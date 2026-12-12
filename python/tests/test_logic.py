"""State machine, fault and sorting behaviour of the mock PLC, driven scan by scan."""

import pytest

from mock_plc.io_map import (
    COMMS_TIMEOUT,
    DI,
    DO,
    FAULT_BIT,
    HR,
    HR_COUNT,
    IR,
    JAM_TIME,
    LANE_FULL_TIME,
    RESET_TIME,
    START_WARN_TIME,
    CART_CAPACITY,
    CART_SWAP_TIMEOUT,
    RESET_TIME as _RT,
    BoxType,
    CellDI,
    CellDO,
    Fault,
    PackML,
    get_bit,
)
from mock_plc.logic import LineController

DT = 0.01


class Plant:
    """Minimal test harness: holds plant inputs, steps the controller in 10 ms scans."""

    def __init__(self) -> None:
        self.plc = LineController()
        self.t = 0.0
        self.inputs: set[DI] = {DI.ESTOP_OK}
        # cells healthy by default: robots ready, gates closed, carts parked
        self.cell: set[CellDI] = {
            CellDI.R1_READY, CellDI.CELL1_GATE_CLOSED, CellDI.CART1_PRESENT,
            CellDI.R2_READY, CellDI.CELL2_GATE_CLOSED, CellDI.CART2_PRESENT,
        }
        self.box_type = 0
        self.hb = 0
        self.heartbeat_alive = True
        self.ir = self.step()

    def step(self, seconds: float = DT) -> list[int]:
        end = self.t + seconds
        while True:
            hr = [0] * HR_COUNT
            hr[HR.PLANT_DI] = sum(1 << int(b) for b in self.inputs)
            hr[HR.BOX_TYPE] = self.box_type
            hr[HR.CELL_DI] = sum(1 << int(b) for b in self.cell)
            if self.heartbeat_alive:
                self.hb = (self.hb + 1) & 0xFFFF
            hr[HR.PLANT_HEARTBEAT] = self.hb
            self.ir = self.plc.scan(hr, self.t)
            self.t = round(self.t + DT, 6)
            if self.t >= end - 1e-9:
                return self.ir

    def press(self, button: DI) -> None:
        self.inputs.add(button)
        self.step()
        self.inputs.discard(button)
        self.step()

    def set(self, bit: DI, on: bool) -> None:
        (self.inputs.add if on else self.inputs.discard)(bit)

    @property
    def state(self) -> PackML:
        return PackML(self.ir[IR.PACKML_STATE])

    def out(self, bit: DO) -> bool:
        return get_bit(self.ir[IR.PLC_DO], bit)

    def cell_out(self, bit: CellDO) -> bool:
        return get_bit(self.ir[IR.CELL_DO], bit)

    def set_cell(self, bit: CellDI, on: bool) -> None:
        (self.cell.add if on else self.cell.discard)(bit)

    def fault_bit(self, fault: Fault) -> bool:
        return get_bit(self.ir[IR.FAULT_BITS], FAULT_BIT[fault])

    def run_to_execute(self) -> None:
        self.press(DI.PB_START)
        self.step(START_WARN_TIME + 0.05)
        assert self.state == PackML.EXECUTE

    def pass_box(self, eye: DI, seconds: float = 0.3) -> None:
        self.set(eye, True)
        self.step(seconds)
        self.set(eye, False)
        self.step()


@pytest.fixture
def plant() -> Plant:
    return Plant()


# ---- state machine ---------------------------------------------------------

def test_powers_up_stopped_with_amber(plant):
    assert plant.state == PackML.STOPPED
    assert plant.out(DO.LAMP_AMBER) and not plant.out(DO.M_INFEED)


def test_start_sequence_sounds_horn_then_runs(plant):
    plant.press(DI.PB_START)
    assert plant.state == PackML.STARTING
    assert plant.out(DO.HORN) and not plant.out(DO.M_INFEED)
    plant.step(START_WARN_TIME)
    assert plant.state == PackML.EXECUTE
    assert not plant.out(DO.HORN)
    for bit in (DO.M_INFEED, DO.M_SORTER, DO.M_LANE1, DO.M_LANE2, DO.LAMP_GREEN):
        assert plant.out(bit), bit.name


def test_holding_start_does_not_retrigger(plant):
    plant.run_to_execute()
    plant.set(DI.PB_START, True)  # start held down (stuck button) through the stop
    plant.step()
    plant.press(DI.PB_STOP)
    plant.step(0.5)
    assert plant.state == PackML.STOPPED  # no new rising edge, no restart


def test_stop_from_execute(plant):
    plant.run_to_execute()
    plant.press(DI.PB_STOP)
    assert plant.state == PackML.STOPPED
    assert not plant.out(DO.M_INFEED)


def test_uptime_counts_only_in_execute(plant):
    plant.step(3.0)
    assert plant.ir[IR.UPTIME_LO] == 0
    plant.run_to_execute()
    plant.step(5.0)
    assert plant.ir[IR.UPTIME_LO] == 5


# ---- abort-class faults ----------------------------------------------------

def test_estop_aborts_and_reset_needs_release(plant):
    plant.run_to_execute()
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ESTOP
    assert plant.out(DO.LAMP_RED) and not plant.out(DO.M_SORTER)

    plant.press(DI.PB_RESET)  # still pressed: refused
    assert plant.state == PackML.ABORTED

    plant.set(DI.ESTOP_OK, True)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING
    plant.step(RESET_TIME)
    assert plant.state == PackML.STOPPED
    assert plant.ir[IR.FIRST_FAULT] == 0 and plant.ir[IR.FAULT_BITS] == 0


def test_estop_in_stopped_also_aborts(plant):
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.state == PackML.ABORTED


def test_start_ignored_while_aborted(plant):
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    plant.set(DI.ESTOP_OK, True)
    plant.press(DI.PB_START)
    assert plant.state == PackML.ABORTED


@pytest.mark.parametrize(
    "eye,fault",
    [(DI.PE_INFEED, Fault.JAM_INFEED), (DI.PE_SCANNER, Fault.JAM_SCANNER), (DI.PE_DIVERTER, Fault.JAM_DIVERTER)],
)
def test_jam_detected_after_jam_time(plant, eye, fault):
    plant.run_to_execute()
    plant.set(eye, True)
    plant.step(JAM_TIME - 0.1)
    assert plant.state == PackML.EXECUTE
    plant.step(0.2)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == fault
    assert plant.ir[IR.JAM_COUNT] == 1


def test_jam_reset_refused_until_box_removed(plant):
    plant.run_to_execute()
    plant.set(DI.PE_SCANNER, True)
    plant.step(JAM_TIME + 0.1)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.ABORTED
    plant.set(DI.PE_SCANNER, False)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_reset_allowed_with_boxes_parked_on_eyes(plant):
    """After an e-stop the belts stop wherever they are; a box sitting on a
    photo-eye is not a jam and must not block reset."""
    plant.run_to_execute()
    plant.set(DI.PE_SCANNER, True)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    plant.set(DI.ESTOP_OK, True)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_no_jam_while_stopped(plant):
    plant.set(DI.PE_INFEED, True)
    plant.step(JAM_TIME * 2)
    assert plant.state == PackML.STOPPED


def test_motor_overload_aborts(plant):
    plant.run_to_execute()
    plant.set(DI.OL_SORTER, True)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.OL_SORTER
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.ABORTED  # relay still tripped
    plant.set(DI.OL_SORTER, False)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_first_out_keeps_first_fault(plant):
    plant.run_to_execute()
    plant.set(DI.OL_INFEED, True)
    plant.step()
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.ir[IR.FIRST_FAULT] == Fault.OL_INFEED
    assert plant.fault_bit(Fault.OL_INFEED) and plant.fault_bit(Fault.ESTOP)


def test_comms_loss_from_stale_heartbeat(plant):
    plant.run_to_execute()
    plant.heartbeat_alive = False
    plant.step(COMMS_TIMEOUT - 0.1)
    assert plant.state == PackML.EXECUTE
    plant.step(0.2)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.COMMS_LOSS
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.ABORTED  # still no heartbeat
    plant.heartbeat_alive = True
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_plc_heartbeat_increments(plant):
    a = plant.ir[IR.PLC_HEARTBEAT]
    plant.step()
    assert plant.ir[IR.PLC_HEARTBEAT] == (a + 1) & 0xFFFF


# ---- hold-class faults -----------------------------------------------------

def test_lane_full_holds_and_resumes(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.state == PackML.HELD
    assert plant.ir[IR.FIRST_FAULT] == Fault.LANE2_FULL
    assert not plant.out(DO.M_INFEED) and not plant.out(DO.M_SORTER)
    assert plant.out(DO.M_LANE2) and plant.out(DO.LAMP_AMBER)

    plant.press(DI.PB_START)  # lane still full: stays held
    assert plant.state == PackML.HELD

    plant.set(DI.LANE2_FULL, False)
    plant.step()
    assert plant.ir[IR.FIRST_FAULT] == 0
    plant.press(DI.PB_START)
    assert plant.state == PackML.EXECUTE


def test_brief_lane_full_blip_does_not_hold(plant):
    plant.run_to_execute()
    plant.pass_box(DI.LANE1_FULL, LANE_FULL_TIME - 0.5)
    assert plant.state == PackML.EXECUTE


def test_abort_overrides_hold_as_first_fault(plant):
    plant.run_to_execute()
    plant.set(DI.LANE1_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ESTOP


# ---- sorting ---------------------------------------------------------------

def scan_box(plant: Plant, box: BoxType) -> None:
    plant.box_type = int(box)
    plant.pass_box(DI.PE_SCANNER)
    plant.box_type = 0


def arrive_at_diverter(plant: Plant, feedback: bool = True) -> bool:
    """Box reaches the pusher. Returns whether the pusher fired."""
    plant.set(DI.PE_DIVERTER, True)
    plant.step()
    fired = plant.out(DO.DIVERTER_EXTEND)
    if fired and feedback:
        plant.step(0.2)
        plant.set(DI.DIVERTER_EXTENDED, True)
    plant.step(0.2)
    plant.set(DI.PE_DIVERTER, False)
    plant.step(0.5)
    plant.set(DI.DIVERTER_EXTENDED, False)
    plant.step()
    return fired


def test_small_box_is_pushed_to_lane1(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    assert plant.ir[IR.TRACKED_COUNT] == 1
    assert arrive_at_diverter(plant)
    assert plant.ir[IR.TRACKED_COUNT] == 0
    assert not plant.out(DO.DIVERTER_EXTEND)  # pulse ended
    assert plant.state == PackML.EXECUTE


def test_large_box_passes_through(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.LARGE)
    assert not arrive_at_diverter(plant)
    assert plant.ir[IR.NOREAD_COUNT] == 0


def test_tracking_is_fifo(plant):
    plant.run_to_execute()
    for box in (BoxType.LARGE, BoxType.SMALL, BoxType.LARGE):
        scan_box(plant, box)
    assert plant.ir[IR.TRACKED_COUNT] == 3
    assert [arrive_at_diverter(plant) for _ in range(3)] == [False, True, False]


def test_noread_and_untracked_go_to_lane2(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.NONE)
    assert not arrive_at_diverter(plant)
    assert not arrive_at_diverter(plant)  # nothing tracked at all
    assert plant.ir[IR.NOREAD_COUNT] == 2


def test_diverter_without_feedback_faults(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    arrive_at_diverter(plant, feedback=False)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.DIVERTER_FB


def test_lane_counters(plant):
    plant.run_to_execute()
    plant.pass_box(DI.PE_LANE1_ENTRY)
    plant.pass_box(DI.PE_LANE2_ENTRY)
    plant.pass_box(DI.PE_LANE2_ENTRY)
    assert (plant.ir[IR.LANE1_COUNT], plant.ir[IR.LANE2_COUNT]) == (1, 2)


def test_tracking_cleared_on_abort(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.ir[IR.TRACKED_COUNT] == 0


# ---- robot cells -----------------------------------------------------------

def robot_cycle(plant: Plant, cell: int = 1) -> None:
    """Play the robot side of one handshake: REQ -> BUSY -> DONE -> READY."""
    off = 0 if cell == 1 else 8
    ready, busy, done = CellDI(0 + off), CellDI(1 + off), CellDI(2 + off)
    assert plant.cell_out(CellDO(1 + off)), "expected a pick request"
    plant.set_cell(ready, False)
    plant.set_cell(busy, True)
    plant.step(0.5)
    plant.set_cell(busy, False)
    plant.set_cell(done, True)
    plant.step(0.2)
    assert not plant.cell_out(CellDO(1 + off)), "PLC must drop PICK_REQ after DONE"
    plant.set_cell(done, False)
    plant.set_cell(ready, True)
    plant.step()


def test_robots_enabled_only_when_line_can_run(plant):
    assert not plant.cell_out(CellDO.R1_ENABLE)
    plant.run_to_execute()
    assert plant.cell_out(CellDO.R1_ENABLE) and plant.cell_out(CellDO.R2_ENABLE)


def test_pick_handshake_counts_box_onto_cart(plant):
    plant.run_to_execute()
    assert not plant.cell_out(CellDO.R1_PICK_REQ)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    robot_cycle(plant, 1)
    plant.set(DI.PE_LANE1_PICK, False)
    plant.step()
    assert plant.ir[IR.CART1_COUNT] == 1
    assert not plant.cell_out(CellDO.R1_PICK_REQ)


@pytest.mark.parametrize("missing", [CellDI.R1_READY, CellDI.CART1_PRESENT])
def test_no_pick_without_ready_robot_or_cart(plant, missing):
    plant.run_to_execute()
    plant.set_cell(missing, False)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step(0.2)
    assert not plant.cell_out(CellDO.R1_PICK_REQ)


def test_full_cart_requests_swap_and_ships(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE2_PICK, True)
    plant.step()
    for _ in range(CART_CAPACITY[2]):
        robot_cycle(plant, 2)
    assert plant.ir[IR.CART2_COUNT] == CART_CAPACITY[2]
    assert plant.cell_out(CellDO.CART2_SWAP_REQ)
    plant.step(0.2)
    assert not plant.cell_out(CellDO.R2_PICK_REQ), "no picks onto a full cart"
    plant.set_cell(CellDI.CART2_PRESENT, False)  # AMR lifts the cart away
    plant.step()
    assert plant.ir[IR.CART2_COUNT] == 0 and plant.ir[IR.CARTS_SHIPPED] == 1
    assert not plant.cell_out(CellDO.CART2_SWAP_REQ)
    plant.set_cell(CellDI.CART2_PRESENT, True)  # empty cart delivered
    plant.step()
    assert plant.cell_out(CellDO.R2_PICK_REQ)


def test_swap_timeout_holds_then_clears(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    for _ in range(CART_CAPACITY[1]):
        robot_cycle(plant, 1)
    plant.step(CART_SWAP_TIMEOUT + 0.1)  # AMR fleet never comes
    assert plant.state == PackML.HELD
    assert plant.ir[IR.FIRST_FAULT] == Fault.CART1_SWAP_TIMEOUT
    plant.set_cell(CellDI.CART1_PRESENT, False)
    plant.step(0.5)
    plant.set_cell(CellDI.CART1_PRESENT, True)
    plant.step()
    assert not plant.fault_bit(Fault.CART1_SWAP_TIMEOUT)
    plant.press(DI.PB_START)
    assert plant.state == PackML.EXECUTE


def test_gate_open_while_running_aborts(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.CELL2_GATE_OPEN
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.ABORTED  # gate still open
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, True)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_start_refused_with_gate_open_but_no_fault(plant):
    plant.set_cell(CellDI.CELL1_GATE_CLOSED, False)
    plant.step()
    plant.press(DI.PB_START)
    assert plant.state == PackML.STOPPED
    assert plant.ir[IR.FAULT_BITS] == 0


def test_robot_fault_aborts_and_reset_pulses_robot(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.R1_FAULT, True)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ROBOT1_FAULT
    assert not plant.cell_out(CellDO.R1_ENABLE)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING
    assert plant.cell_out(CellDO.R1_RESET)
    plant.set_cell(CellDI.R1_FAULT, False)  # robot clears on the reset pulse
    plant.step(_RT)
    assert plant.state == PackML.STOPPED
    assert not plant.cell_out(CellDO.R1_RESET)


def test_robot_fault_that_does_not_clear_returns_to_aborted(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.R2_FAULT, True)  # dropped box still in the cell
    plant.step()
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING
    plant.step(_RT + 0.05)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ROBOT2_FAULT


def test_second_hold_fault_does_not_replace_first(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    plant.set(DI.LANE1_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.ir[IR.FIRST_FAULT] == Fault.LANE2_FULL
    assert plant.fault_bit(Fault.LANE1_FULL)
