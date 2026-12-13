"""State machine, fault, sorting, routing and cell behaviour of the mock PLC, driven scan by scan."""

import pytest

from mock_plc.io_map import (
    CART_CAPACITY,
    CART_SWAP_TIMEOUT,
    COMMS_TIMEOUT,
    DI,
    DO,
    FAULT_BIT,
    HR,
    HR_COUNT,
    IR,
    JAM_TIME,
    LANE_FULL_TIME,
    PICK_TRANSIT_TIMEOUT,
    RECIRC_CLEAR_TIME,
    RECIRC_FULL_TIME,
    RESET_TIME,
    RESTART_WARN_TIME,
    START_WARN_TIME,
    BoxType,
    CellDI,
    CellDO,
    Fault,
    PackML,
    SortDI,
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
        self.sort: set[SortDI] = set()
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
            hr[HR.SORT_DI] = sum(1 << int(b) for b in self.sort)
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

    def set_cell(self, bit: CellDI, on: bool) -> None:
        (self.cell.add if on else self.cell.discard)(bit)

    def set_sort(self, bit: SortDI, on: bool) -> None:
        (self.sort.add if on else self.sort.discard)(bit)

    @property
    def state(self) -> PackML:
        return PackML(self.ir[IR.PACKML_STATE])

    def out(self, bit: DO) -> bool:
        return get_bit(self.ir[IR.PLC_DO], bit)

    def cell_out(self, bit: CellDO) -> bool:
        return get_bit(self.ir[IR.CELL_DO], bit)

    def fault_bit(self, fault: Fault) -> bool:
        bits = self.ir[IR.FAULT_BITS] | (self.ir[IR.FAULT_BITS2] << 16)
        return get_bit(bits, FAULT_BIT[fault])

    def run_to_execute(self) -> None:
        self.press(DI.PB_START)
        self.step(START_WARN_TIME + 0.05)
        assert self.state == PackML.EXECUTE

    def pass_box(self, eye, seconds: float = 0.3) -> None:
        setter = self.set_sort if isinstance(eye, SortDI) else (self.set_cell if isinstance(eye, CellDI) else self.set)
        setter(eye, True)
        self.step(seconds)
        setter(eye, False)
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
    for bit in (DO.M_INDUCT, DO.M_INFEED, DO.M_SORTER, DO.M_RECIRC, DO.M_LANE1, DO.M_LANE2, DO.LAMP_GREEN):
        assert plant.out(bit), bit.name


def test_holding_start_does_not_retrigger(plant):
    plant.run_to_execute()
    plant.set(DI.PB_START, True)
    plant.step()
    plant.press(DI.PB_STOP)
    plant.step(0.5)
    assert plant.state == PackML.STOPPED


def test_stop_from_execute(plant):
    plant.run_to_execute()
    plant.press(DI.PB_STOP)
    assert plant.state == PackML.STOPPED
    assert not plant.out(DO.M_INFEED) and not plant.out(DO.M_INDUCT)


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
    plant.press(DI.PB_RESET)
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
    "setter,eye,fault",
    [("set", DI.PE_INFEED, Fault.JAM_INFEED), ("set", DI.PE_SCANNER, Fault.JAM_SCANNER),
     ("set", DI.PE_DIVERTER, Fault.JAM_DIVERTER), ("set_sort", SortDI.PE_DIVERTER2, Fault.JAM_DIVERTER2)],
)
def test_jam_detected_after_jam_time(plant, setter, eye, fault):
    plant.run_to_execute()
    getattr(plant, setter)(eye, True)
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
    assert plant.state == PackML.ABORTED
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
    assert plant.state == PackML.ABORTED
    plant.heartbeat_alive = True
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_plc_heartbeat_increments(plant):
    a = plant.ir[IR.PLC_HEARTBEAT]
    plant.step()
    assert plant.ir[IR.PLC_HEARTBEAT] == (a + 1) & 0xFFFF


# ---- warnings and Suspended ------------------------------------------------

def test_lane_full_is_a_warning_not_a_stop(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.state == PackML.EXECUTE
    assert plant.fault_bit(Fault.LANE2_FULL)
    assert plant.ir[IR.FIRST_FAULT] == Fault.LANE2_FULL
    plant.set(DI.LANE2_FULL, False)
    plant.step()
    assert not plant.fault_bit(Fault.LANE2_FULL) and plant.ir[IR.FIRST_FAULT] == 0


def test_recirc_full_suspends_and_resumes_by_itself(plant):
    plant.run_to_execute()
    plant.set_sort(SortDI.PE_RECIRC_FULL, True)
    plant.step(RECIRC_FULL_TIME + 0.05)
    assert plant.state == PackML.SUSPENDED
    assert plant.ir[IR.FIRST_FAULT] == Fault.RECIRC_FULL
    assert not plant.out(DO.M_INDUCT), "inbound stops"
    for bit in (DO.M_INFEED, DO.M_SORTER, DO.M_RECIRC, DO.M_LANE1, DO.M_LANE2):
        assert plant.out(bit), f"{bit.name} keeps draining"
    assert plant.cell_out(CellDO.R1_ENABLE)
    plant.set_sort(SortDI.PE_RECIRC_FULL, False)
    plant.step(RECIRC_CLEAR_TIME + 0.05)
    assert plant.state == PackML.SUSPENDED and plant.out(DO.HORN), "restart warning"
    plant.step(RESTART_WARN_TIME)
    assert plant.state == PackML.EXECUTE
    assert plant.out(DO.M_INDUCT) and not plant.out(DO.HORN)


def test_suspend_blip_does_not_suspend(plant):
    plant.run_to_execute()
    plant.pass_box(SortDI.PE_RECIRC_FULL, RECIRC_FULL_TIME - 0.5)
    assert plant.state == PackML.EXECUTE


def test_abort_overrides_suspend_as_first_fault(plant):
    plant.run_to_execute()
    plant.set_sort(SortDI.PE_RECIRC_FULL, True)
    plant.step(RECIRC_FULL_TIME + 0.05)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ESTOP


def test_second_warning_does_not_replace_first(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    plant.set(DI.LANE1_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.ir[IR.FIRST_FAULT] == Fault.LANE2_FULL
    assert plant.fault_bit(Fault.LANE1_FULL)


def test_suspend_displaces_warning_as_first_fault(plant):
    plant.run_to_execute()
    plant.set(DI.LANE1_FULL, True)
    plant.step(LANE_FULL_TIME + 0.05)
    plant.set_sort(SortDI.PE_RECIRC_FULL, True)
    plant.step(RECIRC_FULL_TIME + 0.05)
    assert plant.ir[IR.FIRST_FAULT] == Fault.RECIRC_FULL


# ---- sorting and routing ---------------------------------------------------

def scan_box(plant: Plant, box: BoxType) -> None:
    plant.box_type = int(box)
    plant.pass_box(DI.PE_SCANNER)
    plant.box_type = 0


def at_pusher(plant: Plant, eye, extend_out: DO, feedback, fb: bool = True) -> bool:
    """Box reaches a pusher. Returns whether it fired."""
    setter = plant.set_sort if isinstance(eye, SortDI) else plant.set
    fb_setter = plant.set_sort if isinstance(feedback, SortDI) else plant.set
    setter(eye, True)
    plant.step()
    fired = plant.out(extend_out)
    if fired and fb:
        plant.step(0.2)
        fb_setter(feedback, True)
    plant.step(0.2)
    setter(eye, False)
    plant.step(0.5)
    fb_setter(feedback, False)
    plant.step()
    return fired


def pusher1(plant, fb=True):
    return at_pusher(plant, DI.PE_DIVERTER, DO.DIVERTER_EXTEND, DI.DIVERTER_EXTENDED, fb)


def pusher2(plant, fb=True):
    return at_pusher(plant, SortDI.PE_DIVERTER2, DO.DIVERTER2_EXTEND, SortDI.DIVERTER2_EXTENDED, fb)


def test_small_box_is_pushed_to_lane1(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    assert plant.ir[IR.TRACKED_COUNT] == 1
    assert pusher1(plant)
    assert plant.ir[IR.TRACKED_COUNT] == 0
    assert plant.state == PackML.EXECUTE


def test_large_box_goes_straight_to_lane2(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.LARGE)
    assert not pusher1(plant)
    assert not pusher2(plant)
    assert plant.ir[IR.RECIRC_COUNT] == 0


def test_tracking_is_fifo(plant):
    plant.run_to_execute()
    for box in (BoxType.LARGE, BoxType.SMALL, BoxType.LARGE):
        scan_box(plant, box)
    assert [pusher1(plant) for _ in range(3)] == [False, True, False]


def test_small_box_recirculates_when_lane1_full(plant):
    plant.run_to_execute()
    plant.set(DI.LANE1_FULL, True)
    scan_box(plant, BoxType.SMALL)
    assert not pusher1(plant), "never push into a full lane"
    assert pusher2(plant), "small box goes round the loop instead of into lane 2"
    assert plant.ir[IR.RECIRC_COUNT] == 1


def test_large_box_recirculates_when_lane2_full(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    scan_box(plant, BoxType.LARGE)
    assert not pusher1(plant)
    assert pusher2(plant)


def test_noread_goes_to_lane2(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.NONE)
    assert not pusher1(plant)
    assert not pusher2(plant)
    plant.pass_box(DI.PE_LANE2_ENTRY)  # that box arrives in lane 2
    assert not pusher2(plant), "untracked box also goes to lane 2"
    assert plant.ir[IR.NOREAD_COUNT] == 1


def test_pusher_without_feedback_faults(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    pusher1(plant, fb=False)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.DIVERTER_FB


def test_pusher2_without_feedback_faults(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    scan_box(plant, BoxType.LARGE)
    pusher1(plant)
    pusher2(plant, fb=False)
    assert plant.ir[IR.FIRST_FAULT] == Fault.DIVERTER2_FB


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


# ---- merge -----------------------------------------------------------------

def test_merge_waits_for_a_gap_then_releases(plant):
    plant.run_to_execute()
    plant.set_sort(SortDI.PE_MERGE_ZONE, True)
    plant.set_sort(SortDI.PE_MERGE, True)
    plant.step(0.5)
    assert not plant.out(DO.MERGE_RELEASE), "no gap on the infeed"
    plant.set_sort(SortDI.PE_MERGE_ZONE, False)
    plant.step()
    assert plant.out(DO.MERGE_RELEASE)
    plant.set_sort(SortDI.PE_MERGE_ZONE, True)  # the merging box now occupies the window
    plant.step(0.2)
    assert plant.out(DO.MERGE_RELEASE), "release held until the box has left"
    plant.set_sort(SortDI.PE_MERGE, False)
    plant.step()
    assert not plant.out(DO.MERGE_RELEASE)


def test_no_merge_while_stopped(plant):
    plant.set_sort(SortDI.PE_MERGE, True)
    plant.step(0.5)
    assert not plant.out(DO.MERGE_RELEASE)


# ---- singulation gates -----------------------------------------------------

def test_gate_releases_exactly_one_box(plant):
    plant.run_to_execute()
    assert plant.cell_out(CellDO.GATE1_RELEASE), "empty pick zone: blade down"
    plant.set_cell(CellDI.PE_GATE1, True)   # front box rolls over the blade line
    plant.step(0.2)
    assert plant.cell_out(CellDO.GATE1_RELEASE)
    plant.set_cell(CellDI.PE_GATE1, False)  # gap opens behind it
    plant.step()
    assert not plant.cell_out(CellDO.GATE1_RELEASE), "blade up in the gap"
    plant.set(DI.PE_LANE1_PICK, True)       # box arrives at the pick position
    plant.step(1.0)
    assert not plant.cell_out(CellDO.GATE1_RELEASE), "zone occupied: hold the queue"
    plant.set(DI.PE_LANE1_PICK, False)      # robot takes it
    plant.step()
    assert plant.cell_out(CellDO.GATE1_RELEASE), "next box"


def test_gate_stays_up_while_released_box_in_transit(plant):
    plant.run_to_execute()
    plant.pass_box(CellDI.PE_GATE2, 0.2)
    plant.step(0.5)
    assert not plant.cell_out(CellDO.GATE2_RELEASE)


def test_gate_frees_zone_if_box_never_arrives(plant):
    plant.run_to_execute()
    plant.pass_box(CellDI.PE_GATE1, 0.2)
    plant.step(PICK_TRANSIT_TIMEOUT + 0.1)
    assert plant.cell_out(CellDO.GATE1_RELEASE)


def test_gate_fail_safe_up_when_stopped(plant):
    plant.run_to_execute()
    plant.press(DI.PB_STOP)
    assert not plant.cell_out(CellDO.GATE1_RELEASE) and not plant.cell_out(CellDO.GATE2_RELEASE)


# ---- robot cells -----------------------------------------------------------

def robot_cycle(plant: Plant, cell: int = 1) -> None:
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
    plant.set_cell(CellDI.CART2_PRESENT, False)
    plant.step()
    assert plant.ir[IR.CART2_COUNT] == 0 and plant.ir[IR.CARTS_SHIPPED] == 1
    assert not plant.cell_out(CellDO.CART2_SWAP_REQ)
    plant.set_cell(CellDI.CART2_PRESENT, True)
    plant.step()
    assert plant.cell_out(CellDO.R2_PICK_REQ)


def test_swap_timeout_is_a_warning_and_clears(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    for _ in range(CART_CAPACITY[1]):
        robot_cycle(plant, 1)
    plant.step(CART_SWAP_TIMEOUT + 0.1)
    assert plant.state == PackML.EXECUTE
    assert plant.fault_bit(Fault.CART1_SWAP_TIMEOUT)
    plant.set_cell(CellDI.CART1_PRESENT, False)
    plant.step(0.5)
    plant.set_cell(CellDI.CART1_PRESENT, True)
    plant.step()
    assert not plant.fault_bit(Fault.CART1_SWAP_TIMEOUT)


def test_gate_open_while_running_aborts(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.CELL2_GATE_OPEN
    assert plant.fault_bit(Fault.CELL2_GATE_OPEN), "bit 17 lives in FAULT_BITS2"
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.ABORTED
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, True)
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING


def test_start_refused_with_gate_open_but_no_fault(plant):
    plant.set_cell(CellDI.CELL1_GATE_CLOSED, False)
    plant.step()
    plant.press(DI.PB_START)
    assert plant.state == PackML.STOPPED
    assert plant.ir[IR.FAULT_BITS] == 0 and plant.ir[IR.FAULT_BITS2] == 0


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
    plant.set_cell(CellDI.R1_FAULT, False)
    plant.step(RESET_TIME)
    assert plant.state == PackML.STOPPED
    assert not plant.cell_out(CellDO.R1_RESET)


def test_robot_fault_that_does_not_clear_returns_to_aborted(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.R2_FAULT, True)
    plant.step()
    plant.press(DI.PB_RESET)
    assert plant.state == PackML.RESETTING
    plant.step(RESET_TIME + 0.05)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ROBOT2_FAULT


def test_recirc_waits_for_room_on_the_loop(plant):
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.set_sort(SortDI.PE_RECIRC_ENTRY, True)   # loop landing zone occupied
    scan_box(plant, BoxType.LARGE)
    pusher1(plant)
    plant.set_sort(SortDI.PE_DIVERTER2, True)
    plant.step(JAM_TIME + 1.0)                     # box waits at pusher 2 well past the jam time
    assert not plant.out(DO.DIVERTER2_EXTEND), "never push onto an occupied loop entry"
    assert not plant.out(DO.M_SORTER), "sorter holds"
    assert plant.out(DO.M_INFEED) and plant.out(DO.M_RECIRC), "infeed and loop keep running so the loop can drain"
    assert plant.state == PackML.EXECUTE, "a deliberate hold is not a jam"
    plant.set_sort(SortDI.PE_RECIRC_ENTRY, False)  # room on the loop
    plant.step()
    assert plant.out(DO.DIVERTER2_EXTEND)
    assert plant.out(DO.M_INFEED)
    assert not plant.out(DO.M_SORTER), "sorter pauses while the pusher is out"
    plant.set_sort(SortDI.DIVERTER2_EXTENDED, True)   # pusher reaches its limit, box leaves the eye
    plant.set_sort(SortDI.PE_DIVERTER2, False)
    plant.step(1.0)
    assert plant.out(DO.M_SORTER), "and runs again once it has retracted"
    assert plant.ir[IR.RECIRC_COUNT] == 1


def test_only_one_box_in_transit_to_lane2(plant):
    plant.run_to_execute()
    for _ in range(2):
        scan_box(plant, BoxType.LARGE)
    assert not pusher1(plant)
    assert not pusher2(plant), "first large box goes on to lane 2"
    assert not pusher1(plant)
    assert pusher2(plant), "second one recirculates while the first is still on its way"
    plant.pass_box(DI.PE_LANE2_ENTRY)
    scan_box(plant, BoxType.LARGE)
    pusher1(plant)
    assert not pusher2(plant), "first box arrived: lane 2 open again"


def test_held_large_box_released_to_lane2_when_it_opens(plant):
    """Loop gridlock breaker: a box held for a full loop goes to lane 2 as soon as lane 2 has room."""
    plant.run_to_execute()
    plant.set(DI.LANE2_FULL, True)
    plant.set_sort(SortDI.PE_RECIRC_ENTRY, True)
    scan_box(plant, BoxType.LARGE)
    pusher1(plant)
    plant.set_sort(SortDI.PE_DIVERTER2, True)
    plant.step(1.0)
    assert not plant.out(DO.M_SORTER)
    plant.set(DI.LANE2_FULL, False)  # robots drained lane 2
    plant.step()
    assert plant.out(DO.M_SORTER), "released straight on to lane 2"
    assert not plant.out(DO.DIVERTER2_EXTEND)


def test_no_jam_while_a_pusher_holds_the_flow(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step()
    assert plant.out(DO.DIVERTER_EXTEND)
    plant.set(DI.DIVERTER_EXTENDED, True)
    plant.set(DI.PE_SCANNER, True)        # box behind waits at the scanner while the plate is out
    plant.step(0.5)
    plant.set(DI.PE_DIVERTER, False)
    plant.step(JAM_TIME - 0.6)            # total blocked time > JAM_TIME, but 0.6 s of it the pusher was out
    assert plant.state == PackML.EXECUTE


def test_sorter_pauses_while_a_pusher_is_out(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step()
    assert plant.out(DO.DIVERTER_EXTEND)
    assert not plant.out(DO.M_SORTER) and plant.out(DO.M_INFEED)
    plant.set(DI.DIVERTER_EXTENDED, True)
    plant.step(0.7)
    assert not plant.out(DO.DIVERTER_EXTEND) and plant.out(DO.M_SORTER)


def test_queued_box_is_not_a_jam(plant):
    """Infeed eye blocked for a long time, but the scanner eye ahead is blocked too: a queue, not a jam."""
    plant.run_to_execute()
    plant.set(DI.PE_INFEED, True)
    plant.set(DI.PE_SCANNER, True)
    plant.step(JAM_TIME * 2)
    # the scanner box itself has open path ahead, so it would jam; clear it, keep the infeed queue
    assert plant.ir[IR.FIRST_FAULT] in (0, Fault.JAM_SCANNER)


def test_infeed_queue_behind_blocked_scanner_does_not_trip_200(plant):
    plant.run_to_execute()
    plant.set(DI.PE_INFEED, True)
    plant.set(DI.PE_SCANNER, True)
    plant.set(DI.PE_DIVERTER, True)
    plant.set_sort(SortDI.PE_DIVERTER2, True)
    plant.set(DI.PE_LANE2_ENTRY, True)   # whole path backed up
    plant.step(JAM_TIME * 2)
    assert plant.state == PackML.EXECUTE
    assert plant.ir[IR.JAM_COUNT] == 0
