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
    LANE_EMPTY_TIME,
    THROTTLE_CYCLE,
    THROTTLE_ON,
    TRACK_MIN_1,
    TRACK_MIN_2,
    BLOCKED_TIME,
    UNBLOCKED_TIME,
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
            CellDI.R1_READY, CellDI.CELL1_GATE_CLOSED, CellDI.CART1A_PRESENT, CellDI.CART1B_PRESENT,
            CellDI.R2_READY, CellDI.CELL2_GATE_CLOSED, CellDI.CART2A_PRESENT, CellDI.CART2B_PRESENT,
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
    for bit in (DO.M_INDUCT, DO.M_INFEED, DO.M_SORTER, DO.M_EXCEPT, DO.M_LANE1, DO.M_LANE2, DO.LAMP_GREEN):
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
    if eye == SortDI.PE_DIVERTER2:
        # a tracked large box that should roll straight on to lane 2, but sticks at pusher 2
        plant.box_type = int(BoxType.LARGE)
        plant.pass_box(DI.PE_SCANNER)
        plant.box_type = 0
        plant.step(TRACK_MIN_1)
        plant.pass_box(DI.PE_DIVERTER)
        plant.step(TRACK_MIN_2)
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


# ---- warnings, flow control and Suspended -----------------------------------

def test_lane_full_is_a_warning_not_a_stop(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE2, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.state == PackML.EXECUTE
    assert plant.fault_bit(Fault.LANE2_FULL)
    plant.set(DI.PE_LANE2, False)
    plant.step()
    assert not plant.fault_bit(Fault.LANE2_FULL) and plant.ir[IR.FIRST_FAULT] == 0


def test_except_full_is_a_warning(plant):
    plant.set_sort(SortDI.PE_EXCEPT_FULL, True)
    plant.step(2.1)
    assert plant.fault_bit(Fault.EXCEPT_FULL) and plant.state == PackML.STOPPED


def test_second_warning_does_not_replace_first(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE2, True)
    plant.step(LANE_FULL_TIME + 0.05)
    plant.set(DI.PE_LANE1, True)
    plant.step(LANE_FULL_TIME + 0.05)
    assert plant.ir[IR.FIRST_FAULT] == Fault.LANE2_FULL
    assert plant.fault_bit(Fault.LANE1_FULL)


# ---- sorting and routing ---------------------------------------------------

def scan_box(plant: Plant, box: BoxType) -> None:
    plant.box_type = int(box)
    plant.pass_box(DI.PE_SCANNER)
    plant.box_type = 0
    plant.step(TRACK_MIN_1)   # sorter carries it down to pusher 1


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
    plant.step(TRACK_MIN_2)   # from pusher 1 down to pusher 2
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
    assert plant.out(DO.M_SORTER), "lane 2 had room: no hold"


def test_noread_goes_to_problem_solve(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.NONE)
    assert not pusher1(plant)
    assert pusher2(plant)
    assert plant.ir[IR.NOREAD_COUNT] == 1 and plant.ir[IR.EXCEPT_COUNT] == 1


def test_untracked_box_goes_to_problem_solve(plant):
    plant.run_to_execute()
    assert pusher2(plant)


def test_tracking_is_fifo(plant):
    plant.run_to_execute()
    for box in (BoxType.LARGE, BoxType.SMALL, BoxType.LARGE):
        scan_box(plant, box)
    result = []
    for _ in range(3):
        pushed = pusher1(plant)
        result.append(pushed)
        plant.pass_box(DI.PE_LANE1 if pushed else DI.PE_LANE2)   # each box arrives in its lane
    assert result == [False, True, False]


def test_small_box_overflows_to_lane2_when_lane1_full(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    scan_box(plant, BoxType.SMALL)
    assert not pusher1(plant), "never push into a full lane"
    assert plant.out(DO.M_SORTER), "lane 2 has room: no hold"
    assert not pusher2(plant), "passed on to lane 2"


def test_large_box_overflows_to_lane1_when_lane2_full(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE2, True)
    scan_box(plant, BoxType.LARGE)
    assert pusher1(plant), "large box pushed into lane 1 instead of waiting"


def test_box_held_at_pusher1_only_when_both_lanes_full(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    plant.set(DI.PE_LANE2, True)
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step(1.0)
    assert not plant.out(DO.DIVERTER_EXTEND)
    assert not plant.out(DO.M_SORTER) and plant.out(DO.M_INFEED), "sorter holds, infeed accumulates"
    plant.set(DI.PE_LANE2, False)     # lane 2 frees first: the small box goes there
    plant.step()
    assert plant.out(DO.M_SORTER) and not plant.out(DO.DIVERTER_EXTEND)


def test_box_committed_to_lane2_waits_at_pusher2(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.LARGE)
    assert not pusher1(plant)            # lane 2 had room: rolls on
    plant.set(DI.PE_LANE2, True)       # ...but fills before it gets there
    plant.set_sort(SortDI.PE_DIVERTER2, True)
    plant.step(1.0)
    assert not plant.out(DO.M_SORTER)
    assert not plant.out(DO.DIVERTER2_EXTEND), "sorted boxes are never sent to problem solve"
    plant.set(DI.PE_LANE2, False)
    plant.step()
    assert plant.out(DO.M_SORTER)


def test_two_boxes_in_flight_to_lane2_then_a_third_waits(plant):
    """Metered boxes on a moving sorter: two may roll on towards lane 2 at once; a third waits for
    the first to arrive, so a lane that fills up never has boxes stuck at the sorter's end."""
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)       # no overflow possible: all must go to lane 2
    for _ in range(3):
        scan_box(plant, BoxType.LARGE)
    pusher1(plant)
    pusher2(plant)                       # first goes on
    plant.step(TRACK_MIN_1)
    pusher1(plant)
    pusher2(plant)                       # second goes on too, no hold
    assert plant.plc._lane2_transit == 2
    plant.step(TRACK_MIN_1)
    plant.set(DI.PE_DIVERTER, True)      # third reaches pusher 1: two already in flight, lane 1 full
    plant.step(0.5)
    assert not plant.out(DO.M_SORTER), "third waits while two are still on their way"
    plant.pass_box(DI.PE_LANE2)          # first arrives
    assert plant.out(DO.M_SORTER), "third released on towards lane 2"


def test_lane2_queue_room_limits_boxes_in_flight(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    for _ in range(6):                   # lane 2 already holds six boxes
        plant.pass_box(DI.PE_LANE2, 0.05)
    scan_box(plant, BoxType.LARGE)
    plant.set(DI.PE_DIVERTER, True)
    plant.step(0.5)
    assert not plant.out(DO.M_SORTER), "no queue room in lane 2: the box waits at pusher 1"


def test_long_hold_suspends_induct_and_resumes(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    plant.set(DI.PE_LANE2, True)
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step(BLOCKED_TIME + 0.1)
    assert plant.state == PackML.SUSPENDED
    assert plant.ir[IR.FIRST_FAULT] == Fault.LINE_BLOCKED
    assert not plant.out(DO.M_INDUCT), "induct stops"
    assert plant.out(DO.M_INFEED) and plant.out(DO.M_LANE1) and plant.cell_out(CellDO.R1_ENABLE), "the rest keeps draining"
    plant.set(DI.PE_LANE1, False)      # robot drained lane 1
    plant.set(DI.PE_LANE2, False)
    plant.step()
    plant.set(DI.DIVERTER_EXTENDED, True)
    plant.set(DI.PE_DIVERTER, False)
    plant.step(UNBLOCKED_TIME + 0.1)
    assert plant.state == PackML.SUSPENDED and plant.out(DO.HORN), "restart warning"
    plant.step(RESTART_WARN_TIME)
    assert plant.state == PackML.EXECUTE and plant.out(DO.M_INDUCT)


def test_short_hold_does_not_suspend(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    plant.set(DI.PE_LANE2, True)
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step(BLOCKED_TIME - 0.5)
    plant.set(DI.PE_LANE1, False)
    plant.set(DI.PE_LANE2, False)
    plant.step()
    assert plant.state == PackML.EXECUTE


def test_abort_overrides_suspend_as_first_fault(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1, True)
    plant.set(DI.PE_LANE2, True)
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step(BLOCKED_TIME + 0.1)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.ESTOP


def test_pusher_without_feedback_faults(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    pusher1(plant, fb=False)
    assert plant.state == PackML.ABORTED
    assert plant.ir[IR.FIRST_FAULT] == Fault.DIVERTER_FB


def test_pusher2_without_feedback_faults(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.NONE)
    pusher1(plant)
    pusher2(plant, fb=False)
    assert plant.ir[IR.FIRST_FAULT] == Fault.DIVERTER2_FB


def test_sorter_keeps_running_through_a_pusher_stroke(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.PE_DIVERTER, True)
    plant.step()
    assert plant.out(DO.DIVERTER_EXTEND)
    assert plant.out(DO.M_SORTER) and plant.out(DO.M_INFEED), "boxes are metered apart: no stop for a push"
    plant.set(DI.DIVERTER_EXTENDED, True)
    plant.set(DI.PE_DIVERTER, False)
    plant.step(0.7)
    assert not plant.out(DO.DIVERTER_EXTEND) and plant.out(DO.M_SORTER)


def test_infeed_queue_behind_blocked_scanner_does_not_jam(plant):
    plant.run_to_execute()
    for eye in (DI.PE_INFEED, DI.PE_SCANNER, DI.PE_DIVERTER, DI.PE_LANE2):
        plant.set(eye, True)
    plant.set_sort(SortDI.PE_DIVERTER2, True)
    plant.step(JAM_TIME * 2)
    assert plant.ir[IR.JAM_COUNT] == 0


def test_lane_counters(plant):
    plant.run_to_execute()
    plant.pass_box(DI.PE_LANE1)
    plant.pass_box(DI.PE_LANE2)
    plant.pass_box(DI.PE_LANE2)
    assert (plant.ir[IR.LANE1_COUNT], plant.ir[IR.LANE2_COUNT]) == (1, 2)


def test_tracking_cleared_on_abort(plant):
    plant.run_to_execute()
    scan_box(plant, BoxType.SMALL)
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    assert plant.ir[IR.TRACKED_COUNT] == 0


# ---- vacuum pick from the end stop, capacity routing, fleet alarm -----------

def test_robot_picks_lead_box_from_end_stop_without_a_gate(plant):
    """Vacuum gripper lifts the lead box straight up: a box at the end stop is enough."""
    plant.run_to_execute()
    assert not plant.cell_out(CellDO.R1_PICK_REQ)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    assert plant.cell_out(CellDO.R1_PICK_REQ)


def test_one_lane_eye_counts_and_signals_full(plant):
    plant.run_to_execute()
    plant.pass_box(DI.PE_LANE1)
    assert plant.ir[IR.LANE1_COUNT] == 1
    assert plant.plc.cells[1].queued == 1
    plant.set(DI.PE_LANE1, True)
    plant.step(LANE_FULL_TIME + 0.1)
    assert plant.fault_bit(Fault.LANE1_FULL)


def test_lane_queue_drops_when_robot_places(plant):
    plant.run_to_execute()
    plant.pass_box(DI.PE_LANE1)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    robot_cycle(plant, 1)
    assert plant.plc.cells[1].queued == 0


def test_lane_queue_self_heals_when_lane_seen_empty(plant):
    plant.run_to_execute()
    plant.pass_box(DI.PE_LANE1)
    plant.pass_box(DI.PE_LANE1)
    plant.step(LANE_EMPTY_TIME + 0.1)
    assert plant.plc.cells[1].queued == 0


def test_capacity_routing_avoids_cell_waiting_for_carts(plant):
    """Cell 1 has no cart it can fill (AMR late or down): a small box goes to lane 2 straight away."""
    plant.run_to_execute()
    plant.set_cell(CellDI.CART1A_PRESENT, False)
    plant.set_cell(CellDI.CART1B_PRESENT, False)
    plant.step()
    scan_box(plant, BoxType.SMALL)
    plant.pass_box(DI.PE_DIVERTER)
    plant.step(0.1)
    assert not plant.out(DO.DIVERTER_EXTEND), "small box must not be pushed to a cell with no cart"
    assert plant.ir[IR.TRACKED_COUNT] == 1, "passed on towards lane 2"


def test_capacity_routing_balances_queues(plant):
    """Lane 1 already has more boxes queued than its carts can take: a small box goes to lane 2."""
    plant.run_to_execute()
    for _ in range(2 * 6 + 1):
        plant.pass_box(DI.PE_LANE1, 0.05)
    scan_box(plant, BoxType.SMALL)
    plant.pass_box(DI.PE_DIVERTER)
    plant.step(0.1)
    assert not plant.out(DO.DIVERTER_EXTEND)


def test_fleet_degraded_warns_and_calls_problem_solve(plant):
    plant.run_to_execute()
    assert not plant.out(DO.PS_BEACON)
    plant.sort.add(SortDI.FLEET_DEGRADED)
    plant.step()
    assert plant.fault_bit(Fault.FLEET_DEGRADED)
    assert plant.out(DO.PS_BEACON)
    assert plant.ir[IR.PACKML_STATE] == PackML.EXECUTE, "a warning: the line keeps running"
    plant.sort.discard(SortDI.FLEET_DEGRADED)
    plant.step()
    assert not plant.fault_bit(Fault.FLEET_DEGRADED)
    assert not plant.out(DO.PS_BEACON)


# ---- robot cells and dual cart stations ---------------------------------------

def robot_cycle(plant: Plant, cell: int = 1) -> bool:
    """Play the robot side of one handshake. Returns whether the PLC asked to place on station B."""
    off = 0 if cell == 1 else 8
    ready, busy, done = CellDI(0 + off), CellDI(1 + off), CellDI(2 + off)
    assert plant.cell_out(CellDO(1 + off)), "expected a pick request"
    place_b = plant.cell_out(CellDO(6 + off))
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
    return place_b


def test_robots_enabled_only_when_line_can_run(plant):
    assert not plant.cell_out(CellDO.R1_ENABLE)
    plant.run_to_execute()
    assert plant.cell_out(CellDO.R1_ENABLE) and plant.cell_out(CellDO.R2_ENABLE)


def test_pick_handshake_counts_box_onto_station_a(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    assert robot_cycle(plant, 1) is False
    assert plant.ir[IR.CART1A_COUNT] == 1 and plant.ir[IR.CART1B_COUNT] == 0


def test_robot_switches_to_station_b_while_a_is_swapped(plant):
    plant.run_to_execute()
    plant.set(DI.PE_LANE2_PICK, True)
    plant.step()
    for _ in range(CART_CAPACITY[2]):
        assert robot_cycle(plant, 2) is False
    assert plant.cell_out(CellDO.CART2A_SWAP_REQ)
    assert robot_cycle(plant, 2) is True, "keeps working on station B"
    assert plant.ir[IR.CART2B_COUNT] == 1
    plant.set_cell(CellDI.CART2A_PRESENT, False)   # AMR takes the full cart
    plant.step()
    assert plant.ir[IR.CART2A_COUNT] == 0 and plant.ir[IR.CARTS_SHIPPED] == 1
    assert not plant.cell_out(CellDO.CART2A_SWAP_REQ)
    plant.set_cell(CellDI.CART2A_PRESENT, True)    # empty cart delivered
    plant.step()
    assert robot_cycle(plant, 2) is True, "stays on B until B is full"


@pytest.mark.parametrize("missing", [CellDI.R1_READY])
def test_no_pick_without_ready_robot(plant, missing):
    plant.run_to_execute()
    plant.set_cell(missing, False)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step(0.2)
    assert not plant.cell_out(CellDO.R1_PICK_REQ)


def test_no_pick_without_any_cart(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.CART1A_PRESENT, False)
    plant.set_cell(CellDI.CART1B_PRESENT, False)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step(0.2)
    assert not plant.cell_out(CellDO.R1_PICK_REQ)


def test_swap_timeout_is_a_warning_and_clears(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.CART1B_PRESENT, False)
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    for _ in range(CART_CAPACITY[1]):
        robot_cycle(plant, 1)
    plant.step(CART_SWAP_TIMEOUT + 0.1)
    assert plant.state == PackML.EXECUTE
    assert plant.fault_bit(Fault.CART1_SWAP_TIMEOUT)
    plant.set_cell(CellDI.CART1A_PRESENT, False)
    plant.step(0.5)
    plant.set_cell(CellDI.CART1A_PRESENT, True)
    plant.step()
    assert not plant.fault_bit(Fault.CART1_SWAP_TIMEOUT)


def cell_reset(plant: Plant, n: int) -> None:
    """Technician presses the cell reset button at the gate."""
    bit = CellDI.CELL1_RESET if n == 1 else CellDI.CELL2_RESET
    plant.set_cell(bit, True)
    plant.step(0.1)
    plant.set_cell(bit, False)
    plant.step()


def test_gate_open_while_running_stops_that_cell_only(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, False)
    plant.step()
    assert plant.state == PackML.EXECUTE, "a cell gate stops its own cell, not the line"
    assert plant.fault_bit(Fault.CELL2_GATE_OPEN), "bit 19 lives in FAULT_BITS2"
    assert not plant.cell_out(CellDO.R2_ENABLE)
    assert not plant.out(DO.M_LANE2), "lane 2 pick zone is inside the fence"
    assert plant.cell_out(CellDO.R1_ENABLE) and plant.out(DO.M_LANE1)
    cell_reset(plant, 2)
    assert plant.fault_bit(Fault.CELL2_GATE_OPEN), "reset refused while the gate is open"
    plant.set_cell(CellDI.CELL2_GATE_CLOSED, True)
    plant.step()
    assert plant.fault_bit(Fault.CELL2_GATE_OPEN), "closing the gate alone does not restart the cell"
    cell_reset(plant, 2)
    assert not plant.fault_bit(Fault.CELL2_GATE_OPEN)
    assert plant.cell_out(CellDO.R2_ENABLE) and plant.out(DO.M_LANE2)


def test_line_starts_with_a_cell_gate_open(plant):
    plant.set_cell(CellDI.CELL1_GATE_CLOSED, False)
    plant.step()
    plant.press(DI.PB_START)
    plant.step(START_WARN_TIME + 0.05)
    assert plant.state == PackML.EXECUTE
    assert plant.fault_bit(Fault.CELL1_GATE_OPEN)
    assert not plant.cell_out(CellDO.R1_ENABLE)


def test_main_robot_down_line_keeps_running_on_the_other_cell(plant):
    """Robot 1 faults: cell 1 stops, small boxes go to lane 2, the line never stops."""
    plant.run_to_execute()
    plant.set_cell(CellDI.R1_FAULT, True)
    plant.step()
    assert plant.state == PackML.EXECUTE
    assert plant.ir[IR.FIRST_FAULT] == Fault.ROBOT1_FAULT
    assert not plant.cell_out(CellDO.R1_ENABLE)
    scan_box(plant, BoxType.SMALL)
    plant.pass_box(DI.PE_DIVERTER)
    plant.step(0.1)
    assert not plant.out(DO.DIVERTER_EXTEND), "nothing is pushed to a cell that is down"
    assert plant.out(DO.M_SORTER), "rolls on to lane 2 without a hold"
    plant.set(DI.PE_LANE1_PICK, True)
    plant.step()
    assert not plant.cell_out(CellDO.R1_PICK_REQ)


def test_robot_repaired_by_technician_cell_reset_pulses_robot(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.R1_FAULT, True)
    plant.step()
    plant.set_cell(CellDI.CELL1_GATE_CLOSED, False)   # technician goes in
    plant.step(5.0)
    plant.set_cell(CellDI.CELL1_GATE_CLOSED, True)    # comes out, closes the gate
    cell_reset(plant, 1)
    assert plant.cell_out(CellDO.R1_RESET), "cell reset pulses the robot controller reset"
    plant.set_cell(CellDI.R1_FAULT, False)            # robot controller clears
    plant.step(0.6)
    assert not plant.fault_bit(Fault.ROBOT1_FAULT) and not plant.fault_bit(Fault.CELL1_GATE_OPEN)
    assert plant.cell_out(CellDO.R1_ENABLE) and not plant.cell_out(CellDO.R1_RESET)
    assert plant.state == PackML.EXECUTE


def test_robot_fault_that_does_not_clear_comes_back_after_cell_reset(plant):
    plant.run_to_execute()
    plant.set_cell(CellDI.R2_FAULT, True)
    plant.step()
    cell_reset(plant, 2)
    plant.step(0.6)
    assert plant.fault_bit(Fault.ROBOT2_FAULT)
    assert plant.state == PackML.EXECUTE


def test_all_robots_down_line_suspends_then_resumes(plant):
    """Both robots fault: no cell can take a box, the box waits at pusher 1 and the induct suspends.
    Technicians fix both cells; the line resumes by itself."""
    plant.run_to_execute()
    plant.set_cell(CellDI.R1_FAULT, True)
    plant.set_cell(CellDI.R2_FAULT, True)
    plant.step()
    assert plant.state == PackML.EXECUTE
    scan_box(plant, BoxType.LARGE)
    plant.pass_box(DI.PE_DIVERTER)
    plant.step(BLOCKED_TIME + 0.1)
    assert plant.state == PackML.SUSPENDED
    assert plant.fault_bit(Fault.LINE_BLOCKED)
    assert not plant.out(DO.M_INDUCT) and plant.out(DO.M_INFEED)
    plant.set_cell(CellDI.R2_FAULT, False)
    cell_reset(plant, 2)
    plant.step(UNBLOCKED_TIME + RESTART_WARN_TIME + 0.2)
    assert plant.state == PackML.EXECUTE, "one cell back is enough to run"
    assert plant.fault_bit(Fault.ROBOT1_FAULT)
    plant.set_cell(CellDI.R1_FAULT, False)
    cell_reset(plant, 1)
    plant.step(0.6)
    assert not plant.fault_bit(Fault.ROBOT1_FAULT)


def test_problem_solve_station_signals(plant):
    plant.run_to_execute()
    plant.sort.add(SortDI.PS_DEGRADED)
    plant.step()
    assert plant.fault_bit(Fault.PS_STATION_DOWN) and plant.out(DO.PS_BEACON)
    plant.sort.add(SortDI.PS_ALL_DOWN)
    plant.step()
    assert plant.fault_bit(Fault.PS_ALL_DOWN)
    assert plant.state == PackML.EXECUTE
    plant.sort.clear()
    plant.step()
    assert not plant.fault_bit(Fault.PS_STATION_DOWN) and not plant.fault_bit(Fault.PS_ALL_DOWN)



def test_untracked_box_after_abort_goes_to_problem_solve(plant):
    """A box that was already past the scanner when an abort cleared tracking must not take the
    queue entry of the box scanned behind it after the restart."""
    plant.run_to_execute()
    plant.set(DI.ESTOP_OK, False)
    plant.step()
    plant.set(DI.ESTOP_OK, True)
    plant.press(DI.PB_RESET)
    plant.step(RESET_TIME + 0.1)
    plant.run_to_execute()
    plant.box_type = int(BoxType.SMALL)
    plant.pass_box(DI.PE_SCANNER)          # the box behind is scanned...
    plant.box_type = 0
    assert not pusher1(plant), "...so the untracked box arriving first is not pushed to lane 1"
    assert plant.ir[IR.NOREAD_COUNT] == 1
    plant.step(TRACK_MIN_1)
    assert pusher1(plant), "the scanned box keeps its own entry"



def test_induct_throttles_while_a_cell_is_down(plant):
    """One cell can only take about half the flow: the induct runs half the time instead of
    running flat out into a blocked sorter."""
    plant.run_to_execute()
    assert plant.out(DO.M_INDUCT)
    plant.set_cell(CellDI.R1_FAULT, True)
    plant.step()
    on = 0
    total = int(THROTTLE_CYCLE * 2 / 0.01)
    for _ in range(total):
        plant.step()
        on += plant.out(DO.M_INDUCT)
    assert abs(on / total - THROTTLE_ON / THROTTLE_CYCLE) < 0.05
    assert plant.out(DO.M_INFEED) and plant.out(DO.M_SORTER), "only the induct is metered"
    plant.set_cell(CellDI.R1_FAULT, False)
    plant.set_cell(CellDI.CELL1_RESET, True)
    plant.step(0.1)
    plant.set_cell(CellDI.CELL1_RESET, False)
    plant.step(0.6)
    assert plant.out(DO.M_INDUCT), "full flow once the cell is back"
