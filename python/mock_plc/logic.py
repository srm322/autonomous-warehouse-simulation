"""Mock PLC control logic.

A plain-Python stand-in for the Codesys program so the Godot plant can be
developed without Codesys running. Same register map, same states, same fault
codes; simplified internals. `LineController.scan()` is one PLC scan: it takes
the holding-register image and the current time, and returns the
input-register image. No I/O happens here, which keeps it unit-testable.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

from .io_map import (
    CART_CAPACITY,
    CART_SWAP_TIMEOUT,
    CELL_BIT_OFFSET,
    COMMS_TIMEOUT,
    DIVERT_PULSE,
    DIVERTER_FB_TIME,
    DI,
    DO,
    FAULT_BIT,
    FIFO_DEPTH,
    HOLD_FAULTS,
    HR,
    HR_COUNT,
    IR,
    IR_COUNT,
    JAM_FAULTS,
    JAM_TIME,
    LANE_FULL_TIME,
    RESET_TIME,
    ROBOT_RESET_PULSE,
    START_WARN_TIME,
    BoxType,
    CellDI,
    CellDO,
    Fault,
    PackML,
    get_bit,
    pack_bits,
)


class OnDelay:
    """TON: output goes true after `preset` seconds of continuous input."""

    def __init__(self, preset: float):
        self.preset = preset
        self._since: float | None = None

    def __call__(self, inp: bool, now: float) -> bool:
        if not inp:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.preset


class RisingEdge:
    """R_TRIG."""

    def __init__(self) -> None:
        self._last = False

    def __call__(self, inp: bool) -> bool:
        q = inp and not self._last
        self._last = inp
        return q


ROBOT_FAULT = {1: Fault.ROBOT1_FAULT, 2: Fault.ROBOT2_FAULT}
SWAP_TIMEOUT = {1: Fault.CART1_SWAP_TIMEOUT, 2: Fault.CART2_SWAP_TIMEOUT}
GATE_OPEN = {1: Fault.CELL1_GATE_OPEN, 2: Fault.CELL2_GATE_OPEN}


class Cell:
    """PLC side of one palletizing cell: robot handshake, cart count, swap request."""

    def __init__(self, n: int) -> None:
        self.n = n
        self.offset = CELL_BIT_OFFSET[n]
        self.capacity = CART_CAPACITY[n]
        self.count = 0
        self.full = False
        self.req = False
        self.swap_since: float | None = None
        self._done_edge = RisingEdge()
        self._last_present: bool | None = None
        self.outputs = 0

    def inp(self, word: int, cell1_bit: CellDI) -> bool:
        """Read this cell's copy of a cell-1 signal from HR5."""
        return get_bit(word, int(cell1_bit) + self.offset)

    def out_bit(self, cell1_bit: CellDO) -> int:
        return int(cell1_bit) + self.offset


@dataclass
class Counters:
    lane1: int = 0
    lane2: int = 0
    jams: int = 0
    noreads: int = 0
    carts_shipped: int = 0
    uptime_s: float = 0.0


@dataclass
class LineController:
    state: PackML = PackML.STOPPED
    latched: set[Fault] = field(default_factory=set)
    first_fault: int = 0
    counters: Counters = field(default_factory=Counters)
    fifo: deque[int] = field(default_factory=lambda: deque(maxlen=FIFO_DEPTH))
    heartbeat: int = 0

    def __post_init__(self) -> None:
        self._state_since = 0.0
        self._last_now: float | None = None
        self._plant_hb: int | None = None
        self._plant_hb_changed = 0.0
        self._divert_until: float | None = None
        self._divert_started = 0.0
        self._divert_fb_seen = False
        self._jam = {
            Fault.JAM_INFEED: OnDelay(JAM_TIME),
            Fault.JAM_SCANNER: OnDelay(JAM_TIME),
            Fault.JAM_DIVERTER: OnDelay(JAM_TIME),
        }
        self._full = {Fault.LANE1_FULL: OnDelay(LANE_FULL_TIME), Fault.LANE2_FULL: OnDelay(LANE_FULL_TIME)}
        self._start_edge = RisingEdge()
        self._reset_edge = RisingEdge()
        self._scanner_edge = RisingEdge()
        self._diverter_edge = RisingEdge()
        self._lane1_edge = RisingEdge()
        self._lane2_edge = RisingEdge()
        self._outputs = 0
        self.cells = {1: Cell(1), 2: Cell(2)}

    # ---- helpers -------------------------------------------------------
    def _goto(self, state: PackML, now: float) -> None:
        if state != self.state:
            self.state = state
            self._state_since = now

    def _latch(self, fault: Fault) -> None:
        if fault in self.latched:
            return
        self.latched.add(fault)
        if fault in JAM_FAULTS:
            self.counters.jams += 1
        # first-out: an abort fault may displace a hold fault, nothing else is replaced
        if not self.first_fault or (self.first_fault in HOLD_FAULTS and fault not in HOLD_FAULTS):
            self.first_fault = int(fault)

    def _abort_conditions(self, di: int, now: float) -> set[Fault]:
        """Abort-class fault conditions that are physically present right now."""
        present: set[Fault] = set()
        if not get_bit(di, DI.ESTOP_OK):
            present.add(Fault.ESTOP)
        if now - self._plant_hb_changed >= COMMS_TIMEOUT:
            present.add(Fault.COMMS_LOSS)
        if get_bit(di, DI.OL_INFEED):
            present.add(Fault.OL_INFEED)
        if get_bit(di, DI.OL_SORTER):
            present.add(Fault.OL_SORTER)
        return present

    def _robot_faults_present(self, cdi: int) -> set[Fault]:
        return {ROBOT_FAULT[c.n] for c in self.cells.values() if c.inp(cdi, CellDI.R1_FAULT)}

    def _gates_closed(self, cdi: int) -> bool:
        return all(c.inp(cdi, CellDI.CELL1_GATE_CLOSED) for c in self.cells.values())

    def _update_cells(self, di: int, cdi: int, now: float) -> None:
        enable = self.state in (PackML.EXECUTE, PackML.HELD)
        resetting_robots = self.state == PackML.RESETTING and now - self._state_since < ROBOT_RESET_PULSE
        pick_pe = {1: get_bit(di, DI.PE_LANE1_PICK), 2: get_bit(di, DI.PE_LANE2_PICK)}
        for c in self.cells.values():
            ready = c.inp(cdi, CellDI.R1_READY)
            busy = c.inp(cdi, CellDI.R1_BUSY)
            done = c.inp(cdi, CellDI.R1_DONE)
            fault = c.inp(cdi, CellDI.R1_FAULT)
            gate = c.inp(cdi, CellDI.CELL1_GATE_CLOSED)
            present = c.inp(cdi, CellDI.CART1_PRESENT)

            # cart taken away by the AMR: ship it, start counting the next one
            if c._last_present and not present:
                if c.full:
                    self.counters.carts_shipped += 1
                c.count = 0
                c.full = False
            c._last_present = present

            # handshake step 3: robot finished a place
            if c._done_edge(done):
                c.count += 1
                c.req = False
                if c.count >= c.capacity:
                    c.full = True

            # swap request supervision (hold class, clears itself)
            if c.full and c.swap_since is None:
                c.swap_since = now
            if c.swap_since is not None and present and not c.full:
                c.swap_since = None
            fault_code = SWAP_TIMEOUT[c.n]
            if c.swap_since is not None and now - c.swap_since >= CART_SWAP_TIMEOUT:
                self._latch(fault_code)
            elif c.swap_since is None and fault_code in self.latched:
                self.latched.discard(fault_code)
                if self.first_fault == fault_code:
                    self.first_fault = 0

            # handshake step 1: request a pick
            if (not c.req and enable and pick_pe[c.n] and present and not c.full
                    and ready and gate and not fault and not done):
                c.req = True
            if c.req and not busy and not pick_pe[c.n]:
                c.req = False  # box removed before the robot started

            c.outputs = pack_bits({
                c.out_bit(CellDO.R1_ENABLE): enable,
                c.out_bit(CellDO.R1_PICK_REQ): c.req and enable,
                c.out_bit(CellDO.R1_RESET): resetting_robots,
                c.out_bit(CellDO.CART1_SWAP_REQ): c.full,
            })

    # ---- one scan --------------------------------------------------------
    def scan(self, hr: list[int], now: float) -> list[int]:
        if len(hr) != HR_COUNT:
            raise ValueError(f"expected {HR_COUNT} holding registers, got {len(hr)}")
        dt = 0.0 if self._last_now is None else now - self._last_now
        if self._last_now is None:
            self._state_since = now
            self._plant_hb_changed = now
        self._last_now = now
        self.heartbeat = (self.heartbeat + 1) & 0xFFFF

        di = hr[HR.PLANT_DI]
        cdi = hr[HR.CELL_DI]
        box_type = hr[HR.BOX_TYPE]
        plant_hb = hr[HR.PLANT_HEARTBEAT]

        # Comms watchdog: the plant heartbeat must keep changing.
        if plant_hb != self._plant_hb:
            self._plant_hb = plant_hb
            self._plant_hb_changed = now

        start = self._start_edge(get_bit(di, DI.PB_START))
        reset = self._reset_edge(get_bit(di, DI.PB_RESET))
        stop = get_bit(di, DI.PB_STOP)

        conveyors_running = self.state == PackML.EXECUTE

        # Abort-class faults: e-stop, comms, overloads (any state)
        present = self._abort_conditions(di, now)
        for fault in present:
            self._latch(fault)
        # Robot controller faults (not while Resetting: that is when robots get reset)
        if self.state != PackML.RESETTING:
            for fault in self._robot_faults_present(cdi):
                self._latch(fault)
        # Safety gates: opening one while the line can move aborts
        if self.state in (PackML.STARTING, PackML.EXECUTE, PackML.HELD):
            for c in self.cells.values():
                if not c.inp(cdi, CellDI.CELL1_GATE_CLOSED):
                    self._latch(GATE_OPEN[c.n])

        # Jams: photo-eye blocked too long while its belt runs
        jam_inputs = {
            Fault.JAM_INFEED: get_bit(di, DI.PE_INFEED),
            Fault.JAM_SCANNER: get_bit(di, DI.PE_SCANNER),
            Fault.JAM_DIVERTER: get_bit(di, DI.PE_DIVERTER),
        }
        for fault, blocked in jam_inputs.items():
            if self._jam[fault](blocked and conveyors_running, now):
                self._latch(fault)

        # Diverter feedback supervision
        extending = self._divert_until is not None
        if extending:
            if get_bit(di, DI.DIVERTER_EXTENDED):
                self._divert_fb_seen = True
            if not self._divert_fb_seen and now - self._divert_started >= DIVERTER_FB_TIME:
                self._latch(Fault.DIVERTER_FB)
            if now >= self._divert_until:
                self._divert_until = None

        # Lane full (hold class): only meaningful while running
        lane_full_now = {
            Fault.LANE1_FULL: get_bit(di, DI.LANE1_FULL),
            Fault.LANE2_FULL: get_bit(di, DI.LANE2_FULL),
        }
        for fault, blocked in lane_full_now.items():
            timed_out = self._full[fault](blocked and self.state in (PackML.EXECUTE, PackML.HELD), now)
            if timed_out:
                self._latch(fault)
            elif fault in self.latched and not blocked:
                self.latched.discard(fault)
                if self.first_fault == fault:
                    self.first_fault = 0

        abort_latched = any(f not in HOLD_FAULTS for f in self.latched)
        hold_active = any(f in HOLD_FAULTS for f in self.latched)

        # ---- PackML state machine ------------------------------------
        in_state = now - self._state_since
        if abort_latched and self.state != PackML.ABORTED:
            self._goto(PackML.ABORTED, now)
            self._divert_until = None
            self.fifo.clear()
        elif self.state == PackML.STOPPED:
            if start and not stop and self._gates_closed(cdi):
                self._goto(PackML.STARTING, now)
        elif self.state == PackML.STARTING:
            if stop:
                self._goto(PackML.STOPPED, now)
            elif in_state >= START_WARN_TIME:
                self._goto(PackML.EXECUTE, now)
        elif self.state == PackML.EXECUTE:
            if stop:
                self._goto(PackML.STOPPED, now)
            elif hold_active:
                self._goto(PackML.HELD, now)
        elif self.state == PackML.HELD:
            if stop:
                self._goto(PackML.STOPPED, now)
            elif start and not hold_active:
                self._goto(PackML.EXECUTE, now)
        elif self.state == PackML.ABORTED:
            # Reset needs every abort condition gone. For a latched jam that means
            # its own photo-eye is clear; boxes parked on other eyes are fine.
            jam_still_blocked = any(jam_inputs[f] for f in self.latched if f in JAM_FAULTS)
            # Robot faults are not checked here: Resetting pulses the robot reset.
            if (reset and not self._abort_conditions(di, now) and not jam_still_blocked
                    and self._gates_closed(cdi)):
                self.latched.clear()
                self.first_fault = 0
                self._goto(PackML.RESETTING, now)
        elif self.state == PackML.RESETTING:
            if in_state >= RESET_TIME:
                still_faulted = self._robot_faults_present(cdi)
                if still_faulted:  # robot did not clear (box still in the cell)
                    for fault in still_faulted:
                        self._latch(fault)
                    self._goto(PackML.ABORTED, now)
                else:
                    self.fifo.clear()
                    self._goto(PackML.STOPPED, now)

        running = self.state == PackML.EXECUTE

        # ---- Sort tracking (only while running) ----------------------
        if self._scanner_edge(get_bit(di, DI.PE_SCANNER)) and running:
            self.fifo.append(box_type)
        if self._diverter_edge(get_bit(di, DI.PE_DIVERTER)) and running:
            box = self.fifo.popleft() if self.fifo else BoxType.NONE
            if box == BoxType.SMALL:
                self._divert_until = now + DIVERT_PULSE
                self._divert_started = now
                self._divert_fb_seen = False
            elif box != BoxType.LARGE:
                self.counters.noreads += 1
        if self._lane1_edge(get_bit(di, DI.PE_LANE1_ENTRY)):
            self.counters.lane1 += 1
        if self._lane2_edge(get_bit(di, DI.PE_LANE2_ENTRY)):
            self.counters.lane2 += 1

        if running:
            self.counters.uptime_s += dt

        self._update_cells(di, cdi, now)

        # ---- Outputs -------------------------------------------------
        lanes_on = self.state in (PackML.EXECUTE, PackML.HELD)
        self._outputs = pack_bits(
            {
                DO.M_INFEED: running,
                DO.M_SORTER: running,
                DO.M_LANE1: lanes_on,
                DO.M_LANE2: lanes_on,
                DO.DIVERTER_EXTEND: running and self._divert_until is not None,
                DO.LAMP_GREEN: running,
                DO.LAMP_AMBER: self.state in (PackML.STOPPED, PackML.HELD, PackML.RESETTING),
                DO.LAMP_RED: self.state == PackML.ABORTED,
                DO.HORN: self.state == PackML.STARTING,
            }
        )
        return self.input_registers()

    def input_registers(self) -> list[int]:
        ir = [0] * IR_COUNT
        uptime = int(self.counters.uptime_s) & 0xFFFFFFFF
        ir[IR.PLC_DO] = self._outputs
        ir[IR.PACKML_STATE] = int(self.state)
        ir[IR.FIRST_FAULT] = self.first_fault
        ir[IR.FAULT_BITS] = pack_bits({FAULT_BIT[f]: True for f in self.latched})
        ir[IR.PLC_HEARTBEAT] = self.heartbeat
        ir[IR.LANE1_COUNT] = self.counters.lane1 & 0xFFFF
        ir[IR.LANE2_COUNT] = self.counters.lane2 & 0xFFFF
        ir[IR.JAM_COUNT] = self.counters.jams & 0xFFFF
        ir[IR.UPTIME_LO] = uptime & 0xFFFF
        ir[IR.UPTIME_HI] = uptime >> 16
        ir[IR.TRACKED_COUNT] = len(self.fifo)
        ir[IR.NOREAD_COUNT] = self.counters.noreads & 0xFFFF
        ir[IR.CELL_DO] = self.cells[1].outputs | self.cells[2].outputs
        ir[IR.CART1_COUNT] = self.cells[1].count
        ir[IR.CART2_COUNT] = self.cells[2].count
        ir[IR.CARTS_SHIPPED] = self.counters.carts_shipped & 0xFFFF
        return ir
