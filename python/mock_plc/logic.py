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
    HR,
    HR_COUNT,
    IR,
    IR_COUNT,
    JAM_FAULTS,
    JAM_TIME,
    LANE_FULL_TIME,
    LANE2_TRANSIT_TIMEOUT,
    PICK_TRANSIT_TIMEOUT,
    RECIRC_CLEAR_TIME,
    RECIRC_FULL_TIME,
    RESET_TIME,
    RESTART_WARN_TIME,
    ROBOT_RESET_PULSE,
    SELF_CLEARING,
    START_WARN_TIME,
    SUSPEND_FAULTS,
    WARNING_FAULTS,
    BoxType,
    CellDI,
    CellDO,
    Fault,
    PackML,
    SortDI,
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


class FallingEdge:
    """F_TRIG."""

    def __init__(self) -> None:
        self._last = False

    def __call__(self, inp: bool) -> bool:
        q = self._last and not inp
        self._last = inp
        return q


class Pusher:
    """One pusher/diverter: timed extend pulse with extended-feedback supervision."""

    def __init__(self, fault: Fault) -> None:
        self.fault = fault
        self.until: float | None = None
        self.started = 0.0
        self.fb_seen = False

    def fire(self, now: float) -> None:
        self.until = now + DIVERT_PULSE
        self.started = now
        self.fb_seen = False

    def supervise(self, extended: bool, now: float) -> Fault | None:
        if self.until is None:
            return None
        if extended:
            self.fb_seen = True
        failed = not self.fb_seen and now - self.started >= DIVERTER_FB_TIME
        if now >= self.until:
            self.until = None
        return self.fault if failed else None

    @property
    def extending(self) -> bool:
        return self.until is not None


ROBOT_FAULT = {1: Fault.ROBOT1_FAULT, 2: Fault.ROBOT2_FAULT}
SWAP_TIMEOUT = {1: Fault.CART1_SWAP_TIMEOUT, 2: Fault.CART2_SWAP_TIMEOUT}
GATE_OPEN = {1: Fault.CELL1_GATE_OPEN, 2: Fault.CELL2_GATE_OPEN}
PICK_PE = {1: DI.PE_LANE1_PICK, 2: DI.PE_LANE2_PICK}


class Cell:
    """PLC side of one palletizing cell: singulation gate, robot handshake, cart count, swap request."""

    def __init__(self, n: int) -> None:
        self.n = n
        self.offset = CELL_BIT_OFFSET[n]
        self.capacity = CART_CAPACITY[n]
        self.count = 0
        self.full = False
        self.req = False
        self.swap_since: float | None = None
        self.releasing = False         # singulation gate is down, letting one box through
        self.seen_box = False          # a box has reached the gate during this release
        self.zone_reserved = False     # a released box is on its way to / sitting in the pick zone
        self.reserved_since = 0.0
        self._done_edge = RisingEdge()
        self._pick_fall = FallingEdge()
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
    recirc: int = 0
    carts_shipped: int = 0
    uptime_s: float = 0.0


@dataclass
class LineController:
    state: PackML = PackML.STOPPED
    latched: set[Fault] = field(default_factory=set)
    first_fault: int = 0
    counters: Counters = field(default_factory=Counters)
    fifo: deque[int] = field(default_factory=lambda: deque(maxlen=FIFO_DEPTH))    # scanner -> diverter 1
    fifo2: deque[int] = field(default_factory=lambda: deque(maxlen=FIFO_DEPTH))   # diverter 1 -> diverter 2
    heartbeat: int = 0

    def __post_init__(self) -> None:
        self._state_since = 0.0
        self._last_now: float | None = None
        self._plant_hb: int | None = None
        self._plant_hb_changed = 0.0
        self._unsuspend_since: float | None = None
        self.pusher1 = Pusher(Fault.DIVERTER_FB)
        self.pusher2 = Pusher(Fault.DIVERTER2_FB)
        self._jam = {f: OnDelay(JAM_TIME) for f in JAM_FAULTS}
        self._full = {Fault.LANE1_FULL: OnDelay(LANE_FULL_TIME), Fault.LANE2_FULL: OnDelay(LANE_FULL_TIME)}
        self._recirc_full = OnDelay(RECIRC_FULL_TIME)
        self._recirc_clear = OnDelay(RECIRC_CLEAR_TIME)
        self._start_edge = RisingEdge()
        self._reset_edge = RisingEdge()
        self._scanner_edge = RisingEdge()
        self._diverter_edge = RisingEdge()
        self._diverter2_edge = RisingEdge()
        self._lane1_edge = RisingEdge()
        self._lane2_edge = RisingEdge()
        self._merging = False
        self._pending_recirc = False   # a box at pusher 2 must recirculate but the loop entry is occupied
        self._pending_box = BoxType.NONE
        self._lane2_transit = 0        # boxes sent on to lane 2 that have not reached its entry eye yet
        self._lane2_transit_since = 0.0
        self._outputs = 0
        self.cells = {1: Cell(1), 2: Cell(2)}

    # ---- helpers -------------------------------------------------------
    def _goto(self, state: PackML, now: float) -> None:
        if state != self.state:
            self.state = state
            self._state_since = now

    @staticmethod
    def _rank(fault: int) -> int:
        """First-out priority: abort 2, suspend 1, warning 0."""
        if fault in WARNING_FAULTS:
            return 0
        if fault in SUSPEND_FAULTS:
            return 1
        return 2

    def _latch(self, fault: Fault) -> None:
        if fault in self.latched:
            return
        self.latched.add(fault)
        if fault in JAM_FAULTS:
            self.counters.jams += 1
        # first-out: a more serious class displaces a lesser one, nothing else is replaced
        if not self.first_fault or self._rank(fault) > self._rank(self.first_fault):
            self.first_fault = int(fault)

    def _clear(self, fault: Fault) -> None:
        """Self-clearing condition went away."""
        if fault not in self.latched:
            return
        self.latched.discard(fault)
        if self.first_fault == fault:
            remaining = sorted(self.latched, key=self._rank, reverse=True)
            self.first_fault = int(remaining[0]) if remaining else 0

    def _abort_conditions(self, di: int, now: float) -> set[Fault]:
        """Abort-class fault conditions that are physically present right now (robots excluded)."""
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

    # ---- cells: singulation gate, robot handshake, carts -----------------
    def _update_cells(self, di: int, cdi: int, now: float) -> None:
        lanes_running = self.state in (PackML.EXECUTE, PackML.SUSPENDED)
        resetting_robots = self.state == PackML.RESETTING and now - self._state_since < ROBOT_RESET_PULSE
        for c in self.cells.values():
            ready = c.inp(cdi, CellDI.R1_READY)
            busy = c.inp(cdi, CellDI.R1_BUSY)
            done = c.inp(cdi, CellDI.R1_DONE)
            fault = c.inp(cdi, CellDI.R1_FAULT)
            gate = c.inp(cdi, CellDI.CELL1_GATE_CLOSED)
            present = c.inp(cdi, CellDI.CART1_PRESENT)
            at_gate = c.inp(cdi, CellDI.PE_GATE1)
            pick = get_bit(di, PICK_PE[c.n])

            # --- singulation gate: release exactly one box into an empty pick zone
            if c._pick_fall(pick):
                c.zone_reserved = False  # robot took the box
            if c.zone_reserved and not pick and lanes_running and now - c.reserved_since > PICK_TRANSIT_TIMEOUT:
                c.zone_reserved = False  # released box never arrived (removed by hand): self-heal
            if not c.releasing and lanes_running and not pick and not c.zone_reserved:
                c.releasing = True
                c.seen_box = False
            if c.releasing:
                if at_gate:
                    c.seen_box = True
                elif c.seen_box:
                    # box has fully passed the blade: blade up, zone now holds that box
                    c.releasing = False
                    c.zone_reserved = True
                    c.reserved_since = now

            # --- carts
            if c._last_present and not present:
                if c.full:
                    self.counters.carts_shipped += 1
                c.count = 0
                c.full = False
            c._last_present = present

            if c._done_edge(done):
                c.count += 1
                c.req = False
                if c.count >= c.capacity:
                    c.full = True

            if c.full and c.swap_since is None:
                c.swap_since = now
            if c.swap_since is not None and present and not c.full:
                c.swap_since = None
            if c.swap_since is not None and now - c.swap_since >= CART_SWAP_TIMEOUT:
                self._latch(SWAP_TIMEOUT[c.n])
            elif c.swap_since is None:
                self._clear(SWAP_TIMEOUT[c.n])

            # --- robot handshake
            if (not c.req and lanes_running and pick and present and not c.full
                    and ready and gate and not fault and not done):
                c.req = True
            if c.req and not busy and not pick:
                c.req = False

            c.outputs = pack_bits({
                c.out_bit(CellDO.R1_ENABLE): lanes_running,
                c.out_bit(CellDO.R1_PICK_REQ): c.req and lanes_running,
                c.out_bit(CellDO.R1_RESET): resetting_robots,
                c.out_bit(CellDO.CART1_SWAP_REQ): c.full,
                c.out_bit(CellDO.GATE1_RELEASE): c.releasing and lanes_running,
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
        sdi = hr[HR.SORT_DI]
        box_type = hr[HR.BOX_TYPE]
        plant_hb = hr[HR.PLANT_HEARTBEAT]

        if plant_hb != self._plant_hb:
            self._plant_hb = plant_hb
            self._plant_hb_changed = now

        start = self._start_edge(get_bit(di, DI.PB_START))
        reset = self._reset_edge(get_bit(di, DI.PB_RESET))
        stop = get_bit(di, DI.PB_STOP)

        sort_running = self.state in (PackML.EXECUTE, PackML.SUSPENDED)
        # sorter and infeed actually moving (they pause while a box waits for room on the loop)
        sorter_moving = sort_running and not self._pending_recirc
        # the infeed keeps running during a sorter hold (boxes accumulate at its end) so the loop
        # can keep merging off and the hold always clears

        # ---- abort-class faults
        for fault in self._abort_conditions(di, now):
            self._latch(fault)
        if self.state != PackML.RESETTING:
            for fault in self._robot_faults_present(cdi):
                self._latch(fault)
        if self.state in (PackML.STARTING, PackML.EXECUTE, PackML.SUSPENDED):
            for c in self.cells.values():
                if not c.inp(cdi, CellDI.CELL1_GATE_CLOSED):
                    self._latch(GATE_OPEN[c.n])

        jam_inputs = {
            Fault.JAM_INFEED: get_bit(di, DI.PE_INFEED),
            Fault.JAM_SCANNER: get_bit(di, DI.PE_SCANNER),
            Fault.JAM_DIVERTER: get_bit(di, DI.PE_DIVERTER),
            Fault.JAM_DIVERTER2: get_bit(sdi, SortDI.PE_DIVERTER2),
        }
        # a pusher plate across the sorter stops the flow on purpose: not a jam
        sorter_flowing = sorter_moving and not self.pusher1.extending and not self.pusher2.extending
        # accumulation-aware: a jam timer only runs while the path ahead of its eye is open
        # (next eye downstream clear). A box waiting behind a queue is not jammed.
        path_open = {
            Fault.JAM_INFEED: sorter_moving and not jam_inputs[Fault.JAM_SCANNER],
            Fault.JAM_SCANNER: sorter_flowing and not jam_inputs[Fault.JAM_DIVERTER],
            Fault.JAM_DIVERTER: sorter_flowing and not jam_inputs[Fault.JAM_DIVERTER2],
            Fault.JAM_DIVERTER2: sorter_flowing and not get_bit(di, DI.PE_LANE2_ENTRY),
        }
        for fault, blocked in jam_inputs.items():
            if self._jam[fault](blocked and path_open[fault], now):
                self._latch(fault)

        for pusher, fb in ((self.pusher1, get_bit(di, DI.DIVERTER_EXTENDED)),
                           (self.pusher2, get_bit(sdi, SortDI.DIVERTER2_EXTENDED))):
            failed = pusher.supervise(fb, now)
            if failed is not None:
                self._latch(failed)

        # ---- self-clearing conditions: lane full (warning), recirc full (suspend)
        for fault, blocked in ((Fault.LANE1_FULL, get_bit(di, DI.LANE1_FULL)),
                               (Fault.LANE2_FULL, get_bit(di, DI.LANE2_FULL))):
            if self._full[fault](blocked and sort_running, now):
                self._latch(fault)
            elif not blocked:
                self._clear(fault)
        recirc_full = get_bit(sdi, SortDI.PE_RECIRC_FULL)
        if self._recirc_full(recirc_full and sort_running, now):
            self._latch(Fault.RECIRC_FULL)
        if self._recirc_clear(not recirc_full, now):
            self._clear(Fault.RECIRC_FULL)

        abort_latched = any(f not in SELF_CLEARING for f in self.latched)
        suspend_active = any(f in SUSPEND_FAULTS for f in self.latched)

        # ---- PackML state machine ------------------------------------
        in_state = now - self._state_since
        if abort_latched and self.state != PackML.ABORTED:
            self._goto(PackML.ABORTED, now)
            self.pusher1.until = None
            self.pusher2.until = None
            self.fifo.clear()
            self.fifo2.clear()
            self._pending_recirc = False
            self._lane2_transit = 0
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
            elif suspend_active:
                self._goto(PackML.SUSPENDED, now)
                self._unsuspend_since = None
        elif self.state == PackML.SUSPENDED:
            # downstream blocked: inbound stopped, everything else drains; resumes by itself
            if stop:
                self._goto(PackML.STOPPED, now)
            elif suspend_active:
                self._unsuspend_since = None
            else:
                if self._unsuspend_since is None:
                    self._unsuspend_since = now
                if now - self._unsuspend_since >= RESTART_WARN_TIME:
                    self._goto(PackML.EXECUTE, now)
        elif self.state == PackML.ABORTED:
            jam_still_blocked = any(jam_inputs[f] for f in self.latched if f in JAM_FAULTS)
            if (reset and not self._abort_conditions(di, now) and not jam_still_blocked
                    and self._gates_closed(cdi)):
                self.latched.clear()
                self.first_fault = 0
                self._goto(PackML.RESETTING, now)
        elif self.state == PackML.RESETTING:
            if in_state >= RESET_TIME:
                still_faulted = self._robot_faults_present(cdi)
                if still_faulted:
                    for fault in still_faulted:
                        self._latch(fault)
                    self._goto(PackML.ABORTED, now)
                else:
                    self.fifo.clear()
                    self.fifo2.clear()
                    self._pending_recirc = False
                    self._goto(PackML.STOPPED, now)

        running = self.state == PackML.EXECUTE
        sort_running = self.state in (PackML.EXECUTE, PackML.SUSPENDED)
        lane1_blocked = get_bit(di, DI.LANE1_FULL)
        lane2_blocked = get_bit(di, DI.LANE2_FULL)

        # ---- Sort tracking --------------------------------------------
        if self._scanner_edge(get_bit(di, DI.PE_SCANNER)) and sort_running:
            self.fifo.append(box_type)
        if self._diverter_edge(get_bit(di, DI.PE_DIVERTER)) and sort_running:
            box = self.fifo.popleft() if self.fifo else BoxType.NONE
            if box == BoxType.SMALL and not lane1_blocked:
                self.pusher1.fire(now)
            else:
                if box not in (BoxType.SMALL, BoxType.LARGE):
                    self.counters.noreads += 1
                self.fifo2.append(box)  # decided at diverter 2: lane 2 or recirculation
        if self._diverter2_edge(get_bit(sdi, SortDI.PE_DIVERTER2)) and sort_running:
            box = self.fifo2.popleft() if self.fifo2 else BoxType.NONE
            # small boxes only get here when lane 1 was full. Anything else goes on to lane 2 only if
            # its landing zone is free and no box already sent there is still on its way.
            if box == BoxType.SMALL or lane2_blocked or self._lane2_transit > 0:
                self._pending_recirc = True
                self._pending_box = box
            else:
                self._lane2_transit += 1
                self._lane2_transit_since = now
        # never push onto an occupied loop entry: hold the sorter until the landing zone is free.
        # A held box that may use lane 2 is let through as soon as lane 2 opens (breaks loop gridlock).
        if (self._pending_recirc and sort_running and self._pending_box != BoxType.SMALL
                and not lane2_blocked and self._lane2_transit == 0 and get_bit(sdi, SortDI.PE_RECIRC_ENTRY)):
            self._pending_recirc = False
            self._lane2_transit = 1
            self._lane2_transit_since = now
        if self._pending_recirc and sort_running and not get_bit(sdi, SortDI.PE_RECIRC_ENTRY):
            self.pusher2.fire(now)
            self.counters.recirc += 1
            self._pending_recirc = False
        if self._lane1_edge(get_bit(di, DI.PE_LANE1_ENTRY)):
            self.counters.lane1 += 1
        if self._lane2_edge(get_bit(di, DI.PE_LANE2_ENTRY)):
            self.counters.lane2 += 1
            self._lane2_transit = max(0, self._lane2_transit - 1)
            self._lane2_transit_since = now
        if self._lane2_transit and sorter_moving and now - self._lane2_transit_since > LANE2_TRANSIT_TIMEOUT:
            self._lane2_transit = 0  # box removed by hand on the way: stop waiting for it

        # ---- Merge: recirculated box joins the infeed in a gap
        if self._merging and not get_bit(sdi, SortDI.PE_MERGE):
            self._merging = False
        if (not self._merging and sort_running and get_bit(sdi, SortDI.PE_MERGE)
                and not get_bit(sdi, SortDI.PE_MERGE_ZONE)):
            self._merging = True

        if running:
            self.counters.uptime_s += dt

        self._update_cells(di, cdi, now)

        # ---- Outputs -------------------------------------------------
        restart_warning = self.state == PackML.SUSPENDED and self._unsuspend_since is not None
        # the sorter also pauses while a pusher is out, so boxes behind it never close up nose to tail
        # (touching boxes would read as one at the photo-eyes and break tracking)
        sorter_moving = (sort_running and not self._pending_recirc
                         and not self.pusher1.extending and not self.pusher2.extending)
        # the infeed keeps running during a sorter hold (boxes accumulate at its end) so the loop
        # can keep merging off and the hold always clears
        self._outputs = pack_bits(
            {
                DO.M_INDUCT: running,
                DO.M_INFEED: sort_running,
                DO.M_SORTER: sorter_moving,
                DO.M_RECIRC: sort_running,
                DO.M_LANE1: sort_running,
                DO.M_LANE2: sort_running,
                DO.DIVERTER_EXTEND: sort_running and self.pusher1.extending,
                DO.DIVERTER2_EXTEND: sort_running and self.pusher2.extending,
                DO.MERGE_RELEASE: sort_running and self._merging,
                DO.LAMP_GREEN: running,
                DO.LAMP_AMBER: self.state in (PackML.STOPPED, PackML.SUSPENDED, PackML.RESETTING),
                DO.LAMP_RED: self.state == PackML.ABORTED,
                DO.HORN: self.state == PackML.STARTING or restart_warning,
            }
        )
        return self.input_registers()

    def input_registers(self) -> list[int]:
        ir = [0] * IR_COUNT
        uptime = int(self.counters.uptime_s) & 0xFFFFFFFF
        bits = 0
        for f in self.latched:
            bits |= 1 << FAULT_BIT[f]
        ir[IR.PLC_DO] = self._outputs
        ir[IR.PACKML_STATE] = int(self.state)
        ir[IR.FIRST_FAULT] = self.first_fault
        ir[IR.FAULT_BITS] = bits & 0xFFFF
        ir[IR.FAULT_BITS2] = bits >> 16
        ir[IR.PLC_HEARTBEAT] = self.heartbeat
        ir[IR.LANE1_COUNT] = self.counters.lane1 & 0xFFFF
        ir[IR.LANE2_COUNT] = self.counters.lane2 & 0xFFFF
        ir[IR.JAM_COUNT] = self.counters.jams & 0xFFFF
        ir[IR.UPTIME_LO] = uptime & 0xFFFF
        ir[IR.UPTIME_HI] = uptime >> 16
        ir[IR.TRACKED_COUNT] = len(self.fifo) + len(self.fifo2)
        ir[IR.NOREAD_COUNT] = self.counters.noreads & 0xFFFF
        ir[IR.CELL_DO] = self.cells[1].outputs | self.cells[2].outputs
        ir[IR.CART1_COUNT] = self.cells[1].count
        ir[IR.CART2_COUNT] = self.cells[2].count
        ir[IR.CARTS_SHIPPED] = self.counters.carts_shipped & 0xFFFF
        ir[IR.RECIRC_COUNT] = self.counters.recirc & 0xFFFF
        return ir
