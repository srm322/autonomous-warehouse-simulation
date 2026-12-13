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
    BLOCKED_TIME,
    CART_CAPACITY,
    CART_SWAP_TIMEOUT,
    CELL_BIT_OFFSET,
    CELL_FAULTS,
    COMMS_TIMEOUT,
    DIVERT_PULSE,
    DIVERTER_FB_TIME,
    DI,
    DO,
    EXCEPT_FULL_TIME,
    FAULT_BIT,
    FIFO_DEPTH,
    HR,
    HR_COUNT,
    IR,
    IR_COUNT,
    JAM_FAULTS,
    JAM_TIME,
    LANE2_TRANSIT_TIMEOUT,
    LANE_FULL_TIME,
    LANE_EMPTY_TIME,
    RESET_TIME,
    RESTART_WARN_TIME,
    ROBOT_RESET_PULSE,
    SELF_CLEARING,
    START_WARN_TIME,
    SUSPEND_FAULTS,
    LANE2_IN_FLIGHT,
    LANE2_SLOTS,
    THROTTLE_CYCLE,
    THROTTLE_ON,
    TRACK_MIN_1,
    TRACK_MIN_2,
    UNBLOCKED_TIME,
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
PS_ATTENTION = frozenset({Fault.FLEET_DEGRADED, Fault.EXCEPT_FULL, Fault.LINE_BLOCKED,
                          Fault.CART1_SWAP_TIMEOUT, Fault.CART2_SWAP_TIMEOUT,
                          Fault.PS_STATION_DOWN, Fault.PS_ALL_DOWN}) | CELL_FAULTS
LANE_PE = {1: DI.PE_LANE1, 2: DI.PE_LANE2}
STATION_PRESENT = (CellDI.CART1A_PRESENT, CellDI.CART1B_PRESENT)
STATION_SWAP = (CellDO.CART1A_SWAP_REQ, CellDO.CART1B_SWAP_REQ)


class Station:
    """One cart position in a palletizing cell."""

    def __init__(self) -> None:
        self.count = 0
        self.full = False
        self.swap_since: float | None = None
        self.last_present: bool | None = None


class Cell:
    """PLC side of one palletizing cell: robot handshake and two cart stations (the robot builds
    on one while the AMR swaps the other). The vacuum gripper lifts the lead box straight up off
    the end stop, so boxes may queue nose to tail behind it: no singulation gate is needed."""

    def __init__(self, n: int) -> None:
        self.n = n
        self.offset = CELL_BIT_OFFSET[n]
        self.capacity = CART_CAPACITY[n]
        self.stations = (Station(), Station())
        self.active = 0                # station the robot is currently filling
        self.req = False
        self.req_station = 0
        self.queued = 0                # boxes counted into this lane and not yet placed by the robot
        self._lane_edge = RisingEdge()
        self._empty = OnDelay(LANE_EMPTY_TIME)
        self._done_edge = RisingEdge()
        self._reset_edge = RisingEdge()
        self.reset_until = -1.0        # robot reset pulse after the cell reset button
        self._pick_fall = FallingEdge()
        self.outputs = 0

    def inp(self, word: int, cell1_bit: CellDI) -> bool:
        """Read this cell's copy of a cell-1 signal from HR5."""
        return get_bit(word, int(cell1_bit) + self.offset)

    def out_bit(self, cell1_bit: CellDO) -> int:
        return int(cell1_bit) + self.offset

    def faults(self) -> tuple[Fault, Fault]:
        return ROBOT_FAULT[self.n], GATE_OPEN[self.n]

    def free_slots(self, cdi: int) -> int:
        """Places left on carts that are present and not full."""
        free = 0
        for i, st in enumerate(self.stations):
            if self.inp(cdi, STATION_PRESENT[i]) and not st.full:
                free += self.capacity - st.count
        return free


@dataclass
class Counters:
    lane1: int = 0
    lane2: int = 0
    jams: int = 0
    noreads: int = 0
    exceptions: int = 0
    carts_shipped: int = 0
    uptime_s: float = 0.0


@dataclass
class LineController:
    state: PackML = PackML.STOPPED
    latched: set[Fault] = field(default_factory=set)
    first_fault: int = 0
    counters: Counters = field(default_factory=Counters)
    # tracking queues of [box type, seconds the sorter has moved since the box passed the last eye]
    fifo: deque[list] = field(default_factory=lambda: deque(maxlen=FIFO_DEPTH))   # scanner -> pusher 1
    fifo2: deque[list] = field(default_factory=lambda: deque(maxlen=FIFO_DEPTH))  # pusher 1 -> pusher 2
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
        self._except_full = OnDelay(EXCEPT_FULL_TIME)
        self._blocked = OnDelay(BLOCKED_TIME)
        self._unblocked = OnDelay(UNBLOCKED_TIME)
        self._start_edge = RisingEdge()
        self._reset_edge = RisingEdge()
        self._scanner_edge = RisingEdge()
        self._diverter_edge = RisingEdge()
        self._diverter2_edge = RisingEdge()
        # a box held in front of a divert point until a destination has room:
        # "lane_any" (at pusher 1: lane 1 or on to lane 2, whichever frees first),
        # "push2" (no-read -> exception lane), "pass2" (on to lane 2)
        self.hold: str | None = None
        self._hold_box = BoxType.NONE
        self._throttle_t = 0.0
        self._lane1_last = False
        self._lane2_last = False
        self._lane2_transit = 0        # boxes sent on to lane 2 not yet at its entry eye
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
        """First-out priority: abort 2, suspend / cell 1, warning 0."""
        if fault in WARNING_FAULTS:
            return 0
        if fault in SUSPEND_FAULTS or fault in CELL_FAULTS:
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

    def _cell_down(self, n: int) -> bool:
        return any(f in self.latched for f in self.cells[n].faults())

    def _lane_score(self, n: int, cdi: int) -> int:
        """Downstream capacity of lane n: cart places left minus boxes already on their way there."""
        c = self.cells[n]
        transit = self._lane2_transit if n == 2 else 0
        return c.free_slots(cdi) - c.queued - transit

    def _clear_tracking(self) -> None:
        self.fifo.clear()
        self.fifo2.clear()
        self.hold = None
        self._lane2_transit = 0
        for c in self.cells.values():
            c.queued = 0

    # ---- cells: robot handshake, two cart stations ---------------------------
    def _update_cells(self, di: int, cdi: int, now: float) -> None:
        lanes_running = self.state in (PackML.EXECUTE, PackML.SUSPENDED)
        resetting_robots = self.state == PackML.RESETTING and now - self._state_since < ROBOT_RESET_PULSE
        for c in self.cells.values():
            ready = c.inp(cdi, CellDI.R1_READY)
            busy = c.inp(cdi, CellDI.R1_BUSY)
            done = c.inp(cdi, CellDI.R1_DONE)
            fault = c.inp(cdi, CellDI.R1_FAULT)
            gate = c.inp(cdi, CellDI.CELL1_GATE_CLOSED)
            pick = get_bit(di, PICK_PE[c.n])

            # --- cell-level faults: a robot fault or an open cell gate stops this cell only.
            # The line keeps running and routes boxes to the other cell. The technician closes
            # the gate and presses the cell reset button; that pulses the robot's reset.
            pulsing = now < c.reset_until
            if fault and not pulsing and self.state != PackML.RESETTING:
                self._latch(ROBOT_FAULT[c.n])
            if not gate and self.state in (PackML.STARTING, PackML.EXECUTE, PackML.SUSPENDED):
                self._latch(GATE_OPEN[c.n])
            if c._reset_edge(c.inp(cdi, CellDI.CELL1_RESET)) and gate:
                for f in c.faults():
                    self._clear(f)
                c.reset_until = now + ROBOT_RESET_PULSE
            down = self._cell_down(c.n)
            lane_eye = get_bit(di, LANE_PE[c.n])

            # --- lane queue: counted in at the lane eye, out when the robot reports a place
            if c._lane_edge(lane_eye):
                c.queued += 1
            transit = self._lane2_transit if c.n == 2 else 0
            if c._empty(lanes_running and not lane_eye and not pick and not transit and not c.req, now):
                c.queued = 0  # lane seen empty: drop any count left by boxes taken off by hand

            # --- cart stations
            present = [c.inp(cdi, STATION_PRESENT[i]) for i in (0, 1)]
            for i, st in enumerate(c.stations):
                if st.last_present and not present[i]:  # cart taken away by the AMR
                    if st.full:
                        self.counters.carts_shipped += 1
                    st.count = 0
                    st.full = False
                st.last_present = present[i]

            if c._done_edge(done):
                st = c.stations[c.req_station]
                st.count += 1
                c.queued = max(0, c.queued - 1)
                c.req = False
                if st.count >= c.capacity:
                    st.full = True

            swap_late = False
            for i, st in enumerate(c.stations):
                if st.full and st.swap_since is None:
                    st.swap_since = now
                if st.swap_since is not None and present[i] and not st.full:
                    st.swap_since = None
                if st.swap_since is not None and now - st.swap_since >= CART_SWAP_TIMEOUT:
                    swap_late = True
            if swap_late:
                self._latch(SWAP_TIMEOUT[c.n])
            else:
                self._clear(SWAP_TIMEOUT[c.n])

            # --- robot handshake: keep filling the active station, switch when it is full or gone
            usable = [present[i] and not c.stations[i].full for i in (0, 1)]
            if not usable[c.active] and usable[1 - c.active]:
                c.active = 1 - c.active
            if (not c.req and lanes_running and pick and usable[c.active] and not down
                    and ready and gate and not fault and not done):
                c.req = True
                c.req_station = c.active
            if c.req and not busy and not pick:
                c.req = False

            c.outputs = pack_bits({
                c.out_bit(CellDO.R1_ENABLE): lanes_running and not down,
                c.out_bit(CellDO.R1_PICK_REQ): c.req and lanes_running,
                c.out_bit(CellDO.R1_PLACE_B): c.req and c.req_station == 1,
                c.out_bit(CellDO.R1_RESET): resetting_robots or pulsing,
                c.out_bit(CellDO.CART1A_SWAP_REQ): c.stations[0].full,
                c.out_bit(CellDO.CART1B_SWAP_REQ): c.stations[1].full,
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
        # the sorter keeps running through pusher strokes (boxes are metered far enough apart
        # for a stroke and retract between them); it only stops while a box is held because
        # its destination has no room, and the infeed accumulates behind it
        sorter_moving = sort_running and self.hold is None

        # ---- abort-class faults (cell faults are handled per cell in _update_cells)
        for fault in self._abort_conditions(di, now):
            self._latch(fault)

        jam_inputs = {
            Fault.JAM_INFEED: get_bit(di, DI.PE_INFEED),
            Fault.JAM_SCANNER: get_bit(di, DI.PE_SCANNER),
            Fault.JAM_DIVERTER: get_bit(di, DI.PE_DIVERTER),
            Fault.JAM_DIVERTER2: get_bit(sdi, SortDI.PE_DIVERTER2),
        }
        # accumulation-aware: a jam timer only runs while its belt moves and the next eye
        # downstream is clear. A box waiting behind a queue is not jammed.
        path_open = {
            Fault.JAM_INFEED: sorter_moving and not jam_inputs[Fault.JAM_SCANNER],
            Fault.JAM_SCANNER: sorter_moving and not jam_inputs[Fault.JAM_DIVERTER],
            Fault.JAM_DIVERTER: sorter_moving and not jam_inputs[Fault.JAM_DIVERTER2],
            Fault.JAM_DIVERTER2: sorter_moving and not get_bit(di, DI.PE_LANE2),
        }
        for fault, blocked in jam_inputs.items():
            if self._jam[fault](blocked and path_open[fault], now):
                self._latch(fault)

        for pusher, fb in ((self.pusher1, get_bit(di, DI.DIVERTER_EXTENDED)),
                           (self.pusher2, get_bit(sdi, SortDI.DIVERTER2_EXTENDED))):
            failed = pusher.supervise(fb, now)
            if failed is not None:
                self._latch(failed)

        # ---- self-clearing conditions
        for fault, blocked in ((Fault.LANE1_FULL, get_bit(di, DI.PE_LANE1)),
                               (Fault.LANE2_FULL, get_bit(di, DI.PE_LANE2))):
            if self._full[fault](blocked and sort_running, now):
                self._latch(fault)
            elif not blocked:
                self._clear(fault)
        for fault, bit in ((Fault.PS_STATION_DOWN, SortDI.PS_DEGRADED), (Fault.PS_ALL_DOWN, SortDI.PS_ALL_DOWN)):
            if get_bit(sdi, bit):
                self._latch(fault)
            else:
                self._clear(fault)
        if get_bit(sdi, SortDI.FLEET_DEGRADED):
            self._latch(Fault.FLEET_DEGRADED)
        else:
            self._clear(Fault.FLEET_DEGRADED)
        except_full = get_bit(sdi, SortDI.PE_EXCEPT_FULL)
        if self._except_full(except_full, now):
            self._latch(Fault.EXCEPT_FULL)
        elif not except_full:
            self._clear(Fault.EXCEPT_FULL)
        # flow control: the sorter has been held for a destination too long -> stop the induct
        if self._blocked(sort_running and self.hold is not None, now):
            self._latch(Fault.LINE_BLOCKED)
        if self._unblocked(self.hold is None, now):
            self._clear(Fault.LINE_BLOCKED)

        abort_latched = any(f not in SELF_CLEARING and f not in CELL_FAULTS for f in self.latched)
        suspend_active = any(f in SUSPEND_FAULTS for f in self.latched)

        # ---- PackML state machine ------------------------------------
        in_state = now - self._state_since
        if abort_latched and self.state != PackML.ABORTED:
            self._goto(PackML.ABORTED, now)
            self.pusher1.until = None
            self.pusher2.until = None
            self._clear_tracking()
        elif self.state == PackML.STOPPED:
            if start and not stop:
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
            if reset and not self._abort_conditions(di, now) and not jam_still_blocked:
                self.latched.clear()
                self.first_fault = 0
                self._goto(PackML.RESETTING, now)
        elif self.state == PackML.RESETTING:
            if in_state >= RESET_TIME:
                # a robot still faulted after the reset pulse comes back as a cell fault
                self._clear_tracking()
                self._goto(PackML.STOPPED, now)

        running = self.state == PackML.EXECUTE
        sort_running = self.state in (PackML.EXECUTE, PackML.SUSPENDED)
        lane1_room = not get_bit(di, DI.PE_LANE1)
        lane2_room = (not get_bit(di, DI.PE_LANE2) and self._lane2_transit < LANE2_IN_FLIGHT
                      and self.cells[2].queued + self._lane2_transit < LANE2_SLOTS)
        except_room = not get_bit(sdi, SortDI.PE_EXCEPT_ENTRY)

        # ---- Sort tracking and routing ------------------------------------
        if sorter_moving:
            for entry in (*self.fifo, *self.fifo2):
                entry[1] += dt
        if self._scanner_edge(get_bit(di, DI.PE_SCANNER)) and sort_running:
            self.fifo.append([box_type, 0.0])
        # flexible lanes, capacity routing: both cells take either size. Each box goes to the lane
        # whose cell has the most cart places left after the boxes already queued for it; a cell
        # waiting on a cart swap (AMR late or out of service) stops getting boxes at once, before
        # its lane backs up. Ties go by size (small: lane 1, large: lane 2). A box is only held
        # when neither lane has room at its landing zone.
        if self._diverter_edge(get_bit(di, DI.PE_DIVERTER)) and sort_running:
            box = self.fifo.popleft()[0] if self.fifo and self.fifo[0][1] >= TRACK_MIN_1 else BoxType.NONE
            if box in (BoxType.SMALL, BoxType.LARGE):
                self.hold = "lane_any"
                self._hold_box = box
            else:
                self.counters.noreads += 1
                self.fifo2.append([box, 0.0])
        if self._diverter2_edge(get_bit(sdi, SortDI.PE_DIVERTER2)) and sort_running:
            box = self.fifo2.popleft()[0] if self.fifo2 and self.fifo2[0][1] >= TRACK_MIN_2 else BoxType.NONE
            # boxes passed on at pusher 1 go to lane 2; no-reads (and anything unexpected) to problem solve
            self.hold = "pass2" if box in (BoxType.SMALL, BoxType.LARGE) else "push2"
        if sort_running and self.hold is not None:
            if self.hold == "lane_any":
                s1, s2 = self._lane_score(1, cdi), self._lane_score(2, cdi)
                if s1 == s2:
                    first, second = ("lane1", "lane2") if self._hold_box == BoxType.SMALL else ("lane2", "lane1")
                else:
                    first, second = ("lane1", "lane2") if s1 > s2 else ("lane2", "lane1")
                # a cell that is down (robot fault, gate open) gets nothing; if both are down the
                # box waits here and the line suspends until a cell is back
                choices = [ch for ch in (first, second) if not self._cell_down(1 if ch == "lane1" else 2)]
                for choice in choices:
                    if choice == "lane1" and lane1_room:
                        self.pusher1.fire(now)
                        self.hold = None
                        break
                    if choice == "lane2" and lane2_room:
                        self.fifo2.append([self._hold_box, 0.0])   # rolls on; pusher 2 passes it to lane 2
                        self.hold = None
                        break
            elif self.hold == "push2" and except_room:
                self.pusher2.fire(now)
                self.counters.exceptions += 1
                self.hold = None
            elif self.hold == "pass2" and lane2_room:
                self._lane2_transit += 1
                self._lane2_transit_since = now
                self.hold = None
        # lane eyes are edge-detected once per scan, in _update_cells (queue) and here (counters)
        if get_bit(di, DI.PE_LANE1) and not self._lane1_last:
            self.counters.lane1 += 1
        if get_bit(di, DI.PE_LANE2) and not self._lane2_last:
            self.counters.lane2 += 1
            self._lane2_transit = max(0, self._lane2_transit - 1)
            self._lane2_transit_since = now
        self._lane1_last = get_bit(di, DI.PE_LANE1)
        self._lane2_last = get_bit(di, DI.PE_LANE2)
        if self._lane2_transit and sort_running and now - self._lane2_transit_since > LANE2_TRANSIT_TIMEOUT:
            self._lane2_transit = 0  # box removed by hand on the way: stop waiting for it

        if running:
            self.counters.uptime_s += dt

        self._update_cells(di, cdi, now)

        # ---- Outputs -------------------------------------------------
        restart_warning = self.state == PackML.SUSPENDED and self._unsuspend_since is not None
        # induct throttling while a robot cell is down: half duty instead of flat out into a block
        throttled = running and (self._cell_down(1) or self._cell_down(2))
        self._throttle_t = (self._throttle_t + dt) % THROTTLE_CYCLE if throttled else 0.0
        induct_on = running and (not throttled or self._throttle_t < THROTTLE_ON)
        sorter_moving = sort_running and self.hold is None
        self._outputs = pack_bits(
            {
                DO.M_INDUCT: induct_on,
                DO.M_INFEED: sort_running,
                DO.M_SORTER: sorter_moving,
                DO.M_EXCEPT: sort_running,
                # a lane stops while its cell gate is open: its pick zone is inside the fence
                DO.M_LANE1: sort_running and get_bit(cdi, CellDI.CELL1_GATE_CLOSED),
                DO.M_LANE2: sort_running and get_bit(cdi, CellDI.CELL2_GATE_CLOSED),
                DO.DIVERTER_EXTEND: sort_running and self.pusher1.extending,
                DO.DIVERTER2_EXTEND: sort_running and self.pusher2.extending,
                DO.LAMP_GREEN: running,
                DO.LAMP_AMBER: self.state in (PackML.STOPPED, PackML.SUSPENDED, PackML.RESETTING),
                DO.LAMP_RED: self.state == PackML.ABORTED,
                DO.HORN: self.state == PackML.STARTING or restart_warning,
                DO.PS_BEACON: bool(self.latched & PS_ATTENTION),
            }
        )
        return self.input_registers()

    def input_registers(self) -> list[int]:
        ir = [0] * IR_COUNT
        uptime = int(self.counters.uptime_s) & 0xFFFFFFFF
        bits = 0
        for f in self.latched:
            bits |= 1 << FAULT_BIT[f]
        c1, c2 = self.cells[1], self.cells[2]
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
        ir[IR.CELL_DO] = c1.outputs | c2.outputs
        ir[IR.CART1A_COUNT] = c1.stations[0].count
        ir[IR.CART1B_COUNT] = c1.stations[1].count
        ir[IR.CART2A_COUNT] = c2.stations[0].count
        ir[IR.CART2B_COUNT] = c2.stations[1].count
        ir[IR.CARTS_SHIPPED] = self.counters.carts_shipped & 0xFFFF
        ir[IR.EXCEPT_COUNT] = self.counters.exceptions & 0xFFFF
        return ir
