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
    START_WARN_TIME,
    BoxType,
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


@dataclass
class Counters:
    lane1: int = 0
    lane2: int = 0
    jams: int = 0
    noreads: int = 0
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
        if not self.first_fault or self.first_fault in HOLD_FAULTS:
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
            if reset and not self._abort_conditions(di, now) and not jam_still_blocked:
                self.latched.clear()
                self.first_fault = 0
                self._goto(PackML.RESETTING, now)
        elif self.state == PackML.RESETTING:
            if in_state >= RESET_TIME:
                self.fifo.clear()
                self._goto(PackML.STOPPED, now)

        running = self.state == PackML.EXECUTE

        # ---- Sort tracking (only while running) ----------------------
        if self._scanner_edge(get_bit(di, DI.PE_SCANNER)) and running:
            self.fifo.append(box_type)
        if self._diverter_edge(get_bit(di, DI.PE_DIVERTER)) and running:
            box = self.fifo.popleft() if self.fifo else BoxType.NONE
            if box == BoxType.SMALL_RED:
                self._divert_until = now + DIVERT_PULSE
                self._divert_started = now
                self._divert_fb_seen = False
            elif box != BoxType.LARGE_BLUE:
                self.counters.noreads += 1
        if self._lane1_edge(get_bit(di, DI.PE_LANE1_ENTRY)):
            self.counters.lane1 += 1
        if self._lane2_edge(get_bit(di, DI.PE_LANE2_ENTRY)):
            self.counters.lane2 += 1

        if running:
            self.counters.uptime_s += dt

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
        return ir
