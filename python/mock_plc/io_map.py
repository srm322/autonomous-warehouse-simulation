"""Register map. Mirrors docs/io_map.md; tests/test_io_map.py keeps them in sync.

godot/scripts/io_map.gd is generated from this file: python tools/gen_godot_io_map.py
"""

from enum import IntEnum

UNIT_ID = 1
DEFAULT_PORT = 5020


class HR(IntEnum):
    """Holding registers: plant -> PLC (client writes with FC16)."""

    PLANT_DI = 0
    BOX_TYPE = 1
    BOX_ID = 2
    PLANT_HEARTBEAT = 3
    PLANT_SPARE = 4
    CELL_DI = 5
    SORT_DI = 6


class IR(IntEnum):
    """Input registers: PLC -> plant (client reads with FC4)."""

    PLC_DO = 0
    PACKML_STATE = 1
    FIRST_FAULT = 2
    FAULT_BITS = 3
    PLC_HEARTBEAT = 4
    LANE1_COUNT = 5
    LANE2_COUNT = 6
    JAM_COUNT = 7
    UPTIME_LO = 8
    UPTIME_HI = 9
    TRACKED_COUNT = 10
    NOREAD_COUNT = 11
    CELL_DO = 12
    CART1A_COUNT = 13
    CART2A_COUNT = 14
    CARTS_SHIPPED = 15
    EXCEPT_COUNT = 16
    FAULT_BITS2 = 17
    CART1B_COUNT = 18
    CART2B_COUNT = 19


HR_COUNT = len(HR)
IR_COUNT = len(IR)


class DI(IntEnum):
    """Bit numbers inside HR0 PLANT_DI."""

    PE_INFEED = 0
    PE_SCANNER = 1
    PE_DIVERTER = 2
    # bits 3-4 spare (v5: one photo-eye per lane does counting and lane-full)
    PE_LANE1 = 5   # lane 1 entry eye: rising edge counts a box in, blocked = landing zone occupied
    PE_LANE2 = 6
    ESTOP_OK = 7
    PB_START = 8
    PB_STOP = 9
    PB_RESET = 10
    OL_INFEED = 11
    OL_SORTER = 12
    DIVERTER_EXTENDED = 13
    PE_LANE1_PICK = 14
    PE_LANE2_PICK = 15


class SortDI(IntEnum):
    """Bit numbers inside HR6 SORT_DI (pusher 2 and the exception / problem-solve lane)."""

    PE_DIVERTER2 = 0
    DIVERTER2_EXTENDED = 1
    PE_EXCEPT_FULL = 2
    PE_EXCEPT_ENTRY = 3
    FLEET_DEGRADED = 4   # AMR fleet manager: a unit is out of service or stopped dead
    PS_DEGRADED = 5      # problem solve: a station is down (others take its boxes)
    PS_ALL_DOWN = 6      # problem solve: every station is down


class DO(IntEnum):
    """Bit numbers inside IR0 PLC_DO."""

    M_INFEED = 0
    M_SORTER = 1
    M_LANE1 = 2
    M_LANE2 = 3
    DIVERTER_EXTEND = 4
    LAMP_GREEN = 5
    LAMP_AMBER = 6
    LAMP_RED = 7
    HORN = 8
    M_INDUCT = 9
    M_EXCEPT = 10
    DIVERTER2_EXTEND = 11
    PS_BEACON = 12       # beacon + beeper at the problem-solve station: line needs attention


class CellDI(IntEnum):
    """Bit numbers inside HR5 CELL_DI (cell 1 = bits 0-7, cell 2 = same + 8)."""

    R1_READY = 0
    R1_BUSY = 1
    R1_DONE = 2
    R1_FAULT = 3
    CELL1_GATE_CLOSED = 4
    CART1A_PRESENT = 5
    CELL1_RESET = 6      # cell reset pushbutton at the cell 1 gate (technician, after a repair)
    CART1B_PRESENT = 7
    R2_READY = 8
    R2_BUSY = 9
    R2_DONE = 10
    R2_FAULT = 11
    CELL2_GATE_CLOSED = 12
    CART2A_PRESENT = 13
    CELL2_RESET = 14
    CART2B_PRESENT = 15


class CellDO(IntEnum):
    """Bit numbers inside IR12 CELL_DO (cell 1 = bits 0-6, cell 2 = same + 8)."""

    R1_ENABLE = 0
    R1_PICK_REQ = 1
    R1_RESET = 2
    CART1A_SWAP_REQ = 3
    # bit 4 spare
    CART1B_SWAP_REQ = 5
    R1_PLACE_B = 6
    R2_ENABLE = 8
    R2_PICK_REQ = 9
    R2_RESET = 10
    CART2A_SWAP_REQ = 11
    CART2B_SWAP_REQ = 13
    R2_PLACE_B = 14


CELL_BIT_OFFSET = {1: 0, 2: 8}  # cell n signal = cell-1 bit + offset


class PackML(IntEnum):
    STOPPED = 2
    STARTING = 3
    SUSPENDED = 5
    EXECUTE = 6
    ABORTED = 9
    RESETTING = 15


class BoxType(IntEnum):
    NONE = 0
    SMALL = 1  # either lane; lane 1 on a tie
    LARGE = 2  # either lane; lane 2 on a tie


class Fault(IntEnum):
    """Fault code -> value. Bit in FAULT_BITS (IR3, bits 0-15) / FAULT_BITS2 (IR17, bits 16+) is FAULT_BIT[fault]."""

    ESTOP = 100
    COMMS_LOSS = 110
    JAM_INFEED = 200
    JAM_SCANNER = 201
    JAM_DIVERTER = 202
    JAM_DIVERTER2 = 203
    LANE1_FULL = 300
    LANE2_FULL = 301
    EXCEPT_FULL = 302
    LINE_BLOCKED = 303
    OL_INFEED = 400
    OL_SORTER = 401
    DIVERTER_FB = 500
    DIVERTER2_FB = 501
    ROBOT1_FAULT = 600
    ROBOT2_FAULT = 601
    CART1_SWAP_TIMEOUT = 610
    CART2_SWAP_TIMEOUT = 611
    CELL1_GATE_OPEN = 620
    CELL2_GATE_OPEN = 621
    FLEET_DEGRADED = 700
    PS_STATION_DOWN = 710
    PS_ALL_DOWN = 711


FAULT_BIT = {fault: bit for bit, fault in enumerate(Fault)}

# Classes: abort = latch, stop everything, needs Reset.
# cell = latch, stop that robot cell only (the line routes around it), needs that cell's reset button.
# suspend = stop the induct only, clears itself, line resumes by itself.
# warning = informational, no state change, clears itself.
SUSPEND_FAULTS = frozenset({Fault.LINE_BLOCKED})
CELL_FAULTS = frozenset({Fault.ROBOT1_FAULT, Fault.ROBOT2_FAULT, Fault.CELL1_GATE_OPEN, Fault.CELL2_GATE_OPEN})
WARNING_FAULTS = frozenset({Fault.LANE1_FULL, Fault.LANE2_FULL, Fault.EXCEPT_FULL,
                            Fault.CART1_SWAP_TIMEOUT, Fault.CART2_SWAP_TIMEOUT, Fault.FLEET_DEGRADED,
                            Fault.PS_STATION_DOWN, Fault.PS_ALL_DOWN})
SELF_CLEARING = SUSPEND_FAULTS | WARNING_FAULTS
JAM_FAULTS = frozenset({Fault.JAM_INFEED, Fault.JAM_SCANNER, Fault.JAM_DIVERTER, Fault.JAM_DIVERTER2})

# Timing (seconds), see docs/io_map.md "Timing parameters"
SCAN_TIME = 0.010
START_WARN_TIME = 2.0
RESTART_WARN_TIME = 2.0
RESET_TIME = 1.0
JAM_TIME = 3.0
LANE_FULL_TIME = 2.0
EXCEPT_FULL_TIME = 2.0
BLOCKED_TIME = 2.0          # sorter held waiting for a destination this long -> Suspended (induct off)
UNBLOCKED_TIME = 3.0        # sorter flowing again this long -> suspend condition clears
DIVERT_PULSE = 0.6
DIVERTER_FB_TIME = 0.5
COMMS_TIMEOUT = 1.0
LANE_EMPTY_TIME = 8.0       # lane and pick eyes clear this long while running -> lane queue count resets
LANE2_TRANSIT_TIMEOUT = 5.0
FIFO_DEPTH = 16
# Tracking window: a box only takes a queue entry once the sorter has moved long enough for that
# entry's box to get from the previous eye to this one (scanner -> pusher 1 is 3.75 m at 1.8 m/s,
# pusher 1 -> pusher 2 is 1.5 m). An edge with no entry that old is an untracked box (e.g. one
# that was already past the scanner when an abort cleared tracking) and goes to problem solve.
TRACK_MIN_1 = 1.2
# Induct throttling: with a robot cell down the line can only palletize about half the flow, so the
# induct runs THROTTLE_ON seconds out of every THROTTLE_CYCLE instead of running flat out into a
# blocked sorter and suspending.
THROTTLE_CYCLE = 6.0
# Boxes rolling on towards lane 2 at once: they are metered 1.8 m apart on a moving sorter, so two can
# be in flight, as long as lane 2 has queue room for both (LANE2_SLOTS boxes fit before the landing zone)
LANE2_IN_FLIGHT = 2
LANE2_SLOTS = 6
THROTTLE_ON = 3.0
TRACK_MIN_2 = 0.4
CART_CAPACITY = {1: 6, 2: 6}  # both cells stack the same 2-per-layer pattern and take either size
CART_SWAP_TIMEOUT = 60.0
ROBOT_DONE_MIN = 0.15
ROBOT_RESET_PULSE = 0.5


def pack_bits(bits: dict[int, bool]) -> int:
    word = 0
    for bit, on in bits.items():
        if on:
            word |= 1 << int(bit)
    return word


def get_bit(word: int, bit: int) -> bool:
    return bool((word >> int(bit)) & 1)
