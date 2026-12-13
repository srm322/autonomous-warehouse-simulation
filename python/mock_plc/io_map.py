"""Register map. Mirrors docs/io_map.md; tests/test_io_map.py keeps them in sync."""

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
    CART1_COUNT = 13
    CART2_COUNT = 14
    CARTS_SHIPPED = 15
    RECIRC_COUNT = 16
    FAULT_BITS2 = 17


HR_COUNT = len(HR)
IR_COUNT = len(IR)


class DI(IntEnum):
    """Bit numbers inside HR0 PLANT_DI."""

    PE_INFEED = 0
    PE_SCANNER = 1
    PE_DIVERTER = 2
    PE_LANE1_ENTRY = 3
    PE_LANE2_ENTRY = 4
    LANE1_FULL = 5
    LANE2_FULL = 6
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
    """Bit numbers inside HR6 SORT_DI (recirculation loop and merge)."""

    PE_DIVERTER2 = 0
    DIVERTER2_EXTENDED = 1
    PE_RECIRC_FULL = 2
    PE_MERGE = 3
    PE_MERGE_ZONE = 4
    PE_RECIRC_ENTRY = 5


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
    M_RECIRC = 10
    DIVERTER2_EXTEND = 11
    MERGE_RELEASE = 12


class CellDI(IntEnum):
    """Bit numbers inside HR5 CELL_DI (cell 1 = bits 0-6, cell 2 = same + 8)."""

    R1_READY = 0
    R1_BUSY = 1
    R1_DONE = 2
    R1_FAULT = 3
    CELL1_GATE_CLOSED = 4
    CART1_PRESENT = 5
    PE_GATE1 = 6
    R2_READY = 8
    R2_BUSY = 9
    R2_DONE = 10
    R2_FAULT = 11
    CELL2_GATE_CLOSED = 12
    CART2_PRESENT = 13
    PE_GATE2 = 14


class CellDO(IntEnum):
    """Bit numbers inside IR12 CELL_DO (cell 1 = bits 0-4, cell 2 = same + 8)."""

    R1_ENABLE = 0
    R1_PICK_REQ = 1
    R1_RESET = 2
    CART1_SWAP_REQ = 3
    GATE1_RELEASE = 4
    R2_ENABLE = 8
    R2_PICK_REQ = 9
    R2_RESET = 10
    CART2_SWAP_REQ = 11
    GATE2_RELEASE = 12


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
    SMALL = 1  # -> lane 1 (pusher 1 extends)
    LARGE = 2  # -> lane 2 (straight through)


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
    RECIRC_FULL = 302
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


FAULT_BIT = {fault: bit for bit, fault in enumerate(Fault)}

# Classes: abort = latch, stop everything, needs Reset.
# suspend = stop inbound only, clears itself, line resumes by itself.
# warning = informational, no state change, clears itself.
SUSPEND_FAULTS = frozenset({Fault.RECIRC_FULL})
WARNING_FAULTS = frozenset({Fault.LANE1_FULL, Fault.LANE2_FULL, Fault.CART1_SWAP_TIMEOUT, Fault.CART2_SWAP_TIMEOUT})
SELF_CLEARING = SUSPEND_FAULTS | WARNING_FAULTS
JAM_FAULTS = frozenset({Fault.JAM_INFEED, Fault.JAM_SCANNER, Fault.JAM_DIVERTER, Fault.JAM_DIVERTER2})

# Timing (seconds), see docs/io_map.md "Timing parameters"
SCAN_TIME = 0.010
START_WARN_TIME = 2.0
RESTART_WARN_TIME = 2.0
RESET_TIME = 1.0
JAM_TIME = 3.0
LANE_FULL_TIME = 2.0
RECIRC_FULL_TIME = 2.0
RECIRC_CLEAR_TIME = 3.0
DIVERT_PULSE = 0.6
DIVERTER_FB_TIME = 0.5
COMMS_TIMEOUT = 1.0
PICK_TRANSIT_TIMEOUT = 3.0
LANE2_TRANSIT_TIMEOUT = 5.0
FIFO_DEPTH = 16
CART_CAPACITY = {1: 8, 2: 6}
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
