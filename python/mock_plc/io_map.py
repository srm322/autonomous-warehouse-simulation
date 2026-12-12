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


class PackML(IntEnum):
    STOPPED = 2
    STARTING = 3
    EXECUTE = 6
    ABORTED = 9
    HELD = 11
    RESETTING = 15


class BoxType(IntEnum):
    NONE = 0
    SMALL_RED = 1  # -> lane 1 (pusher extends)
    LARGE_BLUE = 2  # -> lane 2 (pass through)


class Fault(IntEnum):
    """Fault code -> value. Bit position in FAULT_BITS is FAULT_BIT[fault]."""

    ESTOP = 100
    COMMS_LOSS = 110
    JAM_INFEED = 200
    JAM_SCANNER = 201
    JAM_DIVERTER = 202
    LANE1_FULL = 300
    LANE2_FULL = 301
    OL_INFEED = 400
    OL_SORTER = 401
    DIVERTER_FB = 500


FAULT_BIT = {fault: bit for bit, fault in enumerate(Fault)}
HOLD_FAULTS = frozenset({Fault.LANE1_FULL, Fault.LANE2_FULL})
JAM_FAULTS = frozenset({Fault.JAM_INFEED, Fault.JAM_SCANNER, Fault.JAM_DIVERTER})

# Timing (seconds), see docs/io_map.md "Timing parameters"
SCAN_TIME = 0.010
START_WARN_TIME = 2.0
RESET_TIME = 1.0
JAM_TIME = 3.0
LANE_FULL_TIME = 2.0
DIVERT_PULSE = 0.6
DIVERTER_FB_TIME = 0.5
COMMS_TIMEOUT = 1.0
FIFO_DEPTH = 16


def pack_bits(bits: dict[int, bool]) -> int:
    word = 0
    for bit, on in bits.items():
        if on:
            word |= 1 << int(bit)
    return word


def get_bit(word: int, bit: int) -> bool:
    return bool((word >> int(bit)) & 1)
