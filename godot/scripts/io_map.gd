## Register map. Mirrors docs/io_map.md; python/tests/test_io_map.py checks it.
extends RefCounted

const UNIT_ID := 1
const DEFAULT_HOST := "127.0.0.1"
const DEFAULT_PORT := 5020  # mock_plc; Codesys uses 502

## Holding registers: plant -> PLC (FC16)
enum HR {
	PLANT_DI = 0,
	BOX_TYPE = 1,
	BOX_ID = 2,
	PLANT_HEARTBEAT = 3,
	PLANT_SPARE = 4,
	CELL_DI = 5,
}
const HR_COUNT := 6

## Input registers: PLC -> plant (FC4)
enum IR {
	PLC_DO = 0,
	PACKML_STATE = 1,
	FIRST_FAULT = 2,
	FAULT_BITS = 3,
	PLC_HEARTBEAT = 4,
	LANE1_COUNT = 5,
	LANE2_COUNT = 6,
	JAM_COUNT = 7,
	UPTIME_LO = 8,
	UPTIME_HI = 9,
	TRACKED_COUNT = 10,
	NOREAD_COUNT = 11,
	CELL_DO = 12,
	CART1_COUNT = 13,
	CART2_COUNT = 14,
	CARTS_SHIPPED = 15,
}
const IR_COUNT := 16

## Bits in HR0 PLANT_DI
enum DI {
	PE_INFEED = 0,
	PE_SCANNER = 1,
	PE_DIVERTER = 2,
	PE_LANE1_ENTRY = 3,
	PE_LANE2_ENTRY = 4,
	LANE1_FULL = 5,
	LANE2_FULL = 6,
	ESTOP_OK = 7,
	PB_START = 8,
	PB_STOP = 9,
	PB_RESET = 10,
	OL_INFEED = 11,
	OL_SORTER = 12,
	DIVERTER_EXTENDED = 13,
	PE_LANE1_PICK = 14,
	PE_LANE2_PICK = 15,
}

## Bits in IR0 PLC_DO
enum DO {
	M_INFEED = 0,
	M_SORTER = 1,
	M_LANE1 = 2,
	M_LANE2 = 3,
	DIVERTER_EXTEND = 4,
	LAMP_GREEN = 5,
	LAMP_AMBER = 6,
	LAMP_RED = 7,
	HORN = 8,
}

## Bits in HR5 CELL_DI (cell 1 = bits 0-5, cell 2 = same + 8)
enum CellDI {
	R1_READY = 0,
	R1_BUSY = 1,
	R1_DONE = 2,
	R1_FAULT = 3,
	CELL1_GATE_CLOSED = 4,
	CART1_PRESENT = 5,
	R2_READY = 8,
	R2_BUSY = 9,
	R2_DONE = 10,
	R2_FAULT = 11,
	CELL2_GATE_CLOSED = 12,
	CART2_PRESENT = 13,
}

## Bits in IR12 CELL_DO (cell 1 = bits 0-3, cell 2 = same + 8)
enum CellDO {
	R1_ENABLE = 0,
	R1_PICK_REQ = 1,
	R1_RESET = 2,
	CART1_SWAP_REQ = 3,
	R2_ENABLE = 8,
	R2_PICK_REQ = 9,
	R2_RESET = 10,
	CART2_SWAP_REQ = 11,
}
const CELL_BIT_OFFSET := {1: 0, 2: 8}
const CART1_CAPACITY := 8
const CART2_CAPACITY := 6

enum PackML {
	STOPPED = 2,
	STARTING = 3,
	EXECUTE = 6,
	ABORTED = 9,
	HELD = 11,
	RESETTING = 15,
}

enum BoxType {
	NONE = 0,
	SMALL = 1,
	LARGE = 2,
}

## Fault code values; FAULT_BIT gives the bit in IR3 FAULT_BITS
enum Fault {
	ESTOP = 100,
	COMMS_LOSS = 110,
	JAM_INFEED = 200,
	JAM_SCANNER = 201,
	JAM_DIVERTER = 202,
	LANE1_FULL = 300,
	LANE2_FULL = 301,
	OL_INFEED = 400,
	OL_SORTER = 401,
	DIVERTER_FB = 500,
	ROBOT1_FAULT = 600,
	ROBOT2_FAULT = 601,
	CART1_SWAP_TIMEOUT = 610,
	CART2_SWAP_TIMEOUT = 611,
	CELL1_GATE_OPEN = 620,
	CELL2_GATE_OPEN = 621,
}

const FAULT_BIT := {
	100: 0, 110: 1, 200: 2, 201: 3, 202: 4,
	300: 5, 301: 6, 400: 7, 401: 8, 500: 9,
	600: 10, 601: 11, 610: 12, 611: 13, 620: 14, 621: 15,
}

const FAULT_TEXT := {
	0: "None",
	100: "E-stop pressed",
	110: "Comms loss (plant heartbeat)",
	200: "Jam at infeed photo-eye",
	201: "Jam at scanner photo-eye",
	202: "Jam at diverter photo-eye",
	300: "Lane 1 full",
	301: "Lane 2 full",
	400: "Infeed motor overload",
	401: "Sorter motor overload",
	500: "Diverter feedback timeout",
	600: "Robot 1 fault (lost vacuum / dropped box)",
	601: "Robot 2 fault (lost vacuum / dropped box)",
	610: "Cell 1 cart swap timeout (AMR)",
	611: "Cell 2 cart swap timeout (AMR)",
	620: "Cell 1 safety gate opened",
	621: "Cell 2 safety gate opened",
}


static func state_name(value: int) -> String:
	for key in PackML:
		if PackML[key] == value:
			return key
	return "UNKNOWN(%d)" % value


static func bit(word: int, n: int) -> bool:
	return (word >> n) & 1 == 1
