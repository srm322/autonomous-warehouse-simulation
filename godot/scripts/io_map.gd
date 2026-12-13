## Register map. Mirrors docs/io_map.md; python/tests/test_io_map.py checks it.
## Generated from python/mock_plc/io_map.py - edit there and regenerate.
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
	SORT_DI = 6,
}
const HR_COUNT := 7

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
	CART1A_COUNT = 13,
	CART2A_COUNT = 14,
	CARTS_SHIPPED = 15,
	EXCEPT_COUNT = 16,
	FAULT_BITS2 = 17,
	CART1B_COUNT = 18,
	CART2B_COUNT = 19,
}
const IR_COUNT := 20

## Bits in HR0 PLANT_DI
enum DI {
	PE_INFEED = 0,
	PE_SCANNER = 1,
	PE_DIVERTER = 2,
	PE_LANE1 = 5,
	PE_LANE2 = 6,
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

## Bits in HR6 SORT_DI
enum SortDI {
	PE_DIVERTER2 = 0,
	DIVERTER2_EXTENDED = 1,
	PE_EXCEPT_FULL = 2,
	PE_EXCEPT_ENTRY = 3,
	FLEET_DEGRADED = 4,
	PS_DEGRADED = 5,
	PS_ALL_DOWN = 6,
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
	M_INDUCT = 9,
	M_EXCEPT = 10,
	DIVERTER2_EXTEND = 11,
	PS_BEACON = 12,
}

## Bits in HR5 CELL_DI (cell 1 = bits 0-6, cell 2 = same + 8)
enum CellDI {
	R1_READY = 0,
	R1_BUSY = 1,
	R1_DONE = 2,
	R1_FAULT = 3,
	CELL1_GATE_CLOSED = 4,
	CART1A_PRESENT = 5,
	CELL1_RESET = 6,
	CART1B_PRESENT = 7,
	R2_READY = 8,
	R2_BUSY = 9,
	R2_DONE = 10,
	R2_FAULT = 11,
	CELL2_GATE_CLOSED = 12,
	CART2A_PRESENT = 13,
	CELL2_RESET = 14,
	CART2B_PRESENT = 15,
}

## Bits in IR12 CELL_DO (cell 1 = bits 0-4, cell 2 = same + 8)
enum CellDO {
	R1_ENABLE = 0,
	R1_PICK_REQ = 1,
	R1_RESET = 2,
	CART1A_SWAP_REQ = 3,
	CART1B_SWAP_REQ = 5,
	R1_PLACE_B = 6,
	R2_ENABLE = 8,
	R2_PICK_REQ = 9,
	R2_RESET = 10,
	CART2A_SWAP_REQ = 11,
	CART2B_SWAP_REQ = 13,
	R2_PLACE_B = 14,
}
const CELL_BIT_OFFSET := {1: 0, 2: 8}
const CART1_CAPACITY := 6
const CART2_CAPACITY := 6

## PackML states used
enum PackML {
	STOPPED = 2,
	STARTING = 3,
	SUSPENDED = 5,
	EXECUTE = 6,
	ABORTED = 9,
	RESETTING = 15,
}

## Box types reported at the scanner
enum BoxType {
	NONE = 0,
	SMALL = 1,
	LARGE = 2,
}

## Fault code values; FAULT_BIT gives the bit in FAULT_BITS (0-15) / FAULT_BITS2 (16+)
enum Fault {
	ESTOP = 100,
	COMMS_LOSS = 110,
	JAM_INFEED = 200,
	JAM_SCANNER = 201,
	JAM_DIVERTER = 202,
	JAM_DIVERTER2 = 203,
	LANE1_FULL = 300,
	LANE2_FULL = 301,
	EXCEPT_FULL = 302,
	LINE_BLOCKED = 303,
	OL_INFEED = 400,
	OL_SORTER = 401,
	DIVERTER_FB = 500,
	DIVERTER2_FB = 501,
	ROBOT1_FAULT = 600,
	ROBOT2_FAULT = 601,
	CART1_SWAP_TIMEOUT = 610,
	CART2_SWAP_TIMEOUT = 611,
	CELL1_GATE_OPEN = 620,
	CELL2_GATE_OPEN = 621,
	FLEET_DEGRADED = 700,
	PS_STATION_DOWN = 710,
	PS_ALL_DOWN = 711,
}

const FAULT_BIT := {100: 0, 110: 1, 200: 2, 201: 3, 202: 4, 203: 5, 300: 6, 301: 7, 302: 8, 303: 9, 400: 10, 401: 11, 500: 12, 501: 13, 600: 14, 601: 15, 610: 16, 611: 17, 620: 18, 621: 19, 700: 20, 710: 21, 711: 22}

const FAULT_TEXT := {
	0: "None",
	100: "E-stop pressed",
	110: "Comms loss (plant heartbeat)",
	200: "Jam at infeed photo-eye",
	201: "Jam at scanner photo-eye",
	202: "Jam at pusher 1 photo-eye",
	203: "Jam at pusher 2 photo-eye",
	300: "Lane 1 full (boxes go to lane 2)",
	301: "Lane 2 full (boxes go to lane 1)",
	302: "Problem-solve lane full",
	303: "Line blocked downstream: induct suspended",
	400: "Infeed motor overload",
	401: "Sorter motor overload",
	500: "Pusher 1 feedback timeout",
	501: "Pusher 2 feedback timeout",
	600: "Robot 1 fault: cell 1 stopped, technician called",
	601: "Robot 2 fault: cell 2 stopped, technician called",
	610: "Cell 1 cart swap timeout (AMR)",
	611: "Cell 2 cart swap timeout (AMR)",
	620: "Cell 1 gate open: cell 1 stopped",
	621: "Cell 2 gate open: cell 2 stopped",
	700: "AMR fleet degraded: unit out of service",
	710: "Problem-solve station down: technician called",
	711: "All problem-solve stations down",
}


static func state_name(value: int) -> String:
	for key in PackML:
		if PackML[key] == value:
			return key
	return "UNKNOWN(%d)" % value


static func bit(word: int, n: int) -> bool:
	return (word >> n) & 1 == 1


## Active-fault test across FAULT_BITS (IR3) and FAULT_BITS2 (IR17).
static func fault_active(ir: Array, code: int) -> bool:
	var b: int = FAULT_BIT[code]
	var word: int = ir[IR.FAULT_BITS] if b < 16 else ir[IR.FAULT_BITS2]
	return bit(word, b % 16)
