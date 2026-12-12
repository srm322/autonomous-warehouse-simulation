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
}
const HR_COUNT := 5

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
}
const IR_COUNT := 12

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
	SMALL_RED = 1,
	LARGE_BLUE = 2,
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
}

const FAULT_BIT := {
	100: 0, 110: 1, 200: 2, 201: 3, 202: 4,
	300: 5, 301: 6, 400: 7, 401: 8, 500: 9,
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
}


static func state_name(value: int) -> String:
	for key in PackML:
		if PackML[key] == value:
			return key
	return "UNKNOWN(%d)" % value


static func bit(word: int, n: int) -> bool:
	return (word >> n) & 1 == 1
