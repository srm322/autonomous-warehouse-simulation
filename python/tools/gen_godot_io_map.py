"""Generate godot/scripts/io_map.gd from python/mock_plc/io_map.py.

Run from the repo:  cd python && uv run python tools/gen_godot_io_map.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))
from mock_plc import io_map as m  # noqa: E402
def enum(name, e, doc):
    body = "\n".join(f"\t{x.name} = {x.value}," for x in e)
    return f"## {doc}\nenum {name} {{\n{body}\n}}\n"
texts = {0:"None",100:"E-stop pressed",110:"Comms loss (plant heartbeat)",200:"Jam at infeed photo-eye",201:"Jam at scanner photo-eye",
202:"Jam at pusher 1 photo-eye",203:"Jam at pusher 2 photo-eye",300:"Lane 1 full (boxes go to lane 2)",301:"Lane 2 full (boxes go to lane 1)",
302:"Problem-solve lane full",303:"Line blocked downstream: induct suspended",400:"Infeed motor overload",401:"Sorter motor overload",500:"Pusher 1 feedback timeout",
501:"Pusher 2 feedback timeout",600:"Robot 1 fault: cell 1 stopped, technician called",601:"Robot 2 fault: cell 2 stopped, technician called",
610:"Cell 1 cart swap timeout (AMR)",611:"Cell 2 cart swap timeout (AMR)",620:"Cell 1 gate open: cell 1 stopped",621:"Cell 2 gate open: cell 2 stopped",700:"AMR fleet degraded: unit out of service",710:"Problem-solve station down: technician called",711:"All problem-solve stations down"}
assert set(texts) - {0} == {f.value for f in m.Fault}
fb = ", ".join(f"{f.value}: {b}" for f, b in m.FAULT_BIT.items())
ft = "\n".join(f'\t{k}: "{v}",' for k, v in texts.items())
out = f'''## Register map. Mirrors docs/io_map.md; python/tests/test_io_map.py checks it.
## Generated from python/mock_plc/io_map.py - edit there and regenerate.
extends RefCounted

const UNIT_ID := {m.UNIT_ID}
const DEFAULT_HOST := "127.0.0.1"
const DEFAULT_PORT := {m.DEFAULT_PORT}  # mock_plc; Codesys uses 502

{enum("HR", m.HR, "Holding registers: plant -> PLC (FC16)")}const HR_COUNT := {m.HR_COUNT}

{enum("IR", m.IR, "Input registers: PLC -> plant (FC4)")}const IR_COUNT := {m.IR_COUNT}

{enum("DI", m.DI, "Bits in HR0 PLANT_DI")}
{enum("SortDI", m.SortDI, "Bits in HR6 SORT_DI")}
{enum("DO", m.DO, "Bits in IR0 PLC_DO")}
{enum("CellDI", m.CellDI, "Bits in HR5 CELL_DI (cell 1 = bits 0-6, cell 2 = same + 8)")}
{enum("CellDO", m.CellDO, "Bits in IR12 CELL_DO (cell 1 = bits 0-4, cell 2 = same + 8)")}const CELL_BIT_OFFSET := {{1: 0, 2: 8}}
const CART1_CAPACITY := {m.CART_CAPACITY[1]}
const CART2_CAPACITY := {m.CART_CAPACITY[2]}

{enum("PackML", m.PackML, "PackML states used")}
{enum("BoxType", m.BoxType, "Box types reported at the scanner")}
{enum("Fault", m.Fault, "Fault code values; FAULT_BIT gives the bit in FAULT_BITS (0-15) / FAULT_BITS2 (16+)")}
const FAULT_BIT := {{{fb}}}

const FAULT_TEXT := {{
{ft}
}}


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
'''
(ROOT / "godot" / "scripts" / "io_map.gd").write_text(out, newline="\n")
print("written", len(out))
