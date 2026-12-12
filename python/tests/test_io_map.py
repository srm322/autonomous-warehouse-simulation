"""docs/io_map.md and docs/fault_codes.md are the source of truth; the code must match them."""

import re
from pathlib import Path

from mock_plc.io_map import DI, DO, FAULT_BIT, HR, IR, CellDI, CellDO, Fault, PackML, SortDI

DOCS = Path(__file__).resolve().parents[2] / "docs"


def _rows(text: str, prefix: str) -> dict[str, str]:
    """Map '| <prefix>... | NAME |' table rows to {address: name}."""
    rows = {}
    for line in text.splitlines():
        m = re.match(rf"^\|\s*({prefix}[\d.]+)\s*\|\s*(\w+)\s*\|", line)
        if m:
            rows[m.group(1)] = m.group(2)
    return rows


def test_holding_registers_match_doc():
    doc = _rows((DOCS / "io_map.md").read_text(), "HR")
    regs = {k: v for k, v in doc.items() if "." not in k}
    assert regs == {f"HR{r.value}": r.name for r in HR}


def test_input_registers_match_doc():
    doc = _rows((DOCS / "io_map.md").read_text(), "IR")
    regs = {k: v for k, v in doc.items() if "." not in k}
    assert regs == {f"IR{r.value}": r.name for r in IR}


def test_input_bits_match_doc():
    doc = _rows((DOCS / "io_map.md").read_text(), "HR0")
    bits = {k: v for k, v in doc.items() if "." in k}
    assert bits == {f"HR0.{b.value}": b.name for b in DI}


def test_output_bits_match_doc():
    doc = _rows((DOCS / "io_map.md").read_text(), "IR0")
    bits = {k: v for k, v in doc.items() if "." in k}
    assert bits == {f"IR0.{b.value}": b.name for b in DO}


def test_cell_bits_match_doc():
    text = (DOCS / "io_map.md").read_text()
    hr5 = {k: v for k, v in _rows(text, "HR5").items() if "." in k}
    ir12 = {k: v for k, v in _rows(text, "IR12").items() if "." in k}
    assert hr5 == {f"HR5.{b.value}": b.name for b in CellDI}
    assert ir12 == {f"IR12.{b.value}": b.name for b in CellDO}
    hr6 = {k: v for k, v in _rows(text, "HR6").items() if "." in k}
    assert hr6 == {f"HR6.{b.value}": b.name for b in SortDI}


def test_packml_states_match_doc():
    text = (DOCS / "io_map.md").read_text()
    doc = dict(re.findall(r"^\|\s*(\d+)\s*\|\s*([A-Z]+)\s*\|", text, re.M))
    assert doc == {str(s.value): s.name for s in PackML}


def test_fault_codes_match_doc():
    text = (DOCS / "fault_codes.md").read_text()
    doc = re.findall(r"^\|\s*(\d{3})\s*\|\s*(\d+)\s*\|\s*(\w+)\s*\|", text, re.M)
    assert {(int(c), int(b), n) for c, b, n in doc} == {(f.value, FAULT_BIT[f], f.name) for f in Fault}


def test_all_bits_fit_in_a_word():
    for bits in (DI, DO, CellDI, CellDO, SortDI):
        assert max(bits) < 16
    assert max(FAULT_BIT.values()) < 32  # FAULT_BITS + FAULT_BITS2


# ---- Godot's copy of the map ------------------------------------------------

GODOT_MAP = Path(__file__).resolve().parents[2] / "godot" / "scripts" / "io_map.gd"


def _gd_enum(name: str) -> dict[str, int]:
    text = GODOT_MAP.read_text()
    body = re.search(rf"enum {name} \{{(.*?)\}}", text, re.S)
    assert body, f"enum {name} missing from io_map.gd"
    return {k: int(v) for k, v in re.findall(r"(\w+)\s*=\s*(\d+)", body.group(1))}


def _gd_const(name: str) -> str:
    m = re.search(rf"^const {name} := (.+)$", GODOT_MAP.read_text(), re.M)
    assert m, f"const {name} missing from io_map.gd"
    return m.group(1).strip()


def test_godot_enums_match_python():
    from mock_plc.io_map import BoxType

    enums = {"HR": HR, "IR": IR, "DI": DI, "DO": DO, "CellDI": CellDI, "CellDO": CellDO, "SortDI": SortDI,
             "PackML": PackML, "BoxType": BoxType, "Fault": Fault}
    for name, enum in enums.items():
        assert _gd_enum(name) == {m.name: m.value for m in enum}, name


def test_godot_counts_and_fault_bits_match_python():
    from mock_plc.io_map import DEFAULT_PORT, HR_COUNT, IR_COUNT, UNIT_ID

    assert int(_gd_const("HR_COUNT")) == HR_COUNT
    assert int(_gd_const("IR_COUNT")) == IR_COUNT
    assert int(_gd_const("UNIT_ID")) == UNIT_ID
    assert int(_gd_const("DEFAULT_PORT").split()[0]) == DEFAULT_PORT
    body = re.search(r"const FAULT_BIT := \{(.*?)\}", GODOT_MAP.read_text(), re.S).group(1)
    gd_bits = {int(k): int(v) for k, v in re.findall(r"(\d+):\s*(\d+)", body)}
    assert gd_bits == {f.value: b for f, b in FAULT_BIT.items()}
    from mock_plc.io_map import CART_CAPACITY

    assert int(_gd_const("CART1_CAPACITY")) == CART_CAPACITY[1]
    assert int(_gd_const("CART2_CAPACITY")) == CART_CAPACITY[2]
