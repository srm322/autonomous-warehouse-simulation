"""docs/io_map.md and docs/fault_codes.md are the source of truth; the code must match them."""

import re
from pathlib import Path

from mock_plc.io_map import DI, DO, FAULT_BIT, HR, IR, Fault, PackML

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


def test_packml_states_match_doc():
    text = (DOCS / "io_map.md").read_text()
    doc = dict(re.findall(r"^\|\s*(\d+)\s*\|\s*([A-Z]+)\s*\|", text, re.M))
    assert doc == {str(s.value): s.name for s in PackML}


def test_fault_codes_match_doc():
    text = (DOCS / "fault_codes.md").read_text()
    doc = re.findall(r"^\|\s*(\d{3})\s*\|\s*(\d+)\s*\|\s*(\w+)\s*\|", text, re.M)
    assert {(int(c), int(b), n) for c, b, n in doc} == {(f.value, FAULT_BIT[f], f.name) for f in Fault}


def test_all_bits_fit_in_a_word():
    assert max(DI) < 16 and max(DO) < 16 and max(FAULT_BIT.values()) < 16
