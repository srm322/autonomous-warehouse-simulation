# AmazonWareHouse: conveyor/sorter digital twin on a soft PLC

Work in progress. A 3D conveyor and sorter line (Godot 4) driven over Modbus TCP
by a PLC program (Codesys), with a Python mock PLC for development and a
fault/downtime logger.

## Status

| Milestone | State |
|---|---|
| M0 Repo skeleton, I/O map, fault codes | Done |
| M1 Mock PLC + tests | Done |
| M2 Godot plant against the mock | Not started |
| M3 Codesys program | Not started |
| M4 Logger | Not started |
| M5 Codesys HMI | Not started |
| M6 README + demo script | Not started |

## What exists now

- [docs/io_map.md](docs/io_map.md): every Modbus address, its type, direction and meaning
- [docs/fault_codes.md](docs/fault_codes.md): numbered faults, classes and operator fixes
- `python/mock_plc`: a pymodbus 3.16 server with the same register map, a
  PackML-style state machine (Stopped, Starting, Execute, Held, Aborted,
  Resetting), jam/e-stop/overload/lane-full/comms/diverter faults, and FIFO
  sort tracking
- `python/tests`: unit tests for the logic, end-to-end Modbus tests, and a test
  that fails if the code and `docs/io_map.md` disagree

## Run (WSL Ubuntu)

```bash
cd ~/AmazonWareHouse/python && uv sync      # first time
uv run pytest -q                            # tests
../scripts/run_mock.sh                      # mock PLC on 127.0.0.1:5020
```

Layout note: `godot/` is a bind mount of `C:\Users\<you>\AmazonWareHouse\godot`
(see `/etc/fstab` in WSL), so Godot on Windows works on a local NTFS folder
while git in WSL still tracks it.
