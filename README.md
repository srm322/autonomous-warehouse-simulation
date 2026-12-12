# AmazonWareHouse: conveyor/sorter digital twin on a soft PLC

Work in progress. A 3D conveyor and sorter line (Godot 4) driven over Modbus TCP
by a PLC program (Codesys), with a Python mock PLC for development and a
fault/downtime logger.

## Status

| Milestone | State |
|---|---|
| M0 Repo skeleton, I/O map, fault codes | Done |
| M1 Mock PLC + tests | Done |
| M2 Godot plant against the mock | Done |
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
  that fails if the code, `docs/io_map.md` and the Godot copy of the map disagree
- `godot/`: Godot 4.7 plant. The 3D scene is built in code from primitive
  meshes (`scripts/plant.gd`): infeed and sorter belts, scanner, pusher, two
  accumulation lanes with entry and full-lane photo-eyes, a control panel and
  a stack light. It contains no control logic: each physics tick it writes the
  sensor word to the PLC and reads the outputs back.
- `godot/scripts/modbus_client.gd`: a small non-blocking Modbus TCP client on
  StreamPeerTCP (FC 1, 3, 4, 5, 6, 15, 16) with timeouts and reconnect. No
  maintained Godot 4 Modbus addon was found, so it is written from scratch.

## Run (WSL Ubuntu)

```bash
cd ~/AmazonWareHouse/python && uv sync      # first time
uv run pytest -q                            # tests
../scripts/run_mock.sh                      # mock PLC on 127.0.0.1:5020
../scripts/test_godot.sh                    # headless Godot client test + plant autotest
```

## Run the 3D plant (Windows)

Start the mock in WSL (`scripts/run_mock.sh`), then open
`C:\Users\<you>\AmazonWareHouse\godot` in Godot 4.7 and press F5, or run:

```powershell
& "$env:USERPROFILE\Tools\Godot\4.7.2\Godot_v4.7.2-stable_win64.exe" --path "$env:USERPROFILE\AmazonWareHouse\godot"
```

Add `-- --host=<ip> --port=<n>` to point it at another PLC (default
`127.0.0.1:5020`). The PLC powers up Aborted with fault 100, so press R (Reset)
and then S (Start).

| Key | Plant action |
|---|---|
| S / X / R | Start, Stop, Reset buttons (or click them on the panel) |
| E | E-stop press/release |
| J, then C | Jam the next box at the scanner; clear stuck boxes |
| O, then K | Trip a motor overload relay; reset the relays |
| D | Stick/free the pusher (diverter feedback fault) |
| N | Pull/reconnect the network cable (comms loss) |
| 1 / 2, U | Empty a lane; lane auto-unload on/off (off lets lanes fill) |
| F | Random overload trips on/off |

Layout note: `godot/` is a bind mount of `C:\Users\<you>\AmazonWareHouse\godot`
(see `/etc/fstab` in WSL), so Godot on Windows works on a local NTFS folder
while git in WSL still tracks it.
