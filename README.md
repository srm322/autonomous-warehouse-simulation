# AmazonWareHouse: conveyor/sorter digital twin on a soft PLC

Work in progress. A 3D warehouse sort line (Godot 4) driven over Modbus TCP by
a PLC program (Codesys), with a Python mock PLC for development and a
fault/downtime logger. Boxes come in through an inbound opening, get scanned
and sorted by size into two lanes, and each lane ends in a robotic palletizing
cell. When a cart is full, an AMR carries it out through a dock door into a
trailer and brings back an empty one.

![Overview](docs/img/overview.png)
![Robot cell](docs/img/robot_cell.png)

## Status

| Milestone | State |
|---|---|
| M0 Repo skeleton, I/O map, fault codes | Done |
| M1 Mock PLC + tests | Done |
| M2 Godot plant against the mock | Done (robot cells, AMRs, docks added) |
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
- `godot/`: Godot 4.7 plant, built entirely in code with procedural materials
  (no imported assets). Warehouse building with racking, inbound opening,
  infeed and sorter conveyors with moving belts, scanner tunnel, pusher, two
  accumulation lanes, two fenced robot palletizing cells with safety gates,
  AMR drive units, carts, and two outbound dock doors with trailers.
  - `scripts/plant.gd`: conveyors, boxes, sensors, the Modbus exchange, HUD
  - `scripts/robot_arm.gd`: arm model (inverse kinematics) and a simulated
    robot controller that follows the PLC handshake
  - `scripts/amr.gd`: AMR drive unit and the fleet manager's cart-swap routes
  - `scripts/look.gd`: procedural textures, materials and mesh helpers
  The line logic lives only in the PLC. Robot motion and AMR routing are
  simulated the way vendor controllers behave: they act only on PLC commands
  (enable, pick request, reset, cart swap request) and report status back.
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

The plant autotest also checks every pair of boxes every physics frame (belts,
robot grippers, cart stacks) with an oriented-box overlap test and fails if any
two interpenetrate. For a longer stress run, `-- --soak=150` runs the line,
takes the AMR fleet down after a third of the time so the lanes back up and the
line holds, and exits non-zero on any overlap.

## Run the 3D plant (Windows)

Start the mock in WSL (`scripts/run_mock.sh`), then open
`C:\Users\<you>\AmazonWareHouse\godot` in Godot 4.7 and press F5, or run:

```powershell
& "$env:USERPROFILE\Tools\Godot\4.7.2\Godot_v4.7.2-stable_win64.exe" --path "$env:USERPROFILE\AmazonWareHouse\godot"
```

Add `-- --host=<ip> --port=<n>` to point it at another PLC (default
`127.0.0.1:5020`). The PLC powers up Aborted with fault 100, so press R (Reset)
and then S (Start). Restart the mock when you restart Godot: the PLC keeps its
cart counts, so a fresh plant with empty carts would otherwise disagree with
it, the same way a real line does after a plant-side restart.

The project uses Godot's Compatibility renderer so the same scene can be
exported for the web later.

| Key | Plant action |
|---|---|
| S / X / R | Start, Stop, Reset buttons (or click them on the panel) |
| E | E-stop press/release |
| J, then C | Jam the next box at the scanner; clear stuck boxes (dropped boxes in a cell need its gate open) |
| O, then K | Trip a motor overload relay; reset the relays |
| D | Stick/free the pusher (diverter feedback fault) |
| N | Pull/reconnect the network cable (comms loss) |
| 1 / 2 | Empty a lane |
| F | Random faults on/off (overloads, vacuum loss) |
| V | Robot vacuum loss: the next carried box drops, robot faults (600/601) |
| G / B | Open/close the cell 1 / cell 2 safety gate (620/621 if the line is running) |
| A | Pause/resume the AMR fleet (cart swap timeout 610/611 after 60 s) |
| F1-F5 | Camera: overview, sorter, cell 1, cell 2, docks |

Layout note: `godot/` is a bind mount of `C:\Users\<you>\AmazonWareHouse\godot`
(see `/etc/fstab` in WSL), so Godot on Windows works on a local NTFS folder
while git in WSL still tracks it.
