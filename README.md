# AmazonWareHouse: conveyor/sorter digital twin on a soft PLC

Work in progress. A 3D warehouse sort line (Godot 4) driven over Modbus TCP by
a PLC program (Codesys), with a Python mock PLC for development and a
fault/downtime logger (planned). Boxes ride in from the yard, get scanned and
sorted by size into two lanes. Boxes whose lane is full go round a
recirculation loop and merge back onto the infeed for another pass. Each lane
ends in a singulation gate and a robotic palletizing cell. Full carts go to
the docks, where dock robots haul them into the trailers; supply robots keep
each cell's empty-cart lane stocked from the yard.

![Overview](docs/img/overview.png)
![Robot cell](docs/img/robot_cell.png)

## Status

| Milestone | State |
|---|---|
| M0 Repo skeleton, I/O map, fault codes | Done |
| M1 Mock PLC + tests | Done |
| M2 Godot plant against the mock | Done (robot cells, singulation, recirculation, cart logistics added) |
| M3 Codesys program | Not started |
| M4 Logger | Not started |
| M5 Codesys HMI | Not started |
| M6 README + demo script | Not started |

## What exists now

- [docs/io_map.md](docs/io_map.md): every Modbus address, its type, direction and meaning
- [docs/fault_codes.md](docs/fault_codes.md): numbered faults, classes and operator fixes
- `python/mock_plc`: a pymodbus 3.16 server with the same register map and the
  same control logic the Codesys program will implement:
  - PackML-style states: Stopped, Starting, Execute, Suspended, Aborted, Resetting.
    Suspended stops only the inbound feed and resumes by itself.
  - Two-pusher sorting with FIFO tracking. It never pushes into a full lane or
    onto an occupied loop entry, and merges recirculated boxes in a checked gap.
  - Singulation gates that release one box at a time into each pick zone.
  - The robot pick/place handshake, cart counts and cart swap requests.
  - Abort, suspend and warning fault classes with first-out reporting.
- `python/tests`: unit tests for the logic, end-to-end Modbus tests, and a test
  that fails if the code, `docs/io_map.md` and the Godot copy of the map disagree
- `godot/`: Godot 4.7 plant, built entirely in code with procedural materials
  (no imported assets):
  - A warehouse building with racking and a dark yard outside.
  - An induct conveyor feeding through a strip curtain, then the infeed, a
    scanner tunnel, and a sorter with two pushers.
  - A recirculation loop with 90-degree transfers and a merge.
  - Two accumulation lanes, each ending in a pop-up singulation blade and a
    faster roller pick zone.
  - Two fenced robot palletizing cells with safety gates and light curtains.
  - Cell AMRs, empty-cart lanes stocked by supply robots, and dock robots that
    load full carts into the trailers at the two outbound docks.
  - `scripts/plant.gd`: conveyors, boxes, sensors, the Modbus exchange, HUD
  - `scripts/robot_arm.gd`: arm model (inverse kinematics) and a simulated
    robot controller that follows the PLC handshake
  - `scripts/amr.gd`: AMR drive unit with a task queue (move, lift, lower, wait, wait-until, call)
  - `scripts/look.gd`: procedural textures, materials and mesh helpers
  The line logic lives only in the PLC. Robot motion and AMR routing are
  simulated the way vendor controllers behave: they act only on PLC commands
  (enable, pick request, reset, cart swap request) and report status back.
  `scripts/io_map.gd` is generated from `python/mock_plc/io_map.py`.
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
two interpenetrate, and counts any frame with more than one box in a pick
zone. For a stress run, `-- --soak=360` runs the line, takes the AMR fleet down
for the second quarter so the lanes and loop back up and the line suspends,
brings it back, and fails on any overlap or if the line is not back in Execute
at the end. For long
observed runs, `-- --autostart --check-collisions --status-every=10
--snapshot-every=60 --snapshot-dir=<dir>` logs a status line (state,
throughput, frame rate, memory, node count) and saves screenshots.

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
| D | Stick/free pusher 1 (feedback fault 500) |
| N | Pull/reconnect the network cable (comms loss) |
| F | Random faults on/off (overloads, vacuum loss) |
| V | Robot vacuum loss: the next carried box drops, robot faults (600/601) |
| G / B | Open/close the cell 1 / cell 2 safety gate (620/621 if the line is running) |
| A | Pause/resume the AMR fleet: carts stop swapping, lanes fill, boxes recirculate, the loop fills and the line suspends |
| F1-F5 | Camera: overview, sorter, cell 1, cell 2, docks |

Layout note: `godot/` is a bind mount of `C:\Users\<you>\AmazonWareHouse\godot`
(see `/etc/fstab` in WSL), so Godot on Windows works on a local NTFS folder
while git in WSL still tracks it.
