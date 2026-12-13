# Autonomous Warehouse Simulation: delivery sort line digital twin on a soft PLC

Work in progress. A 3D warehouse sort line (Godot 4) driven over Modbus TCP by
a PLC program (Codesys), with a Python mock PLC for development and a
fault/downtime logger (planned). Boxes come in from the upstream warehouse (not modelled yet), get scanned and
sorted into two lanes by the PLC, which sends each box to the cell with the
most cart capacity left; no-reads go to an automated problem-solve station that
re-labels them back onto the infeed or rejects them to the warehouse. Each lane
ends in a robotic palletizing cell (vacuum gripper) with two cart stations, so
the robot keeps building on one cart while an AMR swaps the other. AMRs work a
job queue over a route network and rotate through shared chargers on battery
level; full carts go to the docks, where dock robots haul them into the
trailers and bring the same carts back empty. The busy stretch to the chargers
has two one-way lanes with crossovers, so units can get around one that stops
dead.

Flow is matched to what the cells can palletize: the induct runs at about 24
boxes a minute, and the PLC holds a box at its divert point when its lane is
full. If that lasts, it stops the induct (PackML Suspended) until the line
drains, rather than recirculating boxes.

![Overview](docs/img/overview.png)
![Robot cell](docs/img/robot_cell.png)

## Status

| Milestone | State |
|---|---|
| M0 Repo skeleton, I/O map, fault codes | Done |
| M1 Mock PLC + tests | Done |
| M2 Godot plant against the mock | Done (robot cells, capacity routing, flow control, dual cart stations, AMR job queue and failover, problem-solve return line) |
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
  - Two-pusher sorting with FIFO tracking and flow control: a box waits at its
    divert point until its destination has room, and a long wait suspends the
    induct. No-reads go to an exception lane for problem solve.
  - Capacity routing: each box goes to the lane whose cell has the most cart
    places left after the boxes already queued for it, so a cell waiting on an
    AMR stops getting boxes straight away.
  - Accumulation-aware jam detection.
  - An AMR-fleet-degraded warning and a beacon at the problem-solve station.
  - The robot pick/place handshake, two cart stations per cell, cart counts and
    swap requests.
  - Abort, suspend and warning fault classes with first-out reporting.
- `python/tests`: unit tests for the logic, end-to-end Modbus tests, and a test
  that fails if the code, `docs/io_map.md` and the Godot copy of the map disagree
- `godot/`: Godot 4.7 plant, built entirely in code with procedural materials
  (no imported assets):
  - The delivery sort building with racking; the upstream warehouse and the trucks are outside, in the dark.
  - An induct conveyor feeding through a strip curtain, then the infeed, a
    scanner tunnel, and a sorter with two pushers.
  - An exception lane from pusher 2 to an automated problem-solve station
    (vision re-scan, print-and-apply labeler, remote operator), with a return
    line to the infeed and an outbound conveyor to the warehouse.
  - Two zoned roller accumulation lanes, each ending in a pick zone against an
    end stop; the robot's vacuum pad lifts the lead box straight up.
  - Two fenced robot palletizing cells with two cart stations each, safety
    gates and light curtains.
  - An AMR fleet of four units sharing four chargers: one per cell working a
    job queue over a route network, handing over to a charged unit on low
    battery or a fault, with node reservation and a two-lane charger aisle; and
    dock robots that take full carts into the trailers and bring them back empty.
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
two interpenetrate, and that no two AMRs touch. For a stress run,
`-- --soak=360` runs the line with battery rotations, has the cell 1 AMR report
a fault at 25 %, stops a unit dead in the charger lanes from 48 %, and has the
cell 2 AMR report a fault at 55 % of the run. It fails unless charged units took
over, carts kept shipping, the line is in Execute at the end, and nothing
collided. Failure scenarios, each printing `SCENARIO <name> PASS/FAIL`
(`-- --scenario=<name>`, headless or windowed):

| Scenario | What fails | What must happen |
|---|---|---|
| `arm1` | Main robot arm (cell 1) | Line keeps running on cell 2; a technician walks in, repairs it with a countdown overhead, resets the cell; cell 1 works again |
| `arms` | Both robot arms | Line suspends (nowhere to send boxes); two technicians; line resumes and both cells work |
| `ps1` | Problem-solve station 1 | The other stations take its no-reads; technician repairs it; it takes boxes again |
| `psall` | All three problem-solve stations | No-reads wait at the separator; three technicians; the queue drains |

For long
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
| A | Pause/resume the whole AMR fleet (network outage): carts stop swapping, lanes fill, boxes wait at the pushers and the line suspends |
| M / L | The cell 1 / cell 2 AMR reports a fault: it finishes its job, goes to a charger out of service, and a charged unit takes over (warning 700) |
| U | An AMR driving in the charger lanes stops dead; the others route around it until it is reset |
| 1 / 2 | Robot arm 1 / 2 breaks down: that cell stops, the line carries on, a technician is called out |
| 7 / 8 / 9 | Problem-solve station 1 / 2 / 3 goes down: the others take its boxes, a technician is called out |
| F1-F5 | Camera: overview, sorter, cell 1, cell 2, docks |

Layout note: `godot/` is a bind mount of `C:\Users\<you>\AmazonWareHouse\godot`
(see `/etc/fstab` in WSL), so Godot on Windows works on a local NTFS folder
while git in WSL still tracks it.
