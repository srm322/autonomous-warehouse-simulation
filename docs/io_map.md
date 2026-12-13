# I/O map (single source of truth)

Every value exchanged between the Godot plant and the PLC (Codesys or `mock_plc`)
is listed here. `python/mock_plc/io_map.py` mirrors this file and
`godot/scripts/io_map.gd` is generated from it; `python/tests/test_io_map.py`
parses these tables and fails if any of the three drift.

## Transport

| Item | Value |
|---|---|
| Protocol | Modbus TCP, PLC is the server, Godot and the logger are clients |
| Unit / device id | 1 |
| Codesys port | 502 (Codesys Control Win SL on Windows) |
| mock_plc port | 5020 by default (`--port`); ports below 1024 need root on Linux. Binds 127.0.0.1 in WSL; Windows reaches it at `127.0.0.1:5020` through WSL localhost forwarding |
| Addressing | 0-based protocol addresses (HR0 = 40001 in 1-based notation) |
| Word format | 16-bit unsigned; 32-bit values are two words, low word first |

### Why bit-packed registers instead of coils

The Codesys *ModbusTCP Slave Device* exposes one input image and one output
image. Holding registers written by the client appear in the PLC as `%IW`
inputs; the PLC's `%QW` outputs are read by the client as input registers
(FC4). Coils and discrete inputs alias the same memory at different offsets
and are not supported on every target, so all discrete signals are packed into
words. The client only needs FC3/FC4 to read and FC16 to write; FC6 is used to
write a single word.

Codesys device settings this map assumes (Modbus TCP Slave Device > General):
holding registers = 7, writable; input registers = 20. The `%IW`/`%QW` base
address is assigned by Codesys; record it in `plc/README.md` after the first
build. Below, `%IW+n` means "base input word + n".

## Line layout and flow

Boxes come in from the upstream warehouse (pick and pack, not modelled yet) on the **induct** conveyor, through the strip
curtain onto the **infeed**, past the **scanner** onto the **sorter** (a linear
pusher sorter). **Pusher 1** diverts into **lane 1**; boxes that roll on
continue straight into **lane 2**; **pusher 2** sends no-reads onto the
**exception lane** to the automated **problem-solve** station (see "Problem
solve" below). A box it identifies gets a new label and goes back on the return
line to the start of the infeed; one it cannot (or a damaged box) goes out to the
warehouse. Both lanes accept
both box sizes, and the PLC routes each box to the lane whose cell has the most
cart capacity left (see Sorting rules). Each lane is a zoned roller accumulation
conveyor ending in a **pick zone** against an end stop, served by a robot with
a vacuum gripper that palletizes onto one of **two cart stations**.

Flow control (no recirculation): a box is held in front of its divert point
only when neither lane has room. Holding stops the sorter, the infeed keeps
accumulating behind it, and if the hold lasts 2 s the PLC stops the induct
(Suspended) until the line flows again.

## Plant → PLC: holding registers (client writes with FC16 every tick)

| Address | Name | Type | Direction | Codesys | Meaning |
|---|---|---|---|---|---|
| HR0 | PLANT_DI | WORD (bits) | Plant → PLC | %IW+0 | Discrete inputs, see bit table |
| HR1 | BOX_TYPE | UINT | Plant → PLC | %IW+1 | Type of box at the scanner: 0 = none/no-read, 1 = small, 2 = large |
| HR2 | BOX_ID | UINT | Plant → PLC | %IW+2 | Sequence number of the box at the scanner (diagnostics only) |
| HR3 | PLANT_HEARTBEAT | UINT | Plant → PLC | %IW+3 | Incremented by the plant every tick, wraps at 65535 |
| HR4 | PLANT_SPARE | UINT | Plant → PLC | %IW+4 | Reserved, write 0 |
| HR5 | CELL_DI | WORD (bits) | Plant → PLC | %IW+5 | Robot cell, gate and cart status, see bit table |
| HR6 | SORT_DI | WORD (bits) | Plant → PLC | %IW+6 | Pusher 2, exception lane and AMR fleet status, see bit table |

### HR0 PLANT_DI bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR0.0 | PE_INFEED | BOOL | Plant → PLC | Infeed photo-eye blocked |
| HR0.1 | PE_SCANNER | BOOL | Plant → PLC | Scanner photo-eye blocked |
| HR0.2 | PE_DIVERTER | BOOL | Plant → PLC | Pusher 1 photo-eye blocked (box in front of pusher 1) |
| HR0.5 | PE_LANE1 | BOOL | Plant → PLC | Lane 1 entry photo-eye. Rising edge: a box entered lane 1. Blocked: landing zone occupied, no room for another box |
| HR0.6 | PE_LANE2 | BOOL | Plant → PLC | Lane 2 entry photo-eye (same use) |
| HR0.7 | ESTOP_OK | BOOL | Plant → PLC | E-stop circuit healthy. Fail-safe: 1 = OK, 0 = pressed or wire lost |
| HR0.8 | PB_START | BOOL | Plant → PLC | Start pushbutton pressed |
| HR0.9 | PB_STOP | BOOL | Plant → PLC | Stop pushbutton pressed |
| HR0.10 | PB_RESET | BOOL | Plant → PLC | Fault reset pushbutton pressed |
| HR0.11 | OL_INFEED | BOOL | Plant → PLC | Infeed motor overload relay tripped |
| HR0.12 | OL_SORTER | BOOL | Plant → PLC | Sorter motor overload relay tripped |
| HR0.13 | DIVERTER_EXTENDED | BOOL | Plant → PLC | Pusher 1 at full-extend limit switch |
| HR0.14 | PE_LANE1_PICK | BOOL | Plant → PLC | Box at the lane 1 pick position (end of pick zone) |
| HR0.15 | PE_LANE2_PICK | BOOL | Plant → PLC | Box at the lane 2 pick position |

### HR5 CELL_DI bits

Bits 0-7 are cell 1 (lane 1), bits 8-15 the same signals for cell 2 (lane 2).

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR5.0 | R1_READY | BOOL | Plant → PLC | Robot 1 at home, in auto, no fault, gate closed: can accept a pick request |
| HR5.1 | R1_BUSY | BOOL | Plant → PLC | Robot 1 running a pick-and-place cycle |
| HR5.2 | R1_DONE | BOOL | Plant → PLC | Robot 1 placed the box; held until the PLC drops R1_PICK_REQ |
| HR5.3 | R1_FAULT | BOOL | Plant → PLC | Robot 1 controller fault (e.g. lost vacuum, box dropped) |
| HR5.4 | CELL1_GATE_CLOSED | BOOL | Plant → PLC | Cell 1 safety gate closed and locked. Fail-safe: 1 = closed |
| HR5.5 | CART1A_PRESENT | BOOL | Plant → PLC | A cart is parked at cell 1 station A |
| HR5.6 | CELL1_RESET | BOOL | Plant → PLC | Cell 1 reset pushbutton at the gate: clears cell 1 faults (gate must be closed) and pulses the robot reset |
| HR5.7 | CART1B_PRESENT | BOOL | Plant → PLC | A cart is parked at cell 1 station B |
| HR5.8 | R2_READY | BOOL | Plant → PLC | Robot 2 ready (as R1_READY) |
| HR5.9 | R2_BUSY | BOOL | Plant → PLC | Robot 2 busy |
| HR5.10 | R2_DONE | BOOL | Plant → PLC | Robot 2 done |
| HR5.11 | R2_FAULT | BOOL | Plant → PLC | Robot 2 fault |
| HR5.12 | CELL2_GATE_CLOSED | BOOL | Plant → PLC | Cell 2 safety gate closed and locked |
| HR5.13 | CART2A_PRESENT | BOOL | Plant → PLC | Cart parked at cell 2 station A |
| HR5.14 | CELL2_RESET | BOOL | Plant → PLC | Cell 2 reset pushbutton |
| HR5.15 | CART2B_PRESENT | BOOL | Plant → PLC | Cart parked at cell 2 station B |

### HR6 SORT_DI bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR6.0 | PE_DIVERTER2 | BOOL | Plant → PLC | Pusher 2 photo-eye blocked (box in front of pusher 2) |
| HR6.1 | DIVERTER2_EXTENDED | BOOL | Plant → PLC | Pusher 2 at full-extend limit switch |
| HR6.2 | PE_EXCEPT_FULL | BOOL | Plant → PLC | Exception lane backed up to its full photo-eye: problem solve needs attention |
| HR6.3 | PE_EXCEPT_ENTRY | BOOL | Plant → PLC | Exception lane landing zone occupied: pusher 2 must wait |
| HR6.4 | FLEET_DEGRADED | BOOL | Plant → PLC | AMR fleet manager: a unit is out of service (fault) or stopped dead awaiting a remote reset |
| HR6.5 | PS_DEGRADED | BOOL | Plant → PLC | Problem solve: a station is down (the others take its boxes; technician called) |
| HR6.6 | PS_ALL_DOWN | BOOL | Plant → PLC | Problem solve: every station is down |

## PLC → plant: input registers (client reads with FC4 every tick)

| Address | Name | Type | Direction | Codesys | Meaning |
|---|---|---|---|---|---|
| IR0 | PLC_DO | WORD (bits) | PLC → Plant | %QW+0 | Discrete outputs, see bit table |
| IR1 | PACKML_STATE | UINT | PLC → Plant | %QW+1 | PackML state number, see below |
| IR2 | FIRST_FAULT | UINT | PLC → Plant | %QW+2 | First-out fault code, 0 = none (see fault_codes.md) |
| IR3 | FAULT_BITS | WORD (bits) | PLC → Plant | %QW+3 | Active faults, bits 0-15 (see fault_codes.md) |
| IR4 | PLC_HEARTBEAT | UINT | PLC → Plant | %QW+4 | Incremented by the PLC every scan, wraps at 65535 |
| IR5 | LANE1_COUNT | UINT | PLC → Plant | %QW+5 | Boxes counted into lane 1 |
| IR6 | LANE2_COUNT | UINT | PLC → Plant | %QW+6 | Boxes counted into lane 2 |
| IR7 | JAM_COUNT | UINT | PLC → Plant | %QW+7 | Jam faults since power-up |
| IR8 | UPTIME_LO | UINT | PLC → Plant | %QW+8 | Seconds spent in Execute, low word |
| IR9 | UPTIME_HI | UINT | PLC → Plant | %QW+9 | Seconds spent in Execute, high word |
| IR10 | TRACKED_COUNT | UINT | PLC → Plant | %QW+10 | Boxes in the scanner→pusher 1→pusher 2 tracking queues |
| IR11 | NOREAD_COUNT | UINT | PLC → Plant | %QW+11 | Boxes whose type was 0 or untracked at pusher 1 |
| IR12 | CELL_DO | WORD (bits) | PLC → Plant | %QW+12 | Robot cell, gate and AMR commands, see bit table |
| IR13 | CART1A_COUNT | UINT | PLC → Plant | %QW+13 | Boxes placed on the cart at cell 1 station A |
| IR14 | CART2A_COUNT | UINT | PLC → Plant | %QW+14 | Boxes placed on the cart at cell 2 station A |
| IR15 | CARTS_SHIPPED | UINT | PLC → Plant | %QW+15 | Full carts taken away by AMRs, both cells |
| IR16 | EXCEPT_COUNT | UINT | PLC → Plant | %QW+16 | Boxes sent to problem solve |
| IR17 | FAULT_BITS2 | WORD (bits) | PLC → Plant | %QW+17 | Active faults, bits 16-31 (bit n is IR17 bit n-16) |
| IR18 | CART1B_COUNT | UINT | PLC → Plant | %QW+18 | Boxes placed on the cart at cell 1 station B |
| IR19 | CART2B_COUNT | UINT | PLC → Plant | %QW+19 | Boxes placed on the cart at cell 2 station B |

### IR0 PLC_DO bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| IR0.0 | M_INFEED | BOOL | PLC → Plant | Run infeed conveyor (keeps running during a sorter hold and accumulates) |
| IR0.1 | M_SORTER | BOOL | PLC → Plant | Run sorter conveyor (stopped only while a box is held for its destination) |
| IR0.2 | M_LANE1 | BOOL | PLC → Plant | Run lane 1 accumulation conveyor and its pick zone |
| IR0.3 | M_LANE2 | BOOL | PLC → Plant | Run lane 2 accumulation conveyor and its pick zone |
| IR0.4 | DIVERTER_EXTEND | BOOL | PLC → Plant | Extend pusher 1 (box into lane 1) |
| IR0.5 | LAMP_GREEN | BOOL | PLC → Plant | Stack light green: Execute |
| IR0.6 | LAMP_AMBER | BOOL | PLC → Plant | Stack light amber: Stopped, Suspended, Resetting |
| IR0.7 | LAMP_RED | BOOL | PLC → Plant | Stack light red: Aborted (fault) |
| IR0.8 | HORN | BOOL | PLC → Plant | Warning horn: Starting, and the last 2 s before Suspended resumes |
| IR0.9 | M_INDUCT | BOOL | PLC → Plant | Run the induct bringing new boxes in from the warehouse (off when Suspended) |
| IR0.10 | M_EXCEPT | BOOL | PLC → Plant | Run the exception lane to problem solve |
| IR0.11 | DIVERTER2_EXTEND | BOOL | PLC → Plant | Extend pusher 2 (no-read onto the exception lane) |
| IR0.12 | PS_BEACON | BOOL | PLC → Plant | Beacon and beeper at the problem-solve station: fleet degraded, exception lane full, line blocked or a cart swap overdue |

### IR12 CELL_DO bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| IR12.0 | R1_ENABLE | BOOL | PLC → Plant | Robot 1 may move (line in Execute or Suspended and cell 1 not faulted). Off = robot halts in place |
| IR12.1 | R1_PICK_REQ | BOOL | PLC → Plant | Box at the lane 1 pick position and a cart station has room: robot 1 pick it |
| IR12.2 | R1_RESET | BOOL | PLC → Plant | Reset robot 1 controller fault (pulsed in Resetting and after the cell 1 reset button) |
| IR12.3 | CART1A_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 1 station A is full: AMR fleet, swap it |
| IR12.5 | CART1B_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 1 station B is full: swap it |
| IR12.6 | R1_PLACE_B | BOOL | PLC → Plant | With R1_PICK_REQ: place on station B (0 = station A) |
| IR12.8 | R2_ENABLE | BOOL | PLC → Plant | Robot 2 may move |
| IR12.9 | R2_PICK_REQ | BOOL | PLC → Plant | Robot 2 pick request |
| IR12.10 | R2_RESET | BOOL | PLC → Plant | Reset robot 2 controller fault |
| IR12.11 | CART2A_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 2 station A is full: swap it |
| IR12.13 | CART2B_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 2 station B is full: swap it |
| IR12.14 | R2_PLACE_B | BOOL | PLC → Plant | With R2_PICK_REQ: place on station B |

### PACKML_STATE values

PackML state numbers (ISA-TR88.00.02). Only these six are used.

| Value | State | Entered when |
|---|---|---|
| 2 | STOPPED | Power-up, Stop pressed, or Resetting finished |
| 3 | STARTING | Start pressed in Stopped with no faults and both cell gates closed; horn sounds for 2 s |
| 5 | SUSPENDED | Line blocked downstream (fault 303): induct stops, the rest keeps draining; resumes by itself |
| 6 | EXECUTE | Starting finished, or the line flowed again for 3 s while Suspended (then a 2 s horn) |
| 9 | ABORTED | Any abort-class fault (see fault_codes.md) |
| 15 | RESETTING | Reset pressed in Aborted with every line fault condition cleared; pulses robot reset; lasts 1 s |

## Sorting rules

- The scanner pushes `BOX_TYPE` onto queue 1 on the rising edge of `PE_SCANNER`.
  Tracking depends on every box giving its own photo-eye edge, and the pushers
  fire on a moving belt, so a metering belt at the end of the infeed releases
  boxes onto the sorter at least 1.8 m apart: enough for a pusher to stroke and
  retract (0.85 s at 1.8 m/s) before the next box reaches it. The metering belt
  stops while it holds a box for the gap.
- Tracking window: an entry is only taken by an eye once the sorter has moved
  long enough for its box to get there (1.2 s scanner to pusher 1, 0.4 s pusher 1
  to pusher 2; nominal 2.1 s and 0.8 s). A box arriving with no entry that old is
  untracked, for example one that was already past the scanner when an abort
  cleared tracking, and goes to problem solve instead of taking the next box's
  entry.
- Pusher 1, on the rising edge of `PE_DIVERTER`, pops queue 1. A small or large
  box goes to the lane with the higher **capacity score**: cart places left in
  that cell (stations present and not full) minus boxes already queued for it
  (counted in at `PE_LANEn`, out on the robot's `DONE`, plus boxes in transit to
  lane 2). A cell waiting on a cart swap, because its AMR is late or out of
  service, stops getting boxes at once instead of when its lane has backed up.
  On a tie, small boxes go to lane 1 and large to lane 2. If the chosen lane has
  no room at its landing zone the other lane is used, and the box is held in
  front of the pusher only if neither has room. "Lane 1" means a 0.6 s push;
  "lane 2" means it rolls on and is added to queue 2. Lane 2 has room when
  `PE_LANE2` is clear, fewer than 2 boxes are already rolling on towards it,
  and its queue (boxes counted in, not yet placed, plus those in flight) is
  under 6. Type 0
  or an empty queue counts as a no-read and goes to queue 2 for the exception
  lane.
- A lane's queue count resets to 0 if its lane and pick eyes have both been
  clear for 8 s while running (boxes taken off by hand).
- Pusher 2, on the rising edge of `PE_DIVERTER2`, pops queue 2. A sorted box
  rolls on to lane 2 (held only if lane 2 filled up after the decision); a
  no-read (or anything unexpected) is pushed onto the exception lane as soon as
  `PE_EXCEPT_ENTRY` is clear.
- The sorter keeps running while the pushers stroke. While a box is held at a
  pusher for its destination, the sorter is stopped and the infeed accumulates
  behind the metering belt.
- While a robot cell is down the induct is throttled: it runs 3 s out of every
  6 s, about what one cell can palletize, instead of feeding flat out into a
  blocked sorter. Full flow resumes as soon as both cells are up.
- If a hold lasts 2 s the line goes Suspended (fault 303): only the induct
  stops. When the sorter has flowed again for 3 s, the horn sounds for 2 s and
  the line resumes.
- Both pushers must reach their extended limit within 0.5 s of the command,
  or fault 500 / 501 is raised.
- Lane counts increment on the rising edge of `PE_LANE1` / `PE_LANE2`. One photo-eye per lane
  does both jobs: counting on its edge, lane-full while it stays blocked.

## Robot cells and AMR carts

Each lane ends in a palletizing cell: a robot arm picks boxes from the pick
zone and stacks them on a cart at one of two stations. When a cart is full, the
robot carries on at the other station while an AMR swaps the full cart for an
empty one, the way dual-station palletizers avoid downtime.

Who owns what, as on a real line:
- **PLC**: line state, interlocks, flow control, capacity routing, the
  handshake with each robot, which station each box goes to, cart counts, when a
  cart must be swapped, and every fault.
- **Robot controller** (vendor system, simulated in Godot): the arm's motion
  program. It moves only when `Rn_ENABLE` is on and starts a cycle only on
  `Rn_PICK_REQ`, placing on the station given by `Rn_PLACE_B`.
- **AMR fleet manager** (vendor system, simulated in Godot), see "AMR fleet"
  below. It tells the PLC only one thing: `FLEET_DEGRADED`.

Pick zone (per lane). The lane is a zoned roller accumulation conveyor; boxes
queue nose to tail against the end stop of the pick zone. The robot's vacuum
pad lifts the lead box straight up off its top face, so it never pushes or
squeezes the box behind: no singulation gate is needed.

AMR fleet (vendor system, modelled in the plant):
- Four AMRs share four chargers on the east wall between the docks. Each cell
  has one assigned AMR working the cell's job queue: "take the full cart at
  station X to the dock drop spot" and "bring the empty cart waiting at the dock
  pickup spot to the empty station". Routes are planned over a route network
  from wherever the AMR is, so with both carts full it goes from one station
  straight to the other. With nothing queued it tops up on a charger.
- A dock robot takes each full cart into the trailer, where it is unloaded in
  the dark, and brings the same cart back out empty to the pickup spot.
- An AMR leaves its cell only between jobs, after it has set its cart down at a
  station or the dock, so carts are never handed between AMRs. On a low battery
  (25 %) or a reported fault it finishes its job, drives to a free charger and
  hands the cell over; the charged unit (80 % or more) with the fullest battery
  drives over and takes the queue. A unit that reported a fault stays out of
  service on its charger until it is cleared.
- The stretch between the docks, which every unit uses to reach the chargers,
  has two one-way lanes with a crossover at each charger. Each unit reserves the
  next node of its route before driving onto it. A unit that stops dead (lost
  its position) is planned around: the others cross over and run against the
  flow on the other lane, but only once the whole stretch back to their own lane
  is reserved. A remote operator re-localises the stopped unit.
- `FLEET_DEGRADED` is on while a unit is out of service (fault) or stopped dead.

Problem solve (automated cell, modelled in the plant). The cell takes one no-read
at a time at the end of the exception lane and works out why it did not read:
1. Six-sided re-scan with a bottom camera between the rollers: reads a label that
   faced down, and flags a crushed or open box (out to the warehouse to repack).
2. Label present but unreadable: OCR of the printed address and tracking text.
3. Still unidentified (no label, or OCR failed): weigh and dimension the box,
   search the trailer manifest for unsorted packages that match, and have a
   remote operator confirm the match on camera.
An identified box gets a new top label (print-and-apply) and rides the return
line to the start of the infeed, where it is scanned and sorted again. A box the
operator cannot confirm, a damaged box, or a box on its second visit goes out to
the warehouse for manual problem solve: each box loops back at most once.

Cell faults (per cell). A robot fault (600/601) or an open cell gate (620/621)
stops that cell only: its robot is disabled, nothing is routed to it, and the
line keeps running on the other cell. An open gate also stops that lane, whose
pick zone is inside the fence. The fault stays latched until a technician has
closed the gate and pressed the cell's reset button (`CELLn_RESET`), which also
pulses `Rn_RESET`. A robot that still reports a fault after the pulse latches
again. If both cells are down, boxes wait at pusher 1 and the line suspends
until a cell is back.

Robot handshake (per cell):
1. PLC sets `Rn_PICK_REQ` when the line is in Execute or Suspended, a box is at
   the pick photo-eye, a cart station is present and not full, the gate is
   closed, and the robot reports `Rn_READY`. It keeps filling the same station
   until it is full or gone, then switches; `Rn_PLACE_B` says which.
2. Robot drops `READY`, sets `BUSY`, picks, places, returns home, then sets
   `DONE` (held at least 0.15 s).
3. On the rising edge of `DONE` the PLC counts the box onto that station and
   drops `PICK_REQ`. The robot then drops `DONE` and sets `READY`.
4. If `Rn_ENABLE` drops mid-cycle (stop, abort) the robot halts where it is and
   finishes the cycle when enabled again.

How a single box is picked without disturbing its neighbours (modelled in the
plant): the robot only picks a box at rest against the end stop, approaches and leaves vertically, and only
swings at a travel height above the tallest queued box and the tallest stack on
either cart; the vacuum pad (0.30 x 0.24 m) is smaller than the smallest box face.

Cart swap (per station):
- Capacity is 6 boxes at each cell: 2 boxes per layer, 3 layers. The slots fit a
  large box, so either size can be placed in any slot.
- When a station's count reaches capacity the PLC sets its swap request; when
  its cart-present input falls, the count resets to 0, `CARTS_SHIPPED` + 1, and
  the request drops.
- If a full cart has not been replaced 60 s after the request, warning 610/611.

## Timing parameters

| Parameter | Value | Used for |
|---|---|---|
| PLC scan (mock) | 10 ms | Logic loop period |
| Plant tick (Godot) | 60 Hz physics | One FC16 write + one FC4 read per tick |
| START_WARN_TIME | 2.0 s | Horn duration in Starting |
| RESTART_WARN_TIME | 2.0 s | Horn before Suspended resumes Execute |
| RESET_TIME | 1.0 s | Duration of Resetting |
| JAM_TIME | 3.0 s | Photo-eye blocked while its belt moves and the path ahead is clear |
| LANE_FULL_TIME | 2.0 s | Landing zone occupied before warning 300/301 |
| EXCEPT_FULL_TIME | 2.0 s | Exception lane full before warning 302 |
| BLOCKED_TIME / UNBLOCKED_TIME | 2.0 s / 3.0 s | Hold before Suspended / flowing before the suspend clears |
| DIVERT_PULSE | 0.6 s | Pusher extend time |
| DIVERTER_FB_TIME | 0.5 s | Max time from extend command to extended feedback |
| COMMS_TIMEOUT | 1.0 s | Plant heartbeat unchanged → fault 110 |
| LANE_EMPTY_TIME | 8.0 s | Lane and pick eyes clear this long → lane queue count resets |
| LANE2_TRANSIT_TIMEOUT | 5.0 s | Box passed on at pusher 2 must reach the lane 2 entry eye |
| CART1_CAPACITY / CART2_CAPACITY | 6 / 6 boxes | Boxes per cart before a swap |
| CART_SWAP_TIMEOUT | 60 s | Swap request to empty cart present → warning 610/611 |
| ROBOT_DONE_MIN | 0.15 s | Minimum time the robot holds DONE |
