# I/O map (single source of truth)

Every value exchanged between the Godot plant and the PLC (Codesys or `mock_plc`)
is listed here. `python/mock_plc/io_map.py` and `godot/scripts/io_map.gd` mirror
this file, and `python/tests/test_io_map.py` parses these tables and fails if
any of the three drift.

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
holding registers = 7, writable; input registers = 18. The `%IW`/`%QW` base
address is assigned by Codesys; record it in `plc/README.md` after the first
build. Below, `%IW+n` means "base input word + n".

## Line layout

Boxes ride in from the yard on the **induct** conveyor, through the strip
curtain onto the **infeed**, past the **scanner** onto the **sorter**.
Pusher 1 sends small boxes into **lane 1**; pusher 2 sends boxes that cannot
go to their lane onto the **recirculation loop**, which runs back along the far
side and **merges** them onto the infeed again for another pass. Everything else
continues straight into **lane 2**. Each lane is an accumulation conveyor that
ends in a **singulation gate** and a short, faster **pick zone** served by a
robot.

## Plant → PLC: holding registers (client writes with FC16 every tick)

| Address | Name | Type | Direction | Codesys | Meaning |
|---|---|---|---|---|---|
| HR0 | PLANT_DI | WORD (bits) | Plant → PLC | %IW+0 | Discrete inputs, see bit table |
| HR1 | BOX_TYPE | UINT | Plant → PLC | %IW+1 | Type of box at the scanner: 0 = none/no-read, 1 = small, 2 = large |
| HR2 | BOX_ID | UINT | Plant → PLC | %IW+2 | Sequence number of the box at the scanner (diagnostics only) |
| HR3 | PLANT_HEARTBEAT | UINT | Plant → PLC | %IW+3 | Incremented by the plant every tick, wraps at 65535 |
| HR4 | PLANT_SPARE | UINT | Plant → PLC | %IW+4 | Reserved, write 0 |
| HR5 | CELL_DI | WORD (bits) | Plant → PLC | %IW+5 | Robot cell, gate and cart status, see bit table |
| HR6 | SORT_DI | WORD (bits) | Plant → PLC | %IW+6 | Pusher 2, recirculation and merge sensors, see bit table |

### HR0 PLANT_DI bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR0.0 | PE_INFEED | BOOL | Plant → PLC | Infeed photo-eye blocked |
| HR0.1 | PE_SCANNER | BOOL | Plant → PLC | Scanner photo-eye blocked |
| HR0.2 | PE_DIVERTER | BOOL | Plant → PLC | Pusher 1 photo-eye blocked (box in front of pusher 1) |
| HR0.3 | PE_LANE1_ENTRY | BOOL | Plant → PLC | Lane 1 entry photo-eye blocked |
| HR0.4 | PE_LANE2_ENTRY | BOOL | Plant → PLC | Lane 2 entry photo-eye blocked |
| HR0.5 | LANE1_FULL | BOOL | Plant → PLC | Lane 1 full-lane photo-eye (near the lane entry) blocked |
| HR0.6 | LANE2_FULL | BOOL | Plant → PLC | Lane 2 full-lane photo-eye blocked |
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

Bits 0-6 are cell 1 (lane 1), bits 8-14 the same signals for cell 2 (lane 2).

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR5.0 | R1_READY | BOOL | Plant → PLC | Robot 1 at home, in auto, no fault, gate closed: can accept a pick request |
| HR5.1 | R1_BUSY | BOOL | Plant → PLC | Robot 1 running a pick-and-place cycle |
| HR5.2 | R1_DONE | BOOL | Plant → PLC | Robot 1 placed the box; held until the PLC drops R1_PICK_REQ |
| HR5.3 | R1_FAULT | BOOL | Plant → PLC | Robot 1 controller fault (e.g. lost vacuum, box dropped) |
| HR5.4 | CELL1_GATE_CLOSED | BOOL | Plant → PLC | Cell 1 safety gate closed and locked. Fail-safe: 1 = closed |
| HR5.5 | CART1_PRESENT | BOOL | Plant → PLC | A cart is parked at the cell 1 place position |
| HR5.6 | PE_GATE1 | BOOL | Plant → PLC | Lane 1 singulation-gate photo-eye: a box is over the gate line |
| HR5.8 | R2_READY | BOOL | Plant → PLC | Robot 2 ready (as R1_READY) |
| HR5.9 | R2_BUSY | BOOL | Plant → PLC | Robot 2 busy |
| HR5.10 | R2_DONE | BOOL | Plant → PLC | Robot 2 done |
| HR5.11 | R2_FAULT | BOOL | Plant → PLC | Robot 2 fault |
| HR5.12 | CELL2_GATE_CLOSED | BOOL | Plant → PLC | Cell 2 safety gate closed and locked |
| HR5.13 | CART2_PRESENT | BOOL | Plant → PLC | Cart parked at the cell 2 place position |
| HR5.14 | PE_GATE2 | BOOL | Plant → PLC | Lane 2 singulation-gate photo-eye |

### HR6 SORT_DI bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR6.0 | PE_DIVERTER2 | BOOL | Plant → PLC | Pusher 2 photo-eye blocked (box in front of pusher 2) |
| HR6.1 | DIVERTER2_EXTENDED | BOOL | Plant → PLC | Pusher 2 at full-extend limit switch |
| HR6.2 | PE_RECIRC_FULL | BOOL | Plant → PLC | Recirculation loop backed up to its full photo-eye |
| HR6.3 | PE_MERGE | BOOL | Plant → PLC | Box waiting at the end of the recirculation loop, beside the infeed |
| HR6.4 | PE_MERGE_ZONE | BOOL | Plant → PLC | Infeed merge window occupied (no gap to merge into) |
| HR6.5 | PE_RECIRC_ENTRY | BOOL | Plant → PLC | Recirculation landing zone occupied: pusher 2 must wait |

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
| IR13 | CART1_COUNT | UINT | PLC → Plant | %QW+13 | Boxes placed on the cart at cell 1 |
| IR14 | CART2_COUNT | UINT | PLC → Plant | %QW+14 | Boxes placed on the cart at cell 2 |
| IR15 | CARTS_SHIPPED | UINT | PLC → Plant | %QW+15 | Full carts taken away by AMRs, both cells |
| IR16 | RECIRC_COUNT | UINT | PLC → Plant | %QW+16 | Boxes sent round the recirculation loop |
| IR17 | FAULT_BITS2 | WORD (bits) | PLC → Plant | %QW+17 | Active faults, bits 16-31 (bit n is IR17 bit n-16) |

### IR0 PLC_DO bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| IR0.0 | M_INFEED | BOOL | PLC → Plant | Run infeed conveyor |
| IR0.1 | M_SORTER | BOOL | PLC → Plant | Run sorter conveyor |
| IR0.2 | M_LANE1 | BOOL | PLC → Plant | Run lane 1 accumulation conveyor and its pick zone |
| IR0.3 | M_LANE2 | BOOL | PLC → Plant | Run lane 2 accumulation conveyor and its pick zone |
| IR0.4 | DIVERTER_EXTEND | BOOL | PLC → Plant | Extend pusher 1 (box into lane 1) |
| IR0.5 | LAMP_GREEN | BOOL | PLC → Plant | Stack light green: Execute |
| IR0.6 | LAMP_AMBER | BOOL | PLC → Plant | Stack light amber: Stopped, Suspended, Resetting |
| IR0.7 | LAMP_RED | BOOL | PLC → Plant | Stack light red: Aborted (fault) |
| IR0.8 | HORN | BOOL | PLC → Plant | Warning horn: Starting, and the last 2 s before Suspended resumes |
| IR0.9 | M_INDUCT | BOOL | PLC → Plant | Run the induct conveyor bringing new boxes in from the yard (off when Suspended) |
| IR0.10 | M_RECIRC | BOOL | PLC → Plant | Run the recirculation loop |
| IR0.11 | DIVERTER2_EXTEND | BOOL | PLC → Plant | Extend pusher 2 (box onto the recirculation loop) |
| IR0.12 | MERGE_RELEASE | BOOL | PLC → Plant | Transfer the waiting recirculated box onto the infeed |

### IR12 CELL_DO bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| IR12.0 | R1_ENABLE | BOOL | PLC → Plant | Robot 1 may move (line in Execute or Suspended). Off = robot halts in place |
| IR12.1 | R1_PICK_REQ | BOOL | PLC → Plant | Box at the lane 1 pick position and the cart has room: robot 1 pick it |
| IR12.2 | R1_RESET | BOOL | PLC → Plant | Reset robot 1 controller fault (pulsed in Resetting) |
| IR12.3 | CART1_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 1 is full: AMR fleet, swap it for an empty one |
| IR12.4 | GATE1_RELEASE | BOOL | PLC → Plant | Lower the lane 1 singulation blade. Fail-safe: 0 = blade up, holding the queue |
| IR12.8 | R2_ENABLE | BOOL | PLC → Plant | Robot 2 may move |
| IR12.9 | R2_PICK_REQ | BOOL | PLC → Plant | Robot 2 pick request |
| IR12.10 | R2_RESET | BOOL | PLC → Plant | Reset robot 2 controller fault |
| IR12.11 | CART2_SWAP_REQ | BOOL | PLC → Plant | Cart at cell 2 is full: swap it |
| IR12.12 | GATE2_RELEASE | BOOL | PLC → Plant | Lower the lane 2 singulation blade |

### PACKML_STATE values

PackML state numbers (ISA-TR88.00.02). Only these six are used.

| Value | State | Entered when |
|---|---|---|
| 2 | STOPPED | Power-up, Stop pressed, or Resetting finished |
| 3 | STARTING | Start pressed in Stopped with no faults and both cell gates closed; horn sounds for 2 s |
| 5 | SUSPENDED | Recirculation loop full (fault 302). Inbound stops, the rest keeps draining; resumes by itself |
| 6 | EXECUTE | Starting finished, or Suspended condition gone for 2 s (horn) |
| 9 | ABORTED | Any abort-class fault (see fault_codes.md) |
| 15 | RESETTING | Reset pressed in Aborted with every line fault condition cleared; pulses robot reset; lasts 1 s |

## Sorting rules

- The scanner pushes `BOX_TYPE` onto queue 1 on the rising edge of `PE_SCANNER`.
  Tracking depends on every box giving its own photo-eye edge, so the plant
  meters boxes onto the sorter with at least a 0.45 m gap, and the sorter runs
  faster (1.8 m/s) than the infeed (1.2 m/s).
- Pusher 1, on the rising edge of `PE_DIVERTER`, pops queue 1. A small box is
  pushed into lane 1 (0.6 s pulse) unless `LANE1_FULL` is blocked. Every other
  box (large, no-read, or small with lane 1 full) is passed to queue 2.
  Type 0 or an empty queue counts as a no-read.
- Pusher 2, on the rising edge of `PE_DIVERTER2`, pops queue 2. A small box
  (lane 1 was full) or any box while `LANE2_FULL` is blocked is pushed onto the
  recirculation loop. A box only continues into lane 2 if `LANE2_FULL` is clear
  and no box already sent there is still in transit (the PLC counts boxes passed
  on at pusher 2 against `PE_LANE2_ENTRY` edges); otherwise it recirculates, so
  nothing ever queues at the sorter discharge. A box is never
  pushed onto an occupied loop entry: while `PE_RECIRC_ENTRY` is blocked the
  PLC stops the sorter (the box waits in front of pusher 2) and fires as soon
  as the landing zone is free. The infeed keeps running during the hold so the
  loop can keep merging off and the hold always clears; if the held box is
  large or a no-read and lane 2 opens first, it is released to lane 2 instead. Jam timers only run while those
  belts are actually commanded to move.
- The sorter pauses for the 0.6 s a pusher is out (the infeed keeps running and
  accumulates), so boxes behind a pusher never close up nose to tail: touching
  boxes would read as one at the photo-eyes and break tracking.
- Both pushers must reach their extended limit within 0.5 s of the command,
  or fault 500 / 501 is raised.
- Lane counts increment on the rising edge of `PE_LANE1_ENTRY` / `PE_LANE2_ENTRY`.
- Merge: when a box waits at `PE_MERGE` and the infeed merge window
  (`PE_MERGE_ZONE`) is clear, the PLC sets `MERGE_RELEASE` until `PE_MERGE`
  clears. The box rejoins the infeed in that gap and is scanned again.
- Overflow: if the loop backs up to `PE_RECIRC_FULL` for 2 s the line goes
  Suspended: only the induct stops, so the loop, lanes and robots drain. When the
  photo-eye has been clear for 3 s, the horn sounds for 2 s and the line resumes.

## Robot cells and AMR carts

Each lane ends in a palletizing cell: a robot arm picks boxes from the pick
zone and stacks them on a cart. When the cart is full an AMR (autonomous mobile
robot) takes it to the dock and brings back an empty one from the cell's
empty-cart lane.

Who owns what, as on a real line:
- **PLC**: line state, interlocks, singulation gates, the handshake with each
  robot, cart counts, when a cart must be swapped, and every fault.
- **Robot controller** (vendor system, simulated in Godot): the arm's motion
  program. It moves only when `Rn_ENABLE` is on and starts a cycle only on
  `Rn_PICK_REQ`.
- **AMR fleet manager** (vendor system, simulated in Godot): the cell AMRs
  answer `CARTn_SWAP_REQ`; supply robots keep the empty-cart lanes stocked from
  the yard; dock robots haul full carts from the dock staging spot into the
  trailers.

Singulation (per lane). The lane is an accumulation conveyor where boxes queue
nose to tail against a pop-up blade. Past the blade is a short pick-zone
conveyor running faster than the lane.
1. When the pick zone is empty (no box at `PE_LANEn_PICK` and none released
   but not yet arrived), the PLC sets `GATEn_RELEASE` and the blade drops.
2. The front box rolls onto the faster pick-zone conveyor and pulls away from
   the box behind it, opening a gap at the blade.
3. When `PE_GATEn` has seen the box and then clears, the box is fully past:
   the PLC drops `GATEn_RELEASE` and the blade comes up in the gap, holding the
   rest of the queue.
4. The zone counts as occupied until the robot takes the box (`PE_LANEn_PICK`
   falls). If a released box never arrives within 3 s, the zone frees itself.

Robot handshake (per cell):
1. PLC sets `Rn_PICK_REQ` when the line is in Execute or Suspended, a box is at
   the pick photo-eye, the cart is present and not full, the gate is closed, and
   the robot reports `Rn_READY`.
2. Robot drops `READY`, sets `BUSY`, picks, places, returns home, then sets
   `DONE` (held at least 0.15 s).
3. On the rising edge of `DONE` the PLC counts the box onto the cart and drops
   `PICK_REQ`. The robot then drops `DONE` and sets `READY`.
4. If `Rn_ENABLE` drops mid-cycle (stop, abort) the robot halts where it is and
   finishes the cycle when enabled again.

How a single box is picked without disturbing its neighbours (modelled in the
plant): the singulation gate above presents one box at a time; the robot
approaches and leaves vertically and only swings at a travel height above the
tallest queued box and the tallest stack on the cart; the vacuum pad
(0.30 x 0.24 m) is smaller than the smallest box face.

Cart swap (per cell):
- Capacity is 8 boxes at cell 1 (small boxes, 2 x 2 x 2) and 6 at cell 2
  (large boxes, 2 per layer x 3).
- When the count reaches capacity the PLC stops issuing picks and sets
  `CARTn_SWAP_REQ`. When `CARTn_PRESENT` falls, the count resets to 0,
  `CARTS_SHIPPED` + 1, and the request drops.
- If no empty cart is present 60 s after the request, warning 610/611 is raised.

## Timing parameters

| Parameter | Value | Used for |
|---|---|---|
| PLC scan (mock) | 10 ms | Logic loop period |
| Plant tick (Godot) | 60 Hz physics | One FC16 write + one FC4 read per tick |
| START_WARN_TIME | 2.0 s | Horn duration in Starting |
| RESTART_WARN_TIME | 2.0 s | Horn before Suspended resumes Execute |
| RESET_TIME | 1.0 s | Duration of Resetting |
| JAM_TIME | 3.0 s | Photo-eye blocked continuously while its belt runs |
| LANE_FULL_TIME | 2.0 s | Full-lane photo-eye blocked before warning 300/301 |
| RECIRC_FULL_TIME / RECIRC_CLEAR_TIME | 2.0 s / 3.0 s | Loop full before Suspended / clear before resuming |
| DIVERT_PULSE | 0.6 s | Pusher extend time |
| DIVERTER_FB_TIME | 0.5 s | Max time from extend command to extended feedback |
| COMMS_TIMEOUT | 1.0 s | Plant heartbeat unchanged → fault 110 |
| PICK_TRANSIT_TIMEOUT | 3.0 s | Released box must reach the pick position |
| LANE2_TRANSIT_TIMEOUT | 5.0 s | Box passed on at pusher 2 must reach the lane 2 entry eye |
| CART1_CAPACITY / CART2_CAPACITY | 8 / 6 boxes | Boxes per cart before a swap |
| CART_SWAP_TIMEOUT | 60 s | Swap request to empty cart present → warning 610/611 |
| ROBOT_DONE_MIN | 0.15 s | Minimum time the robot holds DONE |
