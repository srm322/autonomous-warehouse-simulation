# Fault codes

`FIRST_FAULT` (IR2) holds the most serious fault active since the last reset,
first-out within its class: an abort fault displaces a suspend or warning, a
suspend displaces a warning, nothing else is replaced. `FAULT_BITS` (IR3, bits
0-15) and `FAULT_BITS2` (IR17, bits 16-31) hold every active fault.

Abort faults latch. Reset (PB_RESET in Aborted) clears them, but only once
every fault's condition is physically gone; otherwise reset is refused and the
line stays Aborted. For a latched jam the condition is its own photo-eye being
blocked; boxes that stopped on other photo-eyes when the line aborted do not
block reset. Robot faults are reset by the robot itself: the PLC pulses
`Rn_RESET` during Resetting, and if the robot still reports a fault when
Resetting ends (box still lying in the cell), the line goes back to Aborted.

Jam detection is accumulation-aware: a photo-eye's 3 s jam timer only runs
while its belt is moving and the next photo-eye downstream is clear. A box
waiting in a queue behind another box, or held by the PLC for its destination,
is not a jam; a box that stays put with open belt in front of it is.

Interlocks that are not faults: Start is refused while either cell gate is
open, and a robot gets no pick request while its gate is open or neither cart
station has room.

| Code | Bit | Name | Class | Detected when | Operator fix |
|---|---|---|---|---|---|
| 100 | 0 | ESTOP | Abort | `ESTOP_OK` = 0 in any state | Release the e-stop, press Reset |
| 110 | 1 | COMMS_LOSS | Abort | `PLANT_HEARTBEAT` unchanged for 1.0 s | Restore the plant connection, press Reset |
| 200 | 2 | JAM_INFEED | Abort | `PE_INFEED` blocked 3.0 s while the sorter moves and `PE_SCANNER` ahead is clear | Remove the stuck box, press Reset |
| 201 | 3 | JAM_SCANNER | Abort | `PE_SCANNER` blocked 3.0 s while the sorter moves and `PE_DIVERTER` ahead is clear | Remove the stuck box, press Reset |
| 202 | 4 | JAM_DIVERTER | Abort | `PE_DIVERTER` blocked 3.0 s while the sorter moves and `PE_DIVERTER2` ahead is clear | Remove the stuck box, press Reset |
| 203 | 5 | JAM_DIVERTER2 | Abort | `PE_DIVERTER2` blocked 3.0 s while the sorter moves and `PE_LANE2` ahead is clear | Remove the stuck box, press Reset |
| 300 | 6 | LANE1_FULL | Warning | `PE_LANE1` blocked 2.0 s (landing zone occupied) | None needed: boxes go to lane 2; check robot 1 and its carts if it persists |
| 301 | 7 | LANE2_FULL | Warning | `PE_LANE2` blocked 2.0 s | None needed: boxes go to lane 1; check robot 2 and its carts if it persists |
| 302 | 8 | EXCEPT_FULL | Warning | `PE_EXCEPT_FULL` blocked 2.0 s | Problem solve is behind: check the station and the remote-operator queue |
| 303 | 9 | LINE_BLOCKED | Suspend | Sorter held 2.0 s because neither lane (or the exception lane) has room | None needed: induct stops until the line flows again |
| 400 | 10 | OL_INFEED | Abort | `OL_INFEED` = 1 | Reset the overload relay, press Reset |
| 401 | 11 | OL_SORTER | Abort | `OL_SORTER` = 1 | Reset the overload relay, press Reset |
| 500 | 12 | DIVERTER_FB | Abort | Pusher 1 not extended 0.5 s after the command | Free pusher 1, press Reset |
| 501 | 13 | DIVERTER2_FB | Abort | Pusher 2 not extended 0.5 s after the command | Free pusher 2, press Reset |
| 600 | 14 | ROBOT1_FAULT | Cell | `R1_FAULT` = 1 (robot controller fault, e.g. lost vacuum and dropped box, servo fault) | Technician: open cell 1 gate, fix the robot / remove the dropped box, close the gate, press the cell 1 reset button |
| 601 | 15 | ROBOT2_FAULT | Cell | `R2_FAULT` = 1 | Same for cell 2 |
| 610 | 16 | CART1_SWAP_TIMEOUT | Warning | A full cart at cell 1 not replaced 60 s after its swap request | Restore the AMR fleet / bring a cart; clears when the cart arrives |
| 611 | 17 | CART2_SWAP_TIMEOUT | Warning | Same for cell 2 | Same for cell 2 |
| 620 | 18 | CELL1_GATE_OPEN | Cell | `CELL1_GATE_CLOSED` = 0 while Starting, Execute or Suspended | Close the gate, press the cell 1 reset button |
| 621 | 19 | CELL2_GATE_OPEN | Cell | `CELL2_GATE_CLOSED` = 0 while Starting, Execute or Suspended | Close the gate, press the cell 2 reset button |
| 700 | 20 | FLEET_DEGRADED | Warning | `FLEET_DEGRADED` = 1: an AMR is out of service (reported a fault) or stopped dead awaiting a remote reset | None needed: a charged unit takes over its cell, capacity routing favours the other cell meanwhile, and the problem-solve beacon comes on. Clear the unit's fault |
| 710 | 21 | PS_STATION_DOWN | Warning | `PS_DEGRADED` = 1: a problem-solve station is down | None needed: the other stations take its boxes; a technician is called |
| 711 | 22 | PS_ALL_DOWN | Warning | `PS_ALL_DOWN` = 1: every problem-solve station is down | Technicians called; no-reads queue on the problem-solve line, then the exception lane |

## Classes

- **Abort**: all motors, pushers and robots stop at once, red lamp, state
  ABORTED (9). Latched until Reset. Jam faults also increment `JAM_COUNT`.
- **Suspend**: the line is blocked downstream. Only the induct (new boxes from
  the warehouse) stops; everything else keeps running so the blockage drains. Amber
  lamp, state SUSPENDED (5). Clears itself; the line resumes after a 2 s horn.
  This is PackML's Suspended: external, self-clearing conditions, as opposed to
  Held, which needs an operator.
- **Cell**: one robot cell stops (robot disabled, nothing routed to it); the
  line keeps running on the other cell. Latched until the cell's own reset
  button is pressed with its gate closed. If both cells are down the line
  suspends (303) until one is back.
- **Warning**: shown in `FAULT_BITS` and the HMI while active, no state change.
  Clears itself.

## Notes

- At power-up the input image is all zeros, so `ESTOP_OK` reads 0 and the PLC
  latches fault 100 straight away, then 110 after 1 s if no plant heartbeat
  arrives. The PLC sits in ABORTED until a plant is connected and Reset is
  pressed. That is intentional: the line must never start without a live,
  healthy plant.
- The plant side also watches `PLC_HEARTBEAT`. If it stops changing for
  1.0 s, Godot treats every output as off, the way a drive drops out when its
  fieldbus connection is lost.
