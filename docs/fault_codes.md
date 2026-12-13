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
waiting in a queue behind another box is not a jam; a box that stays put with
open belt in front of it is.

Interlocks that are not faults: Start is refused while either cell gate is
open, and a robot gets no pick request while its gate is open, its cart is
missing or full.

| Code | Bit | Name | Class | Detected when | Operator fix |
|---|---|---|---|---|---|
| 100 | 0 | ESTOP | Abort | `ESTOP_OK` = 0 in any state | Release the e-stop, press Reset |
| 110 | 1 | COMMS_LOSS | Abort | `PLANT_HEARTBEAT` unchanged for 1.0 s | Restore the plant connection, press Reset |
| 200 | 2 | JAM_INFEED | Abort | `PE_INFEED` blocked 3.0 s while the sorter runs, no pusher is extended and `PE_SCANNER` ahead is clear | Remove the stuck box, press Reset |
| 201 | 3 | JAM_SCANNER | Abort | `PE_SCANNER` blocked 3.0 s while the sorter runs, no pusher is extended and `PE_DIVERTER` ahead is clear | Remove the stuck box, press Reset |
| 202 | 4 | JAM_DIVERTER | Abort | `PE_DIVERTER` blocked 3.0 s while the sorter runs, no pusher is extended and `PE_DIVERTER2` ahead is clear | Remove the stuck box, press Reset |
| 203 | 5 | JAM_DIVERTER2 | Abort | `PE_DIVERTER2` blocked 3.0 s while the sorter runs, no pusher is extended and `PE_LANE2_ENTRY` ahead is clear | Remove the stuck box, press Reset |
| 300 | 6 | LANE1_FULL | Warning | `LANE1_FULL` blocked 2.0 s | None needed: small boxes recirculate until lane 1 drains |
| 301 | 7 | LANE2_FULL | Warning | `LANE2_FULL` blocked 2.0 s | None needed: boxes recirculate until lane 2 drains |
| 302 | 8 | RECIRC_FULL | Suspend | `PE_RECIRC_FULL` blocked 2.0 s | None needed: inbound stops until the loop drains; check robots and carts if it repeats |
| 400 | 9 | OL_INFEED | Abort | `OL_INFEED` = 1 | Reset the overload relay, press Reset |
| 401 | 10 | OL_SORTER | Abort | `OL_SORTER` = 1 | Reset the overload relay, press Reset |
| 500 | 11 | DIVERTER_FB | Abort | Pusher 1 not extended 0.5 s after the command | Free pusher 1, press Reset |
| 501 | 12 | DIVERTER2_FB | Abort | Pusher 2 not extended 0.5 s after the command | Free pusher 2, press Reset |
| 600 | 13 | ROBOT1_FAULT | Abort | `R1_FAULT` = 1 (robot controller fault, e.g. lost vacuum and dropped box) | Open cell 1 gate, remove the dropped box, close gate, press Reset |
| 601 | 14 | ROBOT2_FAULT | Abort | `R2_FAULT` = 1 | Same for cell 2 |
| 610 | 15 | CART1_SWAP_TIMEOUT | Warning | No empty cart at cell 1 60 s after `CART1_SWAP_REQ` | Restore the AMR fleet / bring a cart; clears when the cart arrives |
| 611 | 16 | CART2_SWAP_TIMEOUT | Warning | Same for cell 2 | Same for cell 2 |
| 620 | 17 | CELL1_GATE_OPEN | Abort | `CELL1_GATE_CLOSED` = 0 while Starting, Execute or Suspended | Close the gate, press Reset |
| 621 | 18 | CELL2_GATE_OPEN | Abort | `CELL2_GATE_CLOSED` = 0 while Starting, Execute or Suspended | Close the gate, press Reset |

## Classes

- **Abort**: all motors, pushers and robots stop at once, red lamp, state
  ABORTED (9). Latched until Reset. Jam faults also increment `JAM_COUNT`.
- **Suspend**: the line is blocked downstream. Only the induct (new boxes from
  the yard) stops; infeed, sorter, recirculation loop, lanes and robots keep
  running so the blockage drains. Amber lamp, state SUSPENDED (5). Clears
  itself; the line resumes after a 2 s horn. This is PackML's Suspended:
  external, self-clearing conditions, as opposed to Held, which needs an
  operator.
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
  fieldbus connection is lost. Singulation blades are fail-safe: with no
  output they stay up and hold the queue.
