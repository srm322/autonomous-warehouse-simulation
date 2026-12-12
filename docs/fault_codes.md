# Fault codes

Faults latch. `FIRST_FAULT` (IR2) holds the first fault that latched since the
last reset (first-out), and `FAULT_BITS` (IR3) holds every latched fault.
Reset (PB_RESET in Aborted) clears all latches, but only once every fault's
condition is physically gone. If a condition is still present, reset is
refused and the line stays Aborted. For a latched jam the condition is its
own photo-eye being blocked; boxes that stopped on other photo-eyes when the
line aborted do not block reset. Robot faults are reset by the robot itself:
the PLC pulses `Rn_RESET` during Resetting, and if the robot still reports a
fault when Resetting ends (box still lying in the cell), the line goes back to
Aborted with 600/601.

Interlocks that are not faults: Start is refused while either cell gate is
open, and a robot gets no pick request while its gate is open, its cart is
missing or full.

| Code | Bit (IR3) | Name | Class | Detected when | Operator fix |
|---|---|---|---|---|---|
| 100 | 0 | ESTOP | Abort | `ESTOP_OK` = 0 in any state | Release the e-stop, press Reset |
| 110 | 1 | COMMS_LOSS | Abort | `PLANT_HEARTBEAT` unchanged for 1.0 s | Restore the plant connection, press Reset |
| 200 | 2 | JAM_INFEED | Abort | `PE_INFEED` blocked 3.0 s while infeed runs | Remove the stuck box, press Reset |
| 201 | 3 | JAM_SCANNER | Abort | `PE_SCANNER` blocked 3.0 s while sorter runs | Remove the stuck box, press Reset |
| 202 | 4 | JAM_DIVERTER | Abort | `PE_DIVERTER` blocked 3.0 s while sorter runs | Remove the stuck box, press Reset |
| 300 | 5 | LANE1_FULL | Hold | `LANE1_FULL` blocked 2.0 s in Execute | Empty lane 1, press Start |
| 301 | 6 | LANE2_FULL | Hold | `LANE2_FULL` blocked 2.0 s in Execute | Empty lane 2, press Start |
| 400 | 7 | OL_INFEED | Abort | `OL_INFEED` = 1 | Reset the overload relay, press Reset |
| 401 | 8 | OL_SORTER | Abort | `OL_SORTER` = 1 | Reset the overload relay, press Reset |
| 500 | 9 | DIVERTER_FB | Abort | `DIVERTER_EXTENDED` not seen 0.5 s after extend command | Free the pusher, press Reset |
| 600 | 10 | ROBOT1_FAULT | Abort | `R1_FAULT` = 1 (robot controller fault, e.g. lost vacuum and dropped box) | Open cell 1 gate, remove the dropped box, close gate, press Reset |
| 601 | 11 | ROBOT2_FAULT | Abort | `R2_FAULT` = 1 | Same for cell 2 |
| 610 | 12 | CART1_SWAP_TIMEOUT | Hold | No empty cart at cell 1 60 s after `CART1_SWAP_REQ` | Restore the AMR fleet / bring a cart; clears when the cart arrives, press Start |
| 611 | 13 | CART2_SWAP_TIMEOUT | Hold | Same for cell 2 | Same for cell 2 |
| 620 | 14 | CELL1_GATE_OPEN | Abort | `CELL1_GATE_CLOSED` = 0 while Starting, Execute or Held | Close the gate, press Reset |
| 621 | 15 | CELL2_GATE_OPEN | Abort | `CELL2_GATE_CLOSED` = 0 while Starting, Execute or Held | Close the gate, press Reset |

## Classes

- **Abort**: all motors and the pusher stop at once, red lamp, state ABORTED (9).
  JAM faults also increment `JAM_COUNT`.
- **Hold**: infeed and sorter stop, lane conveyors and robots keep running so
  the lanes drain onto the carts; amber lamp, state HELD (11). Hold faults
  (lane full, cart swap timeout) clear themselves when the condition clears;
  Start resumes Execute. They only appear in `FAULT_BITS` while the condition
  is active, and become `FIRST_FAULT` only if no other fault is latched.

## Notes

- At power-up the input image is all zeros, so `ESTOP_OK` reads 0 and the PLC
  latches fault 100 straight away, then 110 after 1 s if no plant heartbeat
  arrives. The PLC sits in ABORTED until a plant is connected and Reset is
  pressed. That is intentional: the line must never start without a live,
  healthy plant.
- The plant side also watches `PLC_HEARTBEAT`. If it stops changing for
  1.0 s, Godot treats every output as off, the way a drive drops out when its
  fieldbus connection is lost. That is plant behaviour, not control logic.
