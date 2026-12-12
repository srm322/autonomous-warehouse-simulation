# I/O map (single source of truth)

Every value exchanged between the Godot plant and the PLC (Codesys or `mock_plc`)
is listed here. `python/mock_plc/io_map.py` mirrors this file, and
`python/tests/test_io_map.py` parses these tables and fails if the two drift.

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
holding registers = 5, writable; input registers = 12. The `%IW`/`%QW` base
address is assigned by Codesys; record it in `plc/README.md` after the first
build. Below, `%IW+n` means "base input word + n".

## Plant → PLC: holding registers (client writes with FC16 every tick)

| Address | Name | Type | Direction | Codesys | Meaning |
|---|---|---|---|---|---|
| HR0 | PLANT_DI | WORD (bits) | Plant → PLC | %IW+0 | Discrete inputs, see bit table |
| HR1 | BOX_TYPE | UINT | Plant → PLC | %IW+1 | Type of box at the scanner: 0 = none/no-read, 1 = small/red, 2 = large/blue |
| HR2 | BOX_ID | UINT | Plant → PLC | %IW+2 | Sequence number of the box at the scanner (diagnostics only) |
| HR3 | PLANT_HEARTBEAT | UINT | Plant → PLC | %IW+3 | Incremented by the plant every tick, wraps at 65535 |
| HR4 | PLANT_SPARE | UINT | Plant → PLC | %IW+4 | Reserved, write 0 |

### HR0 PLANT_DI bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| HR0.0 | PE_INFEED | BOOL | Plant → PLC | Infeed photo-eye blocked |
| HR0.1 | PE_SCANNER | BOOL | Plant → PLC | Scanner photo-eye blocked |
| HR0.2 | PE_DIVERTER | BOOL | Plant → PLC | Diverter photo-eye blocked (box in front of pusher) |
| HR0.3 | PE_LANE1_ENTRY | BOOL | Plant → PLC | Lane 1 entry photo-eye blocked |
| HR0.4 | PE_LANE2_ENTRY | BOOL | Plant → PLC | Lane 2 entry photo-eye blocked |
| HR0.5 | LANE1_FULL | BOOL | Plant → PLC | Lane 1 full-lane photo-eye blocked |
| HR0.6 | LANE2_FULL | BOOL | Plant → PLC | Lane 2 full-lane photo-eye blocked |
| HR0.7 | ESTOP_OK | BOOL | Plant → PLC | E-stop circuit healthy. Fail-safe: 1 = OK, 0 = pressed or wire lost |
| HR0.8 | PB_START | BOOL | Plant → PLC | Start pushbutton pressed (also unholds from Held) |
| HR0.9 | PB_STOP | BOOL | Plant → PLC | Stop pushbutton pressed |
| HR0.10 | PB_RESET | BOOL | Plant → PLC | Fault reset pushbutton pressed |
| HR0.11 | OL_INFEED | BOOL | Plant → PLC | Infeed motor overload relay tripped |
| HR0.12 | OL_SORTER | BOOL | Plant → PLC | Sorter motor overload relay tripped |
| HR0.13 | DIVERTER_EXTENDED | BOOL | Plant → PLC | Pusher at full-extend limit switch |

## PLC → plant: input registers (client reads with FC4 every tick)

| Address | Name | Type | Direction | Codesys | Meaning |
|---|---|---|---|---|---|
| IR0 | PLC_DO | WORD (bits) | PLC → Plant | %QW+0 | Discrete outputs, see bit table |
| IR1 | PACKML_STATE | UINT | PLC → Plant | %QW+1 | PackML state number, see below |
| IR2 | FIRST_FAULT | UINT | PLC → Plant | %QW+2 | First-out fault code, 0 = none (see fault_codes.md) |
| IR3 | FAULT_BITS | WORD (bits) | PLC → Plant | %QW+3 | All latched faults, one bit each (see fault_codes.md) |
| IR4 | PLC_HEARTBEAT | UINT | PLC → Plant | %QW+4 | Incremented by the PLC every scan, wraps at 65535 |
| IR5 | LANE1_COUNT | UINT | PLC → Plant | %QW+5 | Boxes counted into lane 1 |
| IR6 | LANE2_COUNT | UINT | PLC → Plant | %QW+6 | Boxes counted into lane 2 |
| IR7 | JAM_COUNT | UINT | PLC → Plant | %QW+7 | Jam faults since power-up |
| IR8 | UPTIME_LO | UINT | PLC → Plant | %QW+8 | Seconds spent in Execute, low word |
| IR9 | UPTIME_HI | UINT | PLC → Plant | %QW+9 | Seconds spent in Execute, high word |
| IR10 | TRACKED_COUNT | UINT | PLC → Plant | %QW+10 | Boxes in the scanner→diverter tracking queue |
| IR11 | NOREAD_COUNT | UINT | PLC → Plant | %QW+11 | Boxes sent to lane 2 because type was 0 or untracked |

### IR0 PLC_DO bits

| Bit | Name | Type | Direction | Meaning |
|---|---|---|---|---|
| IR0.0 | M_INFEED | BOOL | PLC → Plant | Run infeed conveyor motor |
| IR0.1 | M_SORTER | BOOL | PLC → Plant | Run sorter conveyor motor |
| IR0.2 | M_LANE1 | BOOL | PLC → Plant | Run lane 1 accumulation conveyor |
| IR0.3 | M_LANE2 | BOOL | PLC → Plant | Run lane 2 accumulation conveyor |
| IR0.4 | DIVERTER_EXTEND | BOOL | PLC → Plant | Extend pusher (pushes box into lane 1) |
| IR0.5 | LAMP_GREEN | BOOL | PLC → Plant | Stack light green: Execute |
| IR0.6 | LAMP_AMBER | BOOL | PLC → Plant | Stack light amber: Stopped, Held, Resetting |
| IR0.7 | LAMP_RED | BOOL | PLC → Plant | Stack light red: Aborted (fault) |
| IR0.8 | HORN | BOOL | PLC → Plant | Start-up warning horn (Starting state) |

### PACKML_STATE values

PackML state numbers (ISA-TR88.00.02). Only these six are used.

| Value | State | Entered when |
|---|---|---|
| 2 | STOPPED | Power-up, Stop pressed, or Resetting finished |
| 3 | STARTING | Start pressed in Stopped with no faults; horn sounds for 2 s |
| 6 | EXECUTE | Starting finished, or Start pressed in Held with lanes clear |
| 9 | ABORTED | Any abort-class fault (see fault_codes.md) |
| 11 | HELD | A lane-full condition while in Execute |
| 15 | RESETTING | Reset pressed in Aborted with every fault condition cleared; lasts 1 s |

## Sorting rules

- The diverter is a pusher on the sorter belt. Extended pushes the box into
  lane 1; retracted lets it continue into lane 2.
- On the rising edge of `PE_SCANNER` the PLC pushes `BOX_TYPE` onto a FIFO
  (16 deep). On the rising edge of `PE_DIVERTER` it pops one entry.
- Type 1 → extend the pusher for 0.6 s. Type 2 → no push. Type 0 (no-read)
  or an empty FIFO → no push and `NOREAD_COUNT` + 1.
- The pusher must reach `DIVERTER_EXTENDED` within 0.5 s of the command or
  fault 500 is raised.
- Lane counts increment on the rising edge of `PE_LANE1_ENTRY` / `PE_LANE2_ENTRY`.

## Timing parameters

| Parameter | Value | Used for |
|---|---|---|
| PLC scan (mock) | 10 ms | Logic loop period |
| Plant tick (Godot) | 60 Hz physics | One FC16 write + one FC4 read per tick |
| START_WARN_TIME | 2.0 s | Horn duration in Starting |
| RESET_TIME | 1.0 s | Duration of Resetting |
| JAM_TIME | 3.0 s | Photo-eye blocked continuously while its belt runs |
| LANE_FULL_TIME | 2.0 s | Full-lane photo-eye blocked before the line holds |
| DIVERT_PULSE | 0.6 s | Pusher extend time |
| DIVERTER_FB_TIME | 0.5 s | Max time from extend command to extended feedback |
| COMMS_TIMEOUT | 1.0 s | Plant heartbeat unchanged → fault 110 |
