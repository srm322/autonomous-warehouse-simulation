## Headless test of modbus_client.gd against a running Modbus server (mock_plc).
##   godot --headless --path godot --script res://tests/test_modbus_client.gd -- --port=5020
## Exit code 0 = all checks passed.
extends SceneTree

const ModbusClient := preload("res://scripts/modbus_client.gd")
const IoMap := preload("res://scripts/io_map.gd")

var client
var steps: Array[Callable] = []
var waiting := false
var failures := 0
var deadline := 0.0


func _initialize() -> void:
	var port := 5020
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--port="):
			port = int(a.get_slice("=", 1))
	client = ModbusClient.new("127.0.0.1", port, 1)
	steps = [
		_step_write_read_holding,
		_step_single_register,
		_step_read_input,
		_step_illegal_address,
		_step_coils_rejected,
	]
	deadline = Time.get_ticks_msec() / 1000.0 + 10.0


func _process(_dt: float) -> bool:
	client.poll()
	if Time.get_ticks_msec() / 1000.0 > deadline:
		_check(false, "timed out (last error: %s)" % client.last_error)
		return _finish()
	if not client.is_online() or waiting:
		return false
	if steps.is_empty():
		return _finish()
	waiting = true
	steps.pop_front().call()
	return false


func _finish() -> bool:
	print("RESULT: %s (%d failure(s))" % ["PASS" if failures == 0 else "FAIL", failures])
	quit(0 if failures == 0 else 1)
	return true


func _check(cond: bool, msg: String) -> void:
	print(("  ok   " if cond else "  FAIL ") + msg)
	if not cond:
		failures += 1


func _done() -> void:
	waiting = false


func _step_write_read_holding() -> void:
	client.write_multiple_registers(0, [11, 22, 33, 44, 55], func(ok, _v, err):
		_check(ok, "FC16 write HR0-4 " + err))
	client.read_holding_registers(0, 5, func(ok, v, err):
		_check(ok and v == [11, 22, 33, 44, 55], "FC3 read back HR0-4 = %s %s" % [v, err])
		_done())


func _step_single_register() -> void:
	client.write_single_register(4, 0xBEEF, func(ok, _v, err):
		_check(ok, "FC6 write HR4 " + err))
	client.read_holding_registers(4, 1, func(ok, v, err):
		_check(ok and v == [0xBEEF], "FC3 read HR4 = %s %s" % [v, err])
		_done())


func _step_read_input() -> void:
	client.read_input_registers(0, IoMap.IR_COUNT, func(ok, v, err):
		_check(ok and v.size() == IoMap.IR_COUNT, "FC4 read all %d input registers (%d values) %s" % [IoMap.IR_COUNT, v.size(), err])
		_check(ok and v[1] in [2, 3, 6, 9, 11, 15], "IR1 is a PackML state: %s" % (v[1] if ok else "-"))
		_done())


func _step_illegal_address() -> void:
	client.read_input_registers(IoMap.IR_COUNT, 1, func(ok, _v, err):
		_check(not ok and err.contains("exception 2"), "FC4 past the last IR -> illegal data address (%s)" % err)
		_done())


func _step_coils_rejected() -> void:
	# The map uses no coils, so FC1/FC5/FC15 must be rejected by the server,
	# which proves the client frames them correctly and handles exceptions.
	client.read_coils(0, 8, func(ok, _v, err):
		_check(not ok and err.contains("exception"), "FC1 read coils rejected (%s)" % err))
	client.write_single_coil(0, true, func(ok, _v, err):
		_check(not ok and err.contains("exception"), "FC5 write coil rejected (%s)" % err))
	client.write_multiple_coils(0, [true, false, true], func(ok, _v, err):
		_check(not ok and err.contains("exception"), "FC15 write coils rejected (%s)" % err)
		_check(client.is_online(), "connection survives exceptions")
		_done())
