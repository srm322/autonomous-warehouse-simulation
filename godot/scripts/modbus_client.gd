## Minimal non-blocking Modbus TCP client on StreamPeerTCP.
##
## No maintained Godot 4 Modbus addon exists, so this implements the subset the
## project needs: FC1, 3, 4, 5, 6, 15, 16. One request is in flight at a time
## (Codesys and pymodbus both answer in order); others wait in a short queue.
## Call poll() every frame. On timeout or socket error the connection is dropped,
## every pending callback gets ok=false, and it reconnects after reconnect_delay_s.
##
## Callbacks: func(ok: bool, values: Array, error: String)
##   values = registers (int) for FC3/FC4, bools for FC1, [] for writes.
extends RefCounted

signal connection_changed(connected: bool)

const FC_READ_COILS := 1
const FC_READ_HOLDING := 3
const FC_READ_INPUT := 4
const FC_WRITE_COIL := 5
const FC_WRITE_REGISTER := 6
const FC_WRITE_COILS := 15
const FC_WRITE_REGISTERS := 16

const EXCEPTION_TEXT := {
	1: "illegal function", 2: "illegal data address", 3: "illegal data value",
	4: "server device failure", 6: "server busy",
}

var host := "127.0.0.1"
var port := 502
var unit_id := 1
var timeout_s := 0.5
var connect_timeout_s := 2.0
var reconnect_delay_s := 1.0
var max_queue := 8

var last_error := ""
var stats := {"requests": 0, "responses": 0, "exceptions": 0, "timeouts": 0, "connects": 0}

var _tcp := StreamPeerTCP.new()
var _queue: Array[Dictionary] = []
var _inflight: Dictionary = {}
var _inflight_since := 0.0
var _rx := PackedByteArray()
var _tid := 0
var _online := false
var _next_connect_at := 0.0
var _connect_started := 0.0


func _init(p_host := "127.0.0.1", p_port := 502, p_unit := 1) -> void:
	host = p_host
	port = p_port
	unit_id = p_unit


func is_online() -> bool:
	return _online


func pending_count() -> int:
	return _queue.size() + (0 if _inflight.is_empty() else 1)


## Drop the connection on purpose (used to simulate a pulled cable).
func close(reason := "closed by plant") -> void:
	_drop(reason)
	_next_connect_at = INF


## Allow reconnecting after close().
func reopen() -> void:
	_next_connect_at = 0.0


# ---------------------------------------------------------------- public API

func read_coils(address: int, count: int, cb := Callable()) -> bool:
	return _enqueue(FC_READ_COILS, _hdr(FC_READ_COILS, address, count), cb, count)


func read_holding_registers(address: int, count: int, cb := Callable()) -> bool:
	return _enqueue(FC_READ_HOLDING, _hdr(FC_READ_HOLDING, address, count), cb, count)


func read_input_registers(address: int, count: int, cb := Callable()) -> bool:
	return _enqueue(FC_READ_INPUT, _hdr(FC_READ_INPUT, address, count), cb, count)


func write_single_coil(address: int, on: bool, cb := Callable()) -> bool:
	return _enqueue(FC_WRITE_COIL, _hdr(FC_WRITE_COIL, address, 0xFF00 if on else 0x0000), cb, 0)


func write_single_register(address: int, value: int, cb := Callable()) -> bool:
	return _enqueue(FC_WRITE_REGISTER, _hdr(FC_WRITE_REGISTER, address, value & 0xFFFF), cb, 0)


func write_multiple_coils(address: int, bits: Array, cb := Callable()) -> bool:
	var pdu := _hdr(FC_WRITE_COILS, address, bits.size())
	var nbytes := (bits.size() + 7) / 8
	pdu.append(nbytes)
	var packed := PackedByteArray()
	packed.resize(nbytes)
	packed.fill(0)
	for i in bits.size():
		if bits[i]:
			packed[i / 8] |= 1 << (i % 8)
	pdu.append_array(packed)
	return _enqueue(FC_WRITE_COILS, pdu, cb, 0)


func write_multiple_registers(address: int, values: Array, cb := Callable()) -> bool:
	var pdu := _hdr(FC_WRITE_REGISTERS, address, values.size())
	pdu.append(values.size() * 2)
	for v in values:
		_u16(pdu, int(v))
	return _enqueue(FC_WRITE_REGISTERS, pdu, cb, 0)


# ------------------------------------------------------------------ polling

func poll() -> void:
	var now := _now()
	_tcp.poll()
	match _tcp.get_status():
		StreamPeerTCP.STATUS_NONE:
			_set_online(false)
			if now >= _next_connect_at:
				_next_connect_at = now + reconnect_delay_s
				_connect_started = now
				var err := _tcp.connect_to_host(host, port)
				if err != OK:
					last_error = "connect_to_host: %s" % error_string(err)
		StreamPeerTCP.STATUS_CONNECTING:
			if now - _connect_started > connect_timeout_s:
				_drop("connect timeout to %s:%d" % [host, port])
		StreamPeerTCP.STATUS_ERROR:
			_drop("socket error / connection refused at %s:%d" % [host, port])
		StreamPeerTCP.STATUS_CONNECTED:
			if not _online:
				_tcp.set_no_delay(true)
				stats.connects += 1
				last_error = ""
				_set_online(true)
			_receive()
			if not _inflight.is_empty() and now - _inflight_since > timeout_s:
				stats.timeouts += 1
				_drop("response timeout (fc %d)" % _inflight.fc)
				return
			_send_next(now)


# ---------------------------------------------------------------- internals

func _now() -> float:
	return Time.get_ticks_msec() / 1000.0


func _set_online(value: bool) -> void:
	if value != _online:
		_online = value
		connection_changed.emit(value)


func _hdr(fc: int, a: int, b: int) -> PackedByteArray:
	var pdu := PackedByteArray([fc])
	_u16(pdu, a)
	_u16(pdu, b)
	return pdu


func _u16(buf: PackedByteArray, v: int) -> void:
	buf.append((v >> 8) & 0xFF)
	buf.append(v & 0xFF)


func _enqueue(fc: int, pdu: PackedByteArray, cb: Callable, count: int) -> bool:
	if not _online or _queue.size() >= max_queue:
		return false
	_queue.append({"fc": fc, "pdu": pdu, "cb": cb, "count": count})
	return true


func _send_next(now: float) -> void:
	if not _inflight.is_empty() or _queue.is_empty():
		return
	var req: Dictionary = _queue.pop_front()
	_tid = (_tid + 1) & 0xFFFF
	req.tid = _tid
	var pdu: PackedByteArray = req.pdu
	var frame := PackedByteArray()
	_u16(frame, _tid)
	_u16(frame, 0)  # protocol id
	_u16(frame, pdu.size() + 1)  # unit id + pdu
	frame.append(unit_id)
	frame.append_array(pdu)
	var err := _tcp.put_data(frame)
	if err != OK:
		_finish(req, false, [], "send failed: %s" % error_string(err))
		_drop("send failed")
		return
	stats.requests += 1
	_inflight = req
	_inflight_since = now


func _receive() -> void:
	var avail := _tcp.get_available_bytes()
	if avail > 0:
		var res: Array = _tcp.get_partial_data(avail)
		if res[0] == OK:
			_rx.append_array(res[1])
	while _rx.size() >= 7:
		var length := (_rx[4] << 8) | _rx[5]
		var total := 6 + length
		if _rx.size() < total:
			return
		var frame := _rx.slice(0, total)
		_rx = _rx.slice(total)
		_handle(frame)


func _handle(frame: PackedByteArray) -> void:
	var tid := (frame[0] << 8) | frame[1]
	if _inflight.is_empty() or tid != _inflight.tid:
		return  # stale answer to a request we already gave up on
	var req := _inflight
	_inflight = {}
	stats.responses += 1
	var pdu := frame.slice(7)
	if pdu.is_empty():
		_finish(req, false, [], "empty response")
		return
	var fc: int = pdu[0]
	if fc & 0x80:
		stats.exceptions += 1
		var code: int = pdu[1] if pdu.size() > 1 else 0
		_finish(req, false, [], "exception %d (%s)" % [code, EXCEPTION_TEXT.get(code, "?")])
		return
	if fc != req.fc:
		_finish(req, false, [], "function code mismatch %d != %d" % [fc, req.fc])
		return
	match fc:
		FC_READ_HOLDING, FC_READ_INPUT:
			var nbytes: int = pdu[1]
			if pdu.size() < 2 + nbytes or nbytes != req.count * 2:
				_finish(req, false, [], "short register response")
				return
			var regs: Array[int] = []
			for i in req.count:
				regs.append((pdu[2 + 2 * i] << 8) | pdu[3 + 2 * i])
			_finish(req, true, regs, "")
		FC_READ_COILS:
			var nbytes: int = pdu[1]
			if pdu.size() < 2 + nbytes or nbytes * 8 < req.count:
				_finish(req, false, [], "short coil response")
				return
			var bits: Array[bool] = []
			for i in req.count:
				bits.append((pdu[2 + i / 8] >> (i % 8)) & 1 == 1)
			_finish(req, true, bits, "")
		_:
			_finish(req, true, [], "")


func _finish(req: Dictionary, ok: bool, values: Array, err: String) -> void:
	if not ok:
		last_error = err
	var cb: Callable = req.cb
	if cb.is_valid():
		cb.call(ok, values, err)


func _drop(reason: String) -> void:
	last_error = reason
	_tcp.disconnect_from_host()
	_rx.clear()
	var pending: Array[Dictionary] = []
	if not _inflight.is_empty():
		pending.append(_inflight)
	pending.append_array(_queue)
	_inflight = {}
	_queue.clear()
	for req in pending:
		_finish(req, false, [], reason)
	last_error = reason
	_next_connect_at = _now() + reconnect_delay_s
	_set_online(false)
