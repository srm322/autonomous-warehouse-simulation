## Palletizing robot: 3D arm model + a simulated robot controller.
##
## On a real line the arm's motion program runs in the robot vendor's controller,
## not in the PLC. This script plays that controller. It only moves when the PLC
## sets ENABLE and only starts a cycle on PICK_REQ; it reports READY / BUSY /
## DONE / FAULT back (see docs/io_map.md, "Robot cells and AMR carts").
extends Node3D

const Look := preload("res://scripts/look.gd")

enum State { IDLE, CYCLE, DONE_WAIT, FAULT }

const SHOULDER_H := 1.0
const SHOULDER_OFF := 0.15
const L1 := 1.3
const L2 := 1.2
const TOOL_LEN := 0.32
const DONE_MIN := 0.15
const SAFE_Y := 1.85
const TRAVEL_MARGIN := 0.12  # clearance under the carried box at travel height

var cell_id := 1
var state := State.IDLE
var enable := false
var place_b := false        # PLC: place this cycle's box on cart station B (latched at cycle start)
var pick_req := false
var reset_cmd := false
var gate_closed := true
var vacuum_fail_armed := false

## Supplied by the plant: Callables so the robot does not know plant internals.
var take_box: Callable      # () -> Variant: box object at the pick position, removed from the lane, or null
var box_node_of: Callable   # (box) -> Node3D
var place_slot: Callable    # (station, index) -> Transform3D at the top of the target stack, or null if no cart/full
var on_gripped: Callable    # (box) -> void: vacuum on, box now belongs to the robot
var on_placed: Callable     # (box, station, index) -> void
var on_dropped: Callable    # (box, floor_position) -> void
var cart_count: Callable    # (station) -> int
var clear_height: Callable  # () -> float: top of the tallest thing the carried box must pass over

var tool := Vector3.ZERO    # tool tip, world space
var _segments: Array = []   # [{to, time, action}]
var _seg_from := Vector3.ZERO
var _seg_t := 0.0
var _held = null
var _held_yaw_off := 0.0
var _place_index := 0
var _station := 0
var _done_since := 0.0
var _clock := 0.0
var _home := Vector3.ZERO
var _pick_point := Vector3.ZERO

var _turret: Node3D
var _upper: MeshInstance3D
var _fore: MeshInstance3D
var _wrist: MeshInstance3D
var _tool_mesh: MeshInstance3D
var _pad: MeshInstance3D
var _joints: Array[MeshInstance3D] = []
var _status_led: MeshInstance3D
var _mats: Dictionary


func setup(mats: Dictionary, id: int, home_dir: Vector3) -> void:
	_mats = mats
	cell_id = id
	Look.cyl(self, 0.36, 0.08, Vector3(0, 0.04, 0), mats.steel_dark)
	Look.cyl(self, 0.30, 0.5, Vector3(0, 0.3, 0), mats.robot_dark)
	_turret = Node3D.new()
	_turret.position = Vector3(0, 0.55, 0)
	add_child(_turret)
	Look.cyl(_turret, 0.30, 0.22, Vector3(0, 0.11, 0), mats.robot)
	Look.box(_turret, Vector3(0.36, 0.34, 0.42), Vector3(0.05, 0.36, 0), mats.robot)
	_upper = Look.link(self, Vector3.ZERO, Vector3.UP, Vector2(0.2, 0.2), mats.robot)
	_fore = Look.link(self, Vector3.ZERO, Vector3.UP, Vector2(0.15, 0.15), mats.robot)
	_wrist = Look.link(self, Vector3.ZERO, Vector3.UP, Vector2(0.11, 0.11), mats.robot_dark)
	_tool_mesh = Look.link(self, Vector3.ZERO, Vector3.UP, Vector2(0.06, 0.06), mats.steel)
	_pad = Look.box(self, Vector3(0.3, 0.04, 0.24), Vector3.ZERO, mats.rubber)
	for r in [0.15, 0.12, 0.08]:
		var j := Look.cyl(self, r, 0.26, Vector3.ZERO, mats.robot_dark)
		_joints.append(j)
	_status_led = Look.box(_turret, Vector3(0.03, 0.06, 0.12), Vector3(0.235, 0.36, 0), mats.lamp_off)
	_home = global_position + home_dir.normalized() * 0.95 + Vector3(0, SAFE_Y, 0)
	tool = _home
	_solve()


# ----------------------------------------------------------- I/O to PLC

func ready_bit() -> bool:
	return state == State.IDLE and gate_closed


func busy_bit() -> bool:
	return state == State.CYCLE


func done_bit() -> bool:
	return state == State.DONE_WAIT


func fault_bit() -> bool:
	return state == State.FAULT


func status_text() -> String:
	var s: String = ["IDLE", "CYCLE", "DONE", "FAULT"][state]
	if state == State.CYCLE and not (enable and gate_closed):
		s += " (halted)"
	return s


# ------------------------------------------------------------ controller

func step(dt: float, has_dropped_box: bool) -> void:
	_clock += dt
	match state:
		State.IDLE:
			if enable and gate_closed and pick_req:
				_start_cycle()
		State.CYCLE:
			if enable and gate_closed:  # protective stop otherwise: hold position
				_advance(dt)
		State.DONE_WAIT:
			if not pick_req and _clock - _done_since >= DONE_MIN:
				state = State.IDLE
		State.FAULT:
			if reset_cmd and not has_dropped_box:
				state = State.IDLE  # resumes from where it stopped on the next cycle
	_update_led()
	_solve()


## Controller fault with no box in the gripper (servo / encoder fault). Only between cycles.
func breakdown() -> bool:
	if state != State.IDLE:
		return false
	state = State.FAULT
	_update_led()
	return true


func _start_cycle() -> void:
	_station = 1 if place_b else 0
	var slot = place_slot.call(_station, cart_count.call(_station))
	if slot == null:
		return
	var box = take_box.call()
	if box == null:
		return
	_held = box
	var node: Node3D = box_node_of.call(box)
	var box_h: float = box.height
	_pick_point = node.global_position + Vector3(0, box_h / 2.0, 0)
	_place_index = cart_count.call(_station)
	var place_tf: Transform3D = slot  # origin = top of the stack where the box goes
	var place_top := place_tf.origin + Vector3(0, box_h, 0)
	# box is gripped where it sits; it stays on the lane until the gripper closes
	_held = null
	_pending_box = box
	_pending_target_yaw = place_tf.basis.get_euler().y
	# Vertical approach and lift-off; the swing happens only at a travel height
	# that keeps the carried box above every queued box and every cart stack.
	var travel := maxf(maxf(_pick_point.y, place_top.y) + 0.3, float(clear_height.call()) + box_h + TRAVEL_MARGIN)
	var above_pick := Vector3(_pick_point.x, travel, _pick_point.z)
	var above_place := Vector3(place_top.x, travel, place_top.z)
	_segments = [
		{"to": above_pick, "time": 0.45},
		{"to": _pick_point, "time": 0.3},
		{"to": _pick_point, "time": 0.15, "action": "grip"},
		{"to": above_pick, "time": 0.3},
		{"to": above_place, "time": 0.7, "action": "carry"},
		{"to": place_top, "time": 0.3},
		{"to": place_top, "time": 0.15, "action": "release"},
		{"to": above_place, "time": 0.25},
		{"to": _home, "time": 0.45},
	]
	_seg_from = tool
	_seg_t = 0.0
	state = State.CYCLE


var _pending_box = null
var _pending_target_yaw := 0.0


func _advance(dt: float) -> void:
	if _segments.is_empty():
		state = State.DONE_WAIT
		_done_since = _clock
		return
	var seg: Dictionary = _segments[0]
	_seg_t += dt
	var k := clampf(_seg_t / float(seg["time"]), 0.0, 1.0)
	tool = _interp(_seg_from, seg["to"], smoothstep(0.0, 1.0, k))
	var action: String = seg.get("action", "")
	if action == "carry" and _held != null:
		if vacuum_fail_armed and k > 0.4:
			vacuum_fail_armed = false
			var dropped = _held
			_held = null
			on_dropped.call(dropped, Vector3(tool.x, 0.0, tool.z))
			_segments.clear()
			state = State.FAULT
			return
	if _held != null:
		var node: Node3D = box_node_of.call(_held)
		var box_h: float = _held.height
		node.global_position = tool - Vector3(0, box_h / 2.0, 0)
		# Godot's rotation.y turns +X toward -Z, the opposite sense of _yaw_of(),
		# so the box heading that follows the arm is -_yaw_of(tool) + offset.
		var yaw_target := _pending_target_yaw + _yaw_of(tool)
		var off := lerp_angle(_held_yaw_off, yaw_target, clampf(_seg_progress_to_place(), 0.0, 1.0))
		node.global_rotation = Vector3(0, -_yaw_of(tool) + off, 0)
	if k >= 1.0:
		match action:
			"grip":
				_held = _pending_box
				_pending_box = null
				var node: Node3D = box_node_of.call(_held)
				_held_yaw_off = node.global_rotation.y + _yaw_of(tool)
				on_gripped.call(_held)
			"release":
				if _held != null:
					on_placed.call(_held, _station, _place_index)
				_held = null
		_segments.pop_front()
		_seg_from = tool
		_seg_t = 0.0


## 0 until the carry segment starts, then ramps to 1 at the place point.
func _seg_progress_to_place() -> float:
	if _segments.is_empty():
		return 1.0
	var remaining := _segments.size()
	if remaining > 5:
		return 0.0
	if remaining == 5:
		return clampf(_seg_t / float(_segments[0]["time"]), 0.0, 1.0)
	return 1.0


## Interpolate in cylindrical coordinates around the base so the arm swings, not slides.
func _interp(a: Vector3, b: Vector3, k: float) -> Vector3:
	var o := global_position
	var ya := _yaw_of(a)
	var yb := _yaw_of(b)
	var ra := Vector2(a.x - o.x, a.z - o.z).length()
	var rb := Vector2(b.x - o.x, b.z - o.z).length()
	var yaw := lerp_angle(ya, yb, k)
	var r := lerpf(ra, rb, k)
	var y := lerpf(a.y, b.y, k)
	return Vector3(o.x + cos(yaw) * r, y, o.z + sin(yaw) * r)


func _yaw_of(p: Vector3) -> float:
	return atan2(p.z - global_position.z, p.x - global_position.x)


# ---------------------------------------------------------------- IK + draw

func _solve() -> void:
	var o := global_position
	var yaw := _yaw_of(tool)
	var radial := Vector3(cos(yaw), 0, sin(yaw))
	var wrist := tool + Vector3(0, TOOL_LEN, 0)
	var shoulder := o + Vector3(0, SHOULDER_H, 0) + radial * SHOULDER_OFF
	var r := Vector2(wrist.x - shoulder.x, wrist.z - shoulder.z).length()
	var h := wrist.y - shoulder.y
	var d := clampf(sqrt(r * r + h * h), 0.25, L1 + L2 - 0.001)
	var a := atan2(h, r)
	var b := acos(clampf((L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d), -1.0, 1.0))
	var th := a + b  # elbow up
	var elbow := shoulder + radial * (L1 * cos(th)) + Vector3.UP * (L1 * sin(th))
	var w := elbow + (wrist - elbow).normalized() * L2
	var tip := w - Vector3(0, TOOL_LEN, 0)
	_turret.rotation.y = -yaw
	var lo := to_local(shoulder)
	Look.place_link(_upper, lo, to_local(elbow))
	Look.place_link(_fore, to_local(elbow), to_local(w))
	Look.place_link(_wrist, to_local(w), to_local(w - Vector3(0, 0.14, 0)))
	Look.place_link(_tool_mesh, to_local(w - Vector3(0, 0.14, 0)), to_local(tip + Vector3(0, 0.02, 0)))
	_pad.position = to_local(tip)
	_pad.rotation = Vector3(0, -yaw, 0)
	# joint axes are horizontal, perpendicular to the arm plane
	var pts := [shoulder, elbow, w]
	for i in 3:
		_joints[i].position = to_local(pts[i])
		_joints[i].rotation = Vector3(PI / 2.0, -yaw, 0)


func _update_led() -> void:
	var m: Material = _mats.lamp_off
	match state:
		State.FAULT: m = _mats.red
		State.CYCLE: m = _mats.green if enable and gate_closed else _mats.amber
		State.DONE_WAIT: m = _mats.green
		State.IDLE: m = _mats.blue if enable else _mats.lamp_off
	_status_led.material_override = m
