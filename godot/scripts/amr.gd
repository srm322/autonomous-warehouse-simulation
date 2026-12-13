## AMR drive unit: drives under a cart, lifts it, carries it along a route.
##
## AMRs and their fleet manager are vendor systems. The PLC only raises
## CARTnX_SWAP_REQ and watches CARTnX_PRESENT (and is told FLEET_DEGRADED);
## job queues, routing and dock hauling are the fleet's job, not line logic.
##
## Work is a queue of tasks: move (path), lift (cart), lower, wait (seconds),
## wait_until (Callable -> bool), call (Callable). Tasks may append more tasks.
extends Node3D

const Look := preload("res://scripts/look.gd")

const SPEED := 2.2        # m/s
const TURN_SPEED := 3.5   # rad/s
const LIFT_TIME := 0.6    # s
const LIFT_HEIGHT := 0.06

var paused := false
var speed_scale := 1.0         # < 1 while a failed unit limps to maintenance
var faulted := false
var driving := false           # moved this frame (battery drain)
var tasks: Array[Dictionary] = []
var cargo: Node3D = null       # cart node being carried
var _cargo_yaw := 0.0
var _lift := 0.0
var _plate: MeshInstance3D
var _led: MeshInstance3D
var _mats: Dictionary
var label := ""


## body_key: material for the body ("amr" orange = cell AMR, "amr_dock" = dock robot).
func setup(mats: Dictionary, name_text: String, body_key := "amr") -> void:
	_mats = mats
	label = name_text
	Look.box(self, Vector3(0.82, 0.08, 0.82), Vector3(0, 0.06, 0), mats.amr_dark)
	Look.box(self, Vector3(0.78, 0.2, 0.78), Vector3(0, 0.2, 0), mats[body_key])
	Look.box(self, Vector3(0.5, 0.012, 0.06), Vector3(0, 0.305, 0.3), mats.amr_dark)
	_plate = Look.cyl(self, 0.3, 0.04, Vector3(0, 0.32, 0), mats.amr_dark, Vector3.ZERO, 28)
	_led = Look.box(self, Vector3(0.8, 0.03, 0.02), Vector3(0, 0.13, 0.405), mats.blue)
	for x in [-0.3, 0.3]:
		Look.cyl(self, 0.06, 0.04, Vector3(x, 0.06, 0.0), mats.rubber, Vector3(0, 0, PI / 2.0))


func idle() -> bool:
	return tasks.is_empty()


func status_text() -> String:
	if paused:
		return "PAUSED"
	if tasks.is_empty():
		return "parked"
	return str(tasks[0].get("note", tasks[0].type))


func move(path: Array, note := "") -> void:
	tasks.append({"type": "move", "path": path, "i": 0, "note": note})


func lift(cart: Node3D, done := Callable(), note := "lifting cart") -> void:
	tasks.append({"type": "lift", "cart": cart, "done": done, "note": note})


func lower(done := Callable(), note := "lowering cart") -> void:
	tasks.append({"type": "lower", "done": done, "note": note})


## Drive a route chosen one waypoint at a time: next_wp() returns the next point (Vector3), null to
## wait where it is (the way ahead is reserved by another unit), or true when the route is done.
func follow(next_wp: Callable, note := "") -> void:
	tasks.append({"type": "follow", "next": next_wp, "wp": null, "note": note})


func wait(seconds: float, note := "waiting") -> void:
	tasks.append({"type": "wait", "t": seconds, "note": note})


func wait_until(cond: Callable, note := "waiting") -> void:
	tasks.append({"type": "wait_until", "cond": cond, "note": note})


func call_fn(fn: Callable, note := "") -> void:
	tasks.append({"type": "call", "fn": fn, "note": note})


## Take a cart already raised (used out of sight in the yard, where carts are loaded onto supply robots).
func attach(cart: Node3D) -> void:
	cargo = cart
	_cargo_yaw = 0.0  # carts always keep the same heading; robots stack by the cart's axes
	if cart.get_parent() != self:
		if cart.get_parent() != null:
			cart.reparent(self, false)
		else:
			add_child(cart)
	_lift = 1.0
	_sync_cargo()


func step(dt: float) -> void:
	if faulted:
		_led.material_override = _mats.red if fmod(Time.get_ticks_msec() / 1000.0, 0.5) < 0.25 else _mats.amber
	else:
		_led.material_override = _mats.red if paused else (_mats.blue if tasks.is_empty() else _mats.green)
	driving = false
	if paused or tasks.is_empty():
		return
	var t: Dictionary = tasks[0]
	match t.type:
		"move":
			var path: Array = t.path
			if _drive(path[t.i], dt):
				t.i += 1
				if t.i >= path.size():
					tasks.pop_front()
		"follow":
			if t.wp == null:
				var nxt = (t.next as Callable).call()
				if nxt is bool:
					tasks.pop_front()
				elif nxt is Vector3:
					t.wp = nxt
			if t.wp != null and _drive(t.wp, dt):
				t.wp = null
		"lift":
			if _lift == 0.0 and cargo == null:
				cargo = t.cart
				_cargo_yaw = cargo.global_rotation.y
				cargo.reparent(self, true)
			_lift = minf(1.0, _lift + dt / LIFT_TIME)
			if _lift >= 1.0:
				tasks.pop_front()
				var done: Callable = t.done
				if done.is_valid():
					done.call()
		"lower":
			_lift = maxf(0.0, _lift - dt / LIFT_TIME)
			if _lift <= 0.0:
				var c := cargo
				cargo = null
				if c != null:
					c.reparent(get_parent(), true)
				tasks.pop_front()
				var done: Callable = t.done
				if done.is_valid():
					done.call(c)
		"wait":
			t.t -= dt
			if t.t <= 0.0:
				tasks.pop_front()
		"wait_until":
			var cond: Callable = t.cond
			if cond.call():
				tasks.pop_front()
		"call":
			tasks.pop_front()
			var fn: Callable = t.fn
			fn.call()
	_plate.position.y = 0.32 + _lift * LIFT_HEIGHT
	_sync_cargo()


## One step towards target: turn on the spot first, then drive straight. True once there.
func _drive(target: Vector3, dt: float) -> bool:
	var to := Vector3(target.x - position.x, 0, target.z - position.z)
	var dist := to.length()
	if dist < 0.005:
		return true
	driving = true
	var want := atan2(to.x, to.z)
	var diff := wrapf(want - rotation.y, -PI, PI)
	var max_turn := TURN_SPEED * speed_scale * dt
	if absf(diff) > 0.02:
		rotation.y += clampf(diff, -max_turn, max_turn)
	else:
		rotation.y = want
		position += to / dist * minf(SPEED * speed_scale * dt, dist)
	return false


func _sync_cargo() -> void:
	if cargo != null:
		# the drive unit turns under the cart; the cart keeps its heading
		cargo.global_position = Vector3(global_position.x, _lift * LIFT_HEIGHT, global_position.z)
		cargo.global_rotation = Vector3(0, _cargo_yaw, 0)
