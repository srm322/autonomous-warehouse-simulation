## AMR drive unit: drives under a cart, lifts it, carries it along a route.
##
## The AMR and its fleet manager are vendor systems. The PLC only raises
## CARTn_SWAP_REQ and watches CARTn_PRESENT; the routing here is the fleet
## manager's job, not line control logic.
extends Node3D

const Look := preload("res://scripts/look.gd")

const SPEED := 2.2        # m/s
const TURN_SPEED := 3.5   # rad/s
const LIFT_TIME := 0.6    # s
const LIFT_HEIGHT := 0.06

var paused := false
var tasks: Array[Dictionary] = []
var cargo: Node3D = null       # cart node being carried
var _cargo_yaw := 0.0
var _lift := 0.0
var _wait := 0.0
var _plate: MeshInstance3D
var _led: MeshInstance3D
var _mats: Dictionary
var label := ""


func setup(mats: Dictionary, name_text: String) -> void:
	_mats = mats
	label = name_text
	Look.box(self, Vector3(0.82, 0.08, 0.82), Vector3(0, 0.06, 0), mats.amr_dark)    # skirt
	Look.box(self, Vector3(0.78, 0.2, 0.78), Vector3(0, 0.2, 0), mats.amr)           # body
	Look.box(self, Vector3(0.5, 0.012, 0.06), Vector3(0, 0.305, 0.3), mats.amr_dark)  # front marker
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


func lift(cart: Node3D, done := Callable()) -> void:
	tasks.append({"type": "lift", "cart": cart, "done": done, "note": "lifting cart"})


func lower(done := Callable()) -> void:
	tasks.append({"type": "lower", "done": done, "note": "lowering cart"})


func wait(seconds: float, note := "waiting") -> void:
	tasks.append({"type": "wait", "t": seconds, "note": note})


func step(dt: float) -> void:
	_led.material_override = _mats.red if paused else (_mats.blue if tasks.is_empty() else _mats.green)
	if paused or tasks.is_empty():
		return
	var t: Dictionary = tasks[0]
	match t.type:
		"move":
			var path: Array = t.path
			var target: Vector3 = path[t.i]
			var to := Vector3(target.x - position.x, 0, target.z - position.z)
			var dist := to.length()
			if dist < 0.005:
				t.i += 1
				if t.i >= path.size():
					tasks.pop_front()
			else:
				var want := atan2(to.x, to.z)
				var diff := wrapf(want - rotation.y, -PI, PI)
				var max_turn := TURN_SPEED * dt
				if absf(diff) > 0.02:
					rotation.y += clampf(diff, -max_turn, max_turn)
				else:
					rotation.y = want
					var d := minf(SPEED * dt, dist)
					position += to / dist * d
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
	_plate.position.y = 0.32 + _lift * LIFT_HEIGHT
	if cargo != null:
		# the drive unit turns under the cart; the cart keeps its heading
		cargo.global_position = Vector3(global_position.x, _lift * LIFT_HEIGHT, global_position.z)
		cargo.global_rotation = Vector3(0, _cargo_yaw, 0)
