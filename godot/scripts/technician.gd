## Maintenance technician: walks in from the dark through a personnel door, works on a machine
## and walks back out. Work is a task queue: walk (path), work (seconds), call (Callable).
## AMRs stop while a person is close to them (their safety scanners), see plant.gd.
extends Node3D

const Look := preload("res://scripts/look.gd")

const SPEED := 1.3          # m/s walking
const TURN_SPEED := 6.0

var tasks: Array[Dictionary] = []
var carrying: Node3D = null   # a box being carried out
var _legs: Array[Node3D] = []
var _arms: Array[Node3D] = []
var _clock := 0.0
var _mats: Dictionary


func setup(mats: Dictionary) -> void:
	_mats = mats
	for x in [-0.1, 0.1]:
		var leg := Node3D.new()
		leg.position = Vector3(x, 0.85, 0)
		add_child(leg)
		Look.cyl(leg, 0.075, 0.85, Vector3(0, -0.425, 0), mats.black)
		_legs.append(leg)
	Look.box(self, Vector3(0.42, 0.6, 0.26), Vector3(0, 1.16, 0), mats.yellow)        # hi-vis vest
	Look.box(self, Vector3(0.44, 0.05, 0.27), Vector3(0, 1.05, 0), mats.steel)       # reflective band
	for x in [-0.27, 0.27]:
		var arm := Node3D.new()
		arm.position = Vector3(x, 1.42, 0)
		add_child(arm)
		Look.cyl(arm, 0.055, 0.6, Vector3(0, -0.3, 0), mats.yellow)
		_arms.append(arm)
	var head := MeshInstance3D.new()
	var sm := SphereMesh.new()
	sm.radius = 0.12
	sm.height = 0.24
	head.mesh = sm
	head.material_override = mats.cabinet
	head.position = Vector3(0, 1.62, 0)
	add_child(head)
	Look.cyl(self, 0.15, 0.08, Vector3(0, 1.73, 0), mats.line_white)  # hard hat


func walk(path: Array) -> void:
	tasks.append({"type": "walk", "path": path, "i": 0})


func work(seconds: float) -> void:
	tasks.append({"type": "work", "t": seconds})


func call_fn(fn: Callable) -> void:
	tasks.append({"type": "call", "fn": fn})


func idle() -> bool:
	return tasks.is_empty()


func is_walking() -> bool:
	return not tasks.is_empty() and tasks[0].type == "walk"


## Seconds of walking left in the queued walk tasks (for ETAs).
func walk_time_left() -> float:
	var d := 0.0
	var at := position
	for t in tasks:
		if t.type == "walk":
			for k in range(t.i, t.path.size()):
				d += at.distance_to(t.path[k])
				at = t.path[k]
	return d / SPEED


func pick_up(node: Node3D) -> void:
	carrying = node
	node.reparent(self, true)
	node.position = Vector3(0, 1.0, 0.38)
	node.rotation = Vector3.ZERO


func step(dt: float) -> void:
	_clock += dt
	var swing := 0.0
	if not tasks.is_empty():
		var t: Dictionary = tasks[0]
		match t.type:
			"walk":
				var target: Vector3 = t.path[t.i]
				var to := Vector3(target.x - position.x, 0, target.z - position.z)
				var dist := to.length()
				if dist < 0.01:
					t.i += 1
					if t.i >= t.path.size():
						tasks.pop_front()
				else:
					var want := atan2(to.x, to.z)
					rotation.y = lerp_angle(rotation.y, want, clampf(TURN_SPEED * dt, 0.0, 1.0))
					position += to / dist * minf(SPEED * dt, dist)
					swing = sin(_clock * 7.0) * 0.45
			"work":
				t.t -= dt
				if t.t <= 0.0:
					tasks.pop_front()
				for a in _arms:
					a.rotation.x = -1.1 + sin(_clock * 5.0) * 0.25  # hands at work
			"call":
				tasks.pop_front()
				(t.fn as Callable).call()
	for i in _legs.size():
		_legs[i].rotation.x = swing * (1.0 if i == 0 else -1.0)
	if tasks.is_empty() or tasks[0].type != "work":
		for i in _arms.size():
			_arms[i].rotation.x = (-0.9 if carrying != null else -swing * (1.0 if i == 0 else -1.0))
