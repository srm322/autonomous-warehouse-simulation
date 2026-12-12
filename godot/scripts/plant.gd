## Plant simulation: building, conveyors, boxes, sensors, robot cells, AMRs, docks.
##
## No line control logic lives here. Each physics tick the plant
##   1. moves boxes on whichever belts the PLC is running,
##   2. steps the robot controllers and the AMR fleet (vendor systems, see
##      docs/io_map.md "Robot cells and AMR carts"),
##   3. writes sensor and cell status words to the PLC (FC16 HR0-5) and reads
##      its outputs back (FC4 IR0-15).
extends Node3D

const IoMap := preload("res://scripts/io_map.gd")
const ModbusClient := preload("res://scripts/modbus_client.gd")
const Look := preload("res://scripts/look.gd")
const RobotArm := preload("res://scripts/robot_arm.gd")
const Amr := preload("res://scripts/amr.gd")
const DI := IoMap.DI
const DO := IoMap.DO
const IR := IoMap.IR
const HR := IoMap.HR
const CellDI := IoMap.CellDI
const CellDO := IoMap.CellDO

# ----------------------------------------------------------------- tuning
const BELT_SPEED := 1.2          # m/s
const BELT_TOP := 0.85
const BOX_GAP := 0.03
const LANE_GAP := 0.15           # zero-pressure accumulation: boxes queue with a gap, no line pressure
const PICK_CLEARANCE := 0.6      # picked box must be this far above the belt before the next one may enter
const SPAWN_INTERVAL := 1.8
const MAX_BOXES := 70
const PUSHER_X := 3.5
const PUSHER_STROKE_TIME := 0.25
const BUTTON_HOLD := 0.25
const PLC_WATCHDOG := 1.0
const RANDOM_FAULT_MTBF := 150.0
const CART_DECK_TOP := 0.48
const BUFFER_REFILL_TIME := 4.0

enum Track { INFEED, SORTER, LANE1, LANE2, PUSH, ROBOT, DROPPED }
const TRACKS := {
	Track.INFEED: {"start": Vector3(-10, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.0, "motor": DO.M_INFEED, "next": Track.SORTER},
	Track.SORTER: {"start": Vector3(-2, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.0, "motor": DO.M_SORTER, "next": Track.LANE2},
	Track.LANE1: {"start": Vector3(PUSHER_X, 0, 0.55), "dir": Vector3(0, 0, 1), "length": 7.0, "motor": DO.M_LANE1, "next": -1},
	Track.LANE2: {"start": Vector3(6, 0, 0), "dir": Vector3(1, 0, 0), "length": 7.0, "motor": DO.M_LANE2, "next": -1},
}
const EYES := {
	DI.PE_INFEED: [Track.INFEED, 6.5],
	DI.PE_SCANNER: [Track.SORTER, 2.0],
	DI.PE_DIVERTER: [Track.SORTER, 5.75],
	DI.PE_LANE1_ENTRY: [Track.LANE1, 0.6],
	DI.PE_LANE2_ENTRY: [Track.LANE2, 0.6],
	DI.LANE1_FULL: [Track.LANE1, 1.3],
	DI.LANE2_FULL: [Track.LANE2, 1.3],
	DI.PE_LANE1_PICK: [Track.LANE1, 6.7],
	DI.PE_LANE2_PICK: [Track.LANE2, 6.7],
}
const PUSHER_S := 5.5

## Palletizing cells. Routes are the AMR fleet manager's paths.
const CELLS := {
	1: {
		"lane": Track.LANE1, "capacity": IoMap.CART1_CAPACITY,
		"robot": Vector3(1.9, 0, 7.3), "home_dir": Vector3(1, 0, 1),
		"cart": Vector3(1.9, 0, 8.75), "park": Vector3(1.9, 0, 10.6),
		"buffer": Vector3(15.0, 0, 8.6), "dock": Vector3(20.2, 0, 7.0),
		"to_dock": [Vector3(1.9, 0, 10.6), Vector3(16.8, 0, 10.6), Vector3(16.8, 0, 7.0), Vector3(20.2, 0, 7.0)],
		"to_buffer": [Vector3(16.8, 0, 7.0), Vector3(15.0, 0, 7.0), Vector3(15.0, 0, 8.6)],
		"back": [Vector3(15.0, 0, 10.6), Vector3(1.9, 0, 10.6), Vector3(1.9, 0, 8.75)],
		"columns": [Vector2(-0.27, -0.27), Vector2(0.27, -0.27), Vector2(-0.27, 0.27), Vector2(0.27, 0.27)],
		"fence": Rect2(0.3, 6.1, 4.2, 3.6),
		"openings": [["n", 3.0, 4.0], ["s", 1.15, 2.65]],
		"gate": ["w", 7.3, 8.5],
	},
	2: {
		"lane": Track.LANE2, "capacity": IoMap.CART2_CAPACITY,
		"robot": Vector3(12.75, 0, -1.45), "home_dir": Vector3(1, 0, 0),
		"cart": Vector3(12.75, 0, -2.9), "park": Vector3(12.75, 0, -4.7),
		"buffer": Vector3(15.0, 0, -6.3), "dock": Vector3(20.2, 0, -2.9),
		"to_dock": [Vector3(12.75, 0, -4.7), Vector3(16.8, 0, -4.7), Vector3(16.8, 0, -2.9), Vector3(20.2, 0, -2.9)],
		"to_buffer": [Vector3(16.8, 0, -2.9), Vector3(16.8, 0, -6.3), Vector3(15.0, 0, -6.3)],
		"back": [Vector3(12.75, 0, -6.3), Vector3(12.75, 0, -4.7), Vector3(12.75, 0, -2.9)],
		"columns": [Vector2(0, -0.31), Vector2(0, 0.31)],
		"fence": Rect2(11.2, -3.9, 3.2, 4.65),
		"openings": [["w", -0.5, 0.5], ["n", 12.0, 13.5]],
		"gate": ["e", -2.2, -1.0],
	},
}

const CAMERAS := {
	KEY_F1: [Vector3(4.5, 0, 1.5), 27.0, -0.45, -0.78],
	KEY_F2: [Vector3(-1.0, 1.0, 0.5), 9.0, -0.35, -0.45],
	KEY_F3: [Vector3(2.4, 0.8, 8.0), 8.5, -0.9, -0.55],
	KEY_F4: [Vector3(12.8, 1.0, -1.8), 7.5, -0.85, -0.5],
	KEY_F5: [Vector3(17.0, 1.0, 2.0), 13.0, -1.15, -0.42],
}


class Box:
	var id: int
	var kind: int
	var length: float
	var width: float
	var height: float
	var track: int
	var s: float
	var stuck := false
	var reserved := false   # robot has started a cycle for this box, gripper not closed yet
	var pick_lane := -1     # lane a gripped box was taken from
	var cell := 0
	var push_from := Vector3.ZERO
	var push_k := 0.0
	var node: Node3D


class Cart:
	var node: Node3D
	var count := 0
	var heights: Array[float] = []


# ----------------------------------------------------------------- state
var client: ModbusClient
var mats: Dictionary
var boxes: Array[Box] = []
var next_box_id := 1
var spawn_timer := 0.0

var plc_ir: Array = []
var outputs := 0
var cell_do := 0
var plc_alive := false
var plc_hb_last := -1
var plc_hb_changed_at := -100.0
var plant_hb := 0
var comms_cut := false

var estop_pressed := false
var button_until := {DI.PB_START: 0.0, DI.PB_STOP: 0.0, DI.PB_RESET: 0.0}
var ol_infeed := false
var ol_sorter := false
var diverter_stuck := false
var jam_armed := false
var random_faults := false
var fleet_paused := false
var pusher_ext := 0.0
var sim_time := 0.0
var event_log: Array[String] = []
var carts_shipped_plant := 0

## per cell runtime: robot, amr, cart, buffer_cart, gate_closed, job, gate_pivot, gate_sign
var cells := {}

# visuals
var eye_beams := {}
var motor_leds := {}
var belt_mats := {}
var lamp_meshes := {}
var pusher_plate: Node3D
var hud: Label
var help_panel: Control
var camera: Camera3D
var cam_target := Vector3(4.5, 0, 1.5)
var cam_dist := 27.0
var cam_yaw := -0.45
var cam_pitch := -0.78
var cam_goal: Array = []

# headless verification: godot --headless -- --autotest
var autotest := false
var check_collisions := false
var soak_len := 0.0             # --soak=N: run N s, take the AMR fleet down at N/3 so lanes back up
var overlap_count := 0          # frames x pairs with interpenetrating boxes
var overlap_pairs := {}         # "id-id" -> description, first seen
var screenshot_path := ""
var screenshot_after := 8.0


func _ready() -> void:
	var args := _user_args()
	var host: String = args.get("host", IoMap.DEFAULT_HOST)
	var port := int(args.get("port", IoMap.DEFAULT_PORT))
	autotest = args.has("autotest")
	soak_len = float(args.get("soak", 0.0))
	check_collisions = autotest or soak_len > 0.0 or args.has("check-collisions")
	if soak_len > 0.0:
		args["autostart"] = "1"
	screenshot_path = str(args.get("screenshot", ""))
	screenshot_after = float(args.get("after", 8.0))
	if args.has("camera"):
		var keys := [KEY_F1, KEY_F2, KEY_F3, KEY_F4, KEY_F5]
		_set_camera(CAMERAS[keys[clampi(int(args["camera"]) - 1, 0, 4)]], true)
	if args.has("autostart"):
		get_tree().create_timer(1.0).timeout.connect(func(): press(DI.PB_RESET))
		get_tree().create_timer(2.6).timeout.connect(func(): press(DI.PB_START))
	client = ModbusClient.new(host, port, IoMap.UNIT_ID)
	client.connection_changed.connect(_on_connection_changed)
	plc_ir.resize(IoMap.IR_COUNT)
	plc_ir.fill(0)
	mats = Look.build_materials()
	_build_world()
	_log("Plant started, PLC at %s:%d" % [host, port])


func _user_args() -> Dictionary:
	var out := {}
	for a: String in OS.get_cmdline_user_args():
		var kv := a.trim_prefix("--").split("=", true, 1)
		out[kv[0]] = kv[1] if kv.size() > 1 else "1"
	return out


func _on_connection_changed(online: bool) -> void:
	_log("PLC connection %s" % ("UP" if online else "DOWN: " + client.last_error))


func _log(msg: String) -> void:
	var line := "[%7.2f] %s" % [sim_time, msg]
	print(line)
	event_log.append(line)
	if event_log.size() > 7:
		event_log.pop_front()


# =========================================================== physics tick
func _physics_process(dt: float) -> void:
	sim_time += dt
	client.poll()
	_update_outputs()
	_random_faults(dt)
	_move_pusher(dt)
	_move_boxes(dt)
	_spawn(dt)
	_step_cells(dt)
	_exchange_io()
	_update_visuals(dt)
	if check_collisions:
		_check_overlaps()
	if autotest:
		_autotest_step()
	if soak_len > 0.0:
		_soak_step()
	if screenshot_path != "" and sim_time > screenshot_after:
		get_viewport().get_texture().get_image().save_png(screenshot_path)
		print("Saved screenshot to ", screenshot_path)
		screenshot_path = ""
		get_tree().quit()


func _out(bit: int) -> bool:
	return IoMap.bit(outputs, bit)


func _cell_out(n: int, cell1_bit: int) -> bool:
	return IoMap.bit(cell_do, cell1_bit + IoMap.CELL_BIT_OFFSET[n])


## Plant-side watchdog: drives and robots drop out when the PLC stops talking.
func _update_outputs() -> void:
	var hb: int = plc_ir[IR.PLC_HEARTBEAT]
	if hb != plc_hb_last:
		plc_hb_last = hb
		plc_hb_changed_at = sim_time
	plc_alive = client.is_online() and not comms_cut and sim_time - plc_hb_changed_at < PLC_WATCHDOG
	outputs = plc_ir[IR.PLC_DO] if plc_alive else 0
	cell_do = plc_ir[IR.CELL_DO] if plc_alive else 0


func _motor_running(track: int) -> bool:
	if not TRACKS.has(track):
		return false
	if track == Track.INFEED and ol_infeed:
		return false  # tripped overload opens the contactor regardless of the PLC
	if track == Track.SORTER and ol_sorter:
		return false
	return _out(TRACKS[track].motor)


func _random_faults(dt: float) -> void:
	if not random_faults or not _out(DO.M_SORTER):
		return
	if randf() < dt / RANDOM_FAULT_MTBF:
		match randi() % 3:
			0:
				ol_infeed = true
				_log("Random fault: infeed overload relay tripped")
			1:
				ol_sorter = true
				_log("Random fault: sorter overload relay tripped")
			2:
				_arm_vacuum_fault()


func _move_pusher(dt: float) -> void:
	var cmd := _out(DO.DIVERTER_EXTEND) and not diverter_stuck
	var step := dt / PUSHER_STROKE_TIME
	pusher_ext = clampf(pusher_ext + (step if cmd else -step), 0.0, 1.0)
	if pusher_ext > 0.1:
		for b in boxes:
			if b.track == Track.SORTER and absf(b.s - PUSHER_S) < 0.45 and not b.stuck:
				b.track = Track.PUSH
				b.push_from = _track_pos(Track.SORTER, b.s)
	for b in boxes:
		if b.track == Track.PUSH and b.push_k >= 0.99 and _room_at_entry(Track.LANE1, b.length):
			b.track = Track.LANE1
			b.s = b.length / 2.0 + 0.02


func _move_boxes(dt: float) -> void:
	for track in [Track.LANE1, Track.LANE2, Track.SORTER, Track.INFEED]:
		# a box the robot has gripped stays an obstacle in the pick zone until it is lifted clear
		var on_track := boxes.filter(func(x): return x.track == track or (x.track == Track.ROBOT and x.pick_lane == track and not _lifted_clear(x)))
		on_track.sort_custom(func(p, q): return p.s > q.s)
		var running := _motor_running(track)
		var spec: Dictionary = TRACKS[track]
		var gap := LANE_GAP if spec.next == -1 else BOX_GAP
		var ahead: Box = null
		for b: Box in on_track:
			if running and not b.stuck and b.track == track:
				var target := b.s + BELT_SPEED * dt
				if ahead != null:
					target = minf(target, ahead.s - ahead.length / 2.0 - gap - b.length / 2.0)
				elif spec.next == -1:
					target = minf(target, spec.length - b.length / 2.0)
				else:
					# collinear transfer: do not run into the tail of the last box handed over
					var rear := _rear_on(spec.next)
					if rear < INF:
						target = minf(target, spec.length + rear - BOX_GAP - b.length / 2.0)
				b.s = maxf(b.s, target)
				if spec.next != -1 and b.s >= spec.length:
					var nxt: int = spec.next
					if _motor_running(nxt) and _room_at_entry(nxt, b.length):
						b.track = nxt
						b.s -= spec.length
					else:
						b.s = spec.length
			ahead = b


func _lifted_clear(b: Box) -> bool:
	return b.node.global_position.y - b.height / 2.0 > BELT_TOP + PICK_CLEARANCE


## Rear edge (smallest s - length/2) of boxes on a track, INF if empty.
func _rear_on(track: int) -> float:
	var rear := INF
	for b in boxes:
		if b.track == track:
			rear = minf(rear, b.s - b.length / 2.0)
	return rear


func _room_at_entry(track: int, length: float) -> bool:
	for b in boxes:
		if b.track == track and b.s - b.length / 2.0 < length + BOX_GAP:
			return false
	return true


func _spawn(dt: float) -> void:
	spawn_timer -= dt
	if spawn_timer > 0.0 or not _motor_running(Track.INFEED) or boxes.size() >= MAX_BOXES:
		return
	var r := randf()
	var kind: int = IoMap.BoxType.SMALL if r < 0.45 else (IoMap.BoxType.LARGE if r < 0.9 else IoMap.BoxType.NONE)
	var small := kind == IoMap.BoxType.SMALL or (kind == IoMap.BoxType.NONE and randf() < 0.5)
	var length := 0.5 if small else 0.8
	if not _room_at_entry(Track.INFEED, length):
		return
	spawn_timer = SPAWN_INTERVAL
	var b := Box.new()
	b.id = next_box_id
	next_box_id = (next_box_id % 65535) + 1
	b.kind = kind
	b.length = length
	b.width = 0.5 if small else 0.6
	b.height = 0.35 if small else 0.5
	b.track = Track.INFEED
	b.s = length / 2.0
	b.node = Look.make_box(mats, kind, b.length, b.width, b.height, b.id)
	b.node.add_to_group("shipping_box")
	b.node.set_meta("size", Vector3(b.length, b.height, b.width))
	b.node.set_meta("id", b.id)
	add_child(b.node)
	boxes.append(b)


func _remove_box(b: Box) -> void:
	b.node.queue_free()
	boxes.erase(b)


func _eye_blocked(bit: int) -> Box:
	var spec: Array = EYES[bit]
	for b in boxes:
		if b.track == spec[0] and absf(b.s - spec[1]) < b.length / 2.0:
			return b
	return null


# ============================================================ robot cells
func _step_cells(dt: float) -> void:
	for n in cells:
		var c: Dictionary = cells[n]
		var robot = c["robot"]
		robot.enable = _cell_out(n, CellDO.R1_ENABLE)
		robot.pick_req = _cell_out(n, CellDO.R1_PICK_REQ)
		robot.reset_cmd = _cell_out(n, CellDO.R1_RESET)
		robot.gate_closed = c["gate_closed"]
		robot.step(dt, _dropped_in_cell(n))
		# AMR fleet manager: answer a swap request with a full swap job
		var amr = c["amr"]
		amr.paused = fleet_paused
		if _cell_out(n, CellDO.CART1_SWAP_REQ) and not c["job"] and amr.idle() and c["cart"] != null and c["buffer_cart"] != null:
			_start_swap_job(n)
		amr.step(dt)
		var pivot: Node3D = c["gate_pivot"]
		var target: float = (0.0 if c["gate_closed"] else 1.4) * float(c["gate_sign"])
		pivot.rotation.y = move_toward(pivot.rotation.y, target, dt * 2.5)


func _dropped_in_cell(n: int) -> bool:
	return boxes.any(func(x): return x.track == Track.DROPPED and x.cell == n)


func _start_swap_job(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var amr = c["amr"]
	var full: Cart = c["cart"]
	var empty: Cart = c["buffer_cart"]
	c["job"] = true
	_log("AMR %d: swap request from cell %d, fetching full cart" % [n, n])
	amr.move([spec.cart], "to full cart")
	amr.lift(full.node, func(): c["cart"] = null)
	amr.move(spec.to_dock, "to dock %d" % n)
	amr.lower(func(_node): _ship(full, n))
	amr.move(spec.to_buffer, "to empty cart")
	amr.lift(empty.node, func(): _take_buffer_cart(n))
	amr.move(spec.back, "delivering empty cart")
	amr.lower(func(_node): _deliver_cart(n, empty))
	amr.move([spec.park], "parking")


func _take_buffer_cart(n: int) -> void:
	cells[n]["buffer_cart"] = null
	get_tree().create_timer(BUFFER_REFILL_TIME, false).timeout.connect(func(): cells[n]["buffer_cart"] = _make_cart(CELLS[n].buffer))


func _deliver_cart(n: int, cart: Cart) -> void:
	cells[n]["cart"] = cart
	cells[n]["job"] = false
	_log("AMR %d: empty cart in place at cell %d" % [n, n])


func _ship(cart: Cart, n: int) -> void:
	carts_shipped_plant += 1
	_log("AMR %d: cart with %d boxes loaded into trailer at dock %d" % [n, cart.count, n])
	cart.node.queue_free()


func _make_cart(pos: Vector3) -> Cart:
	var cart := Cart.new()
	cart.node = Node3D.new()
	add_child(cart.node)
	cart.node.global_position = pos
	Look.box(cart.node, Vector3(1.2, 0.04, 1.2), Vector3(0, CART_DECK_TOP - 0.02, 0), mats.cart_deck)
	for x in [-0.57, 0.57]:
		for z in [-0.57, 0.57]:
			Look.box(cart.node, Vector3(0.05, CART_DECK_TOP - 0.04, 0.05), Vector3(x, (CART_DECK_TOP - 0.04) / 2.0, z), mats.cart)
	for z in [-0.6, 0.6]:
		Look.box(cart.node, Vector3(1.24, 0.06, 0.03), Vector3(0, CART_DECK_TOP + 0.03, z), mats.cart)
	return cart


## Robot callbacks -------------------------------------------------------
func _robot_take_box(n: int):
	var lane: int = CELLS[n].lane
	var spec: Dictionary = TRACKS[lane]
	var best: Box = null
	for b in boxes:
		if b.track == lane and not b.stuck and not b.reserved and b.s >= spec.length - b.length / 2.0 - 0.06:
			if best == null or b.s > best.s:
				best = b
	if best != null:
		best.reserved = true  # stays on the lane (and keeps the pick eye blocked) until the gripper closes
	return best


func _robot_gripped(n: int, b: Box) -> void:
	b.pick_lane = b.track
	b.track = Track.ROBOT


func _robot_place_slot(n: int, index: int):
	var cart: Cart = cells[n]["cart"]
	if cart == null or index >= CELLS[n].capacity:
		return null
	var cols: Array = CELLS[n].columns
	if cart.heights.size() != cols.size():
		cart.heights.resize(cols.size())
		cart.heights.fill(0.0)
	var j := index % cols.size()
	var off: Vector2 = cols[j]
	var top := cart.node.global_position + Vector3(off.x, CART_DECK_TOP + cart.heights[j], off.y)
	return Transform3D(Basis.IDENTITY, top)


func _robot_placed(n: int, b: Box, index: int) -> void:
	var cart: Cart = cells[n]["cart"]
	if cart == null:
		_remove_box(b)
		return
	var cols: Array = CELLS[n].columns
	var j := index % cols.size()
	var off: Vector2 = cols[j]
	b.node.reparent(cart.node, true)
	b.node.position = Vector3(off.x, CART_DECK_TOP + cart.heights[j] + b.height / 2.0, off.y)
	b.node.rotation = Vector3.ZERO
	cart.heights[j] += b.height
	cart.count += 1
	boxes.erase(b)


func _robot_dropped(n: int, b: Box, floor_pos: Vector3) -> void:
	b.track = Track.DROPPED
	b.cell = n
	var tw := create_tween()
	tw.tween_property(b.node, "global_position", floor_pos + Vector3(0, b.height / 2.0, 0), 0.35).set_ease(Tween.EASE_IN).set_trans(Tween.TRANS_QUAD)
	tw.parallel().tween_property(b.node, "rotation", Vector3(0.0, b.node.rotation.y + 0.6, 0.0), 0.35)
	_log("Robot %d: vacuum lost, box %d dropped in the cell" % [n, b.id])


## Highest surface in the cell the carried box must clear: the tallest box that
## can sit queued on the lane, or the tallest stack on the cart.
func _cell_clear_height(n: int) -> float:
	var top := BELT_TOP + 0.5
	var cart: Cart = cells[n]["cart"]
	if cart != null:
		for h in cart.heights:
			top = maxf(top, cart.node.global_position.y + CART_DECK_TOP + h)
	return top


func _robot_cart_count(n: int) -> int:
	var cart: Cart = cells[n]["cart"]
	return cart.count if cart != null else 0


func _arm_vacuum_fault() -> void:
	for n in cells:
		cells[n]["robot"].vacuum_fail_armed = true
	_log("Vacuum fault armed: the next box a robot carries will drop")


# ================================================================ Modbus I/O
func _exchange_io() -> void:
	if jam_armed:
		var at_scanner := _eye_blocked(DI.PE_SCANNER)
		if at_scanner != null:
			at_scanner.stuck = true
			jam_armed = false
			_log("Injected jam: box %d stuck at scanner" % at_scanner.id)

	var di := 0
	for bit in EYES:
		if _eye_blocked(bit) != null:
			di |= 1 << bit
	if not estop_pressed:
		di |= 1 << DI.ESTOP_OK
	for bit in button_until:
		if sim_time < button_until[bit]:
			di |= 1 << bit
	if ol_infeed:
		di |= 1 << DI.OL_INFEED
	if ol_sorter:
		di |= 1 << DI.OL_SORTER
	if pusher_ext >= 0.95:
		di |= 1 << DI.DIVERTER_EXTENDED

	var cdi := 0
	for n in cells:
		var c: Dictionary = cells[n]
		var off: int = IoMap.CELL_BIT_OFFSET[n]
		var robot = c["robot"]
		var bits := {
			CellDI.R1_READY: robot.ready_bit(),
			CellDI.R1_BUSY: robot.busy_bit(),
			CellDI.R1_DONE: robot.done_bit(),
			CellDI.R1_FAULT: robot.fault_bit(),
			CellDI.CELL1_GATE_CLOSED: c["gate_closed"],
			CellDI.CART1_PRESENT: c["cart"] != null,
		}
		for bit in bits:
			if bits[bit]:
				cdi |= 1 << (bit + off)

	var scanned := _eye_blocked(DI.PE_SCANNER)
	plant_hb = (plant_hb + 1) & 0xFFFF
	var hr := [0, 0, 0, 0, 0, 0]
	hr[HR.PLANT_DI] = di
	hr[HR.BOX_TYPE] = scanned.kind if scanned != null else 0
	hr[HR.BOX_ID] = scanned.id if scanned != null else 0
	hr[HR.PLANT_HEARTBEAT] = plant_hb
	hr[HR.CELL_DI] = cdi

	if comms_cut or not client.is_online():
		return
	if client.pending_count() == 0:
		client.write_multiple_registers(0, hr)
		client.read_input_registers(0, IoMap.IR_COUNT, _on_ir)


func _on_ir(ok: bool, values: Array, err: String) -> void:
	if ok:
		var prev_state: int = plc_ir[IR.PACKML_STATE]
		var prev_fault: int = plc_ir[IR.FIRST_FAULT]
		plc_ir = values
		if values[IR.PACKML_STATE] != prev_state:
			_log("PLC state -> %s" % IoMap.state_name(values[IR.PACKML_STATE]))
		if values[IR.FIRST_FAULT] != prev_fault and values[IR.FIRST_FAULT] != 0:
			_log("PLC fault %d: %s" % [values[IR.FIRST_FAULT], IoMap.FAULT_TEXT.get(values[IR.FIRST_FAULT], "?")])
	else:
		_log("Read failed: " + err)


# =================================================================== input
func press(bit: int) -> void:
	button_until[bit] = sim_time + BUTTON_HOLD


func toggle_estop() -> void:
	estop_pressed = not estop_pressed
	_log("E-stop %s" % ("PRESSED" if estop_pressed else "released"))


func toggle_gate(n: int) -> void:
	cells[n]["gate_closed"] = not cells[n]["gate_closed"]
	_log("Cell %d gate %s" % [n, "CLOSED" if cells[n]["gate_closed"] else "OPEN"])


func clear_boxes() -> void:
	var stuck := boxes.filter(func(x): return x.stuck)
	for b in stuck:
		_remove_box(b)
	var cleared := stuck.size()
	var dropped := boxes.filter(func(x): return x.track == Track.DROPPED)
	for b in dropped:
		if cells[b.cell]["gate_closed"]:
			_log("Box in cell %d: open the cell gate first (G / B)" % b.cell)
		else:
			_remove_box(b)
			cleared += 1
	_log("Cleared %d box(es)" % cleared)


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		if CAMERAS.has(event.keycode):
			_set_camera(CAMERAS[event.keycode], false)
			return
		match event.keycode:
			KEY_S: press(DI.PB_START)
			KEY_X: press(DI.PB_STOP)
			KEY_R: press(DI.PB_RESET)
			KEY_E: toggle_estop()
			KEY_J:
				jam_armed = true
				_log("Jam armed: next box at the scanner will stick")
			KEY_C: clear_boxes()
			KEY_O:
				if randf() < 0.5:
					ol_infeed = true
				else:
					ol_sorter = true
				_log("Injected motor overload (infeed=%s sorter=%s)" % [ol_infeed, ol_sorter])
			KEY_K:
				ol_infeed = false
				ol_sorter = false
				_log("Overload relays reset")
			KEY_D:
				diverter_stuck = not diverter_stuck
				_log("Pusher %s" % ("STUCK (will not extend)" if diverter_stuck else "freed"))
			KEY_V: _arm_vacuum_fault()
			KEY_G: toggle_gate(1)
			KEY_B: toggle_gate(2)
			KEY_A:
				fleet_paused = not fleet_paused
				_log("AMR fleet %s" % ("PAUSED (fleet outage)" if fleet_paused else "resumed"))
			KEY_1, KEY_2:
				var track := Track.LANE1 if event.keycode == KEY_1 else Track.LANE2
				var lane := boxes.filter(func(x): return x.track == track)
				for b in lane:
					_remove_box(b)
				_log("Emptied lane %s (%d boxes)" % ["1" if track == Track.LANE1 else "2", lane.size()])
			KEY_N:
				comms_cut = not comms_cut
				if comms_cut:
					client.close("comms cut by operator")
				else:
					client.reopen()
				_log("Network cable %s" % ("PULLED" if comms_cut else "reconnected"))
			KEY_F:
				random_faults = not random_faults
				_log("Random faults %s" % ("ON" if random_faults else "OFF"))
			KEY_H:
				help_panel.visible = not help_panel.visible
	elif event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_RIGHT:
		cam_goal = []
		cam_yaw -= event.relative.x * 0.005
		cam_pitch = clampf(cam_pitch - event.relative.y * 0.005, -1.45, -0.08)
	elif event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_MIDDLE:
		cam_goal = []
		var right := camera.global_basis.x
		var fwd := Vector3(camera.global_basis.z.x, 0, camera.global_basis.z.z).normalized()
		cam_target -= (right * event.relative.x - fwd * event.relative.y) * cam_dist * 0.0015
	elif event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			cam_goal = []
			cam_dist = maxf(3.0, cam_dist * 0.9)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			cam_goal = []
			cam_dist = minf(45.0, cam_dist * 1.1)


func _set_camera(preset: Array, instant: bool) -> void:
	cam_goal = preset
	if instant:
		cam_target = preset[0]
		cam_dist = preset[1]
		cam_yaw = preset[2]
		cam_pitch = preset[3]


# ================================================================= world
func _build_world() -> void:
	var env := WorldEnvironment.new()
	var e := Environment.new()
	e.background_mode = Environment.BG_COLOR
	e.background_color = Color(0.11, 0.12, 0.14)
	e.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	e.ambient_light_color = Color(0.78, 0.80, 0.85)
	e.ambient_light_energy = 0.55
	e.tonemap_mode = Environment.TONE_MAPPER_FILMIC
	e.tonemap_exposure = 1.05
	e.glow_enabled = true
	e.glow_intensity = 0.6
	e.glow_bloom = 0.05
	env.environment = e
	add_child(env)

	var sun := DirectionalLight3D.new()
	sun.rotation = Vector3(deg_to_rad(-62), deg_to_rad(-28), 0)
	sun.light_energy = 0.75
	sun.light_color = Color(1.0, 0.97, 0.92)
	sun.shadow_enabled = true
	sun.directional_shadow_max_distance = 60.0
	add_child(sun)

	_build_building()
	for track in [Track.INFEED, Track.SORTER, Track.LANE1, Track.LANE2]:
		_build_conveyor(track)
	_build_eyes()
	_build_scanner()
	_build_pusher()
	for n in CELLS:
		_build_cell(n)
	_build_docks()
	_build_panel()
	_build_hud()

	camera = Camera3D.new()
	camera.fov = 55
	camera.far = 200
	add_child(camera)
	_place_camera()
	get_viewport().physics_object_picking = true


func _build_building() -> void:
	var x0 := -10.8
	var x1 := 19.2
	var z0 := -8.0
	var z1 := 12.8
	Look.box(self, Vector3(x1 - x0, 0.1, z1 - z0), Vector3((x0 + x1) / 2.0, -0.05, (z0 + z1) / 2.0), mats.concrete)
	var h := 7.0
	Look.box(self, Vector3(x1 - x0, h, 0.3), Vector3((x0 + x1) / 2.0, h / 2.0, z0 - 0.15), mats.wall)
	Look.box(self, Vector3(x1 - x0, 1.0, 0.32), Vector3((x0 + x1) / 2.0, 0.5, z0 - 0.15), mats.wall_trim)
	_wall_with_openings(x0 - 0.15, z0, z1, h, [[-0.75, 0.75, 1.9]], true)
	_wall_with_openings(x1 + 0.15, z0, z1, h, [[5.6, 8.4, 3.4], [-4.3, -1.5, 3.4]], false)
	for p in [Vector2(-6, -7.6), Vector2(2, -7.6), Vector2(10, -7.6), Vector2(18.6, -7.6), Vector2(9, 5), Vector2(-6, 6.5)]:
		Look.box(self, Vector3(0.32, h, 0.32), Vector3(p.x, h / 2.0, p.y), mats.frame)
		Look.box(self, Vector3(0.42, 1.2, 0.42), Vector3(p.x, 0.6, p.y), mats.yellow)
	for x in [-6.0, 2.0, 10.0, 16.0]:
		for z in [-4.0, 3.0, 9.0]:
			Look.box(self, Vector3(1.6, 0.06, 0.4), Vector3(x, 6.6, z), mats.white_light)
	for p in [Vector3(-4, 5.5, 2), Vector3(6, 5.5, 4), Vector3(14, 5.5, 0), Vector3(8, 5.5, -5)]:
		var omni := OmniLight3D.new()
		omni.position = p
		omni.omni_range = 14.0
		omni.light_energy = 0.9
		omni.light_color = Color(1.0, 0.96, 0.88)
		add_child(omni)
	# pallet racking along the north wall
	var cb: Array = mats.cardboard
	for i in 7:
		var rx := -9.0 + i * 2.7
		for dz in [-7.75, -6.65]:
			Look.box(self, Vector3(0.08, 5.0, 0.08), Vector3(rx, 2.5, dz), mats.rack_upright)
		if i < 6:
			for lvl in [0.15, 1.7, 3.25, 4.8]:
				for dz in [-7.75, -6.65]:
					Look.box(self, Vector3(2.62, 0.12, 0.06), Vector3(rx + 1.35, lvl, dz), mats.rack_beam)
				if lvl < 4.5:
					for k in 3:
						if (i * 7 + k * 3 + int(lvl)) % 5 != 0:
							var sz := Vector3(0.7, 0.55 + 0.1 * ((i + k) % 3), 0.9)
							Look.box(self, sz, Vector3(rx + 0.5 + k * 0.85, lvl + 0.06 + sz.y / 2.0, -7.2), cb[(i + k) % 3])
	# floor markings: walkway, cell borders, AMR paths
	_floor_line(Vector3(-10.5, 0, 12.0), Vector3(18.9, 0, 12.0), mats.line_yellow, 0.1)
	_floor_line(Vector3(-10.5, 0, 11.4), Vector3(18.9, 0, 11.4), mats.line_yellow, 0.1)
	for n in CELLS:
		var spec: Dictionary = CELLS[n]
		var path: Array = [spec.park, spec.cart]
		path.append_array(spec.to_dock)
		path.append_array(spec.to_buffer)
		path.append_array(spec.back)
		for i in path.size() - 1:
			_floor_line(path[i], path[i + 1], mats.line_white, 0.05)
		var r: Rect2 = spec.fence
		var corners := [Vector3(r.position.x - 0.15, 0, r.position.y - 0.15), Vector3(r.end.x + 0.15, 0, r.position.y - 0.15),
			Vector3(r.end.x + 0.15, 0, r.end.y + 0.15), Vector3(r.position.x - 0.15, 0, r.end.y + 0.15)]
		for i in 4:
			_floor_line(corners[i], corners[(i + 1) % 4], mats.line_yellow, 0.08)
	var sign1 := Look.label3d(self, "INBOUND", Vector3(-10.5, 2.6, 0), 96, false)
	sign1.rotation.y = PI / 2.0
	var sign2 := Look.label3d(self, "OUTBOUND DOCK 1", Vector3(19.0, 4.0, 7.0), 80, false)
	sign2.rotation.y = -PI / 2.0
	var sign3 := Look.label3d(self, "OUTBOUND DOCK 2", Vector3(19.0, 4.0, -2.9), 80, false)
	sign3.rotation.y = -PI / 2.0
	Look.label3d(self, "SORT LINE A", Vector3(0, 5.5, -7.7), 140, false)


func _wall_with_openings(x: float, z0: float, z1: float, h: float, openings: Array, west: bool) -> void:
	# openings: [z_from, z_to, height]
	var cuts := openings.duplicate()
	cuts.sort_custom(func(p, q): return p[0] < q[0])
	var z := z0
	for o in cuts:
		if o[0] > z:
			Look.box(self, Vector3(0.3, h, o[0] - z), Vector3(x, h / 2.0, (z + o[0]) / 2.0), mats.wall)
		Look.box(self, Vector3(0.3, h - o[2], o[1] - o[0]), Vector3(x, o[2] + (h - o[2]) / 2.0, (o[0] + o[1]) / 2.0), mats.wall)
		z = o[1]
	Look.box(self, Vector3(0.3, h, z1 - z), Vector3(x, h / 2.0, (z + z1) / 2.0), mats.wall)
	if west:
		# strip curtain over the inbound opening
		var o: Array = openings[0]
		var zz: float = o[0] + 0.1
		while zz < o[1]:
			Look.box(self, Vector3(0.01, o[2] - 0.9, 0.17), Vector3(x + 0.2, 0.9 + (o[2] - 0.9) / 2.0, zz), mats.curtain)
			zz += 0.19


func _floor_line(a: Vector3, b: Vector3, mat: Material, width: float) -> void:
	var mi := Look.box(self, Vector3(width, 0.01, 1.0), Vector3.ZERO, mat)
	Look.place_link(mi, Vector3(a.x, 0.006, a.z), Vector3(b.x, 0.006, b.z))
	mi.scale.z += width


func _track_pos(track: int, s: float) -> Vector3:
	var spec: Dictionary = TRACKS[track]
	return spec.start + spec.dir * s


func _build_conveyor(track: int) -> void:
	var spec: Dictionary = TRACKS[track]
	var length: float = spec.length
	var along_x: bool = spec.dir.x != 0.0
	var root := Node3D.new()
	root.position = spec.start
	if not along_x:
		root.rotation.y = -PI / 2.0  # local +X follows the track
	add_child(root)
	var w := 0.9
	for side in [-1, 1]:
		Look.box(root, Vector3(length, 0.16, 0.05), Vector3(length / 2.0, BELT_TOP - 0.06, side * (w / 2.0 + 0.03)), mats.frame)
		Look.cyl(root, 0.012, length, Vector3(length / 2.0, BELT_TOP + 0.12, side * (w / 2.0 + 0.04)), mats.steel, Vector3(0, 0, PI / 2.0), 8)
		var px := 0.4
		while px < length:
			Look.box(root, Vector3(0.025, 0.12, 0.025), Vector3(px, BELT_TOP + 0.06, side * (w / 2.0 + 0.04)), mats.steel)
			px += 1.6
	var belt := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(length, w)
	belt.mesh = plane
	belt.position = Vector3(length / 2.0, BELT_TOP, 0)
	var bm := Look.belt_material(length)
	belt.material_override = bm
	belt_mats[track] = bm
	root.add_child(belt)
	Look.box(root, Vector3(length, 0.05, w), Vector3(length / 2.0, BELT_TOP - 0.035, 0), mats.steel_dark)
	for x in [0.0, length]:
		Look.cyl(root, 0.06, w, Vector3(x, BELT_TOP - 0.06, 0), mats.roller, Vector3(PI / 2.0, 0, 0), 14)
	var lx := 0.5
	while lx < length:
		for side in [-1, 1]:
			Look.box(root, Vector3(0.06, BELT_TOP - 0.14, 0.06), Vector3(lx, (BELT_TOP - 0.14) / 2.0, side * w / 2.0), mats.frame)
			Look.box(root, Vector3(0.16, 0.015, 0.16), Vector3(lx, 0.008, side * w / 2.0), mats.steel)
		Look.box(root, Vector3(0.04, 0.04, w), Vector3(lx, 0.25, 0), mats.frame)
		lx += 1.7
	var dx := length - 0.35
	Look.box(root, Vector3(0.28, 0.26, 0.24), Vector3(dx, BELT_TOP - 0.3, -(w / 2.0 + 0.18)), mats.gearbox)
	Look.cyl(root, 0.11, 0.38, Vector3(dx, BELT_TOP - 0.3, -(w / 2.0 + 0.5)), mats.motor, Vector3(PI / 2.0, 0, 0))
	motor_leds[track] = Look.box(root, Vector3(0.06, 0.06, 0.02), Vector3(dx, BELT_TOP - 0.12, -(w / 2.0 + 0.31)), mats.lamp_off)
	if spec.next == -1:
		Look.box(root, Vector3(0.08, 0.3, w), Vector3(length + 0.04, BELT_TOP + 0.15, 0), mats.yellow)
	var names := {Track.INFEED: "INFEED", Track.SORTER: "SORTER", Track.LANE1: "LANE 1  small", Track.LANE2: "LANE 2  large / no-read"}
	Look.label3d(root, names[track], Vector3(1.4, 1.5, -0.9), 56)


func _build_eyes() -> void:
	for bit in EYES:
		var spec: Array = EYES[bit]
		var p := _track_pos(spec[0], spec[1])
		var along_x: bool = TRACKS[spec[0]].dir.x != 0.0
		var across := Vector3(0, 0, 1) if along_x else Vector3(1, 0, 0)
		var y := BELT_TOP + 0.13
		var beam := Look.box(self, Vector3(0.012, 0.012, 1.0), Vector3.ZERO, mats.beam_ok)
		Look.place_link(beam, p - across * 0.5 + Vector3(0, y, 0), p + across * 0.5 + Vector3(0, y, 0))
		eye_beams[bit] = beam
		Look.box(self, Vector3(0.07, 0.11, 0.07), p - across * 0.53 + Vector3(0, y, 0), mats.black)
		Look.box(self, Vector3(0.05, 0.05, 0.05), p - across * 0.53 + Vector3(0, y + 0.08, 0), mats.yellow)
		Look.box(self, Vector3(0.06, 0.08, 0.02 if along_x else 0.06), p + across * 0.52 + Vector3(0, y, 0), mats.red)


func _build_scanner() -> void:
	var p := _track_pos(Track.SORTER, 2.0)
	for side in [-1, 1]:
		Look.box(self, Vector3(0.6, 1.0, 0.12), p + Vector3(0, BELT_TOP + 0.5, side * 0.62), mats.scanner)
	Look.box(self, Vector3(0.6, 0.16, 1.36), p + Vector3(0, BELT_TOP + 1.05, 0), mats.scanner)
	Look.box(self, Vector3(0.5, 0.02, 1.0), p + Vector3(0, BELT_TOP + 0.96, 0), mats.green)
	Look.label3d(self, "SCANNER", p + Vector3(0, BELT_TOP + 1.5, 0), 52)


func _build_pusher() -> void:
	var base := Vector3(PUSHER_X, BELT_TOP + 0.18, -0.95)
	Look.box(self, Vector3(0.5, 0.3, 0.5), base, mats.steel_dark)
	Look.box(self, Vector3(0.25, 0.5, 0.25), base - Vector3(0, 0.4, 0), mats.frame)
	Look.cyl(self, 0.07, 0.5, base + Vector3(0, 0, 0.35), mats.steel, Vector3(PI / 2.0, 0, 0))
	pusher_plate = Node3D.new()
	pusher_plate.position = Vector3(PUSHER_X, BELT_TOP + 0.2, -0.55)
	add_child(pusher_plate)
	Look.box(pusher_plate, Vector3(0.9, 0.32, 0.05), Vector3.ZERO, mats.yellow)
	Look.cyl(pusher_plate, 0.025, 0.6, Vector3(0, 0, -0.3), mats.roller, Vector3(PI / 2.0, 0, 0), 8)
	Look.label3d(self, "PUSHER", base + Vector3(0, 0.8, 0), 44)


func _build_cell(n: int) -> void:
	var spec: Dictionary = CELLS[n]
	var robot := RobotArm.new()
	add_child(robot)
	robot.global_position = spec.robot
	robot.setup(mats, n, spec.home_dir)
	robot.take_box = func(): return _robot_take_box(n)
	robot.box_node_of = func(b): return b.node
	robot.place_slot = func(i): return _robot_place_slot(n, i)
	robot.on_gripped = func(b): _robot_gripped(n, b)
	robot.on_placed = func(b, i): _robot_placed(n, b, i)
	robot.on_dropped = func(b, p): _robot_dropped(n, b, p)
	robot.cart_count = func(): return _robot_cart_count(n)
	robot.clear_height = func(): return _cell_clear_height(n)
	var amr := Amr.new()
	add_child(amr)
	amr.global_position = spec.park
	amr.setup(mats, "AMR %d" % n)
	var c := {
		"robot": robot, "amr": amr, "cart": _make_cart(spec.cart), "buffer_cart": _make_cart(spec.buffer),
		"gate_closed": true, "job": false, "gate_pivot": null, "gate_sign": 1.0,
	}
	cells[n] = c
	_build_fence(n, c)
	Look.label3d(self, "ROBOT CELL %d" % n, spec.robot + Vector3(0, 3.0, 0), 44)
	Look.label3d(self, "empty carts", spec.buffer + Vector3(0, 1.6, 0), 40)


func _build_fence(n: int, c: Dictionary) -> void:
	var spec: Dictionary = CELLS[n]
	var r: Rect2 = spec.fence
	var sides := {
		"n": [Vector3(r.position.x, 0, r.position.y), Vector3(r.end.x, 0, r.position.y)],
		"s": [Vector3(r.position.x, 0, r.end.y), Vector3(r.end.x, 0, r.end.y)],
		"w": [Vector3(r.position.x, 0, r.position.y), Vector3(r.position.x, 0, r.end.y)],
		"e": [Vector3(r.end.x, 0, r.position.y), Vector3(r.end.x, 0, r.end.y)],
	}
	var gate: Array = spec.gate
	for side: String in sides:
		var a: Vector3 = sides[side][0]
		var b: Vector3 = sides[side][1]
		var along_x := side == "n" or side == "s"
		var lo := a.x if along_x else a.z
		var hi := b.x if along_x else b.z
		var gaps: Array = []
		for o in spec.openings:
			if o[0] == side:
				gaps.append([o[1], o[2]])
		if gate[0] == side:
			gaps.append([gate[1], gate[2]])
		gaps.sort_custom(func(p, q): return p[0] < q[0])
		var cur := lo
		for g in gaps:
			_fence_run(a, along_x, cur, g[0])
			cur = g[1]
		_fence_run(a, along_x, cur, hi)
		for o in spec.openings:
			if o[0] == side:
				_light_curtain(a, along_x, o[1], o[2])
		if gate[0] == side:
			var hinge := _side_point(a, along_x, gate[1])
			var pivot := Node3D.new()
			pivot.position = hinge
			add_child(pivot)
			var glen: float = gate[2] - gate[1]
			var dir := Vector3(1, 0, 0) if along_x else Vector3(0, 0, 1)
			var psize := Vector3(glen, 1.8, 0.03) if along_x else Vector3(0.03, 1.8, glen)
			var rsize := Vector3(glen, 0.04, 0.04) if along_x else Vector3(0.04, 0.04, glen)
			Look.box(pivot, psize, dir * glen / 2.0 + Vector3(0, 1.0, 0), mats.fence)
			Look.box(pivot, rsize, dir * glen / 2.0 + Vector3(0, 1.92, 0), mats.yellow)
			Look.box(pivot, rsize, dir * glen / 2.0 + Vector3(0, 0.12, 0), mats.yellow)
			Look.box(self, Vector3(0.08, 0.12, 0.08), _side_point(a, along_x, gate[2]) + Vector3(0, 1.1, 0), mats.red)
			c["gate_pivot"] = pivot
			c["gate_sign"] = -1.0 if side == "w" or side == "s" else 1.0
			Look.label3d(self, "GATE", hinge + dir * glen / 2.0 + Vector3(0, 2.25, 0), 36)


func _side_point(a: Vector3, along_x: bool, t: float) -> Vector3:
	return Vector3(t, 0, a.z) if along_x else Vector3(a.x, 0, t)


func _fence_run(a: Vector3, along_x: bool, lo: float, hi: float) -> void:
	if hi - lo < 0.05:
		return
	var count := maxi(1, ceili((hi - lo) / 1.5))
	var step := (hi - lo) / count
	for i in count + 1:
		var p := _side_point(a, along_x, lo + i * step)
		Look.box(self, Vector3(0.06, 2.0, 0.06), p + Vector3(0, 1.0, 0), mats.yellow)
	var mid := _side_point(a, along_x, (lo + hi) / 2.0)
	var size := Vector3(hi - lo, 1.8, 0.02) if along_x else Vector3(0.02, 1.8, hi - lo)
	Look.box(self, size, mid + Vector3(0, 1.0, 0), mats.fence)
	var rail := Vector3(hi - lo, 0.04, 0.04) if along_x else Vector3(0.04, 0.04, hi - lo)
	Look.box(self, rail, mid + Vector3(0, 1.92, 0), mats.yellow)


func _light_curtain(a: Vector3, along_x: bool, lo: float, hi: float) -> void:
	for t in [lo, hi]:
		Look.box(self, Vector3(0.07, 1.6, 0.07), _side_point(a, along_x, t) + Vector3(0, 0.8, 0), mats.black)
		Look.box(self, Vector3(0.075, 0.1, 0.075), _side_point(a, along_x, t) + Vector3(0, 1.62, 0), mats.yellow)


func _build_docks() -> void:
	for z in [7.0, -2.9]:
		var x := 19.2
		Look.box(self, Vector3(7.0, 0.1, 2.5), Vector3(x + 3.8, 0.0, z), mats.trailer_floor)
		for side in [-1, 1]:
			Look.box(self, Vector3(7.0, 2.9, 0.08), Vector3(x + 3.8, 1.45, z + side * 1.25), mats.trailer)
		Look.box(self, Vector3(7.0, 0.08, 2.5), Vector3(x + 3.8, 2.9, z), mats.trailer)
		Look.box(self, Vector3(0.08, 2.9, 2.5), Vector3(x + 7.3, 1.45, z), mats.trailer)
		Look.box(self, Vector3(0.12, 0.7, 2.9), Vector3(x - 0.05, 3.05, z), mats.dock_door)
		for side in [-1, 1]:
			Look.box(self, Vector3(0.2, 0.4, 0.25), Vector3(x - 0.25, 0.25, z + side * 1.25), mats.rubber)
			Look.box(self, Vector3(0.12, 3.4, 0.12), Vector3(x - 0.2, 1.7, z + side * 1.45), mats.yellow)
		Look.box(self, Vector3(1.0, 0.03, 2.3), Vector3(x + 0.2, 0.015, z), mats.steel)
		Look.box(self, Vector3(0.1, 0.08, 0.3), Vector3(x - 0.2, 3.6, z - 1.7), mats.green)


func _build_panel() -> void:
	var base := Vector3(-6.2, 0, 2.6)
	Look.box(self, Vector3(0.2, 0.9, 0.2), base + Vector3(0, 0.45, 0), mats.frame)
	Look.box(self, Vector3(1.2, 0.9, 0.35), base + Vector3(0, 1.3, 0), mats.cabinet)
	Look.box(self, Vector3(1.1, 0.8, 0.01), base + Vector3(0, 1.3, 0.18), mats.cabinet)
	Look.label3d(self, "LINE CONTROL", base + Vector3(0, 1.92, 0.19), 40, false)
	var buttons := [
		[DI.PB_START, "START", mats.btn_start, Vector3(-0.35, 1.5, 0.2)],
		[DI.PB_STOP, "STOP", mats.btn_stop, Vector3(0.0, 1.5, 0.2)],
		[DI.PB_RESET, "RESET", mats.btn_reset, Vector3(0.35, 1.5, 0.2)],
	]
	for spec in buttons:
		var bit: int = spec[0]
		_clickable_button(base + spec[3], spec[2], 0.07, spec[1], func(): press(bit))
	Look.box(self, Vector3(0.22, 0.22, 0.04), base + Vector3(0, 1.08, 0.19), mats.yellow)
	_clickable_button(base + Vector3(0, 1.08, 0.23), mats.btn_stop, 0.1, "E-STOP", toggle_estop)
	var tower := base + Vector3(0.45, 1.75, 0)
	Look.cyl(self, 0.025, 0.4, tower + Vector3(0, 0.2, 0), mats.steel)
	var lamps := [[DO.LAMP_RED, 0.62], [DO.LAMP_AMBER, 0.5], [DO.LAMP_GREEN, 0.38]]
	for spec in lamps:
		lamp_meshes[spec[0]] = Look.cyl(self, 0.06, 0.11, tower + Vector3(0, spec[1], 0), mats.lamp_off)


func _clickable_button(pos: Vector3, mat: Material, radius: float, text: String, action: Callable) -> void:
	var body := StaticBody3D.new()
	body.position = pos
	body.rotation = Vector3(PI / 2.0, 0, 0)
	Look.cyl(body, radius, 0.06, Vector3.ZERO, mat)
	var shape := CollisionShape3D.new()
	var cs := CylinderShape3D.new()
	cs.radius = radius
	cs.height = 0.06
	shape.shape = cs
	body.add_child(shape)
	body.input_event.connect(func(_cam, ev, _p, _n, _i):
		if ev is InputEventMouseButton and ev.pressed and ev.button_index == MOUSE_BUTTON_LEFT:
			action.call())
	add_child(body)
	var l := Look.label3d(self, text, pos + Vector3(0, -radius - 0.07, 0.01), 20, false)
	l.pixel_size = 0.004


func _build_hud() -> void:
	var layer := CanvasLayer.new()
	add_child(layer)
	var style := StyleBoxFlat.new()
	style.bg_color = Color(0.05, 0.06, 0.08, 0.78)
	style.set_corner_radius_all(6)
	style.set_content_margin_all(10)
	var panel := PanelContainer.new()
	panel.add_theme_stylebox_override("panel", style)
	panel.position = Vector2(12, 12)
	layer.add_child(panel)
	hud = Label.new()
	hud.add_theme_font_size_override("font_size", 14)
	panel.add_child(hud)
	var help := Label.new()
	help.text = """Plant / operator actions (the PLC decides everything else)
S start  X stop  R reset  E e-stop        F1-F5 camera views
J jam box at scanner     C clear stuck/dropped boxes
O trip motor overload    K reset overload relays
D stick/free pusher      V robot vacuum loss (drops box)
G / B open/close cell 1 / 2 gate        A pause AMR fleet
N pull network cable     1 / 2 empty lane   F random faults
Right-drag orbit, middle-drag pan, wheel zoom.  H hide help"""
	help.add_theme_font_size_override("font_size", 13)
	help_panel = PanelContainer.new()
	help_panel.add_theme_stylebox_override("panel", style)
	help_panel.anchor_top = 1.0
	help_panel.anchor_bottom = 1.0
	help_panel.offset_left = 12
	help_panel.offset_top = -180
	help_panel.offset_bottom = -12
	help_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	help_panel.add_child(help)
	layer.add_child(help_panel)


func _place_camera() -> void:
	var offset := Vector3(0, 0, cam_dist).rotated(Vector3.RIGHT, cam_pitch).rotated(Vector3.UP, cam_yaw)
	camera.position = cam_target + offset
	camera.look_at(cam_target)


func _update_visuals(dt: float) -> void:
	if not cam_goal.is_empty():
		var k := clampf(dt * 3.0, 0.0, 1.0)
		cam_target = cam_target.lerp(cam_goal[0], k)
		cam_dist = lerpf(cam_dist, cam_goal[1], k)
		cam_yaw = lerp_angle(cam_yaw, cam_goal[2], k)
		cam_pitch = lerpf(cam_pitch, cam_goal[3], k)
	_place_camera()
	for b in boxes:
		var y := BELT_TOP + b.height / 2.0
		match b.track:
			Track.PUSH:
				var lane_entry := _track_pos(Track.LANE1, b.length / 2.0 + 0.02)
				b.push_k = maxf(b.push_k, pusher_ext)
				b.node.position = b.push_from.lerp(lane_entry, b.push_k) + Vector3(0, y, 0)
			Track.INFEED, Track.SORTER, Track.LANE1, Track.LANE2:
				b.node.position = _track_pos(b.track, b.s) + Vector3(0, y, 0)
				b.node.rotation.y = -PI / 2.0 if b.track == Track.LANE1 else 0.0
	for bit in eye_beams:
		eye_beams[bit].material_override = mats.beam_blocked if _eye_blocked(bit) != null else mats.beam_ok
	for track in motor_leds:
		var running := _motor_running(track)
		motor_leds[track].material_override = mats.green if running else mats.lamp_off
		if running:
			var bm: StandardMaterial3D = belt_mats[track]
			bm.uv1_offset.x = fposmod(bm.uv1_offset.x - BELT_SPEED * dt / 2.0, 1.0)
	var lamp_mat := {DO.LAMP_GREEN: mats.green, DO.LAMP_AMBER: mats.amber, DO.LAMP_RED: mats.red}
	for bit in lamp_meshes:
		lamp_meshes[bit].material_override = lamp_mat[bit] if _out(bit) else mats.lamp_off
	pusher_plate.position.z = -0.55 + pusher_ext * 1.0
	_update_hud()


func _update_hud() -> void:
	var ir := plc_ir
	var faults: Array[String] = []
	for code in IoMap.FAULT_BIT:
		if IoMap.bit(ir[IR.FAULT_BITS], IoMap.FAULT_BIT[code]):
			faults.append(str(code))
	var conn := "ONLINE" if client.is_online() and not comms_cut else "OFFLINE (%s)" % client.last_error
	var uptime: int = ir[IR.UPTIME_LO] | (ir[IR.UPTIME_HI] << 16)
	var plant_faults: Array[String] = []
	if estop_pressed: plant_faults.append("e-stop pressed")
	if ol_infeed: plant_faults.append("infeed OL tripped")
	if ol_sorter: plant_faults.append("sorter OL tripped")
	if diverter_stuck: plant_faults.append("pusher stuck")
	if boxes.any(func(x): return x.stuck): plant_faults.append("box jammed")
	if boxes.any(func(x): return x.track == Track.DROPPED): plant_faults.append("box dropped in cell")
	if jam_armed: plant_faults.append("jam armed")
	if fleet_paused: plant_faults.append("AMR fleet paused")
	if comms_cut: plant_faults.append("cable pulled")
	var lines: Array = [
		"PLC %s:%d  %s" % [client.host, client.port, conn],
		"State: %s    First fault: %d %s" % [IoMap.state_name(ir[IR.PACKML_STATE]), ir[IR.FIRST_FAULT], IoMap.FAULT_TEXT.get(ir[IR.FIRST_FAULT], "?")],
		"Active faults: %s" % (", ".join(PackedStringArray(faults)) if faults else "none"),
		"Sorted  lane 1: %d  lane 2: %d  no-read: %d  jams: %d  uptime: %d s" % [ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT], ir[IR.NOREAD_COUNT], ir[IR.JAM_COUNT], uptime],
	]
	for n in cells:
		var c: Dictionary = cells[n]
		lines.append("Cell %d  robot %s  cart %d/%d  gate %s  AMR %s" % [n, c["robot"].status_text(), ir[IR.CART1_COUNT + n - 1],
			CELLS[n].capacity, "closed" if c["gate_closed"] else "OPEN", c["amr"].status_text()])
	lines.append("Carts shipped: %d    Plant: %s" % [ir[IR.CARTS_SHIPPED], ", ".join(PackedStringArray(plant_faults)) if plant_faults else "normal"])
	lines.append("")
	lines.append_array(event_log)
	hud.text = "\n".join(PackedStringArray(lines))


# ================================================== collision verification
## Every box is a solid. Flags any two boxes (on belts, held by a robot, or
## stacked on carts) whose volumes overlap by more than 1 cm.
func _box_where(id: int) -> String:
	for b in boxes:
		if b.id == id:
			return ["infeed", "sorter", "lane1", "lane2", "push", "robot", "dropped"][b.track]
	return "cart"


func _check_overlaps() -> void:
	var nodes := get_tree().get_nodes_in_group("shipping_box")
	var obbs: Array[Dictionary] = []
	for node: Node3D in nodes:
		if not node.is_inside_tree() or node.is_queued_for_deletion():
			continue
		var id: int = node.get_meta("id")
		var dropped := boxes.any(func(x): return x.id == id and x.track == Track.DROPPED)
		if dropped:
			continue  # a dropped box is a fault scenario, it may land anywhere
		var size: Vector3 = node.get_meta("size")
		var basis := node.global_basis.orthonormalized()
		var p := node.global_position
		obbs.append({"id": id, "c": Vector2(p.x, p.z), "y0": p.y - size.y / 2.0, "y1": p.y + size.y / 2.0,
			"ax": Vector2(basis.x.x, basis.x.z).normalized(), "az": Vector2(basis.z.x, basis.z.z).normalized(),
			"hx": size.x / 2.0, "hz": size.z / 2.0})
	for i in obbs.size():
		for j in range(i + 1, obbs.size()):
			if _obb_overlap(obbs[i], obbs[j], 0.01):
				var ids := [obbs[i].id, obbs[j].id]
				overlap_count += 1
				var key := "%d-%d" % [mini(ids[0], ids[1]), maxi(ids[0], ids[1])]
				if not overlap_pairs.has(key):
					var desc := "t=%.2f box %d (%s) overlaps box %d (%s)" % [sim_time, ids[0], _box_where(ids[0]), ids[1], _box_where(ids[1])]
					overlap_pairs[key] = desc
					if overlap_pairs.size() <= 12:
						print("OVERLAP ", desc)


## Boxes only ever rotate about Y: separating-axis test on the XZ rectangles
## plus a height-interval check. tol = allowed penetration per side.
func _obb_overlap(a: Dictionary, b: Dictionary, tol: float) -> bool:
	if a.y1 - tol <= b.y0 or b.y1 - tol <= a.y0:
		return false
	var d: Vector2 = b.c - a.c
	for axis: Vector2 in [a.ax, a.az, b.ax, b.az]:
		var ra: float = a.hx * absf(a.ax.dot(axis)) + a.hz * absf(a.az.dot(axis))
		var rb: float = b.hx * absf(b.ax.dot(axis)) + b.hz * absf(b.az.dot(axis))
		if absf(d.dot(axis)) >= ra + rb - tol:
			return false
	return true


func _soak_step() -> void:
	if not fleet_paused and sim_time > soak_len / 3.0:
		fleet_paused = true
		_log("SOAK: AMR fleet down, lanes will back up")
	if sim_time > soak_len:
		var held: bool = plc_ir[IR.PACKML_STATE] == IoMap.PackML.HELD
		print("SOAK done: %.0f s, state %s (first fault %d), lane1=%d lane2=%d, boxes on line %d, overlapping pairs %d" % [
			sim_time, IoMap.state_name(plc_ir[IR.PACKML_STATE]), plc_ir[IR.FIRST_FAULT], plc_ir[IR.LANE1_COUNT],
			plc_ir[IR.LANE2_COUNT], boxes.size(), overlap_pairs.size()])
		soak_len = 0.0
		get_tree().quit(0 if overlap_pairs.is_empty() and held else 1)


# ====================================================== headless autotest
# Drives the plant like an operator and checks the PLC responds. Exit 0 = pass.
var _at_stage := 0
var _at_mark := 0.0
var _at_cell := 0


func _at(msg: String) -> void:
	print("AUTOTEST ", msg)


func _at_next() -> void:
	_at_stage += 1
	_at_mark = sim_time


func _autotest_step() -> void:
	var state: int = plc_ir[IR.PACKML_STATE]
	var fault: int = plc_ir[IR.FIRST_FAULT]
	var t := sim_time - _at_mark
	match _at_stage:
		0:
			if client.is_online() and sim_time - plc_hb_changed_at < 0.2 and sim_time > 1.0:
				_at("link up, PLC state %s fault %d" % [IoMap.state_name(state), fault])
				press(DI.PB_RESET)
				_at_next()
			elif sim_time > 10.0:
				_autotest_end(false, "no PLC link: " + client.last_error)
		1:
			if t > 1.6:
				if state != IoMap.PackML.STOPPED:
					_autotest_end(false, "reset did not reach STOPPED (%s)" % IoMap.state_name(state)); return
				press(DI.PB_START)
				_at_next()
		2:
			if t > 2.6:
				if state != IoMap.PackML.EXECUTE:
					_autotest_end(false, "start did not reach EXECUTE"); return
				_at("EXECUTE reached; running until a full cart has shipped")
				_at_next()
		3:
			if state != IoMap.PackML.EXECUTE:
				_autotest_end(false, "left EXECUTE: fault %d" % fault); return
			if plc_ir[IR.CARTS_SHIPPED] >= 1 and plc_ir[IR.LANE1_COUNT] > 0 and plc_ir[IR.LANE2_COUNT] > 0:
				_at("after %.0f s: lane1=%d lane2=%d cart1=%d cart2=%d shipped=%d" % [t, plc_ir[IR.LANE1_COUNT], plc_ir[IR.LANE2_COUNT],
					plc_ir[IR.CART1_COUNT], plc_ir[IR.CART2_COUNT], plc_ir[IR.CARTS_SHIPPED]])
				var wrong := boxes.filter(func(x): return (x.track == Track.LANE1 and x.kind != IoMap.BoxType.SMALL) or (x.track == Track.LANE2 and x.kind == IoMap.BoxType.SMALL)).size()
				if wrong > 0:
					_autotest_end(false, "%d box(es) in the wrong lane" % wrong); return
				toggle_estop()
				_at_next()
			elif t > 150.0:
				_autotest_end(false, "no cart shipped within 150 s (shipped=%d)" % plc_ir[IR.CARTS_SHIPPED])
		4:
			if t > 0.5:
				if state != IoMap.PackML.ABORTED or fault != IoMap.Fault.ESTOP:
					_autotest_end(false, "e-stop not detected"); return
				if outputs & ((1 << DO.M_INFEED) | (1 << DO.M_SORTER)) or cell_do & ((1 << CellDO.R1_ENABLE) | (1 << CellDO.R2_ENABLE)):
					_autotest_end(false, "motors or robots still enabled after e-stop"); return
				_at("e-stop -> ABORTED, fault 100, motors and robots disabled")
				toggle_estop()
				press(DI.PB_RESET)
				_at_next()
		5:
			if t > 1.6:
				press(DI.PB_START)
				_arm_vacuum_fault()
				_at_next()
		6:
			if state == IoMap.PackML.ABORTED:
				if fault != IoMap.Fault.ROBOT1_FAULT and fault != IoMap.Fault.ROBOT2_FAULT:
					_autotest_end(false, "expected robot fault 600/601, got %d" % fault); return
				_at_cell = 1 if fault == IoMap.Fault.ROBOT1_FAULT else 2
				_at("vacuum loss -> fault %d after %.1f s" % [fault, t])
				for n in cells:
					cells[n]["robot"].vacuum_fail_armed = false
				press(DI.PB_RESET)  # box still in the cell: robot stays faulted
				_at_next()
			elif t > 40.0:
				_autotest_end(false, "robot fault not detected")
		7:
			if t > 1.8:
				if state != IoMap.PackML.ABORTED:
					_autotest_end(false, "line recovered with the dropped box still in the cell"); return
				_at("reset refused while dropped box is in cell %d" % _at_cell)
				toggle_gate(_at_cell)
				clear_boxes()
				toggle_gate(_at_cell)
				press(DI.PB_RESET)
				_at_next()
		8:
			if t > 1.8:
				if state != IoMap.PackML.STOPPED:
					_autotest_end(false, "recovery reset did not reach STOPPED (%s, fault %d)" % [IoMap.state_name(state), fault]); return
				_at("cell cleared, robot reset, line STOPPED")
				press(DI.PB_START)
				jam_armed = true
				_at_next()
		9:
			if state == IoMap.PackML.ABORTED:
				if fault != IoMap.Fault.JAM_SCANNER:
					_autotest_end(false, "expected jam 201, got %d" % fault); return
				_at("injected jam -> fault 201 after %.1f s" % t)
				_autotest_end(true, "")
			elif t > 20.0:
				_autotest_end(false, "jam not detected")


func _autotest_end(ok: bool, why: String) -> void:
	_at("collision check: %d overlapping pair(s), %d pair-frames" % [overlap_pairs.size(), overlap_count])
	if ok and not overlap_pairs.is_empty():
		ok = false
		why = "boxes interpenetrated (see OVERLAP lines)"
	_at("PASS" if ok else "FAIL: " + why)
	autotest = false
	get_tree().quit(0 if ok else 1)
