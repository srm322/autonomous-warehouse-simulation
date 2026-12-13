## Plant simulation: building, conveyors, boxes, sensors, robot cells, AMRs, docks.
##
## No line control logic lives here. Each physics tick the plant
##   1. moves boxes on whichever belts the PLC is running and positions the
##      pushers, singulation blades and merge transfer the PLC commands,
##   2. steps the robot controllers and the AMR fleet (vendor systems, see
##      docs/io_map.md "Robot cells and AMR carts"),
##   3. writes sensor and status words to the PLC (FC16 HR0-6) and reads its
##      outputs back (FC4 IR0-17).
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
const SortDI := IoMap.SortDI

# ----------------------------------------------------------------- tuning
const BELT_SPEED := 1.2          # m/s, all belts except the pick zones
const PICK_SPEED := 2.4          # m/s, pick-zone conveyors run faster to open a gap at the blade
const BELT_TOP := 0.85
const BOX_GAP := 0.03
const INDUCT_GAP := 0.45         # metered gap when a box goes onto the sorter: every box gets its own photo-eye edge
const SPAWN_INTERVAL := 2.0
const MAX_BOXES := 80
const PUSHER_STROKE_TIME := 0.25
const BUTTON_HOLD := 0.25
const PLC_WATCHDOG := 1.0
const RANDOM_FAULT_MTBF := 150.0
const CART_DECK_TOP := 0.48
const PICK_CLEARANCE := 0.6
const MERGE_S := 4.8             # where the loop rejoins the infeed (x = -6)
const MERGE_WINDOW := [3.5, 5.4] # infeed span that must be clear to merge
const MERGE_TIME := 0.5
const SUPPLY_LOAD_TIME := 2.0    # supply robot takes on a new empty cart in the yard

enum Track { INDUCT, INFEED, SORTER, LANE1, PICK1, LANE2, PICK2, RECIRC_A, RECIRC_B, RECIRC_C, PUSH, ROBOT, DROPPED }
const TRACK_NAMES := ["induct", "infeed", "sorter", "lane1", "pick1", "lane2", "pick2", "recirc_a", "recirc_b", "recirc_c", "push", "robot", "dropped"]
const BELTS := [Track.INDUCT, Track.INFEED, Track.SORTER, Track.LANE1, Track.PICK1, Track.LANE2, Track.PICK2, Track.RECIRC_A, Track.RECIRC_B, Track.RECIRC_C]
const TRACKS := {
	Track.INDUCT: {"start": Vector3(-16, 0, 0), "dir": Vector3(1, 0, 0), "length": 5.2, "motor": DO.M_INDUCT, "next": Track.INFEED},
	Track.INFEED: {"start": Vector3(-10.8, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.8, "motor": DO.M_INFEED, "next": Track.SORTER},
	# the sorter runs faster than the infeed so boxes speed up as they come aboard and gaps open
	Track.SORTER: {"start": Vector3(-2, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.0, "motor": DO.M_SORTER, "next": Track.LANE2, "speed": 1.8},
	Track.LANE1: {"start": Vector3(3.5, 0, 0.55), "dir": Vector3(0, 0, 1), "length": 5.8, "motor": DO.M_LANE1, "next": Track.PICK1, "gate": 1},
	Track.PICK1: {"start": Vector3(3.5, 0, 6.35), "dir": Vector3(0, 0, 1), "length": 1.2, "motor": DO.M_LANE1, "next": -1, "speed": PICK_SPEED, "rollers": true},
	Track.LANE2: {"start": Vector3(6, 0, 0), "dir": Vector3(1, 0, 0), "length": 5.8, "motor": DO.M_LANE2, "next": Track.PICK2, "gate": 2},
	Track.PICK2: {"start": Vector3(11.8, 0, 0), "dir": Vector3(1, 0, 0), "length": 1.2, "motor": DO.M_LANE2, "next": -1, "speed": PICK_SPEED, "rollers": true},
	Track.RECIRC_A: {"start": Vector3(5.0, 0, -0.55), "dir": Vector3(0, 0, -1), "length": 2.05, "motor": DO.M_RECIRC, "next": Track.RECIRC_B},
	Track.RECIRC_B: {"start": Vector3(5.0, 0, -2.6), "dir": Vector3(-1, 0, 0), "length": 11.0, "motor": DO.M_RECIRC, "next": Track.RECIRC_C},
	Track.RECIRC_C: {"start": Vector3(-6.0, 0, -2.6), "dir": Vector3(0, 0, 1), "length": 2.0, "motor": DO.M_RECIRC, "next": -1},
}
const BELT_NAMES := {Track.INDUCT: "INDUCT", Track.INFEED: "INFEED", Track.SORTER: "SORTER", Track.LANE1: "LANE 1  small",
	Track.PICK1: "PICK ZONE 1", Track.LANE2: "LANE 2  large / no-read", Track.PICK2: "PICK ZONE 2", Track.RECIRC_B: "RECIRCULATION"}

# Photo-eyes: [register word, bit, track, s]
const W_DI := 0
const W_SORT := 6
const EYES := [
	[W_DI, DI.PE_INFEED, Track.INFEED, 7.3],
	[W_DI, DI.PE_SCANNER, Track.SORTER, 2.0],
	[W_DI, DI.PE_DIVERTER, Track.SORTER, 5.75],
	[W_SORT, SortDI.PE_DIVERTER2, Track.SORTER, 7.25],
	[W_DI, DI.PE_LANE1_ENTRY, Track.LANE1, 0.6],
	[W_DI, DI.PE_LANE2_ENTRY, Track.LANE2, 0.6],
	[W_DI, DI.LANE1_FULL, Track.LANE1, 0.8],   # covers the landing zone: blocked = no room for another box
	[W_DI, DI.LANE2_FULL, Track.LANE2, 0.8],
	[W_DI, DI.PE_LANE1_PICK, Track.PICK1, 0.9],
	[W_DI, DI.PE_LANE2_PICK, Track.PICK2, 0.9],
	[W_SORT, SortDI.PE_RECIRC_ENTRY, Track.RECIRC_A, 0.6],
	[W_SORT, SortDI.PE_RECIRC_FULL, Track.RECIRC_A, 1.4],
	[W_SORT, SortDI.PE_MERGE, Track.RECIRC_C, 1.7],
]

# Pushers on the sorter: s = pusher centre, side = where the cylinder sits (-1: -z side pushing +z)
const PUSHERS := [
	{"s": 5.5, "side": -1.0, "dest": Track.LANE1, "out": DO.DIVERTER_EXTEND, "name": "PUSHER 1"},
	{"s": 7.0, "side": 1.0, "dest": Track.RECIRC_A, "out": DO.DIVERTER2_EXTEND, "name": "PUSHER 2"},
]

## Palletizing cells, their empty-cart lanes, supply robots and docks. Routes are the fleet manager's paths.
const CELLS := {
	1: {
		"accum": Track.LANE1, "lane": Track.PICK1, "capacity": IoMap.CART1_CAPACITY,
		"robot": Vector3(1.9, 0, 7.3), "home_dir": Vector3(1, 0, 1),
		"cart": Vector3(1.9, 0, 8.75), "park": Vector3(1.9, 0, 10.6),
		"to_staging": [Vector3(1.9, 0, 10.6), Vector3(16.8, 0, 10.6), Vector3(16.8, 0, 7.0)],
		"staging": Vector3(18.2, 0, 7.0), "staging_back": Vector3(16.8, 0, 7.0),
		"slots": [Vector3(12.6, 0, 8.8), Vector3(13.9, 0, 8.8), Vector3(15.2, 0, 8.8)],
		"to_slots": [Vector3(16.8, 0, 10.6)], "cell_row": 10.6, "supply_row": 5.6,
		"supply_home": Vector3(27.0, 0, 2.0), "supply_entry": [Vector3(17.8, 0, 2.0), Vector3(17.8, 0, 5.6)],
		"tug_home": Vector3(26.0, 0, 7.0), "trailer_drop": Vector3(24.6, 0, 7.0),
		"columns": [Vector2(-0.27, -0.27), Vector2(0.27, -0.27), Vector2(-0.27, 0.27), Vector2(0.27, 0.27)],
		"fence": Rect2(0.3, 6.1, 4.2, 3.6),
		"openings": [["n", 3.0, 4.0], ["s", 1.15, 2.65]],
		"gate": ["w", 7.3, 8.5],
	},
	2: {
		"accum": Track.LANE2, "lane": Track.PICK2, "capacity": IoMap.CART2_CAPACITY,
		"robot": Vector3(12.75, 0, -1.45), "home_dir": Vector3(1, 0, 0),
		"cart": Vector3(12.75, 0, -2.9), "park": Vector3(12.75, 0, -4.7),
		"to_staging": [Vector3(12.75, 0, -4.7), Vector3(16.8, 0, -4.7), Vector3(16.8, 0, -2.9)],
		"staging": Vector3(18.2, 0, -2.9), "staging_back": Vector3(16.8, 0, -2.9),
		"slots": [Vector3(12.6, 0, -6.3), Vector3(13.9, 0, -6.3), Vector3(15.2, 0, -6.3)],
		"to_slots": [Vector3(16.8, 0, -4.7)], "cell_row": -4.7, "supply_row": -7.45,
		"supply_home": Vector3(14.0, 0, -15.0), "supply_entry": [Vector3(14.0, 0, -7.45)],
		"tug_home": Vector3(26.0, 0, -2.9), "trailer_drop": Vector3(24.6, 0, -2.9),
		"columns": [Vector2(0, -0.31), Vector2(0, 0.31)],
		"fence": Rect2(11.2, -3.9, 3.2, 4.65),
		"openings": [["w", -0.5, 0.5], ["n", 12.0, 13.5]],
		"gate": ["e", -2.2, -1.0],
	},
}

const CAMERAS := {
	KEY_F1: [Vector3(4.5, 0, 1.5), 30.0, -0.45, -0.8],
	KEY_F2: [Vector3(-1.0, 1.0, 0.0), 10.0, -0.35, -0.5],
	KEY_F3: [Vector3(2.6, 0.8, 7.6), 8.5, -0.9, -0.55],
	KEY_F4: [Vector3(12.6, 0.8, -1.6), 8.5, -0.5, -0.55],
	KEY_F5: [Vector3(18.0, 1.0, 2.0), 15.0, -1.2, -0.5],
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
	var reserved := false
	var pick_lane := -1
	var cell := 0
	var push_from := Vector3.ZERO
	var push_dest := -1
	var push_k := 0.0
	var merge_from := Vector3.ZERO
	var merge_k := 1.0
	var merge_c_s := 0.0     # where the merging box sat on the loop end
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
var pusher_stuck := false
var jam_armed := false
var random_faults := false
var fleet_paused := false
var pusher_ext: Array[float] = [0.0, 0.0]
var pusher_cmd_last: Array[bool] = [false, false]
var gate_up := {1: true, 2: true}
var sim_time := 0.0
var event_log: Array[String] = []
var carts_loaded := 0
var double_releases := 0

## per cell runtime: robot, amr, cart, gate_closed, job, gate_pivot, gate_sign,
## slots [{pos, cart, incoming}], supply, tug, staging
var cells := {}

# visuals
var eye_beams: Array = []
var motor_leds := {}
var belt_mats := {}
var lamp_meshes := {}
var pusher_plates: Array[Node3D] = []
var blades := {}
var merge_plate: Node3D
var hud: Label
var help_panel: Control
var camera: Camera3D
var cam_target := Vector3(4.5, 0, 1.5)
var cam_dist := 30.0
var cam_yaw := -0.45
var cam_pitch := -0.8
var cam_goal: Array = []

# verification / logging options (see README)
var autotest := false
var check_collisions := false
var overlap_count := 0
var overlap_pairs := {}
var status_every := 0.0
var snapshot_every := 0.0
var snapshot_dir := ""
var _next_status := 0.0
var _next_snapshot := 0.0
var soak_len := 0.0
var soak_saw_suspend := false
var soak_saw_resume := false
var soak_saw_abort := false
var screenshot_path := ""
var screenshot_after := 8.0


func _ready() -> void:
	var args := _user_args()
	var host: String = args.get("host", IoMap.DEFAULT_HOST)
	var port := int(args.get("port", IoMap.DEFAULT_PORT))
	autotest = args.has("autotest")
	status_every = float(args.get("status-every", 0.0))
	snapshot_every = float(args.get("snapshot-every", 0.0))
	snapshot_dir = str(args.get("snapshot-dir", ""))
	_next_status = status_every
	_next_snapshot = snapshot_every
	soak_len = float(args.get("soak", 0.0))
	check_collisions = autotest or soak_len > 0.0 or args.has("check-collisions")
	screenshot_path = str(args.get("screenshot", ""))
	screenshot_after = float(args.get("after", 8.0))
	if args.has("camera"):
		var keys := [KEY_F1, KEY_F2, KEY_F3, KEY_F4, KEY_F5]
		_set_camera(CAMERAS[keys[clampi(int(args["camera"]) - 1, 0, 4)]], true)
	if args.has("autostart") or soak_len > 0.0:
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
	_move_pushers(dt)
	_update_gates()
	_update_merge(dt)
	_move_boxes(dt)
	_spawn(dt)
	_step_cells(dt)
	_exchange_io()
	_update_visuals(dt)
	if check_collisions:
		_check_overlaps()
		for n in CELLS:
			var in_zone := boxes.filter(func(x): return x.track == CELLS[n].lane).size()
			if in_zone > 1:
				double_releases += 1
	if autotest:
		_autotest_step()
	if soak_len > 0.0:
		_soak_step()
	if status_every > 0.0 and sim_time >= _next_status:
		_next_status += status_every
		_print_status()
	if snapshot_every > 0.0 and snapshot_dir != "" and sim_time >= _next_snapshot:
		_next_snapshot += snapshot_every
		var path := "%s/snap_%04d.png" % [snapshot_dir, int(sim_time)]
		get_viewport().get_texture().get_image().save_png(path)
		print("SNAPSHOT ", path)
	if screenshot_path != "" and sim_time > screenshot_after:
		get_viewport().get_texture().get_image().save_png(screenshot_path)
		print("Saved screenshot to ", screenshot_path)
		screenshot_path = ""
		get_tree().quit()


func _out(bit: int) -> bool:
	return IoMap.bit(outputs, bit)


func _cell_out(n: int, cell1_bit: int) -> bool:
	return IoMap.bit(cell_do, cell1_bit + IoMap.CELL_BIT_OFFSET[n])


## Plant-side watchdog: drives, blades and robots drop out when the PLC stops talking.
func _update_outputs() -> void:
	var hb: int = plc_ir[IR.PLC_HEARTBEAT]
	if hb != plc_hb_last:
		plc_hb_last = hb
		plc_hb_changed_at = sim_time
	plc_alive = client.is_online() and not comms_cut and sim_time - plc_hb_changed_at < PLC_WATCHDOG
	outputs = plc_ir[IR.PLC_DO] if plc_alive else 0
	cell_do = plc_ir[IR.CELL_DO] if plc_alive else 0


func _speed(track: int) -> float:
	return float(TRACKS[track].get("speed", BELT_SPEED))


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


# ---------------------------------------------------------- pushers, gates, merge
func _move_pushers(dt: float) -> void:
	var step := dt / PUSHER_STROKE_TIME
	for i in PUSHERS.size():
		var p: Dictionary = PUSHERS[i]
		var cmd := _out(p.out) and not (i == 0 and pusher_stuck)
		var stroke_start := cmd and not pusher_cmd_last[i]
		pusher_cmd_last[i] = cmd
		pusher_ext[i] = clampf(pusher_ext[i] + (step if cmd else -step), 0.0, 1.0)
		if stroke_start:
			# the plate only takes the one box centred in front of it when the stroke begins
			var best: Box = null
			for b in boxes:
				if b.track == Track.SORTER and absf(b.s - p.s) < 0.3 and not b.stuck:
					if best == null or absf(b.s - p.s) < absf(best.s - p.s):
						best = b
			if best != null:
				best.track = Track.PUSH
				best.push_from = _track_pos(Track.SORTER, best.s)
				best.push_dest = p.dest
				best.push_k = 0.0
		for b in boxes:
			if b.track == Track.PUSH and b.push_dest == p.dest:
				b.push_k = maxf(b.push_k, pusher_ext[i])
				if b.push_k >= 0.99 and _room_at_entry(p.dest, b.length):
					b.track = p.dest
					b.s = b.length / 2.0 + 0.02


## A box is over the blade line between a lane and its pick zone.
func _gate_spanned(n: int) -> bool:
	var accum: int = CELLS[n].accum
	var pick: int = CELLS[n].lane
	var length: float = TRACKS[accum].length
	for b in boxes:
		if b.track == accum and b.s + b.length / 2.0 > length + 0.005:
			return true
		if b.track == pick and b.s - b.length / 2.0 < -0.005:
			return true
	return false


func _update_gates() -> void:
	for n in CELLS:
		if _cell_out(n, CellDO.GATE1_RELEASE):
			gate_up[n] = false
		elif not gate_up[n] and not _gate_spanned(n):
			gate_up[n] = true  # blade can only rise into an empty gap


## Plant side of the merge: the transfer only moves when commanded and the infeed window is clear.
func _merge_window_clear() -> bool:
	for b in boxes:
		if b.track == Track.INFEED and b.s + b.length / 2.0 > MERGE_WINDOW[0] and b.s - b.length / 2.0 < MERGE_WINDOW[1]:
			return false
	return true


func _update_merge(dt: float) -> void:
	for b in boxes:
		if b.merge_k < 1.0:
			b.merge_k = minf(1.0, b.merge_k + dt / MERGE_TIME)
	if not _out(DO.MERGE_RELEASE) or not _motor_running(Track.INFEED) or not _merge_window_clear():
		return
	var spec: Dictionary = TRACKS[Track.RECIRC_C]
	for b in boxes:
		if b.track == Track.RECIRC_C and b.s >= spec.length - b.length / 2.0 - 0.05:
			b.merge_from = b.node.position
			b.merge_c_s = b.s
			b.merge_k = 0.0
			b.track = Track.INFEED
			b.s = MERGE_S
			_log("Merge: box %d rejoins the infeed" % b.id)
			return


# ------------------------------------------------------------------ belts
func _move_boxes(dt: float) -> void:
	for track in [Track.PICK1, Track.PICK2, Track.LANE1, Track.LANE2, Track.RECIRC_C, Track.RECIRC_B, Track.RECIRC_A, Track.SORTER, Track.INFEED, Track.INDUCT]:
		# a box the robot has gripped stays an obstacle in the pick zone until it is lifted clear
		# entries: [s, length, box riding this belt or null for a fixed obstacle]. Obstacles are
		# boxes no longer riding the belt but still physically on it (being lifted, pushed, merged).
		var entries: Array = []
		for x in boxes:
			if x.track == track:
				entries.append([x.s, x.length, x])
			else:
				var os := _obstacle_s(x, track)
				if os < INF:
					entries.append([os, x.length, null])
		for po in _plate_obstacles(track):
			entries.append([po[0], po[1], null])
		entries.sort_custom(func(p, q): return p[0] > q[0])
		var running := _motor_running(track)
		var spec: Dictionary = TRACKS[track]
		var gated: bool = spec.has("gate") and gate_up[spec.gate]
		var ahead_s := INF
		var ahead_len := 0.0
		for e in entries:
			var b: Box = e[2]
			if b != null and running and not b.stuck:
				var target := b.s + _speed(track) * dt
				if ahead_s < INF:
					target = minf(target, ahead_s - ahead_len / 2.0 - BOX_GAP - b.length / 2.0)
				elif spec.next == -1 or gated:
					target = minf(target, spec.length - b.length / 2.0)  # end stop or raised blade
				else:
					var rear := _rear_on(spec.next)
					if rear < INF:
						if _perpendicular(track, spec.next) and rear < 0.45:
							# 90-degree transfer: the turning box still sits across this belt, so stop
							# clear of its side (half the widest box + margin) until it has moved off
							target = minf(target, spec.length - 0.35 - BOX_GAP - b.length / 2.0)
						else:
							var g := INDUCT_GAP if spec.next == Track.SORTER else BOX_GAP
							target = minf(target, spec.length + rear - g - b.length / 2.0)
				b.s = maxf(b.s, target)
				if spec.next != -1 and not gated and b.s >= spec.length:
					var nxt: int = spec.next
					if _motor_running(nxt) and _room_at_entry(nxt, b.length):
						b.track = nxt
						b.s -= spec.length
					else:
						b.s = spec.length
			ahead_s = b.s if b != null else float(e[0])
			ahead_len = e[1]


## An extended pusher plate lies across the sorter: [s, length] or [] when retracted.
func _plate_obstacles(track: int) -> Array:
	var out: Array = []
	if track == Track.SORTER:
		for i in PUSHERS.size():
			if pusher_ext[i] > 0.3:
				out.append([float(PUSHERS[i].s), 0.9])
	return out


## Where box x still physically occupies `track` although it no longer rides it, or INF.
func _obstacle_s(x: Box, track: int) -> float:
	if x.track == Track.ROBOT and x.pick_lane == track and not _lifted_clear(x):
		return x.s
	if x.track == Track.PUSH and track == Track.SORTER and x.push_k < 0.9:
		return x.s
	if track == Track.RECIRC_C and x.track == Track.INFEED and x.merge_k < 0.85:
		return x.merge_c_s
	return INF


func _perpendicular(a: int, b: int) -> bool:
	return absf((TRACKS[a].dir as Vector3).dot(TRACKS[b].dir)) < 0.5


func _lifted_clear(b: Box) -> bool:
	return b.node.global_position.y - b.height / 2.0 > BELT_TOP + PICK_CLEARANCE


func _rear_on(track: int) -> float:
	var rear := INF
	for b in boxes:
		if b.track == track:
			rear = minf(rear, b.s - b.length / 2.0)
		else:
			var os := _obstacle_s(b, track)
			if os < INF:
				rear = minf(rear, os - b.length / 2.0)
	return rear


func _push_pending(dest: int) -> bool:
	return boxes.any(func(x): return x.track == Track.PUSH and x.push_dest == dest)


func _room_at_entry(track: int, length: float) -> bool:
	for b in boxes:
		if b.track == track and b.s - b.length / 2.0 < length + BOX_GAP:
			return false
	return true


func _spawn(dt: float) -> void:
	spawn_timer -= dt
	if spawn_timer > 0.0 or not _motor_running(Track.INDUCT) or boxes.size() >= MAX_BOXES:
		return
	var r := randf()
	var kind: int = IoMap.BoxType.SMALL if r < 0.45 else (IoMap.BoxType.LARGE if r < 0.9 else IoMap.BoxType.NONE)
	var small := kind == IoMap.BoxType.SMALL or (kind == IoMap.BoxType.NONE and randf() < 0.5)
	var length := 0.5 if small else 0.8
	if not _room_at_entry(Track.INDUCT, length):
		return
	spawn_timer = SPAWN_INTERVAL
	var b := Box.new()
	b.id = next_box_id
	next_box_id = (next_box_id % 65535) + 1
	b.kind = kind
	b.length = length
	b.width = 0.5 if small else 0.6
	b.height = 0.35 if small else 0.5
	b.track = Track.INDUCT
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


func _eye_blocked(i: int) -> Box:
	var e: Array = EYES[i]
	for b in boxes:
		if b.track == e[2] and absf(b.s - e[3]) < b.length / 2.0:
			return b
	return null


func _eye_index(word: int, bit: int) -> int:
	for i in EYES.size():
		if EYES[i][0] == word and EYES[i][1] == bit:
			return i
	return -1


# ============================================================ robot cells and fleet
func _step_cells(dt: float) -> void:
	for n in cells:
		var c: Dictionary = cells[n]
		var robot = c["robot"]
		robot.enable = _cell_out(n, CellDO.R1_ENABLE)
		robot.pick_req = _cell_out(n, CellDO.R1_PICK_REQ)
		robot.reset_cmd = _cell_out(n, CellDO.R1_RESET)
		robot.gate_closed = c["gate_closed"]
		robot.step(dt, _dropped_in_cell(n))
		for key in ["amr", "supply", "tug"]:
			c[key].paused = fleet_paused
		_fleet_dispatch(n)
		for key in ["amr", "supply", "tug"]:
			c[key].step(dt)
		var pivot: Node3D = c["gate_pivot"]
		var target: float = (0.0 if c["gate_closed"] else 1.4) * float(c["gate_sign"])
		pivot.rotation.y = move_toward(pivot.rotation.y, target, dt * 2.5)


func _dropped_in_cell(n: int) -> bool:
	return boxes.any(func(x): return x.track == Track.DROPPED and x.cell == n)


## Fleet manager: cell AMR answers swap requests, supply robot keeps the empty lane stocked,
## dock robot hauls full carts from staging into the trailer.
func _fleet_dispatch(n: int) -> void:
	if fleet_paused:
		return
	var c: Dictionary = cells[n]
	if _cell_out(n, CellDO.CART1_SWAP_REQ) and not c["job"] and c["amr"].idle() and c["cart"] != null:
		_start_swap_job(n)
	var supply = c["supply"]
	if supply.idle() and supply.cargo != null:
		for slot: Dictionary in c["slots"]:
			if slot["cart"] == null and not slot["incoming"]:
				_start_supply_job(n, slot)
				break
	var tug = c["tug"]
	if tug.idle() and c["staging"] != null:
		_start_tug_job(n)


func _start_swap_job(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var amr = c["amr"]
	var full: Cart = c["cart"]
	c["job"] = true
	_log("AMR %d: swap request from cell %d, taking the full cart to dock %d" % [n, n, n])
	amr.move([spec.cart], "to full cart")
	amr.lift(full.node, func(): c["cart"] = null)
	amr.move(spec.to_staging, "to dock %d" % n)
	amr.wait_until(func(): return c["staging"] == null, "waiting for dock staging")
	amr.move([spec.staging], "into dock staging")
	amr.lower(func(_node): c["staging"] = full)
	amr.move([spec.staging_back], "leaving dock")
	amr.wait_until(func(): return c["slots"].any(func(s): return s["cart"] != null and not s["taken"]), "waiting for an empty cart")
	amr.call_fn(func(): _plan_fetch_empty(n), "to empty-cart lane")


func _plan_fetch_empty(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var amr = c["amr"]
	var slot: Dictionary = {}
	for s: Dictionary in c["slots"]:
		if s["cart"] != null and not s["taken"]:
			slot = s
			break
	slot["taken"] = true
	var p: Vector3 = slot["pos"]
	var row: float = spec.cell_row
	var empty: Cart = slot["cart"]
	amr.move(spec.to_slots + [Vector3(p.x, 0, row), p], "to empty-cart lane")
	amr.lift(empty.node, func():
		slot["cart"] = null
		slot["taken"] = false)
	amr.move([Vector3(p.x, 0, row), spec.park, spec.cart], "delivering empty cart")
	amr.lower(func(_node):
		c["cart"] = empty
		c["job"] = false
		_log("AMR %d: empty cart in place at cell %d" % [n, n]))
	amr.move([spec.park], "parking")


func _start_supply_job(n: int, slot: Dictionary) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var supply = c["supply"]
	var cart_node: Node3D = supply.cargo
	var cart: Cart = cart_node.get_meta("cart")
	slot["incoming"] = true
	var p: Vector3 = slot["pos"]
	var row: float = spec.supply_row
	var path_in: Array = spec.supply_entry.duplicate()
	path_in.append_array([Vector3(p.x, 0, row), p])
	var path_out: Array = [Vector3(p.x, 0, row)]
	var back: Array = spec.supply_entry.duplicate()
	back.reverse()
	path_out.append_array(back)
	path_out.append(spec.supply_home)
	supply.move(path_in, "bringing an empty cart")
	supply.lower(func(_node):
		slot["cart"] = cart
		slot["incoming"] = false)
	supply.move(path_out, "back to the yard")
	supply.wait(SUPPLY_LOAD_TIME, "loading empty cart in the yard")
	supply.call_fn(func(): supply.attach(_make_cart(spec.supply_home).node), "")


func _start_tug_job(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var tug = c["tug"]
	var cart: Cart = c["staging"]
	tug.move([spec.staging], "collecting full cart")
	tug.lift(cart.node, func(): c["staging"] = null)
	tug.move([spec.trailer_drop], "loading trailer")
	tug.lower(func(_node): _load_trailer(cart, n))
	tug.move([spec.tug_home], "in trailer")


func _load_trailer(cart: Cart, n: int) -> void:
	carts_loaded += 1
	_log("Dock %d: cart with %d boxes loaded onto the truck" % [n, cart.count])
	cart.node.queue_free()


func _make_cart(pos: Vector3) -> Cart:
	var cart := Cart.new()
	cart.node = Node3D.new()
	cart.node.set_meta("cart", cart)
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
		# only a box at rest against the end stop: the robot aims where the box will stay
		if b.track == lane and not b.stuck and not b.reserved and b.s >= spec.length - b.length / 2.0 - 0.005:
			if best == null or b.s > best.s:
				best = b
	if best != null:
		best.reserved = true
	return best


func _robot_gripped(_n: int, b: Box) -> void:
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


var wrong_cart := 0


func _robot_placed(n: int, b: Box, index: int) -> void:
	if (n == 1 and b.kind != IoMap.BoxType.SMALL) or (n == 2 and b.kind == IoMap.BoxType.SMALL):
		wrong_cart += 1
		print("WRONG CART box %d kind %d placed on cell %d cart" % [b.id, b.kind, n])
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


func _robot_cart_count(n: int) -> int:
	var cart: Cart = cells[n]["cart"]
	return cart.count if cart != null else 0


func _cell_clear_height(n: int) -> float:
	var top := BELT_TOP + 0.5
	var cart: Cart = cells[n]["cart"]
	if cart != null:
		for h in cart.heights:
			top = maxf(top, cart.node.global_position.y + CART_DECK_TOP + h)
	return top


func _arm_vacuum_fault() -> void:
	for n in cells:
		cells[n]["robot"].vacuum_fail_armed = true
	_log("Vacuum fault armed: the next box a robot carries will drop")


# ================================================================ Modbus I/O
func _exchange_io() -> void:
	if jam_armed:
		var at_scanner := _eye_blocked(_eye_index(W_DI, DI.PE_SCANNER))
		if at_scanner != null:
			at_scanner.stuck = true
			jam_armed = false
			_log("Injected jam: box %d stuck at scanner" % at_scanner.id)

	var di := 0
	var sdi := 0
	for i in EYES.size():
		if _eye_blocked(i) != null:
			if EYES[i][0] == W_DI:
				di |= 1 << EYES[i][1]
			else:
				sdi |= 1 << EYES[i][1]
	if not estop_pressed:
		di |= 1 << DI.ESTOP_OK
	for bit in button_until:
		if sim_time < button_until[bit]:
			di |= 1 << bit
	if ol_infeed:
		di |= 1 << DI.OL_INFEED
	if ol_sorter:
		di |= 1 << DI.OL_SORTER
	if pusher_ext[0] >= 0.95:
		di |= 1 << DI.DIVERTER_EXTENDED
	if pusher_ext[1] >= 0.95:
		sdi |= 1 << SortDI.DIVERTER2_EXTENDED
	if not _merge_window_clear():
		sdi |= 1 << SortDI.PE_MERGE_ZONE
	# landing-zone sensors: blocked whenever a pushed box would have nowhere to land
	if not _room_at_entry(Track.RECIRC_A, 0.8) or _push_pending(Track.RECIRC_A):
		sdi |= 1 << SortDI.PE_RECIRC_ENTRY
	if not _room_at_entry(Track.LANE1, 0.5) or _push_pending(Track.LANE1):
		di |= 1 << DI.LANE1_FULL
	if not _room_at_entry(Track.LANE2, 0.8):
		di |= 1 << DI.LANE2_FULL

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
			CellDI.PE_GATE1: _gate_spanned(n),
		}
		for bit in bits:
			if bits[bit]:
				cdi |= 1 << (bit + off)

	var scanned := _eye_blocked(_eye_index(W_DI, DI.PE_SCANNER))
	plant_hb = (plant_hb + 1) & 0xFFFF
	var hr := []
	hr.resize(IoMap.HR_COUNT)
	hr.fill(0)
	hr[HR.PLANT_DI] = di
	hr[HR.BOX_TYPE] = scanned.kind if scanned != null else 0
	hr[HR.BOX_ID] = scanned.id if scanned != null else 0
	hr[HR.PLANT_HEARTBEAT] = plant_hb
	hr[HR.CELL_DI] = cdi
	hr[HR.SORT_DI] = sdi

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
			if values[IR.FIRST_FAULT] in [200, 201, 202, 203]:
				_dump_sorter()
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
				pusher_stuck = not pusher_stuck
				_log("Pusher 1 %s" % ("STUCK (will not extend)" if pusher_stuck else "freed"))
			KEY_V: _arm_vacuum_fault()
			KEY_G: toggle_gate(1)
			KEY_B: toggle_gate(2)
			KEY_A:
				fleet_paused = not fleet_paused
				_log("AMR fleet %s" % ("PAUSED (fleet outage)" if fleet_paused else "resumed"))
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
			cam_dist = minf(60.0, cam_dist * 1.1)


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
	e.background_color = Color(0.015, 0.015, 0.02)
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
	sun.directional_shadow_max_distance = 70.0
	add_child(sun)

	_build_building()
	for track in BELTS:
		_build_conveyor(track)
	_build_eyes()
	_build_scanner()
	_build_pushers()
	_build_gates()
	_build_merge()
	for n in CELLS:
		_build_cell(n)
	_build_docks()
	_build_panel()
	_build_hud()

	camera = Camera3D.new()
	camera.fov = 55
	camera.far = 250
	add_child(camera)
	_place_camera()
	get_viewport().physics_object_picking = true


func _build_building() -> void:
	var x0 := -10.8
	var x1 := 19.2
	var z0 := -8.0
	var z1 := 12.8
	Look.box(self, Vector3(x1 - x0, 0.1, z1 - z0), Vector3((x0 + x1) / 2.0, -0.05, (z0 + z1) / 2.0), mats.concrete)
	# the yard outside: dark asphalt fading into the night
	Look.box(self, Vector3(14, 0.1, 30), Vector3(x1 + 7.15, -0.06, 2.0), mats.asphalt)
	Look.box(self, Vector3(26, 0.1, 12), Vector3(19.0, -0.06, z0 - 6.15), mats.asphalt)
	Look.box(self, Vector3(9, 0.1, 10), Vector3(x0 - 4.65, -0.06, 0.0), mats.asphalt)
	var h := 7.0
	_wall_along_x(z0 - 0.15, x0, x1, h, [[13.2, 14.8, 2.5]])
	Look.box(self, Vector3(x1 - x0, 1.0, 0.32), Vector3((x0 + x1) / 2.0, 0.5, z0 - 0.15), mats.wall_trim)
	_wall_along_z(x0 - 0.15, z0, z1, h, [[-0.75, 0.75, 1.9]], true)
	_wall_along_z(x1 + 0.15, z0, z1, h, [[5.6, 8.4, 3.4], [1.2, 2.8, 2.5], [-4.3, -1.5, 3.4]], false)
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
	# floor markings: walkway, cell borders, AMR paths, empty-cart lanes
	_floor_line(Vector3(-10.5, 0, 12.0), Vector3(18.9, 0, 12.0), mats.line_yellow, 0.1)
	_floor_line(Vector3(-10.5, 0, 11.4), Vector3(18.9, 0, 11.4), mats.line_yellow, 0.1)
	for n in CELLS:
		var spec: Dictionary = CELLS[n]
		var path: Array = [spec.cart]
		path.append_array(spec.to_staging)
		path.append(spec.staging)
		for i in path.size() - 1:
			_floor_line(path[i], path[i + 1], mats.line_white, 0.05)
		for slot: Vector3 in spec.slots:
			var r := Rect2(slot.x - 0.7, slot.z - 0.7, 1.4, 1.4)
			var cs := [Vector3(r.position.x, 0, r.position.y), Vector3(r.end.x, 0, r.position.y), Vector3(r.end.x, 0, r.end.y), Vector3(r.position.x, 0, r.end.y)]
			for i in 4:
				_floor_line(cs[i], cs[(i + 1) % 4], mats.line_green, 0.05)
		var fr: Rect2 = spec.fence
		var corners := [Vector3(fr.position.x - 0.15, 0, fr.position.y - 0.15), Vector3(fr.end.x + 0.15, 0, fr.position.y - 0.15),
			Vector3(fr.end.x + 0.15, 0, fr.end.y + 0.15), Vector3(fr.position.x - 0.15, 0, fr.end.y + 0.15)]
		for i in 4:
			_floor_line(corners[i], corners[(i + 1) % 4], mats.line_yellow, 0.08)
		Look.label3d(self, "EMPTY CARTS %d" % n, spec.slots[1] + Vector3(0, 1.4, 0), 40)
	var s1 := Look.label3d(self, "INBOUND", Vector3(-10.5, 2.6, 0), 96, false)
	s1.rotation.y = PI / 2.0
	var s2 := Look.label3d(self, "OUTBOUND DOCK 1", Vector3(19.0, 4.0, 7.0), 80, false)
	s2.rotation.y = -PI / 2.0
	var s3 := Look.label3d(self, "OUTBOUND DOCK 2", Vector3(19.0, 4.0, -2.9), 80, false)
	s3.rotation.y = -PI / 2.0
	var s4 := Look.label3d(self, "CART RETURN", Vector3(19.0, 3.0, 2.0), 64, false)
	s4.rotation.y = -PI / 2.0
	Look.label3d(self, "CART RETURN", Vector3(14.0, 3.0, -7.8), 64, false)
	Look.label3d(self, "SORT LINE A", Vector3(-2, 5.5, -7.7), 140, false)


## Wall along X at a fixed z. openings: [x_from, x_to, height]
func _wall_along_x(z: float, x0: float, x1: float, h: float, openings: Array) -> void:
	var x := x0
	for o in openings:
		if o[0] > x:
			Look.box(self, Vector3(o[0] - x, h, 0.3), Vector3((x + o[0]) / 2.0, h / 2.0, z), mats.wall)
		Look.box(self, Vector3(o[1] - o[0], h - o[2], 0.3), Vector3((o[0] + o[1]) / 2.0, o[2] + (h - o[2]) / 2.0, z), mats.wall)
		x = o[1]
	Look.box(self, Vector3(x1 - x, h, 0.3), Vector3((x + x1) / 2.0, h / 2.0, z), mats.wall)


## Wall along Z at a fixed x. openings: [z_from, z_to, height]
func _wall_along_z(x: float, z0: float, z1: float, h: float, openings: Array, west: bool) -> void:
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


func _track_yaw(track: int) -> float:
	var d: Vector3 = TRACKS[track].dir
	return atan2(-d.z, d.x)


func _build_conveyor(track: int) -> void:
	var spec: Dictionary = TRACKS[track]
	var length: float = spec.length
	var root := Node3D.new()
	root.position = spec.start
	root.rotation.y = _track_yaw(track)  # local +X follows the track
	add_child(root)
	var w := 0.9
	var pick := spec.has("rollers")
	for side in [-1, 1]:
		Look.box(root, Vector3(length, 0.16, 0.05), Vector3(length / 2.0, BELT_TOP - 0.06, side * (w / 2.0 + 0.03)), mats.frame)
		Look.cyl(root, 0.012, length, Vector3(length / 2.0, BELT_TOP + 0.12, side * (w / 2.0 + 0.04)), mats.steel, Vector3(0, 0, PI / 2.0), 8)
	if pick:
		# pick zones are powered roller conveyors: visible rollers, no belt
		var rx := 0.06
		while rx < length:
			Look.cyl(root, 0.035, w, Vector3(rx, BELT_TOP - 0.035, 0), mats.pick_rollers, Vector3(PI / 2.0, 0, 0), 10)
			rx += 0.09
		belt_mats[track] = null
	else:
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
	var lx := 0.5 if length > 1.0 else length / 2.0
	while lx < length:
		for side in [-1, 1]:
			Look.box(root, Vector3(0.06, BELT_TOP - 0.14, 0.06), Vector3(lx, (BELT_TOP - 0.14) / 2.0, side * w / 2.0), mats.frame)
			Look.box(root, Vector3(0.16, 0.015, 0.16), Vector3(lx, 0.008, side * w / 2.0), mats.steel)
		Look.box(root, Vector3(0.04, 0.04, w), Vector3(lx, 0.25, 0), mats.frame)
		lx += 1.7
	var dx := length - 0.35 if length > 1.0 else length / 2.0
	Look.box(root, Vector3(0.28, 0.26, 0.24), Vector3(dx, BELT_TOP - 0.3, -(w / 2.0 + 0.18)), mats.gearbox)
	Look.cyl(root, 0.11, 0.38, Vector3(dx, BELT_TOP - 0.3, -(w / 2.0 + 0.5)), mats.motor, Vector3(PI / 2.0, 0, 0))
	motor_leds[track] = Look.box(root, Vector3(0.06, 0.06, 0.02), Vector3(dx, BELT_TOP - 0.12, -(w / 2.0 + 0.31)), mats.lamp_off)
	if spec.next == -1:
		Look.box(root, Vector3(0.08, 0.3, w), Vector3(length + 0.04, BELT_TOP + 0.15, 0), mats.yellow)
	if BELT_NAMES.has(track):
		Look.label3d(root, BELT_NAMES[track], Vector3(minf(1.4, length / 2.0), 1.5, -0.9), 48 if pick else 56)


func _build_eyes() -> void:
	for i in EYES.size():
		var e: Array = EYES[i]
		var p := _track_pos(e[2], e[3])
		var d: Vector3 = TRACKS[e[2]].dir
		var across := Vector3(-d.z, 0, d.x)
		var y := BELT_TOP + 0.13
		var beam := Look.box(self, Vector3(0.012, 0.012, 1.0), Vector3.ZERO, mats.beam_ok)
		Look.place_link(beam, p - across * 0.5 + Vector3(0, y, 0), p + across * 0.5 + Vector3(0, y, 0))
		eye_beams.append(beam)
		Look.box(self, Vector3(0.07, 0.11, 0.07), p - across * 0.53 + Vector3(0, y, 0), mats.black)
		Look.box(self, Vector3(0.05, 0.05, 0.05), p - across * 0.53 + Vector3(0, y + 0.08, 0), mats.yellow)
		Look.box(self, Vector3(0.05, 0.08, 0.05), p + across * 0.52 + Vector3(0, y, 0), mats.red)


func _build_scanner() -> void:
	var p := _track_pos(Track.SORTER, 2.0)
	for side in [-1, 1]:
		Look.box(self, Vector3(0.6, 1.0, 0.12), p + Vector3(0, BELT_TOP + 0.5, side * 0.62), mats.scanner)
	Look.box(self, Vector3(0.6, 0.16, 1.36), p + Vector3(0, BELT_TOP + 1.05, 0), mats.scanner)
	Look.box(self, Vector3(0.5, 0.02, 1.0), p + Vector3(0, BELT_TOP + 0.96, 0), mats.green)
	Look.label3d(self, "SCANNER", p + Vector3(0, BELT_TOP + 1.5, 0), 52)


func _build_pushers() -> void:
	for p: Dictionary in PUSHERS:
		var x: float = _track_pos(Track.SORTER, p.s).x
		var side: float = p.side
		var base := Vector3(x, BELT_TOP + 0.18, side * 0.95)
		Look.box(self, Vector3(0.5, 0.3, 0.5), base, mats.steel_dark)
		Look.box(self, Vector3(0.25, 0.5, 0.25), base - Vector3(0, 0.4, 0), mats.frame)
		Look.cyl(self, 0.07, 0.5, base - Vector3(0, 0, side * 0.35), mats.steel, Vector3(PI / 2.0, 0, 0))
		var plate := Node3D.new()
		plate.position = Vector3(x, BELT_TOP + 0.2, side * 0.55)
		add_child(plate)
		Look.box(plate, Vector3(0.9, 0.32, 0.05), Vector3.ZERO, mats.yellow)
		Look.cyl(plate, 0.025, 0.6, Vector3(0, 0, side * 0.3), mats.roller, Vector3(PI / 2.0, 0, 0), 8)
		pusher_plates.append(plate)
		Look.label3d(self, p.name, base + Vector3(0, 0.8, 0), 40)


func _build_gates() -> void:
	for n in CELLS:
		var accum: int = CELLS[n].accum
		var p := _track_pos(accum, TRACKS[accum].length)
		var d: Vector3 = TRACKS[accum].dir
		var across := Vector3(-d.z, 0, d.x)
		var blade := Node3D.new()
		blade.position = p + Vector3(0, BELT_TOP + 0.07, 0)
		blade.rotation.y = _track_yaw(accum)
		add_child(blade)
		Look.box(blade, Vector3(0.025, 0.14, 0.86), Vector3(0, 0, 0), mats.blade)
		blades[n] = blade
		for s in [-1, 1]:
			Look.box(self, Vector3(0.08, 0.35, 0.08), p + across * (s * 0.5) + Vector3(0, BELT_TOP - 0.1, 0), mats.steel_dark)
		Look.label3d(self, "SINGULATION GATE", p + Vector3(0, 1.25, 0) + across * 0.9, 34)


func _build_merge() -> void:
	var p := Vector3(-6.0, BELT_TOP - 0.03, -0.55)
	merge_plate = Look.box(self, Vector3(0.9, 0.04, 0.5), p, mats.blade)
	Look.label3d(self, "MERGE", p + Vector3(0, 1.2, -0.4), 40)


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
	amr.setup(mats, "AMR %d" % n, "amr")
	var supply := Amr.new()
	add_child(supply)
	supply.global_position = spec.supply_home
	supply.setup(mats, "Supply %d" % n, "amr_supply")
	supply.attach(_make_cart(spec.supply_home).node)
	var tug := Amr.new()
	add_child(tug)
	tug.global_position = spec.tug_home
	tug.rotation.y = -PI / 2.0
	tug.setup(mats, "Dock %d" % n, "amr_dock")
	var slots: Array = []
	for pos: Vector3 in spec.slots:
		slots.append({"pos": pos, "cart": _make_cart(pos), "incoming": false, "taken": false})
	var c := {
		"robot": robot, "amr": amr, "supply": supply, "tug": tug, "cart": _make_cart(spec.cart),
		"slots": slots, "staging": null, "gate_closed": true, "job": false, "gate_pivot": null, "gate_sign": 1.0,
	}
	cells[n] = c
	_build_fence(n, c)
	Look.label3d(self, "ROBOT CELL %d" % n, spec.robot + Vector3(0, 3.0, 0), 44)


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
		# staging spot inside the door
		var st := Vector3(18.2, 0, z)
		var cs := [st + Vector3(-0.7, 0, -0.7), st + Vector3(0.7, 0, -0.7), st + Vector3(0.7, 0, 0.7), st + Vector3(-0.7, 0, 0.7)]
		for i in 4:
			_floor_line(cs[i], cs[(i + 1) % 4], mats.line_yellow, 0.05)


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
D stick/free pusher 1    V robot vacuum loss (drops box)
G / B open/close cell 1 / 2 gate        A pause AMR fleet
N pull network cable     F random faults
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
		if b.track == Track.PUSH:
			var dest_entry := _track_pos(b.push_dest, b.length / 2.0 + 0.02)
			# straight across the belt first; only once clear of it does the box line up with its new belt
			var across := b.push_from.lerp(dest_entry, b.push_k)
			var sorter_dir: Vector3 = TRACKS[Track.SORTER].dir
			var along_k := clampf((b.push_k - 0.8) / 0.2, 0.0, 1.0)
			var along := (dest_entry - b.push_from).dot(sorter_dir)
			across -= sorter_dir * along * (b.push_k - along_k)
			b.node.position = across + Vector3(0, y, 0)
			# keep its sorter coordinate on its real position: it slides along the belt while being pushed
			var sorter: Dictionary = TRACKS[Track.SORTER]
			b.s = (b.node.position - sorter.start).dot(sorter.dir)
		elif TRACKS.has(b.track):
			var pos := _track_pos(b.track, b.s) + Vector3(0, y, 0)
			if b.merge_k < 1.0:
				pos = b.merge_from.lerp(pos, smoothstep(0.0, 1.0, b.merge_k))
			b.node.position = pos
			b.node.rotation.y = _track_yaw(b.track)
	for i in eye_beams.size():
		eye_beams[i].material_override = mats.beam_blocked if _eye_blocked(i) != null else mats.beam_ok
	for track in motor_leds:
		var running := _motor_running(track)
		motor_leds[track].material_override = mats.green if running else mats.lamp_off
		var bm = belt_mats.get(track)
		if running and bm != null:
			bm.uv1_offset.x = fposmod(bm.uv1_offset.x - _speed(track) * dt / 2.0, 1.0)
	var lamp_mat := {DO.LAMP_GREEN: mats.green, DO.LAMP_AMBER: mats.amber, DO.LAMP_RED: mats.red}
	for bit in lamp_meshes:
		lamp_meshes[bit].material_override = lamp_mat[bit] if _out(bit) else mats.lamp_off
	for i in pusher_plates.size():
		var side: float = PUSHERS[i].side
		pusher_plates[i].position.z = side * (0.55 - pusher_ext[i] * 1.0)
	for n in blades:
		var target_y := BELT_TOP + 0.07 if gate_up[n] else BELT_TOP - 0.12
		blades[n].position.y = move_toward(blades[n].position.y, target_y, dt * 2.0)
	merge_plate.position.y = BELT_TOP - 0.03 + (0.03 if _out(DO.MERGE_RELEASE) else 0.0)
	_update_hud()


func _update_hud() -> void:
	var ir := plc_ir
	var faults: Array[String] = []
	for code in IoMap.FAULT_BIT:
		if IoMap.fault_active(ir, code):
			faults.append(str(code))
	var conn := "ONLINE" if client.is_online() and not comms_cut else "OFFLINE (%s)" % client.last_error
	var uptime: int = ir[IR.UPTIME_LO] | (ir[IR.UPTIME_HI] << 16)
	var plant_faults: Array[String] = []
	if estop_pressed: plant_faults.append("e-stop pressed")
	if ol_infeed: plant_faults.append("infeed OL tripped")
	if ol_sorter: plant_faults.append("sorter OL tripped")
	if pusher_stuck: plant_faults.append("pusher 1 stuck")
	if boxes.any(func(x): return x.stuck): plant_faults.append("box jammed")
	if boxes.any(func(x): return x.track == Track.DROPPED): plant_faults.append("box dropped in cell")
	if jam_armed: plant_faults.append("jam armed")
	if fleet_paused: plant_faults.append("AMR fleet paused")
	if comms_cut: plant_faults.append("cable pulled")
	var lines: Array = [
		"PLC %s:%d  %s" % [client.host, client.port, conn],
		"State: %s    First fault: %d %s" % [IoMap.state_name(ir[IR.PACKML_STATE]), ir[IR.FIRST_FAULT], IoMap.FAULT_TEXT.get(ir[IR.FIRST_FAULT], "?")],
		"Active faults/warnings: %s" % (", ".join(PackedStringArray(faults)) if faults else "none"),
		"Sorted  lane 1: %d  lane 2: %d  recirculated: %d  no-read: %d  jams: %d  uptime: %d s" % [ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT],
			ir[IR.RECIRC_COUNT], ir[IR.NOREAD_COUNT], ir[IR.JAM_COUNT], uptime],
	]
	for n in cells:
		var c: Dictionary = cells[n]
		var stock: int = c["slots"].filter(func(s): return s["cart"] != null).size()
		lines.append("Cell %d  robot %s  cart %d/%d  gate %s  AMR %s  empties %d/3" % [n, c["robot"].status_text(), ir[IR.CART1_COUNT + n - 1],
			CELLS[n].capacity, "closed" if c["gate_closed"] else "OPEN", c["amr"].status_text(), stock])
	lines.append("Carts shipped: %d   loaded on trucks: %d    Plant: %s" % [ir[IR.CARTS_SHIPPED], carts_loaded,
		", ".join(PackedStringArray(plant_faults)) if plant_faults else "normal"])
	lines.append("")
	lines.append_array(event_log)
	hud.text = "\n".join(PackedStringArray(lines))


# ================================================== verification and logging
func _box_where(id: int) -> String:
	for b in boxes:
		if b.id == id:
			var p := b.node.global_position
			var extra := ""
			if b.track == Track.ROBOT:
				for n in cells:
					var cart: Cart = cells[n]["cart"]
					if b.pick_lane == CELLS[n].lane and cart != null:
						extra = " robot%d cart count=%d heights=%s robot_index=%d" % [n, cart.count, str(cart.heights), cells[n]["robot"]._place_index]
			return "%s s=%.2f kind=%d at (%.2f,%.2f,%.2f)%s" % [TRACK_NAMES[b.track], b.s, b.kind, p.x, p.y, p.z, extra]
	for node in get_tree().get_nodes_in_group("shipping_box"):
		if node.get_meta("id") == id:
			var p: Vector3 = node.global_position
			return "cart at (%.2f,%.2f,%.2f)" % [p.x, p.y, p.z]
	return "gone"


## Every box is a solid. Flags any two boxes (belts, pushers, grippers, carts) whose volumes overlap by > 1 cm.
func _check_overlaps() -> void:
	var nodes := get_tree().get_nodes_in_group("shipping_box")
	var dropped_ids := {}
	for b in boxes:
		if b.track == Track.DROPPED:
			dropped_ids[b.id] = true
	var obbs: Array[Dictionary] = []
	for node: Node3D in nodes:
		if not node.is_inside_tree() or node.is_queued_for_deletion():
			continue
		var id: int = node.get_meta("id")
		if dropped_ids.has(id):
			continue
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


## Diagnostics for jams: every box on or being pushed off the sorter, and both pushers.
func _dump_sorter() -> void:
	print("JAMDUMP pushers ext=%s cmd=%s sorter_running=%s infeed_running=%s" % [str(pusher_ext), str(pusher_cmd_last), _motor_running(Track.SORTER), _motor_running(Track.INFEED)])
	for b in boxes:
		if b.track in [Track.SORTER, Track.PUSH, Track.INFEED]:
			print("JAMDUMP box %d %s push_k=%.2f dest=%d stuck=%s" % [b.id, _box_where(b.id), b.push_k, b.push_dest, b.stuck])
	print("JAMDUMP room lane1=%s recirc_a=%s lane2=%s" % [_room_at_entry(Track.LANE1, 0.5), _room_at_entry(Track.RECIRC_A, 0.8), _room_at_entry(Track.LANE2, 0.8)])


func _print_status() -> void:
	var ir := plc_ir
	var cells_txt := ""
	for n in cells:
		var c: Dictionary = cells[n]
		var stock: int = c["slots"].filter(func(s): return s["cart"] != null).size()
		cells_txt += " c%d=%s/%s/amr:%s/empties:%d" % [n, c["robot"].status_text(), ir[IR.CART1_COUNT + n - 1], c["amr"].status_text(), stock]
	var on_loop := boxes.filter(func(x): return x.track in [Track.RECIRC_A, Track.RECIRC_B, Track.RECIRC_C]).size()
	print("STATUS t=%.0f state=%s fault=%d lane1=%d lane2=%d recirc=%d on_loop=%d noread=%d jams=%d shipped=%d loaded=%d boxes=%d%s fps=%d phys_ms=%.2f mem_mb=%.1f nodes=%d overlaps=%d double_release_frames=%d link=%s" % [
		sim_time, IoMap.state_name(ir[IR.PACKML_STATE]), ir[IR.FIRST_FAULT],
		ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT], ir[IR.RECIRC_COUNT], on_loop, ir[IR.NOREAD_COUNT], ir[IR.JAM_COUNT],
		ir[IR.CARTS_SHIPPED], carts_loaded, boxes.size(), cells_txt, Engine.get_frames_per_second(),
		Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1000.0,
		Performance.get_monitor(Performance.MEMORY_STATIC) / 1048576.0,
		Performance.get_monitor(Performance.OBJECT_NODE_COUNT), overlap_pairs.size(), double_releases, "up" if plc_alive else "DOWN"])


## --soak=N: run, take the AMR fleet down for the middle third so lanes and the loop back up, then recover.
func _soak_step() -> void:
	var st: int = plc_ir[IR.PACKML_STATE]
	if st == IoMap.PackML.SUSPENDED:
		soak_saw_suspend = true
	elif st == IoMap.PackML.EXECUTE and soak_saw_suspend:
		soak_saw_resume = true
	elif st == IoMap.PackML.ABORTED and sim_time > 10.0:
		soak_saw_abort = true
	if not fleet_paused and sim_time > soak_len * 0.25 and sim_time < soak_len * 0.5:
		fleet_paused = true
		_log("SOAK: AMR fleet down, lanes will back up")
	if fleet_paused and sim_time >= soak_len * 0.5:
		fleet_paused = false
		_log("SOAK: AMR fleet back")
	if sim_time > soak_len:
		var state: int = plc_ir[IR.PACKML_STATE]
		# pass: never aborted, suspended during the outage, resumed by itself, no box ever interpenetrated
		var ok: bool = overlap_pairs.is_empty() and wrong_cart == 0 and not soak_saw_abort and soak_saw_suspend and soak_saw_resume and plc_ir[IR.RECIRC_COUNT] > 0
		print("SOAK done: %.0f s, state %s (first fault %d), lane1=%d lane2=%d recirc=%d shipped=%d loaded=%d, suspended seen=%s resumed=%s aborted=%s, boxes %d, overlapping pairs %d, double-release frames %d -> %s" % [
			sim_time, IoMap.state_name(state), plc_ir[IR.FIRST_FAULT], plc_ir[IR.LANE1_COUNT], plc_ir[IR.LANE2_COUNT],
			plc_ir[IR.RECIRC_COUNT], plc_ir[IR.CARTS_SHIPPED], carts_loaded, soak_saw_suspend, soak_saw_resume, soak_saw_abort, boxes.size(), overlap_pairs.size(),
			double_releases, "PASS" if ok else "FAIL"])
		soak_len = 0.0
		get_tree().quit(0 if ok else 1)


# ====================================================== headless autotest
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
				_at("EXECUTE reached; running until a full cart has been loaded on a truck")
				_at_next()
		3:
			if state == IoMap.PackML.ABORTED:
				_autotest_end(false, "aborted: fault %d" % fault); return
			if carts_loaded >= 1 and plc_ir[IR.LANE1_COUNT] > 0 and plc_ir[IR.LANE2_COUNT] > 0:
				_at("after %.0f s: lane1=%d lane2=%d recirc=%d cart1=%d cart2=%d shipped=%d loaded=%d" % [t, plc_ir[IR.LANE1_COUNT],
					plc_ir[IR.LANE2_COUNT], plc_ir[IR.RECIRC_COUNT], plc_ir[IR.CART1_COUNT], plc_ir[IR.CART2_COUNT], plc_ir[IR.CARTS_SHIPPED], carts_loaded])
				var wrong := boxes.filter(func(x): return (x.track in [Track.LANE1, Track.PICK1] and x.kind != IoMap.BoxType.SMALL) or (x.track in [Track.LANE2, Track.PICK2] and x.kind == IoMap.BoxType.SMALL)).size()
				if wrong > 0:
					for x in boxes:
						if (x.track in [Track.LANE1, Track.PICK1] and x.kind != IoMap.BoxType.SMALL) or (x.track in [Track.LANE2, Track.PICK2] and x.kind == IoMap.BoxType.SMALL):
							print("WRONG LANE box %d: %s" % [x.id, _box_where(x.id)])
					_autotest_end(false, "%d box(es) in the wrong lane" % wrong); return
				toggle_estop()
				_at_next()
			elif t > 180.0:
				_autotest_end(false, "no cart loaded within 180 s (shipped=%d)" % plc_ir[IR.CARTS_SHIPPED])
		4:
			if t > 0.5:
				if state != IoMap.PackML.ABORTED or fault != IoMap.Fault.ESTOP:
					_autotest_end(false, "e-stop not detected"); return
				if outputs & ((1 << DO.M_INFEED) | (1 << DO.M_SORTER) | (1 << DO.M_INDUCT)) or cell_do & ((1 << CellDO.R1_ENABLE) | (1 << CellDO.R2_ENABLE)):
					_autotest_end(false, "motors or robots still enabled after e-stop"); return
				if cell_do & ((1 << CellDO.GATE1_RELEASE) | (1 << CellDO.GATE2_RELEASE)):
					_autotest_end(false, "singulation blades not fail-safe after e-stop"); return
				_at("e-stop -> ABORTED, fault 100, motors, robots and blades safe")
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
				press(DI.PB_RESET)
				_at_next()
			elif t > 60.0:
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
			elif t > 30.0:
				_autotest_end(false, "jam not detected")


func _autotest_end(ok: bool, why: String) -> void:
	_at("collision check: %d overlapping pair(s), %d pair-frames; double-release frames %d" % [overlap_pairs.size(), overlap_count, double_releases])
	if ok and not overlap_pairs.is_empty():
		ok = false
		why = "boxes interpenetrated (see OVERLAP lines)"
	_at("PASS" if ok else "FAIL: " + why)
	autotest = false
	get_tree().quit(0 if ok else 1)
