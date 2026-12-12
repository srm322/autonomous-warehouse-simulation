## Plant simulation: belts, boxes, photo-eyes, pusher, control panel.
##
## This script contains NO control logic. Each physics tick it:
##   1. moves boxes on whichever belts the PLC is currently running,
##   2. computes sensor states (photo-eyes, limit switch, buttons, e-stop, overloads),
##   3. writes them to the PLC (FC16 to HR0-4) and reads the outputs (FC4 from IR0-11).
## Whether a belt runs or the pusher fires is decided only by the PLC.
extends Node3D

const IoMap := preload("res://scripts/io_map.gd")
const ModbusClient := preload("res://scripts/modbus_client.gd")
const DI := IoMap.DI
const DO := IoMap.DO
const IR := IoMap.IR
const HR := IoMap.HR

# ----------------------------------------------------------------- tuning
const BELT_SPEED := 1.0          # m/s
const BELT_TOP := 0.85           # belt surface height
const BOX_GAP := 0.03            # min gap between accumulated boxes
const SPAWN_INTERVAL := 1.6      # s between boxes at the infeed
const MAX_BOXES := 60
const PUSHER_X := 3.5
const PUSHER_STROKE_TIME := 0.25 # s for full extension
const BUTTON_HOLD := 0.25        # s a clicked button stays "pressed"
const PLC_WATCHDOG := 1.0        # s without PLC heartbeat change -> outputs off
const UNLOAD_INTERVAL := 1.2     # s between auto-unloads at a lane end
const RANDOM_OL_MTBF := 120.0    # s, mean time between random overload trips

# Tracks: box positions are a distance s (box centre) along a straight belt.
enum Track { INFEED, SORTER, LANE1, LANE2, PUSH }
const TRACKS := {
	Track.INFEED: {"start": Vector3(-8, 0, 0), "dir": Vector3(1, 0, 0), "length": 6.0, "motor": DO.M_INFEED, "next": Track.SORTER},
	Track.SORTER: {"start": Vector3(-2, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.0, "motor": DO.M_SORTER, "next": Track.LANE2},
	Track.LANE1: {"start": Vector3(PUSHER_X, 0, 0.55), "dir": Vector3(0, 0, 1), "length": 7.0, "motor": DO.M_LANE1, "next": -1},
	Track.LANE2: {"start": Vector3(6, 0, 0), "dir": Vector3(1, 0, 0), "length": 7.0, "motor": DO.M_LANE2, "next": -1},
}
# Photo-eyes: input bit -> [track, s]
const EYES := {
	DI.PE_INFEED: [Track.INFEED, 4.5],
	DI.PE_SCANNER: [Track.SORTER, 2.0],
	DI.PE_DIVERTER: [Track.SORTER, 5.75],   # small box centred on pusher when its front breaks the beam
	DI.PE_LANE1_ENTRY: [Track.LANE1, 0.6],
	DI.PE_LANE2_ENTRY: [Track.LANE2, 0.6],
	DI.LANE1_FULL: [Track.LANE1, 1.3],
	DI.LANE2_FULL: [Track.LANE2, 1.3],
}
const PUSHER_S := 5.5  # pusher centre along SORTER (x = 3.5)


class Box:
	var id: int
	var kind: int            # IoMap.BoxType
	var length: float        # along travel
	var width: float
	var height: float
	var track: int
	var s: float
	var stuck := false       # injected jam: does not move
	var push_from := Vector3.ZERO
	var node: MeshInstance3D


# ----------------------------------------------------------------- state
var client: ModbusClient
var boxes: Array[Box] = []
var next_box_id := 1
var spawn_timer := 0.0

var plc_ir: Array = []           # last good IR image
var outputs := 0                 # effective PLC_DO after plant-side watchdog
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
var auto_unload := true
var unload_timer := {Track.LANE1: 0.0, Track.LANE2: 0.0}
var pusher_ext := 0.0
var sim_time := 0.0
var event_log: Array[String] = []

# visuals
var eye_beams := {}
var motor_leds := {}
var lamp_meshes := {}
var pusher_node: MeshInstance3D
var hud: Label
var help_label: Label
var camera: Camera3D
var cam_yaw := -0.45
var cam_pitch := -0.7
var cam_dist := 13.0
var cam_target := Vector3(1.0, 0.5, 2.0)
var materials := {}

# autotest (headless verification): godot --headless -- --autotest
var autotest := false
# screenshot: godot -- --screenshot=C:/path/shot.png [--after=8] [--autostart]
var screenshot_path := ""
var screenshot_after := 8.0
var autotest_log: Array[String] = []


func _ready() -> void:
	var args := _user_args()
	var host: String = args.get("host", IoMap.DEFAULT_HOST)
	var port := int(args.get("port", IoMap.DEFAULT_PORT))
	autotest = args.has("autotest")
	screenshot_path = str(args.get("screenshot", ""))
	screenshot_after = float(args.get("after", 8.0))
	if args.has("autostart"):
		get_tree().create_timer(1.0).timeout.connect(func(): press(DI.PB_RESET))
		get_tree().create_timer(2.6).timeout.connect(func(): press(DI.PB_START))
	client = ModbusClient.new(host, port, IoMap.UNIT_ID)
	client.connection_changed.connect(_on_connection_changed)
	plc_ir.resize(IoMap.IR_COUNT)
	plc_ir.fill(0)
	Engine.physics_ticks_per_second = 60
	_build_world()
	_log("Plant started, PLC at %s:%d" % [host, port])


func _user_args() -> Dictionary:
	var out := {}
	for a: String in OS.get_cmdline_user_args():
		var kv := a.trim_prefix("--").split("=", true, 1)
		out[kv[0]] = kv[1] if kv.size() > 1 else true
	return out


func _on_connection_changed(online: bool) -> void:
	_log("PLC connection %s" % ("UP" if online else "DOWN: " + client.last_error))


func _log(msg: String) -> void:
	var line := "[%7.2f] %s" % [sim_time, msg]
	print(line)
	event_log.append(line)
	if event_log.size() > 6:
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
	_unload(dt)
	_exchange_io()
	_update_visuals()
	if autotest:
		_autotest_step()
	if screenshot_path != "" and sim_time > screenshot_after:
		get_viewport().get_texture().get_image().save_png(screenshot_path)
		print("Saved screenshot to ", screenshot_path)
		get_tree().quit()


func _out(bit: int) -> bool:
	return IoMap.bit(outputs, bit)


## Plant-side watchdog: drives drop out when the PLC stops talking.
func _update_outputs() -> void:
	var hb: int = plc_ir[IR.PLC_HEARTBEAT]
	if hb != plc_hb_last:
		plc_hb_last = hb
		plc_hb_changed_at = sim_time
	var alive := client.is_online() and not comms_cut and sim_time - plc_hb_changed_at < PLC_WATCHDOG
	outputs = plc_ir[IR.PLC_DO] if alive else 0


func _motor_running(track: int) -> bool:
	if track == Track.PUSH:
		return false
	var running := _out(TRACKS[track].motor)
	# a tripped overload relay opens the motor contactor regardless of the PLC
	if track == Track.INFEED and ol_infeed:
		return false
	if track == Track.SORTER and ol_sorter:
		return false
	return running


func _random_faults(dt: float) -> void:
	if not random_faults or not _out(DO.M_SORTER):
		return
	if randf() < dt / RANDOM_OL_MTBF:
		if randf() < 0.5:
			ol_infeed = true
			_log("Random fault: infeed overload relay tripped")
		else:
			ol_sorter = true
			_log("Random fault: sorter overload relay tripped")


func _move_pusher(dt: float) -> void:
	var cmd := _out(DO.DIVERTER_EXTEND) and not diverter_stuck
	var step := dt / PUSHER_STROKE_TIME
	pusher_ext = clampf(pusher_ext + (step if cmd else -step), 0.0, 1.0)
	if pusher_ext > 0.1:
		for b in boxes:
			if b.track == Track.SORTER and absf(b.s - PUSHER_S) < 0.45 and not b.stuck:
				b.track = Track.PUSH
				b.push_from = _track_pos(Track.SORTER, b.s)
	# boxes being pushed follow the pusher plate, then land on lane 1
	for b in boxes:
		if b.track != Track.PUSH:
			continue
		if pusher_ext >= 0.99 and _room_at_entry(Track.LANE1, b.length):
			b.track = Track.LANE1
			b.s = b.length / 2.0 + 0.02


func _move_boxes(dt: float) -> void:
	for track in [Track.LANE1, Track.LANE2, Track.SORTER, Track.INFEED]:
		var on_track := boxes.filter(func(b): return b.track == track)
		on_track.sort_custom(func(a, b): return a.s > b.s)  # front first
		var running := _motor_running(track)
		var spec: Dictionary = TRACKS[track]
		var ahead: Box = null
		for b: Box in on_track:
			if running and not b.stuck:
				var target := b.s + BELT_SPEED * dt
				if ahead != null:
					target = minf(target, ahead.s - ahead.length / 2.0 - BOX_GAP - b.length / 2.0)
				elif spec.next == -1:
					target = minf(target, spec.length - b.length / 2.0)  # end stop
				b.s = maxf(b.s, target)
				if spec.next != -1 and b.s >= spec.length:
					var nxt: int = spec.next
					if _motor_running(nxt) and _room_at_entry(nxt, b.length):
						b.track = nxt
						b.s -= spec.length
					else:
						b.s = spec.length
			ahead = b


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
	var kind: int = IoMap.BoxType.SMALL_RED if r < 0.45 else (IoMap.BoxType.LARGE_BLUE if r < 0.9 else IoMap.BoxType.NONE)
	var small := kind == IoMap.BoxType.SMALL_RED or (kind == IoMap.BoxType.NONE and randf() < 0.5)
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
	b.node = MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = Vector3(b.length, b.height, b.width)
	b.node.mesh = mesh
	var color_key: String = {IoMap.BoxType.SMALL_RED: "box_red", IoMap.BoxType.LARGE_BLUE: "box_blue"}.get(kind, "box_grey")
	b.node.material_override = materials[color_key]
	add_child(b.node)
	boxes.append(b)


func _unload(dt: float) -> void:
	if not auto_unload:
		return
	for track in [Track.LANE1, Track.LANE2]:
		unload_timer[track] -= dt
		if unload_timer[track] > 0.0:
			continue
		var spec: Dictionary = TRACKS[track]
		for b in boxes:
			if b.track == track and b.s >= spec.length - b.length / 2.0 - 0.01:
				_remove_box(b)
				unload_timer[track] = UNLOAD_INTERVAL
				break


func _remove_box(b: Box) -> void:
	b.node.queue_free()
	boxes.erase(b)


func _eye_blocked(bit: int) -> Box:
	var spec: Array = EYES[bit]
	for b in boxes:
		if b.track == spec[0] and absf(b.s - spec[1]) < b.length / 2.0:
			return b
	return null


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

	var scanned := _eye_blocked(DI.PE_SCANNER)
	plant_hb = (plant_hb + 1) & 0xFFFF
	var hr := [0, 0, 0, 0, 0]
	hr[HR.PLANT_DI] = di
	hr[HR.BOX_TYPE] = scanned.kind if scanned != null else 0
	hr[HR.BOX_ID] = scanned.id if scanned != null else 0
	hr[HR.PLANT_HEARTBEAT] = plant_hb

	if comms_cut or not client.is_online():
		return
	# one write + one read per tick; skip if the previous pair is still pending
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


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_S: press(DI.PB_START)
			KEY_X: press(DI.PB_STOP)
			KEY_R: press(DI.PB_RESET)
			KEY_E: toggle_estop()
			KEY_J:
				jam_armed = true
				_log("Jam armed: next box at the scanner will stick")
			KEY_C:
				var stuck := boxes.filter(func(b): return b.stuck)
				for b in stuck:
					_remove_box(b)
				_log("Cleared %d stuck box(es)" % stuck.size())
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
				_log("Diverter %s" % ("STUCK (will not extend)" if diverter_stuck else "freed"))
			KEY_1, KEY_2:
				var track := Track.LANE1 if event.keycode == KEY_1 else Track.LANE2
				var lane := boxes.filter(func(b): return b.track == track)
				for b in lane:
					_remove_box(b)
				_log("Emptied lane %s (%d boxes)" % ["1" if track == Track.LANE1 else "2", lane.size()])
			KEY_U:
				auto_unload = not auto_unload
				_log("Lane auto-unload %s" % ("ON" if auto_unload else "OFF (lanes will fill)"))
			KEY_N:
				comms_cut = not comms_cut
				if comms_cut:
					client.close("comms cut by operator")
				else:
					client.reopen()
				_log("Network cable %s" % ("PULLED" if comms_cut else "reconnected"))
			KEY_F:
				random_faults = not random_faults
				_log("Random overload faults %s" % ("ON" if random_faults else "OFF"))
			KEY_H:
				help_label.visible = not help_label.visible
	elif event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_RIGHT:
		cam_yaw -= event.relative.x * 0.005
		cam_pitch = clampf(cam_pitch - event.relative.y * 0.005, -1.4, -0.1)
		_place_camera()
	elif event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			cam_dist = maxf(5.0, cam_dist - 1.0)
			_place_camera()
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			cam_dist = minf(40.0, cam_dist + 1.0)
			_place_camera()


# ================================================================= visuals
func _mat(key: String, color: Color, emission := false) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = color
	if emission:
		m.emission_enabled = true
		m.emission = color
		m.emission_energy_multiplier = 1.5
	materials[key] = m
	return m


func _box(size: Vector3, pos: Vector3, mat: Material) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	mi.mesh = mesh
	mi.position = pos
	mi.material_override = mat
	add_child(mi)
	return mi


func _label(text: String, pos: Vector3, size := 48) -> Label3D:
	var l := Label3D.new()
	l.text = text
	l.position = pos
	l.font_size = size
	l.pixel_size = 0.008
	l.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	l.outline_size = 8
	add_child(l)
	return l


func _track_pos(track: int, s: float) -> Vector3:
	var spec: Dictionary = TRACKS[track]
	return spec.start + spec.dir * s


func _build_world() -> void:
	_mat("floor", Color(0.32, 0.33, 0.35))
	_mat("belt", Color(0.12, 0.12, 0.13))
	_mat("frame", Color(0.55, 0.57, 0.6))
	_mat("yellow", Color(0.95, 0.75, 0.1))
	_mat("box_red", Color(0.8, 0.25, 0.2))
	_mat("box_blue", Color(0.2, 0.4, 0.85))
	_mat("box_grey", Color(0.6, 0.6, 0.6))
	_mat("eye_clear", Color(0.1, 0.9, 0.2), true)
	_mat("eye_blocked", Color(1.0, 0.1, 0.1), true)
	_mat("off", Color(0.15, 0.15, 0.15))
	_mat("green", Color(0.1, 0.9, 0.2), true)
	_mat("amber", Color(1.0, 0.6, 0.0), true)
	_mat("red", Color(1.0, 0.1, 0.1), true)
	_mat("cabinet", Color(0.75, 0.75, 0.72))
	_mat("btn_start", Color(0.1, 0.7, 0.2))
	_mat("btn_stop", Color(0.85, 0.1, 0.1))
	_mat("btn_reset", Color(0.15, 0.35, 0.9))
	_mat("estop", Color(0.9, 0.05, 0.05))

	var env := WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = Color(0.17, 0.19, 0.22)
	env.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.environment.ambient_light_color = Color(0.6, 0.6, 0.65)
	env.environment.ambient_light_energy = 0.6
	add_child(env)
	var sun := DirectionalLight3D.new()
	sun.rotation = Vector3(deg_to_rad(-55), deg_to_rad(-35), 0)
	sun.shadow_enabled = true
	add_child(sun)

	_box(Vector3(40, 0.1, 30), Vector3(3, -0.05, 3), materials.floor)

	for track in [Track.INFEED, Track.SORTER, Track.LANE1, Track.LANE2]:
		var spec: Dictionary = TRACKS[track]
		var mid := _track_pos(track, spec.length / 2.0)
		var along_x: bool = spec.dir.x != 0.0
		var size := Vector3(spec.length, 0.1, 0.9) if along_x else Vector3(0.9, 0.1, spec.length)
		_box(size, mid + Vector3(0, BELT_TOP - 0.05, 0), materials.belt)
		var frame := Vector3(spec.length, BELT_TOP - 0.1, 0.8) if along_x else Vector3(0.8, BELT_TOP - 0.1, spec.length)
		_box(frame, mid + Vector3(0, (BELT_TOP - 0.1) / 2.0, 0), materials.frame)
		# motor at the discharge end, lit when running
		var motor_pos := _track_pos(track, spec.length - 0.3) + (Vector3(0, 0.6, -0.65) if along_x else Vector3(0.65, 0.6, 0))
		motor_leds[track] = _box(Vector3(0.3, 0.3, 0.3), motor_pos, materials.off)
		if spec.next == -1:
			var stop_pos := _track_pos(track, spec.length + 0.05) + Vector3(0, BELT_TOP + 0.15, 0)
			_box(Vector3(0.1, 0.3, 0.9) if along_x else Vector3(0.9, 0.3, 0.1), stop_pos, materials.yellow)

	_label("INFEED", _track_pos(Track.INFEED, 1.0) + Vector3(0, 1.6, -0.8))
	_label("SORTER", _track_pos(Track.SORTER, 0.8) + Vector3(0, 1.6, -0.8))
	_label("LANE 1 (small/red)", _track_pos(Track.LANE1, 5.5) + Vector3(0.8, 1.4, 0))
	_label("LANE 2 (large/blue)", _track_pos(Track.LANE2, 5.0) + Vector3(0, 1.4, -0.8))

	for bit in EYES:
		var spec: Array = EYES[bit]
		var p := _track_pos(spec[0], spec[1])
		var along_x: bool = TRACKS[spec[0]].dir.x != 0.0
		var beam_size := Vector3(0.03, 0.03, 1.1) if along_x else Vector3(1.1, 0.03, 0.03)
		eye_beams[bit] = _box(beam_size, p + Vector3(0, BELT_TOP + 0.15, 0), materials.eye_clear)
		var post_off := Vector3(0, 0, -0.6) if along_x else Vector3(-0.6, 0, 0)
		_box(Vector3(0.08, 0.5, 0.08), p + post_off + Vector3(0, BELT_TOP + 0.1, 0), materials.frame)

	# scanner arch
	var sp := _track_pos(Track.SORTER, 2.0)
	_box(Vector3(0.15, 1.4, 0.15), sp + Vector3(0, 0.7 + BELT_TOP / 2.0, -0.6), materials.frame)
	_box(Vector3(0.15, 1.4, 0.15), sp + Vector3(0, 0.7 + BELT_TOP / 2.0, 0.6), materials.frame)
	_box(Vector3(0.3, 0.15, 1.35), sp + Vector3(0, 1.45 + BELT_TOP / 2.0 + 0.1, 0), materials.yellow)
	_label("SCANNER", sp + Vector3(0, 2.4, 0), 40)

	# pusher sits on the -z side of the sorter and strokes toward +z
	pusher_node = _box(Vector3(0.9, 0.4, 0.1), Vector3(PUSHER_X, BELT_TOP + 0.2, -0.55), materials.yellow)
	_box(Vector3(0.5, 0.4, 0.5), Vector3(PUSHER_X, BELT_TOP + 0.2, -1.0), materials.frame)
	_label("PUSHER", Vector3(PUSHER_X, 1.8, -1.1), 40)

	_build_panel()
	_build_hud()

	camera = Camera3D.new()
	add_child(camera)
	_place_camera()
	get_viewport().physics_object_picking = true


func _build_panel() -> void:
	var base := Vector3(-5.5, 0, 2.6)
	_box(Vector3(1.6, 1.4, 0.5), base + Vector3(0, 0.7, 0), materials.cabinet)
	_label("CONTROL PANEL", base + Vector3(0, 1.75, 0), 36)
	var buttons := [
		[DI.PB_START, "START (S)", "btn_start", Vector3(-0.5, 1.1, 0.27)],
		[DI.PB_STOP, "STOP (X)", "btn_stop", Vector3(0.0, 1.1, 0.27)],
		[DI.PB_RESET, "RESET (R)", "btn_reset", Vector3(0.5, 1.1, 0.27)],
	]
	for spec in buttons:
		_clickable_button(base + spec[3], materials[spec[2]], 0.12, spec[1], func(): press(spec[0]))
	_clickable_button(base + Vector3(0, 0.55, 0.3), materials.estop, 0.2, "E-STOP (E)", toggle_estop)

	# stack light
	var tower := base + Vector3(1.3, 0, 0)
	_box(Vector3(0.08, 1.8, 0.08), tower + Vector3(0, 0.9, 0), materials.frame)
	var lamps := [[DO.LAMP_RED, 2.25], [DO.LAMP_AMBER, 2.0], [DO.LAMP_GREEN, 1.75]]
	for spec in lamps:
		var mi := MeshInstance3D.new()
		var cyl := CylinderMesh.new()
		cyl.top_radius = 0.12
		cyl.bottom_radius = 0.12
		cyl.height = 0.22
		mi.mesh = cyl
		mi.position = tower + Vector3(0, spec[1], 0)
		mi.material_override = materials.off
		add_child(mi)
		lamp_meshes[spec[0]] = mi


func _clickable_button(pos: Vector3, mat: Material, radius: float, text: String, action: Callable) -> void:
	var body := StaticBody3D.new()
	body.position = pos
	body.rotation = Vector3(deg_to_rad(90), 0, 0)  # face +z, toward the operator/camera
	var mi := MeshInstance3D.new()
	var cyl := CylinderMesh.new()
	cyl.top_radius = radius
	cyl.bottom_radius = radius
	cyl.height = 0.1
	mi.mesh = cyl
	mi.material_override = mat
	body.add_child(mi)
	var shape := CollisionShape3D.new()
	var cs := CylinderShape3D.new()
	cs.radius = radius
	cs.height = 0.1
	shape.shape = cs
	body.add_child(shape)
	body.input_event.connect(func(_cam, ev, _p, _n, _i):
		if ev is InputEventMouseButton and ev.pressed and ev.button_index == MOUSE_BUTTON_LEFT:
			action.call())
	add_child(body)
	var l := _label(text, pos + Vector3(0, -radius - 0.1, 0.06), 28)
	l.billboard = BaseMaterial3D.BILLBOARD_DISABLED
	l.pixel_size = 0.004


func _build_hud() -> void:
	var layer := CanvasLayer.new()
	add_child(layer)
	var panel := PanelContainer.new()
	panel.position = Vector2(10, 10)
	layer.add_child(panel)
	hud = Label.new()
	hud.add_theme_font_size_override("font_size", 15)
	panel.add_child(hud)
	help_label = Label.new()
	help_label.text = """Plant controls (the PLC decides everything else)
S start   X stop   R reset   E e-stop toggle
J jam next box at scanner     C clear stuck boxes
O trip a motor overload       K reset overload relays
D stick/free the pusher       N pull/reconnect network cable
1 / 2 empty lane              U lane auto-unload on/off
F random overloads on/off     H hide this help
Right-drag orbit, wheel zoom. Click panel buttons too."""
	help_label.add_theme_font_size_override("font_size", 14)
	var help_panel := PanelContainer.new()
	help_panel.anchor_top = 1.0
	help_panel.anchor_bottom = 1.0
	help_panel.offset_left = 10
	help_panel.offset_top = -180
	help_panel.offset_bottom = -10
	help_panel.grow_vertical = Control.GROW_DIRECTION_BEGIN
	help_panel.add_child(help_label)
	layer.add_child(help_panel)


func _place_camera() -> void:
	var offset := Vector3(0, 0, cam_dist).rotated(Vector3.RIGHT, cam_pitch).rotated(Vector3.UP, cam_yaw)
	camera.position = cam_target + offset
	camera.look_at(cam_target)


func _update_visuals() -> void:
	for b in boxes:
		var y := BELT_TOP + b.height / 2.0
		if b.track == Track.PUSH:
			var lane_entry := _track_pos(Track.LANE1, b.length / 2.0 + 0.02)
			b.node.position = b.push_from.lerp(lane_entry, pusher_ext) + Vector3(0, y, 0)
			b.node.rotation.y = 0.0
		else:
			b.node.position = _track_pos(b.track, b.s) + Vector3(0, y, 0)
			b.node.rotation.y = PI / 2.0 if b.track == Track.LANE1 else 0.0
	for bit in eye_beams:
		eye_beams[bit].material_override = materials.eye_blocked if _eye_blocked(bit) != null else materials.eye_clear
	for track in motor_leds:
		motor_leds[track].material_override = materials.green if _motor_running(track) else materials.off
	var lamp_mat := {DO.LAMP_GREEN: "green", DO.LAMP_AMBER: "amber", DO.LAMP_RED: "red"}
	for bit in lamp_meshes:
		lamp_meshes[bit].material_override = materials[lamp_mat[bit]] if _out(bit) else materials.off
	pusher_node.position.z = -0.55 + pusher_ext * 1.0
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
	if boxes.any(func(b): return b.stuck): plant_faults.append("box jammed")
	if jam_armed: plant_faults.append("jam armed")
	if comms_cut: plant_faults.append("cable pulled")
	var lines: Array = [
		"PLC  %s:%d  %s" % [client.host, client.port, conn],
		"State: %s     Horn: %s" % [IoMap.state_name(ir[IR.PACKML_STATE]), "ON" if _out(DO.HORN) else "off"],
		"First fault: %d  %s" % [ir[IR.FIRST_FAULT], IoMap.FAULT_TEXT.get(ir[IR.FIRST_FAULT], "?")],
		"Active faults: %s" % (", ".join(PackedStringArray(faults)) if faults else "none"),
		"Lane 1: %d   Lane 2: %d   No-read: %d   Jams: %d" % [ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT], ir[IR.NOREAD_COUNT], ir[IR.JAM_COUNT]],
		"Uptime: %d s   Tracked: %d   Boxes on line: %d" % [uptime, ir[IR.TRACKED_COUNT], boxes.size()],
		"Plant conditions: %s" % (", ".join(PackedStringArray(plant_faults)) if plant_faults else "normal"),
		"Lane auto-unload: %s   Random faults: %s" % ["on" if auto_unload else "OFF", "ON" if random_faults else "off"],
		"",
	]
	lines.append_array(event_log)
	hud.text = "\n".join(PackedStringArray(lines))


# ====================================================== headless autotest
# Drives the plant like an operator and checks the PLC responds. Exit 0 = pass.
var _at_stage := 0
var _at_mark := 0.0


func _at(msg: String) -> void:
	autotest_log.append(msg)
	print("AUTOTEST ", msg)


func _autotest_step() -> void:
	var state: int = plc_ir[IR.PACKML_STATE]
	var t := sim_time - _at_mark
	match _at_stage:
		0:  # wait for link and PLC heartbeat
			if client.is_online() and sim_time - plc_hb_changed_at < 0.2 and sim_time > 1.0:
				_at("link up, PLC state %s fault %d" % [IoMap.state_name(state), plc_ir[IR.FIRST_FAULT]])
				press(DI.PB_RESET)
				_at_stage = 1; _at_mark = sim_time
			elif sim_time > 10.0:
				_autotest_end(false, "no PLC link: " + client.last_error)
		1:
			if t > 1.5:
				if state != IoMap.PackML.STOPPED:
					_autotest_end(false, "reset did not reach STOPPED (state %s)" % IoMap.state_name(state)); return
				press(DI.PB_START)
				_at_stage = 2; _at_mark = sim_time
		2:
			if t > 2.5:
				if state != IoMap.PackML.EXECUTE:
					_autotest_end(false, "start did not reach EXECUTE"); return
				_at("EXECUTE reached, running 25 s")
				_at_stage = 3; _at_mark = sim_time
		3:
			if state != IoMap.PackML.EXECUTE:
				_autotest_end(false, "left EXECUTE unexpectedly: fault %d" % plc_ir[IR.FIRST_FAULT]); return
			if t > 25.0:
				var l1: int = plc_ir[IR.LANE1_COUNT]
				var l2: int = plc_ir[IR.LANE2_COUNT]
				_at("sorted lane1=%d lane2=%d noread=%d" % [l1, l2, plc_ir[IR.NOREAD_COUNT]])
				if l1 == 0 or l2 == 0:
					_autotest_end(false, "boxes not reaching both lanes"); return
				var wrong := boxes.filter(func(b): return (b.track == Track.LANE1 and b.kind != IoMap.BoxType.SMALL_RED) or (b.track == Track.LANE2 and b.kind == IoMap.BoxType.SMALL_RED))
				if not wrong.is_empty():
					_autotest_end(false, "%d box(es) in the wrong lane" % wrong.size()); return
				toggle_estop()
				_at_stage = 4; _at_mark = sim_time
		4:
			if t > 0.5:
				if state != IoMap.PackML.ABORTED or plc_ir[IR.FIRST_FAULT] != IoMap.Fault.ESTOP:
					_autotest_end(false, "e-stop not detected"); return
				if outputs & ((1 << DO.M_INFEED) | (1 << DO.M_SORTER)):
					_autotest_end(false, "motors still on after e-stop"); return
				_at("e-stop -> ABORTED, fault 100, motors off")
				jam_armed = true
				toggle_estop()
				press(DI.PB_RESET)
				_at_stage = 5; _at_mark = sim_time
		5:
			if t > 1.5 and _at_stage == 5:
				press(DI.PB_START)
				_at_stage = 6; _at_mark = sim_time
		6:
			if state == IoMap.PackML.ABORTED:
				if plc_ir[IR.FIRST_FAULT] != IoMap.Fault.JAM_SCANNER:
					_autotest_end(false, "expected jam 201, got %d" % plc_ir[IR.FIRST_FAULT]); return
				_at("injected jam -> fault 201 after %.1f s" % t)
				_autotest_end(true, "")
			elif t > 15.0:
				_autotest_end(false, "jam not detected")


func _autotest_end(ok: bool, why: String) -> void:
	_at("PASS" if ok else "FAIL: " + why)
	autotest = false
	get_tree().quit(0 if ok else 1)
