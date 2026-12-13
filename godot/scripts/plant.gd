## Plant simulation: building, conveyors, boxes, sensors, robot cells, AMRs, docks.
##
## No line control logic lives here. Each physics tick the plant
##   1. moves boxes on whichever belts the PLC is running and positions the
##      pushers and robot handshakes the PLC commands,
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
const Technician := preload("res://scripts/technician.gd")
const DI := IoMap.DI
const DO := IoMap.DO
const IR := IoMap.IR
const HR := IoMap.HR
const CellDI := IoMap.CellDI
const CellDO := IoMap.CellDO
const SortDI := IoMap.SortDI

# ----------------------------------------------------------------- tuning
const BELT_SPEED := 1.2          # m/s, all belts except the pick zones
const BELT_TOP := 0.85
const BOX_GAP := 0.03
const INDUCT_GAP := 1.8          # metering belt releases boxes this far apart onto the sorter: room for a pusher
                                 # to stroke and retract (0.85 s at 1.8 m/s) before the next box reaches it
const SPAWN_INTERVAL := 2.5      # 24 boxes/min: ~60-70 % of what the two robot cells can palletize
const MAX_BOXES := 80
const PUSHER_STROKE_TIME := 0.25
const BUTTON_HOLD := 0.25
const PLC_WATCHDOG := 1.0
const RANDOM_FAULT_MTBF := 150.0
const CART_DECK_TOP := 0.48
const PICK_CLEARANCE := 0.6
const UNLOAD_TIME := 3.0         # a full cart is unloaded inside the dark trailer, then comes back empty
const PS_SCAN_TIME := 3.0        # problem solve: six-sided re-scan (bottom camera between the rollers)
const PS_OCR_TIME := 2.0         # OCR of the printed address / tracking text on a damaged label
const PS_MANIFEST_TIME := 1.5    # weigh + dimension the box and search the trailer manifest
const PS_OPERATOR_TIME := 6.0    # remote operator reviews the camera images and the candidate match
const PS_LABEL_TIME := 2.0       # print-and-apply a new top label
const PS_SPUR_SPEED := 0.8       # station spur conveyor (reversible)
const PS_HOLD_S := 1.0           # separator before the station bank: front of a waiting box, s on PS_RET
const PS_STATION_X := [2.6, 0.8, -1.0]
const PS_REPAIR_TIME := 25.0     # technician: problem-solve station back in service
const ARM_REPAIR_TIME := 35.0    # technician: robot cell back in service
const TECH_DISPATCH := 3.0       # remote diagnostics decide a technician is needed
const XFER_TIME := 0.7           # right-angle transfer: box lifted off one conveyor onto the other
const AMR_REPAIR_TIME := 75.0    # AMR that reported a fault: back in service after this long on its charger
const AMR_REMOTE_RESET := 40.0   # AMR stopped dead (lost its position): remote operator re-localises it
const BAT_LOW := 25.0            # %: finish the job, then hand the cell over and go to charge
const BAT_READY := 60.0          # %: charged enough to leave the charger for work
const BAT_DRAIN_MOVE := 0.45     # %/s while driving (scaled so rotations show up in a few minutes)
const BAT_DRAIN_IDLE := 0.05     # %/s standing
const BAT_CHARGE := 1.0          # %/s on a charger
const CONTRAFLOW_COST := 8.0     # route cost factor for running against a one-way lane (detours only)

enum Track { INDUCT, INFEED, SORTER, LANE1, PICK1, LANE2, PICK2, EXCEPT, PS_OUT, PS_RET, PS_MERGE, PS_ST1, PS_ST2, PS_ST3, METER, PUSH, XFER, ROBOT, DROPPED }
const TRACK_NAMES := ["induct", "infeed", "sorter", "lane1", "pick1", "lane2", "pick2", "except", "ps_out", "ps_ret", "ps_merge", "ps_st1", "ps_st2", "ps_st3", "meter", "push", "xfer", "robot", "dropped"]
const BELTS := [Track.INDUCT, Track.INFEED, Track.METER, Track.SORTER, Track.LANE1, Track.PICK1, Track.LANE2, Track.PICK2, Track.EXCEPT, Track.PS_OUT, Track.PS_RET, Track.PS_MERGE, Track.PS_ST1, Track.PS_ST2, Track.PS_ST3]
const PS_TRACKS := [Track.PS_ST1, Track.PS_ST2, Track.PS_ST3]
const TRACKS := {
	Track.INDUCT: {"start": Vector3(-16, 0, 0), "dir": Vector3(1, 0, 0), "length": 5.2, "motor": DO.M_INDUCT, "next": Track.INFEED, "rollers": true},
	Track.INFEED: {"start": Vector3(-10.8, 0, 0), "dir": Vector3(1, 0, 0), "length": 7.6, "motor": DO.M_INFEED, "next": Track.METER, "rollers": true},
	# metering belt: holds the front box until the one ahead on the sorter is INDUCT_GAP clear, then
	# releases it (its own drive, part of the infeed; the belt visibly stops while it holds)
	Track.METER: {"start": Vector3(-3.2, 0, 0), "dir": Vector3(1, 0, 0), "length": 1.2, "motor": DO.M_INFEED, "next": Track.SORTER},
	# the sorter runs faster than the infeed so boxes speed up as they come aboard and gaps open
	Track.SORTER: {"start": Vector3(-2, 0, 0), "dir": Vector3(1, 0, 0), "length": 8.0, "motor": DO.M_SORTER, "next": Track.LANE2, "speed": 1.8},
	Track.LANE1: {"start": Vector3(3.5, 0, 0.55), "dir": Vector3(0, 0, 1), "length": 5.8, "motor": DO.M_LANE1, "next": Track.PICK1, "rollers": true},
	Track.PICK1: {"start": Vector3(3.5, 0, 6.35), "dir": Vector3(0, 0, 1), "length": 1.2, "motor": DO.M_LANE1, "next": -1, "rollers": true},
	Track.LANE2: {"start": Vector3(6, 0, 0), "dir": Vector3(1, 0, 0), "length": 5.8, "motor": DO.M_LANE2, "next": Track.PICK2, "rollers": true},
	Track.PICK2: {"start": Vector3(11.8, 0, 0), "dir": Vector3(1, 0, 0), "length": 1.2, "motor": DO.M_LANE2, "next": -1, "rollers": true},
	# exception lane: no-reads go to the problem-solve table at its end
	Track.EXCEPT: {"start": Vector3(5.0, 0, -0.55), "dir": Vector3(0, 0, -1), "length": 3.6, "motor": DO.M_EXCEPT, "next": -1, "rollers": true},
	# problem-solve line: no-reads from the exception lane pass the station bank; re-labelled boxes transfer
	# to the merge at its end and go back onto the infeed, rejects run straight on through the west wall
	Track.PS_RET: {"start": Vector3(4.4, 0, -3.85), "dir": Vector3(-1, 0, 0), "length": 14.4, "motor": -1, "next": Track.PS_OUT, "rollers": true},
	Track.PS_OUT: {"start": Vector3(-10.0, 0, -3.85), "dir": Vector3(-1, 0, 0), "length": 3.2, "motor": -1, "next": -1},
	# problem-solve station spurs (reversible): in through the station's separator, back out the same way
	Track.PS_ST1: {"start": Vector3(2.6, 0, -4.3), "dir": Vector3(0, 0, -1), "length": 1.1, "motor": -1, "next": -1, "rollers": true},
	Track.PS_ST2: {"start": Vector3(0.8, 0, -4.3), "dir": Vector3(0, 0, -1), "length": 1.1, "motor": -1, "next": -1, "rollers": true},
	Track.PS_ST3: {"start": Vector3(-1.0, 0, -4.3), "dir": Vector3(0, 0, -1), "length": 1.1, "motor": -1, "next": -1, "rollers": true},
	Track.PS_MERGE: {"start": Vector3(-9.7, 0, -4.3), "dir": Vector3(0, 0, 1), "length": 3.8, "motor": -1, "next": -1, "rollers": true},
}
const BELT_NAMES := {Track.INDUCT: "INDUCT", Track.INFEED: "INFEED", Track.SORTER: "SORTER", Track.LANE1: "LANE 1",
	Track.PICK1: "PICK ZONE 1", Track.LANE2: "LANE 2", Track.PICK2: "PICK ZONE 2", Track.EXCEPT: "EXCEPTIONS", Track.PS_RET: "PROBLEM-SOLVE LINE"}

# Photo-eyes: [register word, bit, track, s]
const W_DI := 0
const W_SORT := 6
const EYES := [
	[W_DI, DI.PE_INFEED, Track.INFEED, 7.3],
	[W_DI, DI.PE_SCANNER, Track.SORTER, 2.0],
	[W_DI, DI.PE_DIVERTER, Track.SORTER, 5.75],
	[W_SORT, SortDI.PE_DIVERTER2, Track.SORTER, 7.25],
	# one eye per lane over the landing zone: its edge counts a box in, blocked = no room for another
	[W_DI, DI.PE_LANE1, Track.LANE1, 0.8],
	[W_DI, DI.PE_LANE2, Track.LANE2, 0.8],
	[W_DI, DI.PE_LANE1_PICK, Track.PICK1, 0.9],
	[W_DI, DI.PE_LANE2_PICK, Track.PICK2, 0.9],
	[W_SORT, SortDI.PE_EXCEPT_FULL, Track.EXCEPT, 1.0],
]

# Pushers on the sorter: s = pusher centre, side = where the cylinder sits (-1: -z side pushing +z)
const PUSHERS := [
	{"s": 5.5, "side": -1.0, "dest": Track.LANE1, "out": DO.DIVERTER_EXTEND, "name": "PUSHER 1"},
	{"s": 7.0, "side": 1.0, "dest": Track.EXCEPT, "out": DO.DIVERTER2_EXTEND, "name": "PUSHER 2"},
]

## Palletizing cells: two cart stations each and their dock. AMRs plan over the route network NAV.
const CELLS := {
	1: {
		"accum": Track.LANE1, "lane": Track.PICK1, "capacity": IoMap.CART1_CAPACITY,
		"robot": Vector3(1.9, 0, 7.3), "home_dir": Vector3(0, 0, 1),
		# two cart stations: [position, aisle point the AMR approaches from]
		"stations": [[Vector3(1.9, 0, 8.75), Vector3(1.9, 0, 10.6)], [Vector3(0.45, 0, 7.3), Vector3(0.45, 0, 10.6)]],
		"station_nodes": ["s1a", "s1b"], "approach_nodes": ["a1a", "a1b"], "buffer_node": "b1",
		# dock exchange: drop the full cart, pick up an empty one waiting beside it
		"drop": Vector3(18.2, 0, 6.3), "pickup": Vector3(18.2, 0, 7.7), "drop_node": "d1", "pickup_node": "p1", "dock_aisle": "k1d",
		"dock_x": 19.6, "trailer_z": 7.0,
		"tug_home": Vector3(20.5, 0, 7.0), "trailer_drop": Vector3(23.0, 0, 7.0), "trailer_pool": Vector3(25.5, 0, 7.0),
		"columns": [Vector2(0, -0.31), Vector2(0, 0.31)],
		"fence": Rect2(-0.5, 6.1, 5.0, 3.6),
		"openings": [["n", 3.0, 4.0, "conveyor"], ["s", -0.35, 2.65, "amr"]],
		"gate": ["w", 8.2, 9.4],
	},
	2: {
		"accum": Track.LANE2, "lane": Track.PICK2, "capacity": IoMap.CART2_CAPACITY,
		"robot": Vector3(12.75, 0, -1.45), "home_dir": Vector3(-1, 0, 0),
		"stations": [[Vector3(12.75, 0, -2.9), Vector3(12.75, 0, -4.7)], [Vector3(14.2, 0, -1.45), Vector3(14.2, 0, -4.7)]],
		"station_nodes": ["s2a", "s2b"], "approach_nodes": ["a2a", "a2b"], "buffer_node": "b2",
		"drop": Vector3(18.2, 0, -3.6), "pickup": Vector3(18.2, 0, -2.2), "drop_node": "d2", "pickup_node": "p2", "dock_aisle": "k2d",
		"dock_x": 19.6, "trailer_z": -2.9,
		"tug_home": Vector3(20.5, 0, -2.9), "trailer_drop": Vector3(23.0, 0, -2.9), "trailer_pool": Vector3(25.5, 0, -2.9),
		"columns": [Vector2(0, -0.31), Vector2(0, 0.31)],
		"fence": Rect2(11.2, -3.9, 3.9, 4.65),
		"openings": [["w", -0.5, 0.5, "conveyor"], ["n", 12.0, 14.95, "amr"]],
		"gate": ["e", -3.4, -2.4],
	},
}

## AMR route network: floor points and the aisles between them. The fleet manager plans every
## move over it (shortest path), so a job starts from wherever the AMR is, not from a fixed home.
## Each cell's aisle, its stations and its dock spots (drop, pickup and an overflow buffer where a
## full cart can wait while the drop spot is still taken). Between the docks is the busiest
## stretch, the spine to the fleet's four chargers on the east wall: two one-way lanes (west lane
## towards cell 2, east lane towards cell 1) with a crossover at every charger, so units can get
## around one that has stopped dead. A unit reserves every node of its route before it moves and
## releases them behind it, so two units never share a node; units only ever wait at the end of a
## route (stations, dock spots, chargers), never in an aisle.
## The last edge into any cart spot (station, dock pickup / drop, overflow buffer) runs straight along x
## or z: an AMR drives in under a cart between its corner posts and out the same way. Across open
## floor, where there is nothing to drive under, routes may cut diagonally to save distance.
const NAV := {
	"a1b": Vector3(0.45, 0, 10.6), "a1a": Vector3(1.9, 0, 10.6), "m1": Vector3(6.0, 0, 10.6),
	"s1b": Vector3(0.45, 0, 7.3), "s1a": Vector3(1.9, 0, 8.75), "j1": Vector3(16.8, 0, 10.6),
	"k1p": Vector3(16.8, 0, 7.7), "k1d": Vector3(16.8, 0, 6.3), "p1": Vector3(18.2, 0, 7.7), "d1": Vector3(18.2, 0, 6.3),
	"q1": Vector3(16.8, 0, 4.85), "e5": Vector3(17.0, 0, 4.85), "b1": Vector3(18.2, 0, 4.85),
	"w4": Vector3(16.0, 0, 3.6), "w3": Vector3(16.0, 0, 2.4), "w2": Vector3(16.0, 0, 1.2), "w1": Vector3(16.0, 0, 0.0),
	"e4": Vector3(17.0, 0, 3.6), "e3": Vector3(17.0, 0, 2.4), "e2": Vector3(17.0, 0, 1.2), "e1": Vector3(17.0, 0, 0.0),
	"c4": Vector3(18.2, 0, 3.6), "c3": Vector3(18.2, 0, 2.4), "c2": Vector3(18.2, 0, 1.2), "c1": Vector3(18.2, 0, 0.0),
	"q0": Vector3(16.8, 0, -1.0),
	"k2p": Vector3(16.8, 0, -2.2), "k2d": Vector3(16.8, 0, -3.6), "p2": Vector3(18.2, 0, -2.2), "d2": Vector3(18.2, 0, -3.6),
	"j2": Vector3(16.8, 0, -4.7), "q2": Vector3(16.8, 0, -5.15), "b2": Vector3(18.2, 0, -5.15),
	"a2b": Vector3(14.2, 0, -4.7), "a2a": Vector3(12.75, 0, -4.7),
	"s2a": Vector3(12.75, 0, -2.9), "s2b": Vector3(14.2, 0, -1.45),
}
## [a, b] two-way, [a, b, true] one-way a -> b
const NAV_EDGES := [["a1b", "a1a"], ["a1a", "m1"], ["m1", "j1"], ["m1", "k1p"], ["a1b", "s1b"], ["a1a", "s1a"], ["j1", "k1p"], ["k1p", "k1d"],
	["k1p", "p1"], ["k1d", "d1"], ["k1d", "q1"], ["q1", "e5"], ["e5", "b1"],
	["q1", "w4", true], ["w4", "w3", true], ["w3", "w2", true], ["w2", "w1", true], ["w1", "q0", true],
	["q0", "e1", true], ["e1", "e2", true], ["e2", "e3", true], ["e3", "e4", true], ["e4", "q1", true],
	["w1", "e1"], ["w2", "e2"], ["w3", "e3"], ["w4", "e4"],
	["e1", "c1"], ["e2", "c2"], ["e3", "c3"], ["e4", "c4"],
	["q0", "k2p"], ["k2p", "k2d"], ["k2p", "p2"], ["k2d", "d2"], ["k2d", "j2"], ["j2", "q2"], ["q2", "b2"],
	["j2", "a2b"], ["a2b", "a2a"], ["a2a", "s2a"], ["a2b", "s2b"]]
const SPINE := ["w1", "w2", "w3", "w4", "e1", "e2", "e3", "e4"]
const PADS := ["c1", "c2", "c3", "c4"]
const STATION_NODES := ["s1a", "s1b", "s2a", "s2b"]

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
	var turned := false           # crossed a right-angle transfer: its long side now lies across the belt
	var ps_cause := ""            # why a no-read did not read (hidden: problem solve has to find out)
	var ps_visits := 0
	var ps_state := ""            # on the problem-solve line: queued, claimed, in, ok, reject
	var ps_station := -1
	var xfer_src := -1
	var xfer_src_s := 0.0
	var xfer_s := 0.0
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
var sim_time := 0.0
var event_log: Array[String] = []
var carts_loaded := 0

## per cell runtime: robot, amr, cart, gate_closed, job, gate_pivot, gate_sign,
## tug, staging
var cells := {}

# visuals
var eye_beams: Array = []
var motor_leds := {}
var belt_mats := {}
var lamp_meshes := {}
var pusher_plates: Array[Node3D] = []
var ps_beacon: MeshInstance3D
var ps_beeper: AudioStreamPlayer3D
var _beacon_was := false
var _beep_next := 0.0
var fleet: Array = []           # AMR units: {unit, name, node, state, cell, battery, fault, stopped, until}
var fleet_failures := 0
var fleet_takeovers := 0
var fleet_detours := 0
var node_owner := {}            # route-network node -> fleet unit standing on it or with it reserved on its route
var techs: Array = []           # technician call-outs: {kind: arm|ps, n, tech, phase, until, label}
var repairs_done := 0
var cell_reset_until := {1: -1.0, 2: -1.0}
var noread_rate := 0.1
var ps_stations: Array = []     # {i, x, track, up, box, step, until, ok, status, lines, reason, board, light, blade, down_since}
var ps_hold_blade: Node3D
var _prof: Array[float] = [0.0, 0.0, 0.0, 0.0, 0.0]   # ms: belts, cells+fleet, modbus, visuals, collision check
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
var soak_banner := ""         # shown on the HUD during a live stress test
var soak_saw_resume := false
var soak_saw_abort := false
var screenshot_path := ""
var tour_every := 0.0           # --tour=N: cycle the F1-F5 camera views every N s
var _tour_next := 0.0
var _tour_i := 0
var screenshot_after := 8.0


func _ready() -> void:
	var args := _user_args()
	Engine.max_physics_steps_per_frame = 12  # catch up after a slow rendered frame instead of losing plant time
	var host: String = args.get("host", IoMap.DEFAULT_HOST)
	var port := int(args.get("port", IoMap.DEFAULT_PORT))
	autotest = args.has("autotest")
	status_every = float(args.get("status-every", 0.0))
	snapshot_every = float(args.get("snapshot-every", 0.0))
	snapshot_dir = str(args.get("snapshot-dir", ""))
	_next_status = status_every
	_next_snapshot = snapshot_every
	soak_len = float(args.get("soak", 0.0))
	scenario = str(args.get("scenario", ""))
	check_collisions = autotest or soak_len > 0.0 or scenario != "" or args.has("check-collisions")
	screenshot_path = str(args.get("screenshot", ""))
	tour_every = float(args.get("tour", 0.0))
	_tour_next = tour_every
	screenshot_after = float(args.get("after", 8.0))
	if args.has("camera"):
		var keys := [KEY_F1, KEY_F2, KEY_F3, KEY_F4, KEY_F5]
		_set_camera(CAMERAS[keys[clampi(int(args["camera"]) - 1, 0, 4)]], true)
	if args.has("look"):  # --look=x,y,z,dist,yaw,pitch for close-up screenshots
		var v: PackedFloat64Array = str(args["look"]).split_floats(",")
		_set_camera([Vector3(v[0], v[1], v[2]), v[3], v[4], v[5]], true)
	if args.has("autostart") or soak_len > 0.0 or scenario != "":
		get_tree().create_timer(1.0).timeout.connect(func(): press(DI.PB_RESET))
		get_tree().create_timer(2.6).timeout.connect(func(): press(DI.PB_START))
	client = ModbusClient.new(host, port, IoMap.UNIT_ID)
	client.connection_changed.connect(_on_connection_changed)
	plc_ir.resize(IoMap.IR_COUNT)
	plc_ir.fill(0)
	mats = Look.build_materials()
	_build_world()
	if args.has("audit-routes"):
		_audit_routes()
		get_tree().quit(0)
		return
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
	var t0 := Time.get_ticks_usec()
	client.poll()
	_update_outputs()
	_random_faults(dt)
	_move_pushers(dt)
	_move_boxes(dt)
	_spawn(dt)
	var t1 := Time.get_ticks_usec()
	_step_cells(dt)
	_step_problem_solve(dt)
	for b in boxes.filter(func(x): return x.track == Track.PS_OUT and x.s >= TRACKS[Track.PS_OUT].length - x.length / 2.0 - 0.01):
		_remove_box(b)  # through the wall into the dark: gone to the warehouse
	var t2 := Time.get_ticks_usec()
	_exchange_io()
	var t3 := Time.get_ticks_usec()
	_update_visuals(dt)
	var t4 := Time.get_ticks_usec()
	if check_collisions:
		_check_overlaps()
	var t5 := Time.get_ticks_usec()
	for i in 5:
		_prof[i] = _prof[i] * 0.98 + 0.02 * float([t1 - t0, t2 - t1, t3 - t2, t4 - t3, t5 - t4][i]) / 1000.0
	if autotest:
		_autotest_step()
	if soak_len > 0.0:
		_soak_step()
	if scenario != "":
		_scenario_step()
	if tour_every > 0.0 and sim_time >= _tour_next:
		_tour_next += tour_every
		_tour_i = (_tour_i + 1) % 5
		_set_camera(CAMERAS[[KEY_F1, KEY_F2, KEY_F3, KEY_F4, KEY_F5][_tour_i]], false)
	if status_every > 0.0 and sim_time >= _next_status:
		_next_status += status_every
		_print_status()
	if snapshot_every > 0.0 and snapshot_dir != "" and sim_time >= _next_snapshot:
		_next_snapshot += snapshot_every
		var path := "%s/snap_%04d.png" % [snapshot_dir, int(sim_time)]
		# PNG encoding takes long enough to stall the simulation; the PLC keeps real time, so a
		# stalled plant looks like a slow pusher. Encode and write on a worker thread.
		var img := get_viewport().get_texture().get_image()
		WorkerThreadPool.add_task(func(): img.save_png(path))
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


## Plant-side watchdog: drives, pushers and robots drop out when the PLC stops talking.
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
	if track in TRACKS and TRACKS[track].motor == -1:
		return true  # building conveyor outside this line's PLC (problem-solve outbound)
	if track == Track.METER:
		return _out(DO.M_INFEED) and not ol_infeed and not _meter_holding()
	return _out(TRACKS[track].motor)


## The metering belt stops with its front box at the release point until the sorter is running
## and the box ahead on the sorter is INDUCT_GAP clear of the sorter's start.
func _meter_holding() -> bool:
	var spec: Dictionary = TRACKS[Track.METER]
	var front: Box = null
	for b in boxes:
		if b.track == Track.METER and (front == null or b.s > front.s):
			front = b
	if front == null or front.s + front.length / 2.0 < spec.length - 0.02:
		return false
	if not _motor_running(Track.SORTER):
		return true
	return _rear_on(Track.SORTER) < INDUCT_GAP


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


# ---------------------------------------------------------- pushers and gates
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
				if b.push_k >= 0.99 and _room_at_entry(p.dest, b.width):
					_turn(b)  # pushed sideways: the box keeps its heading, so its width now lies along the lane
					b.track = p.dest
					b.s = b.length / 2.0 + 0.02


# ------------------------------------------------------------------ belts
func _move_boxes(dt: float) -> void:
	_step_transfers(dt)
	for track in [Track.PS_OUT, Track.PS_MERGE, Track.PS_RET, Track.PICK1, Track.PICK2, Track.LANE1, Track.LANE2, Track.EXCEPT, Track.SORTER, Track.METER, Track.INFEED, Track.INDUCT]:
		# a box the robot has gripped stays an obstacle in the pick zone until it is lifted clear
		# entries: [s, length, box riding this belt or null for a fixed obstacle]. Obstacles are
		# boxes no longer riding the belt but still physically on it (being lifted or pushed).
		var entries: Array = []
		for x in boxes:
			if x.track == track:
				entries.append([x.s, x.length, x])
			else:
				var os := _obstacle_s(x, track)
				if os < INF:
					entries.append([os, _extent_on(x, track), null])
		for po in _plate_obstacles(track):
			entries.append([po[0], po[1], null])
		entries.sort_custom(func(p, q): return p[0] > q[0])
		var running := _motor_running(track)
		var spec: Dictionary = TRACKS[track]
		var ahead_s := INF
		var ahead_len := 0.0
		for e in entries:
			var b: Box = e[2]
			if b != null and running and not b.stuck:
				var target := b.s + _speed(track) * dt
				if ahead_s < INF:
					target = minf(target, ahead_s - ahead_len / 2.0 - BOX_GAP - b.length / 2.0)
				elif spec.next == -1:
					target = minf(target, spec.length - b.length / 2.0)  # end stop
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
				target = minf(target, _box_stop(b, track))
				b.s = maxf(b.s, target)
				if spec.next != -1 and b.s >= spec.length and _box_stop(b, track) == INF:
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
	if x.track == Track.PS_MERGE and track == Track.PS_RET and x.s - x.length / 2.0 < 0.95:
		return TRACKS[Track.PS_RET].length - x.width / 2.0   # still in the corner transfer
	if x.track == Track.XFER:
		if track == x.push_dest:
			return x.xfer_s       # landing spot is held from the moment the transfer starts
		if track == x.xfer_src:
			return x.xfer_src_s   # still over the conveyor it is leaving until the transfer is done
	return INF


## Where a box on the problem-solve line has to stop: a waiting no-read at the separator before the
## station bank, a box sent to a station at that station's separator, a re-labelled box at the
## transfer to the merge. Rejects run on through the wall.
func _box_stop(b: Box, track: int) -> float:
	if track != Track.PS_RET:
		return INF
	match b.ps_state:
		"queued":
			return PS_HOLD_S - b.length / 2.0
		"claimed":
			return _ps_station_s(b.ps_station)
		"ok":
			return TRACKS[Track.PS_RET].length - b.length / 2.0
	return INF


func _ps_station_s(i: int) -> float:
	return (TRACKS[Track.PS_RET].start as Vector3).x - float(PS_STATION_X[i])


## Length an obstacle box takes up along `track`.
func _extent_on(x: Box, track: int) -> float:
	if x.track == Track.PS_MERGE and track == Track.PS_RET:
		return x.width
	if x.track == Track.XFER and track == x.push_dest and _perpendicular(x.xfer_src, track):
		return x.width
	return x.length


## The box is now crosswise to the way it was travelling.
func _turn(b: Box) -> void:
	var l := b.length
	b.length = b.width
	b.width = l
	b.turned = not b.turned


## Is [s - len/2, s + len/2] on `track` free of every box riding it or still sitting on it?
func _room_at(track: int, s: float, length: float) -> bool:
	for x in boxes:
		var xs := x.s if x.track == track else _obstacle_s(x, track)
		if xs < INF and absf(xs - s) < (length + _extent_on(x, track)) / 2.0 + BOX_GAP:
			return false
	return true


## Right-angle transfer: lift the box off its conveyor and put it down on `dest` at `dest_s`.
func _start_xfer(b: Box, dest: int, dest_s: float) -> void:
	b.xfer_src = b.track
	b.xfer_src_s = b.s
	b.push_from = _track_pos(b.track, b.s)
	b.push_dest = dest
	b.xfer_s = dest_s
	b.push_k = 0.0
	b.track = Track.XFER


## Where a box would land if transferred straight across onto `dest` (its projection on that belt).
func _xfer_s(b: Box, dest: int) -> float:
	var spec: Dictionary = TRACKS[dest]
	var along := b.width if _perpendicular(b.track, dest) else b.length
	return clampf((_track_pos(b.track, b.s) - spec.start).dot(spec.dir), along / 2.0, spec.length - along / 2.0)


func _step_transfers(dt: float) -> void:
	for b in boxes:
		if b.track != Track.XFER:
			continue
		b.push_k = minf(1.0, b.push_k + dt / XFER_TIME)
		if b.push_k >= 1.0:
			if _perpendicular(b.xfer_src, b.push_dest):
				_turn(b)
			b.track = b.push_dest
			b.s = b.xfer_s
			if b.track == Track.INFEED:
				b.ps_state = ""   # back in the flow as an ordinary box
	# the return line hands boxes on at its two corners, each only into a free spot
	for b in boxes:
		if b.track == Track.PS_RET and b.ps_state == "ok" and b.s >= TRACKS[Track.PS_RET].length - b.length / 2.0 - 0.005:
			var ds := _xfer_s(b, Track.PS_MERGE)
			if _room_at(Track.PS_MERGE, ds, b.width):
				_start_xfer(b, Track.PS_MERGE, ds)
		elif b.track == Track.PS_MERGE and b.s >= TRACKS[Track.PS_MERGE].length - b.length / 2.0 - 0.005:
			var ds := _xfer_s(b, Track.INFEED)
			# merge onto the infeed: a free gap there and nothing about to come off the induct into it
			if _motor_running(Track.INFEED) and _room_at(Track.INFEED, ds, b.width) and _room_at(Track.INDUCT, TRACKS[Track.INDUCT].length - 0.4, 0.8):
				_start_xfer(b, Track.INFEED, ds)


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
	var kind: int = IoMap.BoxType.NONE if r < noread_rate else (IoMap.BoxType.SMALL if randf() < 0.5 else IoMap.BoxType.LARGE)
	var small := kind == IoMap.BoxType.SMALL or (kind == IoMap.BoxType.NONE and randf() < 0.5)
	var length := 0.5 if small else 0.8
	if not _room_at_entry(Track.INDUCT, length):
		return
	spawn_timer = SPAWN_INTERVAL
	var b := Box.new()
	b.id = next_box_id
	next_box_id = (next_box_id % 65535) + 1
	b.kind = kind
	if kind == IoMap.BoxType.NONE:
		var c := randf()
		b.ps_cause = "label_under" if c < 0.35 else ("label_damaged" if c < 0.65 else ("no_label" if c < 0.85 else "damaged_box"))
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
		robot.place_b = _cell_out(n, CellDO.R1_PLACE_B)
		robot.reset_cmd = _cell_out(n, CellDO.R1_RESET)
		robot.gate_closed = c["gate_closed"]
		robot.step(dt, _dropped_in_cell(n))
		c["tug"].paused = fleet_paused
		_dock_dispatch(n)
		c["tug"].step(dt)
		if c["breakdown_pending"] and robot.breakdown():
			c["breakdown_pending"] = false
			_log("Robot %d: servo fault, cell %d stopped" % [n, n])
		if robot.fault_bit():
			_call_technician("arm", n)
		var pivot: Node3D = c["gate_pivot"]
		var target: float = (0.0 if c["gate_closed"] else 1.4) * float(c["gate_sign"])
		pivot.rotation.y = move_toward(pivot.rotation.y, target, dt * 2.5)
	_step_fleet(dt)
	_step_technicians(dt)


func _cart_reg(n: int, st: int) -> int:
	if n == 1:
		return IR.CART1A_COUNT if st == 0 else IR.CART1B_COUNT
	return IR.CART2A_COUNT if st == 0 else IR.CART2B_COUNT


## Problem solve (automated, vendor system). No-reads ride the exception lane onto the problem-solve
## line. A separator holds them before a bank of three stations and releases one at a time to a free
## station; that station's separator stops the box and transfers it onto the station spur, under a
## vision arch. Each station works out why the box did not read:
##   1. Six-sided re-scan, with a bottom camera between the rollers: reads a label that faced down,
##      and flags a crushed or open box.
##   2. Label present but unreadable: OCR of the printed address and tracking text.
##   3. Still unidentified (no label, or OCR failed): weigh and dimension the box, search this
##      trailer's manifest for unsorted packages that match, and have a remote operator confirm the
##      match on camera.
## Identified boxes get a new top label and go back out onto the line, to the merge onto the infeed;
## anything else (damaged, no confirmed match, or a second visit) runs on through the wall to the
## warehouse. A station that goes down is skipped (the others take its boxes) and a technician is
## called out to fix it.
var ps_handled := 0
var ps_returned := 0
var ps_rejected := 0


func _step_problem_solve(dt: float) -> void:
	var ex: Dictionary = TRACKS[Track.EXCEPT]
	for b in boxes:
		if b.track == Track.EXCEPT and b.s >= ex.length - b.length / 2.0 - 0.005:
			var ds := _xfer_s(b, Track.PS_RET)
			if _room_at(Track.PS_RET, ds, b.width):
				b.ps_state = "queued"
				b.ps_station = -1
				_start_xfer(b, Track.PS_RET, ds)
			break
	# separator before the bank: release the front waiting box to a free station
	var front: Box = null
	for b in boxes:
		if b.track == Track.PS_RET and b.ps_state == "queued" and b.s >= PS_HOLD_S - b.length / 2.0 - 0.01:
			front = b
	if front != null:
		for st in ps_stations:
			if st.up and st.box == null:
				front.ps_state = "claimed"
				front.ps_station = st.i
				st.box = front
				st.status = "box %d on its way in" % front.id
				break
	for b in boxes:
		if b.track == Track.PS_RET and b.ps_state == "claimed":
			var st: Dictionary = ps_stations[b.ps_station]
			if not st.up:
				# its station went down: take the next free station further down the line, else wait
				for st2 in ps_stations:
					if st2.up and st2.box == null and _ps_station_s(st2.i) > b.s:
						st.box = null
						st.status = ""
						b.ps_station = st2.i
						st2.box = b
						st2.status = "box %d on its way in" % b.id
						break
			elif b.s >= _ps_station_s(b.ps_station) - 0.01:
				b.ps_state = "in"
				_start_xfer(b, PS_TRACKS[b.ps_station], b.width / 2.0 + 0.02)
	for st in ps_stations:
		_step_ps_station(st, dt)


func _step_ps_station(st: Dictionary, dt: float) -> void:
	var b: Box = st.box
	if b == null or b.track == Track.XFER or b.ps_state != "in" or not st.up:
		return
	if sim_time < st.until:
		return
	var spec: Dictionary = TRACKS[st.track]
	match st.step:
		"":
			# spur carries the box in to its end stop under the arch
			b.s = minf(b.s + PS_SPUR_SPEED * dt, spec.length - b.length / 2.0)
			if b.s >= spec.length - b.length / 2.0 - 0.001:
				b.ps_visits += 1
				_ps_lines(st, "box %d (visit %d)" % [b.id, b.ps_visits])
				_ps_next(st, "scan", PS_SCAN_TIME, "six-sided re-scan, bottom camera")
		"scan":
			if b.ps_visits >= 2:
				_ps_decide(st, false, "still unreadable after a new label", "manual problem solve")
			elif b.ps_cause == "damaged_box":
				_ps_decide(st, false, "crushed corner / open flap", "to repack")
			elif b.ps_cause == "label_under":
				_ps_decide(st, true, "label facing down, read by the bottom camera", "")
			elif b.ps_cause == "label_damaged":
				_ps_lines(st, "found: label torn / smudged")
				_ps_next(st, "ocr", PS_OCR_TIME, "reading the printed text (OCR)")
			else:
				_ps_lines(st, "found: no label on any face")
				_ps_next(st, "manifest", PS_MANIFEST_TIME, "weighing, measuring, searching manifest")
		"ocr":
			if randf() < 0.85:
				_ps_decide(st, true, "OCR read the address and tracking number", "")
			else:
				_ps_lines(st, "OCR failed: text unreadable")
				_ps_next(st, "manifest", PS_MANIFEST_TIME, "weighing, measuring, searching manifest")
		"manifest":
			var size: Vector3 = b.node.get_meta("size")
			_ps_lines(st, "%.1f kg, %dx%dx%d cm: %d manifest match(es)" % [2.0 + size.y * 9.0, int(size.x * 100), int(size.z * 100), int(size.y * 100), 1 + randi() % 3])
			_ps_next(st, "operator", PS_OPERATOR_TIME, "remote operator checking the match")
		"operator":
			if randf() < 0.8:
				_ps_decide(st, true, "remote operator confirmed the match", "")
			else:
				_ps_decide(st, false, "operator could not confirm a match", "manual problem solve")
		"label":
			st.step = "back"
			st.status = "sending back out"
		"back":
			# spur reverses and brings the box back to the line, then the separator transfers it across
			b.s = maxf(b.s - PS_SPUR_SPEED * dt, b.length / 2.0)
			if b.s <= b.length / 2.0 + 0.001:
				var s_line := _ps_station_s(st.i)
				if _room_at(Track.PS_RET, s_line, b.width):
					b.ps_state = "ok" if st.ok else "reject"
					_start_xfer(b, Track.PS_RET, s_line)
					st.box = null
					st.step = ""
					st.status = "idle"
					ps_handled += 1
					if st.ok:
						ps_returned += 1
					else:
						ps_rejected += 1
				else:
					st.status = "waiting for a gap on the line"


func _ps_next(st: Dictionary, step: String, seconds: float, status: String) -> void:
	st.step = step
	st.until = sim_time + seconds
	st.status = status


func _ps_lines(st: Dictionary, line: String) -> void:
	st.lines.append(line)
	while st.lines.size() > 4:
		st.lines.pop_front()


func _ps_decide(st: Dictionary, ok: bool, finding: String, where: String) -> void:
	var b: Box = st.box
	st.ok = ok
	if ok:
		_ps_lines(st, "found: " + finding)
		_ps_lines(st, "-> new label, back to the infeed")
		_relabel(b)
		_ps_next(st, "label", PS_LABEL_TIME, "printing and applying a new label")
		_log("PS-%d: box %d %s; new label, back to the infeed" % [st.i + 1, b.id, finding])
	else:
		_ps_lines(st, "found: " + finding)
		_ps_lines(st, "-> out to the warehouse (%s)" % where)
		st.step = "back"
		st.status = "sending out to the warehouse"
		_log("PS-%d: box %d %s; out to the warehouse (%s)" % [st.i + 1, b.id, finding, where])


func ps_station_down(i: int) -> void:
	var st: Dictionary = ps_stations[i]
	if not st.up:
		return
	st.up = false
	st.reason = ["vision camera fault", "label printer jam", "spur transfer motor fault"][randi() % 3]
	st.down_since = sim_time
	_log("PS-%d down: %s. Boxes go to the other stations" % [i + 1, st.reason])
	_call_technician("ps", i)


func _ps_text() -> String:
	var parts: Array[String] = []
	for st in ps_stations:
		var txt: String = "DOWN" if not st.up else (str(st.status) if st.box != null else "idle")
		parts.append("PS-%d %s" % [st.i + 1, txt])
	var waiting := boxes.filter(func(x): return x.track == Track.PS_RET and x.ps_state == "queued").size()
	return "  |  ".join(PackedStringArray(parts)) + "  |  waiting %d" % waiting


## Print-and-apply: the box now carries a readable label for its size.
func _relabel(b: Box) -> void:
	var size: Vector3 = b.node.get_meta("size")
	if randf() < 0.05:
		b.ps_cause = "label_damaged"  # label went on crooked: still a no-read, comes back for a second visit
		return
	b.kind = IoMap.BoxType.SMALL if size.y < 0.4 else IoMap.BoxType.LARGE
	var fresh := Look.make_box(mats, b.kind, size.x, size.z, size.y, b.id)
	fresh.add_to_group("shipping_box")
	fresh.set_meta("size", size)
	fresh.set_meta("id", b.id)
	add_child(fresh)
	fresh.global_transform = b.node.global_transform
	b.node.queue_free()
	b.node = fresh


func _dropped_in_cell(n: int) -> bool:
	return boxes.any(func(x): return x.track == Track.DROPPED and x.cell == n)


## Fleet manager (vendor system), modelled on a warehouse management system: four AMRs in one pool
## and one job list for both cells, rebuilt every tick from what the line reports:
##   deliver: an empty cart waiting at a dock pickup spot to an empty station
##   remove:  a full cart (the PLC's swap request) to its dock drop spot, or to the overflow buffer
##            beside it if the drop spot is still taken, so a second full cart never waits for one AMR
##   shift:   a full cart from the buffer onto the drop spot once the dock robot has cleared it
## Every free unit takes the job nearest to it; a cell whose robot has no cart it can fill gets its
## jobs first. Units are only ever taken off work between jobs, so a cart is never handed between
## AMRs. Below 25 % battery a unit finishes its job and charges; it leaves the charger again at 60 %.
## A unit that reports a fault finishes its job and goes out of service on a charger.
## rec.state: idle (on a charger or free), busy (on a job), maintenance (fault, out of service).
func _dock_dispatch(n: int) -> void:
	if fleet_paused:
		return
	var c: Dictionary = cells[n]
	var tug = c["tug"]
	if not tug.idle() or c["tug_job"]:
		return
	if c["drop"] != null and _drop_spot_clear(n):
		_start_tug_job(n)
	elif c["pickup"] == null and not c["pickup_claimed"] and not c["pool"].is_empty():
		_start_tug_restock(n)


func _fleet_jobs() -> Array:
	var jobs: Array = []
	for n in cells:
		var c: Dictionary = cells[n]
		var spec: Dictionary = CELLS[n]
		var usable := 0
		for st in 2:
			var cart = c["carts"][st]
			if cart != null and not c["outgoing"][st] and cart.count < spec.capacity:
				usable += 1
		var urgent := usable == 0
		if c["pickup"] != null and not c["pickup_claimed"]:
			for st in 2:
				if c["carts"][st] == null and not c["incoming"][st]:
					jobs.append({"type": "deliver", "cell": n, "st": st, "at": spec.pickup_node, "to": spec.station_nodes[st], "prio": 0 if urgent else 2})
					break
		for st in 2:
			var swap_bit: int = CellDO.CART1A_SWAP_REQ if st == 0 else CellDO.CART1B_SWAP_REQ
			if _cell_out(n, swap_bit) and c["carts"][st] != null and not c["outgoing"][st]:
				var dest := ""
				if c["drop"] == null and not c["drop_claimed"]:
					dest = spec.drop_node
				elif c["buffer"] == null and not c["buffer_claimed"]:
					dest = spec.buffer_node
				if dest != "":
					jobs.append({"type": "remove", "cell": n, "st": st, "at": spec.station_nodes[st], "to": dest, "prio": 1 if urgent else 3})
		if c["buffer"] != null and not c["buffer_claimed"] and c["drop"] == null and not c["drop_claimed"]:
			jobs.append({"type": "shift", "cell": n, "st": -1, "at": spec.buffer_node, "to": spec.drop_node, "prio": 4})
	return jobs


func _unit_available(rec: Dictionary) -> bool:
	if rec.state != "idle" or rec.fault or rec.stopped or not rec.unit.idle():
		return false
	if rec.node in PADS:
		return rec.battery >= BAT_READY
	return rec.battery >= BAT_LOW


## Hand out jobs: repeatedly the closest (unit, job) pair, priority first. A job whose start or end
## node is where another unit stands waits until that unit has moved on.
func _fleet_assign() -> void:
	if fleet_paused:
		return
	for _k in fleet.size():
		var jobs := _fleet_jobs()
		if jobs.is_empty():
			break
		var best_rec = null
		var best_job = null
		var best_cost := INF
		for rec in fleet:
			if not _unit_available(rec):
				continue
			for job in jobs:
				var o1 = node_owner.get(job.at)
				var o2 = node_owner.get(job.to)
				if (o1 != null and o1 != rec) or (o2 != null and o2 != rec):
					continue
				var cost: float = float(job.prio) * 6.0 + _nav_dist(rec.node, job.at, rec)
				if cost < best_cost:
					best_cost = cost
					best_rec = rec
					best_job = job
		if best_rec == null:
			break
		_start_job(best_rec, best_job)
	# pre-position: a cart one box from full with no unit under it gets the nearest free charged unit,
	# which parks under it so the swap starts the moment the PLC asks for it
	for n in cells:
		var spec: Dictionary = CELLS[n]
		for st in 2:
			var cart = cells[n]["carts"][st]
			var node: String = spec.station_nodes[st]
			if cart == null or cells[n]["outgoing"][st] or cart.count < spec.capacity - 1 or node_owner.get(node) != null:
				continue
			if fleet.any(func(r): return r.get("prepos", "") == node):
				continue
			var best = null
			var best_d := INF
			for rec in fleet:
				if _unit_available(rec) and rec.battery >= BAT_READY and rec.get("prepos", "") == "":
					var d := _nav_dist(rec.node, node, rec)
					if d < best_d:
						best = rec
						best_d = d
			if best != null:
				best.prepos = node
				_log("%s: cart %s at cell %d nearly full, moving under it" % [best.name, "AB"[st], n])
				_go(best, node, "waiting under the nearly full cart %s, cell %d" % ["AB"[st], n])
				best.unit.call_fn(func(): best.prepos = "")
	# free units: a charged one stays parked under the cart it delivered (it will usually be the one
	# that takes that cart to the dock when it is full); anything else, or a low battery, goes to charge
	for rec in fleet:
		var parked_ok: bool = rec.node in STATION_NODES and rec.battery >= BAT_READY
		if rec.state == "idle" and rec.unit.idle() and not rec.stopped and not rec.node in PADS and not parked_ok and not fleet_paused:
			var pad := _free_pad(rec)
			if pad != "":
				_go(rec, pad, "to charge" if rec.battery < BAT_READY else "to a charger (no work queued)")


func _start_job(rec: Dictionary, job: Dictionary) -> void:
	var n: int = job.cell
	var c: Dictionary = cells[n]
	var unit = rec.unit
	var st: int = job.st
	rec.state = "busy"
	rec.job = job
	match str(job.type):
		"deliver":
			var cart: Cart = c["pickup"]
			c["pickup_claimed"] = true
			c["incoming"][st] = true
			_log("%s: empty cart from dock %d to cell %d station %s" % [rec.name, n, n, "AB"[st]])
			_go(rec, job.at, "to the empty cart at dock %d" % n)
			unit.lift(cart.node, func():
				c["pickup"] = null
				c["pickup_claimed"] = false)
			_go(rec, job.to, "empty cart to cell %d station %s" % [n, "AB"[st]])
			unit.lower(func(_node):
				c["carts"][st] = cart
				c["incoming"][st] = false)
		"remove":
			var cart: Cart = c["carts"][st]
			var to_buffer: bool = job.to == CELLS[n].buffer_node
			c["outgoing"][st] = true
			if to_buffer:
				c["buffer_claimed"] = true
			else:
				c["drop_claimed"] = true
			_log("%s: full cart %s at cell %d to %s" % [rec.name, "AB"[st], n, "the overflow buffer" if to_buffer else "dock %d" % n])
			_go(rec, job.at, "to full cart %s, cell %d" % ["AB"[st], n])
			unit.lift(cart.node, func():
				c["carts"][st] = null
				c["outgoing"][st] = false)
			_go(rec, job.to, "full cart to %s" % ("overflow buffer %d" % n if to_buffer else "dock %d" % n))
			unit.lower(func(_node):
				if to_buffer:
					c["buffer"] = cart
					c["buffer_claimed"] = false
				else:
					c["drop"] = cart
					c["drop_claimed"] = false)
		"shift":
			var cart: Cart = c["buffer"]
			c["buffer_claimed"] = true
			c["drop_claimed"] = true
			_log("%s: buffered full cart onto dock %d" % [rec.name, n])
			_go(rec, job.at, "to the buffered cart, dock %d" % n)
			unit.lift(cart.node, func():
				c["buffer"] = null
				c["buffer_claimed"] = false)
			_go(rec, job.to, "buffered cart onto dock %d" % n)
			unit.lower(func(_node):
				c["drop"] = cart
				c["drop_claimed"] = false)
	unit.call_fn(func():
		rec.state = "idle"
		rec.job = null)


## Queue a drive to a route-network node. The route is planned when the unit sets off, from where it
## is, avoiding units stopped dead; every node of it is reserved before it moves (so it never meets
## another unit) and released behind it as it goes.
func _go(rec: Dictionary, to: String, note: String) -> void:
	rec.unit.follow(func(): return _route_next(rec, to), note)


## Route follower: returns the next waypoint, null to wait for the way to clear, true when arrived.
func _route_next(rec: Dictionary, to: String):
	if rec.get("next_node", "") != "":
		rec.node = rec.next_node
		rec.next_node = ""
		_release_others(rec)
	if rec.node == to:
		rec.waiting = ""
		rec.path = []
		_release_others(rec)
		return true
	var path: Array = rec.get("path", [])
	if path.is_empty():
		var route := _nav_route(rec.node, to, rec)
		if route.is_empty():
			rec.waiting = "no route to %s" % to
			return null
		var names: Array = route.map(func(r): return r[0])
		if not _reserve(rec, names):
			rec.waiting = "waiting for the way to clear"
			return null
		if route.any(func(r): return r[1]):
			fleet_detours += 1
			_log("%s: unit stopped ahead, going round it against the flow" % rec.name)
		rec.waiting = ""
		path = names
		rec.path = path
	var nm: String = path.pop_front()
	rec.next_node = nm
	return NAV[nm]


func _reserve(rec: Dictionary, nodes: Array) -> bool:
	for nm: String in nodes:
		var o = node_owner.get(nm)
		if o != null and o != rec:
			return false
	for nm: String in nodes:
		node_owner[nm] = rec
	return true


## Free every node the unit holds except where it is, where it is going next and the rest of its route.
func _release_others(rec: Dictionary) -> void:
	var keep: Array = rec.get("path", []).duplicate()
	keep.append(rec.node)
	if rec.get("next_node", "") != "":
		keep.append(rec.next_node)
	for nm in node_owner.keys():
		if node_owner[nm] == rec and not nm in keep:
			node_owner.erase(nm)


## Shortest route as [[node, against_the_flow], ...], avoiding nodes held by units stopped dead.
func _nav_route(from: String, to: String, rec = null) -> Array:
	if from == to:
		return []
	var blocked := {}
	for nm in node_owner:
		var o = node_owner[nm]
		if o != rec and o.stopped:
			blocked[nm] = true
	var dist := {from: 0.0}
	var prev := {}
	var contra := {}
	var open: Array = [from]
	while not open.is_empty():
		open.sort_custom(func(p, q): return dist[p] < dist[q])
		var cur: String = open.pop_front()
		if cur == to:
			break
		for e: Array in NAV_EDGES:
			var nb := ""
			var against := false
			if e[0] == cur:
				nb = e[1]
			elif e[1] == cur:
				nb = e[0]
				against = e.size() > 2
			else:
				continue
			if blocked.has(nb):
				continue
			var d: float = dist[cur] + (NAV[cur] as Vector3).distance_to(NAV[nb]) * (CONTRAFLOW_COST if against else 1.0)
			if d < dist.get(nb, INF):
				dist[nb] = d
				prev[nb] = cur
				contra[nb] = against
				open.append(nb)
	if not prev.has(to):
		return []
	var out: Array = []
	var cur2 := to
	while cur2 != from:
		out.push_front([cur2, contra[cur2]])
		cur2 = prev[cur2]
	return out


func _nav_dist(from: String, to: String, rec = null) -> float:
	var d := 0.0
	var cur := from
	for step: Array in _nav_route(from, to, rec):
		d += (NAV[cur] as Vector3).distance_to(NAV[step[0]])
		cur = step[0]
	return d


## The nearest charger nobody is on or heading to.
func _free_pad(rec: Dictionary) -> String:
	var best := ""
	var best_d := INF
	for pad: String in PADS:
		var o = node_owner.get(pad)
		if o != null and o != rec:
			continue
		var d := _nav_dist(rec.node, pad, rec)
		if d < best_d:
			best = pad
			best_d = d
	return best


func _drop_spot_clear(n: int) -> bool:
	for rec in fleet:
		if rec.unit.global_position.distance_to(CELLS[n].drop) < 1.3:
			return false
	return true


func _start_tug_job(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var tug = c["tug"]
	var cart: Cart = c["drop"]
	var drop: Vector3 = spec.drop
	var pickup: Vector3 = spec.pickup
	var dx: float = spec.dock_x
	var tz: float = spec.trailer_z
	c["tug_job"] = true
	tug.move([Vector3(dx, 0, tz), Vector3(dx, 0, drop.z), drop], "collecting full cart")
	tug.lift(cart.node, func(): c["drop"] = null)
	tug.move([Vector3(dx, 0, drop.z), Vector3(dx, 0, tz), spec.trailer_drop], "into the trailer")
	tug.lower(func(_node): _unload_in_trailer(cart, n))
	tug.wait(UNLOAD_TIME, "unloading in the trailer")
	tug.lift(cart.node)
	# empty cart: straight out to the pickup spot if it is free, else to the spare spot at the back
	tug.call_fn(func():
		if c["pickup"] == null and not c["pickup_claimed"] and c["pool"].is_empty():
			tug.move([Vector3(dx, 0, tz), Vector3(dx, 0, pickup.z), pickup], "bringing the empty cart back")
			tug.lower(func(_node):
				c["pickup"] = cart
				c["tug_job"] = false)
			tug.move([Vector3(dx, 0, pickup.z), Vector3(dx, 0, tz), spec.tug_home], "back in the trailer")
		else:
			tug.move([spec.trailer_pool], "parking the empty cart as a spare")
			tug.lower(func(_node):
				c["pool"].append(cart)
				c["tug_job"] = false)
			tug.move([spec.tug_home], "back in the trailer"))


## The dock's pickup spot is empty: bring out the spare empty cart from the back of the trailer.
func _start_tug_restock(n: int) -> void:
	var c: Dictionary = cells[n]
	var spec: Dictionary = CELLS[n]
	var tug = c["tug"]
	var cart: Cart = c["pool"][0]
	var pickup: Vector3 = spec.pickup
	var dx: float = spec.dock_x
	var tz: float = spec.trailer_z
	c["tug_job"] = true
	c["pickup_claimed"] = true
	tug.move([spec.trailer_pool], "fetching the spare empty cart")
	tug.lift(cart.node, func(): c["pool"].erase(cart))
	tug.move([Vector3(dx, 0, tz), Vector3(dx, 0, pickup.z), pickup], "spare empty cart to the pickup spot")
	tug.lower(func(_node):
		c["pickup"] = cart
		c["pickup_claimed"] = false
		c["tug_job"] = false)
	tug.move([Vector3(dx, 0, pickup.z), Vector3(dx, 0, tz), spec.tug_home], "back in the trailer")


## The fleet is short a unit: one has reported a fault, or one is stopped dead awaiting a reset.
func _fleet_degraded() -> bool:
	return fleet.any(func(r): return r.fault or r.stopped)


## An AMR reports a fault (e.g. a bumper or lidar self-test failure): the unit working for cell n, or
## the one nearest it. It is not stopped where it is: it finishes its job (its cart ends up at a
## station or a dock spot) and then goes out of service on a charger.
func fail_amr(n: int) -> void:
	var pick = null
	for r in fleet:
		if not r.fault and r.state == "busy" and r.job != null and r.job.cell == n:
			pick = r
	if pick == null:
		var best_d := INF
		for r in fleet:
			if not r.fault and r.state != "maintenance":
				var d: float = r.unit.global_position.distance_to(CELLS[n].robot)
				if d < best_d:
					pick = r
					best_d = d
	if pick == null:
		return
	pick.fault = true
	pick.unit.faulted = true
	fleet_failures += 1
	_log("%s reports a fault: finishing its current job, then out of service" % pick.name)


## A unit driving in the charger lanes loses its position and stops dead where it is (safe stop).
## The others plan around it; a remote operator re-localises it after AMR_REMOTE_RESET seconds.
func stall_amr_in_lanes() -> bool:
	for r in fleet:
		if not r.stopped and r.unit.driving and (r.node in SPINE or r.get("next_node", "") in SPINE):
			r.stopped = true
			r.until = sim_time + AMR_REMOTE_RESET
			r.unit.faulted = true
			# keep only the spot it is on and the one it was driving onto; free the rest of its route
			var path: Array = r.get("path", [])
			for nm in path:
				if node_owner.get(nm) == r:
					node_owner.erase(nm)
			path.clear()
			fleet_failures += 1
			_log("%s lost its position in the charger lanes: safe stop, remote reset in %d s" % [r.name, int(AMR_REMOTE_RESET)])
			return true
	return false


func _step_fleet(dt: float) -> void:
	_fleet_assign()
	for rec in fleet:
		var unit = rec.unit
		if rec.stopped:
			if sim_time >= rec.until:
				rec.stopped = false
				unit.faulted = rec.fault
				_log("%s re-localised by the remote operator, carrying on" % rec.name)
			else:
				unit.paused = true
				unit.step(dt)
				continue
		# safety scanners: stop while a person is close
		var person_near := techs.any(func(j): return j.tech != null and (j.tech as Node3D).global_position.distance_to(unit.global_position) < 1.4)
		unit.paused = fleet_paused or person_near
		if unit.driving:
			rec.battery = maxf(0.0, rec.battery - BAT_DRAIN_MOVE * dt)
		elif rec.node in PADS and unit.idle():
			rec.battery = minf(100.0, rec.battery + BAT_CHARGE * dt)
		else:
			rec.battery = maxf(0.0, rec.battery - BAT_DRAIN_IDLE * dt)
		if rec.fault and rec.state == "idle" and unit.idle():
			if rec.node in PADS:
				rec.state = "maintenance"
				rec.until = sim_time + AMR_REPAIR_TIME
				_log("%s out of service on charger %s" % [rec.name, rec.node])
			elif not rec.get("to_pad", false):
				var pad := _free_pad(rec)
				if pad != "":
					rec.to_pad = true
					_go(rec, pad, "to a charger, out of service")
					unit.call_fn(func(): rec.to_pad = false)
		elif rec.state == "maintenance" and sim_time >= rec.until:
			rec.fault = false
			unit.faulted = false
			rec.state = "idle"
			_log("%s fault cleared, back in service (battery %d %%)" % [rec.name, int(rec.battery)])
		unit.step(dt)


func _amr_status(n: int) -> String:
	var parts: Array[String] = []
	for r in fleet:
		if r.state == "busy" and r.job != null and r.job.cell == n:
			parts.append("%s %s" % [r.name, r.get("waiting", "") if r.get("waiting", "") != "" else r.unit.status_text()])
	return ", ".join(PackedStringArray(parts)) if not parts.is_empty() else "none on a job"


func _fleet_text() -> String:
	var parts: Array[String] = []
	for r in fleet:
		var where: String = str(r.state)
		if r.state == "busy" and r.job != null:
			where = "%s c%d" % [r.job.type, r.job.cell]
		elif r.state == "idle" and r.node in PADS:
			where = "charging"
		if r.stopped:
			where = "STOPPED"
		elif r.fault:
			where += " (FAULT)"
		parts.append("%s %s %d%%" % [r.name, where, int(r.battery)])
	return "  ".join(PackedStringArray(parts))


## ===================================================================== technicians
## A machine that needs hands on it (robot fault, problem-solve station down) gets a technician:
## remote diagnostics take TECH_DISPATCH seconds, then a technician walks in from the dark through
## the nearest personnel door, repairs it with a countdown over the machine, and walks back out.
func _call_technician(kind: String, n: int) -> void:
	if techs.any(func(j): return j.kind == kind and j.n == n):
		return
	var job := {"kind": kind, "n": n, "tech": null, "phase": "diagnosing", "until": sim_time + TECH_DISPATCH, "label": null}
	var at: Vector3 = CELLS[n].robot + Vector3(0, 3.6, 0) if kind == "arm" else _track_pos(PS_TRACKS[n], 0.6) + Vector3(0, 3.6, 0)
	if kind == "arm":
		job.label = Look.label3d(self, "", at, 40)
	techs.append(job)
	_log("%s: remote diagnostics, technician needed" % _tech_machine(job))


func _tech_machine(job: Dictionary) -> String:
	return ("Robot %d" % job.n) if job.kind == "arm" else ("PS-%d" % (job.n + 1))


## Door outside in the dark, the door itself, and the point the technician works from.
func _tech_route(job: Dictionary) -> Array:
	if job.kind == "ps":
		var x: float = PS_STATION_X[job.n]
		return [Vector3(5.0, 0, -10.5), Vector3(5.0, 0, -8.0), Vector3(5.0, 0, -6.25), Vector3(x, 0, -6.25)]
	if job.n == 1:
		return [Vector3(-1.4, 0, 14.5), Vector3(-1.4, 0, 12.5), Vector3(-1.4, 0, 8.8), Vector3(-0.95, 0, 8.8)]
	return [Vector3(15.6, 0, -10.5), Vector3(15.6, 0, -8.0), Vector3(15.6, 0, -2.9)]


func _step_technicians(dt: float) -> void:
	for job in techs.duplicate():
		match str(job.phase):
			"diagnosing":
				if sim_time >= job.until:
					var t := Technician.new()
					add_child(t)
					t.setup(mats)
					var route := _tech_route(job)
					t.position = route[0]
					t.walk(route.slice(1))
					job.tech = t
					job.phase = "en route"
					t.call_fn(func(): _tech_arrived(job))
					_log("%s: technician on the way" % _tech_machine(job))
			"working":
				pass
		if job.tech != null:
			(job.tech as Node3D).call("step", dt)
		_tech_label(job)


func _tech_arrived(job: Dictionary) -> void:
	var t = job.tech
	var n: int = job.n
	if job.kind == "ps":
		job.phase = "working"
		job.until = sim_time + PS_REPAIR_TIME
		t.work(PS_REPAIR_TIME)
		t.call_fn(func():
			var st: Dictionary = ps_stations[n]
			st.up = true
			st.until = sim_time
			repairs_done += 1
			_log("PS-%d repaired, back in service" % (n + 1))
			_tech_leave(job))
		return
	# robot cell: open the gate (cell stops, lane stops), go in, repair, carry out a dropped box,
	# come out, close the gate, press the cell reset button
	var c: Dictionary = cells[n]
	var inside := Vector3(0.0, 0, 8.9) if n == 1 else Vector3(14.55, 0, -2.9)
	var outside: Vector3 = t.position
	if not c["gate_closed"]:
		pass
	else:
		toggle_gate(n)
	t.walk([inside])
	t.call_fn(func():
		job.phase = "working"
		job.until = sim_time + ARM_REPAIR_TIME)
	t.work(ARM_REPAIR_TIME)
	t.call_fn(func():
		var dropped := boxes.filter(func(x): return x.track == Track.DROPPED and x.cell == n)
		if not dropped.is_empty():
			var b: Box = dropped[0]
			var floor_at: Vector3 = b.node.global_position
			t.walk([Vector3(floor_at.x, 0, floor_at.z), inside])
			t.call_fn(func():
				pass)
			# picked up on arrival at the box
			t.tasks.insert(1, {"type": "call", "fn": func():
				boxes.erase(b)
				t.pick_up(b.node)
				_log("Technician picked up dropped box %d in cell %d" % [b.id, n])})
		t.walk([outside])
		t.call_fn(func():
			if not cells[n]["gate_closed"]:
				toggle_gate(n)
			cell_reset_until[n] = sim_time + 0.3
			repairs_done += 1
			_log("Robot %d repaired: gate closed, cell reset pressed" % n)
			_tech_leave(job)))


func _tech_leave(job: Dictionary) -> void:
	var t = job.tech
	var route := _tech_route(job)
	route.reverse()
	job.phase = "leaving"
	t.walk(route)
	t.call_fn(func():
		# back out in the dark: the technician (and anything carried) has left the building
		techs.erase(job)
		if job.label != null:
			(job.label as Node3D).queue_free()
		t.queue_free())


func _tech_label(job: Dictionary) -> void:
	var txt := _tech_text(job)
	if job.label != null:
		(job.label as Label3D).text = txt


func _tech_text(job: Dictionary) -> String:
	var what := _tech_machine(job)
	match str(job.phase):
		"diagnosing":
			return "%s DOWN: remote diagnostics" % what
		"en route":
			var eta: float = (job.tech as Node3D).call("walk_time_left")
			if job.kind == "arm":
				eta += ARM_REPAIR_TIME + 6.0
			else:
				eta += PS_REPAIR_TIME
			return "%s DOWN: technician en route, back up in ~%d s" % [what, int(eta)]
		"working":
			return "%s REPAIR: back up in %d s" % [what, maxi(0, int(job.until - sim_time))]
		"leaving":
			return "%s back in service" % what
	return what


func _unload_in_trailer(cart: Cart, n: int) -> void:
	if cart.count != CELLS[n].capacity:
		print("CART MISMATCH dock %d: cart shipped with %d boxes, capacity %d" % [n, cart.count, CELLS[n].capacity])
		cart_mismatch += 1
	carts_loaded += 1
	_log("Dock %d: %d boxes unloaded onto the truck, cart coming back empty" % [n, cart.count])
	for child in cart.node.get_children():
		if child.is_in_group("shipping_box"):
			child.queue_free()
	cart.count = 0
	cart.heights.fill(0.0)


func _make_cart(pos: Vector3) -> Cart:
	var cart := Cart.new()
	cart.node = Node3D.new()
	cart.node.set_meta("cart", cart)
	cart.node.add_to_group("cart")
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


func _robot_place_slot(n: int, st: int, index: int):
	var cart: Cart = cells[n]["carts"][st]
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
var cart_mismatch := 0


func _robot_placed(n: int, b: Box, st: int, index: int) -> void:
	if b.kind == IoMap.BoxType.NONE:
		wrong_cart += 1
		print("WRONG CART box %d kind %d placed on cell %d cart" % [b.id, b.kind, n])
	var cart: Cart = cells[n]["carts"][st]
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


func _robot_cart_count(n: int, st: int) -> int:
	var cart: Cart = cells[n]["carts"][st]
	return cart.count if cart != null else 0


func _cell_clear_height(n: int) -> float:
	var top := BELT_TOP + 0.5
	for cart: Cart in cells[n]["carts"]:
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
	# landing-zone sensors: blocked whenever a pushed box would have nowhere to land
	if not _room_at_entry(Track.EXCEPT, 0.8) or _push_pending(Track.EXCEPT):
		sdi |= 1 << SortDI.PE_EXCEPT_ENTRY
	if not _room_at_entry(Track.LANE1, 0.8) or _push_pending(Track.LANE1):  # either size may land here
		di |= 1 << DI.PE_LANE1
	if not _room_at_entry(Track.LANE2, 0.8):
		di |= 1 << DI.PE_LANE2
	if _fleet_degraded():
		sdi |= 1 << SortDI.FLEET_DEGRADED
	var ps_down := ps_stations.filter(func(st): return not st.up).size()
	if ps_down > 0:
		sdi |= 1 << SortDI.PS_DEGRADED
	if ps_down == ps_stations.size() and ps_down > 0:
		sdi |= 1 << SortDI.PS_ALL_DOWN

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
			CellDI.CART1A_PRESENT: c["carts"][0] != null,
			CellDI.CART1B_PRESENT: c["carts"][1] != null,
			CellDI.CELL1_RESET: sim_time < cell_reset_until[n],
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


## Robot n develops a servo fault at the end of its current cycle.
func arm_breakdown(n: int) -> void:
	cells[n]["breakdown_pending"] = true
	_log("Robot %d: fault coming at the end of its cycle" % n)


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
				_log("AMR fleet %s" % ("PAUSED (fleet network outage)" if fleet_paused else "resumed"))
			KEY_1: arm_breakdown(1)
			KEY_2: arm_breakdown(2)
			KEY_7: ps_station_down(0)
			KEY_8: ps_station_down(1)
			KEY_9: ps_station_down(2)
			KEY_M: fail_amr(1)
			KEY_L: fail_amr(2)
			KEY_U:
				if not stall_amr_in_lanes():
					_log("No AMR driving in the charger lanes right now")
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
	_build_problem_solve()
	for n in CELLS:
		_build_cell(n)
	_build_fleet_bays()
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
	_wall_along_x(z0 - 0.15, x0, x1, h, [[4.6, 5.4, 2.1], [15.2, 16.0, 2.1]])  # personnel doors
	Look.box(self, Vector3(x1 - x0, 1.0, 0.32), Vector3((x0 + x1) / 2.0, 0.5, z0 - 0.15), mats.wall_trim)
	_wall_along_z(x0 - 0.15, z0, z1, h, [[-0.75, 0.75, 1.9], [-4.3, -3.4, 1.4]], true)
	_wall_along_z(x1 + 0.15, z0, z1, h, [[5.6, 8.4, 3.4], [-4.3, -1.5, 3.4]], false)
	for p in [Vector2(-6, -7.6), Vector2(2, -7.6), Vector2(10, -7.6), Vector2(18.6, -7.6), Vector2(9, 5), Vector2(-6, 6.5)]:
		static_obstacles.append([Rect2(p.x - 0.21, p.y - 0.21, 0.42, 0.42), "building column"])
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
	for i in 5:  # racks stop short of the problem-solve outbound conveyor
		var rx := -9.0 + i * 2.7
		for dz in [-7.75, -6.65]:
			Look.box(self, Vector3(0.08, 5.0, 0.08), Vector3(rx, 2.5, dz), mats.rack_upright)
		if i < 4:
			for lvl in [0.15, 1.7, 3.25, 4.8]:
				for dz in [-7.75, -6.65]:
					Look.box(self, Vector3(2.62, 0.12, 0.06), Vector3(rx + 1.35, lvl, dz), mats.rack_beam)
				if lvl < 4.5:
					for k in 3:
						if (i * 7 + k * 3 + int(lvl)) % 5 != 0:
							var sz := Vector3(0.7, 0.55 + 0.1 * ((i + k) % 3), 0.9)
							Look.box(self, sz, Vector3(rx + 0.5 + k * 0.85, lvl + 0.06 + sz.y / 2.0, -7.2), cb[(i + k) % 3])
	# floor markings: walkway, cell borders, the AMR route network
	for e: Array in NAV_EDGES:
		_floor_line(NAV[e[0]], NAV[e[1]], mats.line_white, 0.05)
	_floor_line(Vector3(-10.5, 0, 12.0), Vector3(18.9, 0, 12.0), mats.line_yellow, 0.1)
	_floor_line(Vector3(-10.5, 0, 11.4), Vector3(18.9, 0, 11.4), mats.line_yellow, 0.1)
	for n in CELLS:
		var spec: Dictionary = CELLS[n]
		for station: Array in spec.stations:
			var c0: Vector3 = station[0]
			var cs := [c0 + Vector3(-0.7, 0, -0.7), c0 + Vector3(0.7, 0, -0.7), c0 + Vector3(0.7, 0, 0.7), c0 + Vector3(-0.7, 0, 0.7)]
			for i in 4:
				_floor_line(cs[i], cs[(i + 1) % 4], mats.line_green, 0.05)
		var fr: Rect2 = spec.fence
		var corners := [Vector3(fr.position.x - 0.15, 0, fr.position.y - 0.15), Vector3(fr.end.x + 0.15, 0, fr.position.y - 0.15),
			Vector3(fr.end.x + 0.15, 0, fr.end.y + 0.15), Vector3(fr.position.x - 0.15, 0, fr.end.y + 0.15)]
		for i in 4:
			_floor_line(corners[i], corners[(i + 1) % 4], mats.line_yellow, 0.08)
	var s1 := Look.label3d(self, "INBOUND", Vector3(-10.5, 2.6, 0), 96, false)
	s1.rotation.y = PI / 2.0
	var s2 := Look.label3d(self, "OUTBOUND DOCK 1", Vector3(19.0, 4.0, 7.0), 80, false)
	s2.rotation.y = -PI / 2.0
	var s3 := Look.label3d(self, "OUTBOUND DOCK 2", Vector3(19.0, 4.0, -2.9), 80, false)
	s3.rotation.y = -PI / 2.0
	var rw := Look.label3d(self, "TO WAREHOUSE / RETURNS", Vector3(-10.7, 2.2, -3.85), 48, false)
	rw.rotation.y = PI / 2.0
	for dx: float in [5.0, 15.6]:
		Look.label3d(self, "PERSONNEL", Vector3(dx, 2.45, -7.8), 34, false)
		for side in [-0.45, 0.45]:
			Look.box(self, Vector3(0.1, 2.2, 0.12), Vector3(dx + side, 1.1, -8.1), mats.yellow)
		Look.box(self, Vector3(1.0, 0.12, 0.12), Vector3(dx, 2.2, -8.1), mats.yellow)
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
	var c0: Vector3 = spec.start
	var c1: Vector3 = c0 + (spec.dir as Vector3) * length
	var across := Vector3(-(spec.dir as Vector3).z, 0, (spec.dir as Vector3).x) * 0.45
	var r := Rect2(Vector2(c0.x, c0.z), Vector2.ZERO)
	for p: Vector3 in [c0 + across, c0 - across, c1 + across, c1 - across]:
		r = r.expand(Vector2(p.x, p.z))
	static_obstacles.append([r, "conveyor " + str(TRACK_NAMES[track])])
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


## Problem-solve bank: a separator before it, three stations along the line, each with its own
## separator (stop blade + right-angle transfer), a station spur under a vision arch (cameras all
## round and a bottom camera between the rollers), a print-and-apply labeler, a status light and a
## display board saying what it is doing and what it found. One beacon with a beeper for the bank.
func _build_problem_solve() -> void:
	var line: Dictionary = TRACKS[Track.PS_RET]
	ps_hold_blade = _ps_blade(PS_HOLD_S)
	Look.label3d(self, "SEPARATOR", _track_pos(Track.PS_RET, PS_HOLD_S) + Vector3(0, 1.3, 0.7), 26)
	for i in PS_STATION_X.size():
		var track: int = PS_TRACKS[i]
		var spec: Dictionary = TRACKS[track]
		var at_line := _track_pos(Track.PS_RET, _ps_station_s(i))
		# separator: stop blade downstream of the station spot, transfer strips between the rollers
		var blade := _ps_blade(_ps_station_s(i) + 0.45)
		for k in 3:
			Look.box(self, Vector3(0.05, 0.03, 0.85), at_line + Vector3(-0.2 + k * 0.2, BELT_TOP - 0.01, 0), mats.yellow)
		var end := _track_pos(track, spec.length - 0.35)
		for x in [-0.55, 0.55]:
			Look.box(self, Vector3(0.09, 1.9, 0.09), end + Vector3(x, 0.95, 0), mats.frame)
		Look.box(self, Vector3(1.2, 0.2, 0.3), end + Vector3(0, 1.95, 0), mats.scanner)
		for x in [-0.42, 0.42]:
			Look.box(self, Vector3(0.11, 0.11, 0.13), end + Vector3(x, 1.4, 0), mats.black)    # side cameras
		Look.box(self, Vector3(0.11, 0.11, 0.13), end + Vector3(0, 1.8, 0), mats.black)        # top camera
		Look.box(self, Vector3(0.3, 0.04, 0.12), end + Vector3(0, BELT_TOP - 0.05, 0), mats.black)  # bottom camera
		var lab := end + Vector3(0.62, 0, -0.45)
		Look.box(self, Vector3(0.12, 1.2, 0.12), lab + Vector3(0, 0.6, 0), mats.frame)
		Look.box(self, Vector3(0.38, 0.34, 0.3), lab + Vector3(0, 1.35, 0), mats.cabinet)   # label printer
		Look.cyl(self, 0.04, 0.25, end + Vector3(-0.55, 2.15, 0), mats.steel_dark)
		var light := Look.cyl(self, 0.07, 0.14, end + Vector3(-0.55, 2.35, 0), mats.green)
		var board := Look.label3d(self, "", end + Vector3(0, 3.1, 0), 22)
		board.width = 900
		board.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
		ps_stations.append({"i": i, "x": PS_STATION_X[i], "track": track, "up": true, "box": null, "step": "", "until": 0.0,
			"ok": false, "status": "idle", "lines": [], "reason": "", "board": board, "light": light, "blade": blade, "down_since": 0.0})
	var mid := _track_pos(Track.PS_RET, _ps_station_s(1))
	Look.cyl(self, 0.05, 0.3, mid + Vector3(0, 2.7, -1.6), mats.steel_dark)
	ps_beacon = Look.cyl(self, 0.09, 0.2, mid + Vector3(0, 2.95, -1.6), mats.lamp_off)
	ps_beeper = AudioStreamPlayer3D.new()
	ps_beeper.stream = _make_beep()
	ps_beeper.volume_db = -6.0
	ps_beeper.unit_size = 6.0
	ps_beeper.position = mid + Vector3(0, 2.8, -1.6)
	add_child(ps_beeper)
	Look.label3d(self, "PROBLEM SOLVE", mid + Vector3(0, 4.5, -1.2), 56)


## A pop-up stop blade across the problem-solve line at s.
func _ps_blade(s_at: float) -> Node3D:
	var blade := Node3D.new()
	blade.position = _track_pos(Track.PS_RET, s_at) + Vector3(0, BELT_TOP - 0.1, 0)
	add_child(blade)
	Look.box(blade, Vector3(0.025, 0.14, 0.86), Vector3.ZERO, mats.yellow)
	return blade


func _update_ps_visuals(dt: float) -> void:
	if ps_hold_blade != null:
		var releasing := boxes.any(func(x): return x.track == Track.PS_RET and x.ps_state == "claimed" and absf(x.s - PS_HOLD_S) < x.length / 2.0 + 0.05)
		var y := BELT_TOP + 0.07 if not releasing else BELT_TOP - 0.12
		ps_hold_blade.position.y = move_toward(ps_hold_blade.position.y, y, dt * 2.0)
	for st in ps_stations:
		var b = st.box
		var stopping: bool = b != null and b.track == Track.PS_RET and b.ps_state == "claimed"
		var blade: Node3D = st.blade
		blade.position.y = move_toward(blade.position.y, BELT_TOP + 0.07 if stopping else BELT_TOP - 0.12, dt * 2.0)
		var busy: bool = b != null and b.ps_state == "in"
		(st.light as MeshInstance3D).material_override = mats.red if not st.up else (mats.amber if busy else mats.green)
		var head := "PS-%d  %s" % [st.i + 1, "DOWN: " + str(st.reason) if not st.up else ("BUSY" if busy else "READY")]
		var lines: Array[String] = [head]
		if not st.up:
			for job in techs:
				if job.kind == "ps" and job.n == st.i:
					lines.append(_tech_text(job))
		else:
			lines.append("> " + str(st.status))
		for l in st.lines:
			lines.append(str(l))
		(st.board as Label3D).text = "\n".join(PackedStringArray(lines))


## Two short 2.4 kHz beeps.
func _make_beep() -> AudioStreamWAV:
	var rate := 22050
	var data := PackedByteArray()
	for i in int(rate * 0.5):
		var t := float(i) / rate
		var on := t < 0.12 or (t > 0.24 and t < 0.36)
		var v := int(sin(TAU * 2400.0 * t) * 9000.0) if on else 0
		data.append(v & 0xFF)
		data.append((v >> 8) & 0xFF)
	var w := AudioStreamWAV.new()
	w.format = AudioStreamWAV.FORMAT_16_BITS
	w.mix_rate = rate
	w.stereo = false
	w.data = data
	return w


func _build_cell(n: int) -> void:
	var spec: Dictionary = CELLS[n]
	var robot := RobotArm.new()
	add_child(robot)
	robot.global_position = spec.robot
	static_obstacles.append([Rect2(spec.robot.x - 0.35, spec.robot.z - 0.35, 0.7, 0.7), "robot %d base" % n])
	robot.setup(mats, n, spec.home_dir)
	robot.take_box = func(): return _robot_take_box(n)
	robot.box_node_of = func(b): return b.node
	robot.place_slot = func(st, i): return _robot_place_slot(n, st, i)
	robot.on_gripped = func(b): _robot_gripped(n, b)
	robot.on_placed = func(b, st, i): _robot_placed(n, b, st, i)
	robot.on_dropped = func(b, p): _robot_dropped(n, b, p)
	robot.cart_count = func(st): return _robot_cart_count(n, st)
	robot.clear_height = func(): return _cell_clear_height(n)
	var tug := Amr.new()
	add_child(tug)
	tug.global_position = spec.tug_home
	tug.rotation.y = -PI / 2.0
	tug.setup(mats, "Dock %d" % n, "amr_dock")
	var c := {
		"robot": robot, "tug": tug,
		"carts": [_make_cart(spec.stations[0][0]), _make_cart(spec.stations[1][0])],
		"drop": null, "pickup": _make_cart(spec.pickup), "tug_job": false, "gate_closed": true, "gate_pivot": null, "gate_sign": 1.0,
		"incoming": [false, false], "outgoing": [false, false], "drop_claimed": false, "pickup_claimed": false,
		"buffer": null, "buffer_claimed": false, "breakdown_pending": false,
		"pool": [_make_cart(spec.trailer_pool)],
	}
	cells[n] = c
	_build_fence(n, c)
	Look.label3d(self, "ROBOT CELL %d" % n, spec.robot + Vector3(0, 3.0, 0), 44)


## The fleet's charger row on the east wall between the docks: all four AMRs start there.
func _build_fleet_bays() -> void:
	var charge := [55.0, 40.0, 100.0, 90.0]
	for i in PADS.size():
		var pad: String = PADS[3 - i]
		var amr := Amr.new()
		add_child(amr)
		amr.global_position = NAV[pad]
		amr.rotation.y = PI / 2.0
		amr.setup(mats, "AMR %d" % (i + 1), "amr")
		var rec := {"unit": amr, "name": "AMR %d" % (i + 1), "node": pad, "state": "idle", "job": null,
			"until": 0.0, "battery": charge[i], "fault": false, "stopped": false, "path": []}
		fleet.append(rec)
		node_owner[pad] = rec
	for pad: String in PADS:
		_charger(NAV[pad], Vector3(1, 0, 0))
	var lbl := Look.label3d(self, "AMR CHARGERS", NAV["c3"] + Vector3(0.5, 2.2, -0.6), 44)
	lbl.rotation.y = -PI / 2.0
	# overflow buffer spots beside each dock (yellow: full carts only)
	for b: String in ["b1", "b2"]:
		var at: Vector3 = NAV[b]
		var cs := [at + Vector3(-0.65, 0, -0.65), at + Vector3(0.65, 0, -0.65), at + Vector3(0.65, 0, 0.65), at + Vector3(-0.65, 0, 0.65)]
		for k in 4:
			_floor_line(cs[k], cs[(k + 1) % 4], mats.line_yellow, 0.05)
		Look.label3d(self, "OVERFLOW", at + Vector3(0, 0.05, 0), 28, false).rotation = Vector3(-PI / 2.0, PI / 2.0, 0)
	# lane arrows: west lane runs towards cell 2 (-z), east lane towards cell 1 (+z)
	for z in [3.0, 1.8, 0.6]:
		for lane in [[16.0, -1.0], [17.0, 1.0]]:
			var c := Vector3(lane[0], 0, z)
			var tip := c + Vector3(0, 0, 0.25 * lane[1])
			_floor_line(c - Vector3(0, 0, 0.25 * lane[1]), tip, mats.line_yellow, 0.05)
			_floor_line(tip, tip + Vector3(-0.15, 0, -0.15 * lane[1]), mats.line_yellow, 0.05)
			_floor_line(tip, tip + Vector3(0.15, 0, -0.15 * lane[1]), mats.line_yellow, 0.05)


## A floor pad with a charging post behind it.
func _charger(at: Vector3, back: Vector3) -> void:
	var cs := [at + Vector3(-0.6, 0, -0.6), at + Vector3(0.6, 0, -0.6), at + Vector3(0.6, 0, 0.6), at + Vector3(-0.6, 0, 0.6)]
	for i in 4:
		_floor_line(cs[i], cs[(i + 1) % 4], mats.line_green, 0.05)
	var post := at + back * 0.68
	Look.box(self, Vector3(0.25, 0.7, 0.25), post + Vector3(0, 0.35, 0), mats.cabinet)
	Look.box(self, Vector3(0.12, 0.05, 0.12), post + Vector3(0, 0.72, 0), mats.green)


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
				if o[3] == "conveyor":
					_conveyor_tunnel(a, along_x, side, o[1], o[2])
				else:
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
	static_obstacles.append([Rect2(lo, a.z - 0.05, hi - lo, 0.1) if along_x else Rect2(a.x - 0.05, lo, 0.1, hi - lo), "cell fence"])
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


## AMR openings are guarded by a light curtain (muted for the AMR by the cell controller).
func _light_curtain(a: Vector3, along_x: bool, lo: float, hi: float) -> void:
	for t in [lo, hi]:
		Look.box(self, Vector3(0.07, 1.6, 0.07), _side_point(a, along_x, t) + Vector3(0, 0.8, 0), mats.black)
		Look.box(self, Vector3(0.075, 0.1, 0.075), _side_point(a, along_x, t) + Vector3(0, 1.62, 0), mats.yellow)
	var mid := _side_point(a, along_x, (lo + hi) / 2.0)
	var size := Vector3(hi - lo - 0.08, 1.5, 0.005) if along_x else Vector3(0.005, 1.5, hi - lo - 0.08)
	Look.box(self, size, mid + Vector3(0, 0.82, 0), mats.light_curtain)


## Conveyor entries are guarded by a fenced tunnel over the belt, long enough that no one can reach in.
func _conveyor_tunnel(a: Vector3, along_x: bool, side: String, lo: float, hi: float) -> void:
	var out := {"n": Vector3(0, 0, -1), "s": Vector3(0, 0, 1), "w": Vector3(-1, 0, 0), "e": Vector3(1, 0, 0)}[side] as Vector3
	var depth := 1.1
	for t in [lo, hi]:
		var p := _side_point(a, along_x, t) + out * depth / 2.0
		var size := Vector3(0.02, 1.8, depth) if along_x else Vector3(depth, 1.8, 0.02)
		Look.box(self, size, p + Vector3(0, 1.0, 0), mats.fence)
	var mid := _side_point(a, along_x, (lo + hi) / 2.0) + out * depth / 2.0
	var roof := Vector3(hi - lo, 0.02, depth) if along_x else Vector3(depth, 0.02, hi - lo)
	Look.box(self, roof, mid + Vector3(0, 1.9, 0), mats.fence)
	var front := Vector3(hi - lo, 0.75, 0.02) if along_x else Vector3(0.02, 0.75, hi - lo)
	Look.box(self, front, mid + out * depth / 2.0 + Vector3(0, 1.52, 0), mats.fence)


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
		# dock exchange spots inside the door: full carts dropped, empty carts picked up
		for dz in [-0.7, 0.7]:
			var st := Vector3(18.2, 0, z + dz)
			var cs := [st + Vector3(-0.65, 0, -0.65), st + Vector3(0.65, 0, -0.65), st + Vector3(0.65, 0, 0.65), st + Vector3(-0.65, 0, 0.65)]
			for i in 4:
				_floor_line(cs[i], cs[(i + 1) % 4], mats.line_yellow if dz < 0 else mats.line_green, 0.05)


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
M / L AMR at cell 1 / 2 reports a fault    U stop an AMR dead in the charger lanes
1 / 2 robot arm 1 / 2 breaks down    7 / 8 / 9 problem-solve station 1 / 2 / 3 down
(technicians are called out automatically)
N pull network cable     F random faults
Right-drag orbit, middle-drag pan, wheel zoom.  H hide help"""
	help.add_theme_font_size_override("font_size", 13)
	help_panel = PanelContainer.new()
	help_panel.add_theme_stylebox_override("panel", style)
	help_panel.anchor_top = 1.0
	help_panel.anchor_bottom = 1.0
	help_panel.offset_left = 12
	help_panel.offset_top = -215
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
		elif b.track == Track.XFER:
			var to := _track_pos(b.push_dest, b.xfer_s)
			var k := smoothstep(0.0, 1.0, b.push_k)
			b.node.position = b.push_from.lerp(to, k) + Vector3(0, y + sin(PI * b.push_k) * 0.03, 0)
		elif TRACKS.has(b.track):
			var pos := _track_pos(b.track, b.s) + Vector3(0, y, 0)
			b.node.position = pos
			b.node.rotation.y = _track_yaw(b.track) + (PI / 2.0 if b.turned else 0.0)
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
	var beacon := _out(DO.PS_BEACON)
	if ps_beacon != null:
		var flash := beacon and fmod(sim_time, 0.6) < 0.3
		ps_beacon.material_override = mats.amber if flash else mats.lamp_off
	if beacon and not _beacon_was:
		_log("Problem solve: beacon on, %s" % IoMap.FAULT_TEXT.get(plc_ir[IR.FIRST_FAULT], "line needs attention"))
		_beep_next = sim_time
	if beacon and sim_time >= _beep_next and ps_beeper != null:
		ps_beeper.play()
		_beep_next = sim_time + 6.0
	_beacon_was = beacon
	_update_ps_visuals(dt)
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
		"Sorted  lane 1: %d  lane 2: %d  problem solve: %d  jams: %d  uptime: %d s" % [ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT],
			ir[IR.EXCEPT_COUNT], ir[IR.JAM_COUNT], uptime],
	]
	for n in cells:
		var c: Dictionary = cells[n]
		var dock: String = "drop %s, empty %s" % ["full" if c["drop"] != null else "free", "ready" if c["pickup"] != null else "none"]
		lines.append("Cell %d  robot %s  carts A %d B %d /%d  gate %s  AMR %s  dock %s" % [n, c["robot"].status_text(), ir[_cart_reg(n, 0)], ir[_cart_reg(n, 1)],
			CELLS[n].capacity, "closed" if c["gate_closed"] else "OPEN", _amr_status(n), dock])
	lines.append("Fleet: " + _fleet_text())
	lines.append("Problem solve: %s    %d back to infeed, %d to warehouse" % [_ps_text(), ps_returned, ps_rejected])
	for job in techs:
		lines.append("Technician: %s" % _tech_text(job))
	lines.append("Carts shipped: %d   loaded on trucks: %d    Plant: %s" % [ir[IR.CARTS_SHIPPED], carts_loaded,
		", ".join(PackedStringArray(plant_faults)) if plant_faults else "normal"])
	if soak_banner != "":
		lines.append(soak_banner)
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
var amr_clashes := {}
var static_hits := {}
var static_obstacles: Array = []   # [Rect2 footprint on the floor (x, z), name]: fences, conveyors, pillars, robot bases


func _check_overlaps() -> void:
	_check_amr_statics()
	# AMRs: bodies are 0.82 m square; closer than 0.84 m centre to centre side by side means contact
	for i in fleet.size():
		for j in range(i + 1, fleet.size()):
			var a: Vector3 = fleet[i].unit.global_position
			var b: Vector3 = fleet[j].unit.global_position
			if Vector2(a.x - b.x, a.z - b.z).length() < 0.84:
				var key := "%s-%s" % [fleet[i].name, fleet[j].name]
				if not amr_clashes.has(key):
					amr_clashes[key] = true
					print("AMR CLASH t=%.2f %s at %s and %s at %s" % [sim_time, fleet[i].name, fleet[i].node, fleet[j].name, fleet[j].node])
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


## AMRs against the fixed plant (fences, conveyors, columns, robot bases) and a carried cart against
## parked carts. An AMR body is a 0.84 m circle (it turns on the spot); a cart keeps its heading and is
## a 1.24 m square. An empty AMR under a parked cart is normal (that is how it picks one up).
func _check_amr_statics() -> void:
	var parked: Array[Rect2] = []
	for node in get_tree().get_nodes_in_group("cart"):
		var cn := node as Node3D
		if not cn.get_parent() is Amr:
			var p := cn.global_position
			parked.append(Rect2(p.x - 0.62, p.z - 0.62, 1.24, 1.24))
	for rec in fleet:
		var u: Node3D = rec.unit
		var c := Vector2(u.global_position.x, u.global_position.z)
		var carrying: bool = u.get("cargo") != null
		for ob in static_obstacles:
			var r: Rect2 = ob[0]
			var hit := false
			if carrying:
				hit = r.intersects(Rect2(c.x - 0.6, c.y - 0.6, 1.2, 1.2))   # 2 cm grace on each side
			else:
				var q := Vector2(clampf(c.x, r.position.x, r.end.x), clampf(c.y, r.position.y, r.end.y))
				hit = q.distance_to(c) < 0.4
			if hit:
				_static_hit(rec, str(ob[1]), carrying)
		if carrying:
			for pr in parked:
				if pr.intersects(Rect2(c.x - 0.6, c.y - 0.6, 1.2, 1.2)):
					_static_hit(rec, "a parked cart at (%.1f, %.1f)" % [pr.get_center().x, pr.get_center().y], true)


## --audit-routes: walk every edge of the route network (no simulation) with an AMR footprint, and
## with a cart footprint on every edge outside the charger lanes, and report what it would touch.
func _audit_routes() -> void:
	var bad := 0
	for e: Array in NAV_EDGES:
		var a: Vector3 = NAV[e[0]]
		var b: Vector3 = NAV[e[1]]
		var cart_ok: bool = not (e[0] in SPINE or e[1] in SPINE or e[0] in PADS or e[1] in PADS)
		var steps := maxi(2, int(a.distance_to(b) / 0.05))
		var hits := {}
		for k in steps + 1:
			var p := a.lerp(b, float(k) / steps)
			var c := Vector2(p.x, p.z)
			for ob in static_obstacles:
				var r: Rect2 = ob[0]
				var q := Vector2(clampf(c.x, r.position.x, r.end.x), clampf(c.y, r.position.y, r.end.y))
				if q.distance_to(c) < 0.4:
					hits["AMR vs " + str(ob[1])] = true
				elif cart_ok and r.intersects(Rect2(c.x - 0.6, c.y - 0.6, 1.2, 1.2)):
					hits["cart vs " + str(ob[1])] = true
		for h in hits:
			print("ROUTE AUDIT %s-%s: %s" % [e[0], e[1], h])
			bad += 1
	print("ROUTE AUDIT done: %d edges, %d obstacles, %d problem(s)" % [NAV_EDGES.size(), static_obstacles.size(), bad])


func _static_hit(rec: Dictionary, what: String, carrying: bool) -> void:
	var key := "%s-%s" % [rec.name, what]
	if static_hits.has(key):
		return
	static_hits[key] = true
	print("STATIC HIT t=%.2f %s%s touches %s at node %s" % [sim_time, rec.name, " (with cart)" if carrying else "", what, rec.node])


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


## Full snapshot of the line for post-mortems: every box, both cells, the PLC words.
func _dump_line_state() -> void:
	print("DUMP state=%s first_fault=%d fault_bits=%d/%d plc_do=%d cell_do=%d pushers=%s" % [IoMap.state_name(plc_ir[IR.PACKML_STATE]),
		plc_ir[IR.FIRST_FAULT], plc_ir[IR.FAULT_BITS], plc_ir[IR.FAULT_BITS2], plc_ir[IR.PLC_DO], plc_ir[IR.CELL_DO], str(pusher_ext)])
	for r in fleet:
		print("DUMP fleet %s state=%s node=%s job=%s battery=%.0f fault=%s stopped=%s waiting=%s task=%s" % [r.name, r.state, r.node, str(r.job), r.battery, r.fault, r.stopped, r.get("waiting", ""), r.unit.status_text()])
	for n in cells:
		var c: Dictionary = cells[n]
		var r = c["robot"]
		print("DUMP cell %d robot=%s ready=%s busy=%s done=%s fault=%s pick_req=%s place_b=%s carts=[%s, %s] in=%s out=%s dock=%s amr=%s tug=%s" % [n,
			r.status_text(), r.ready_bit(), r.busy_bit(), r.done_bit(), r.fault_bit(), r.pick_req, r.place_b,
			"none" if c["carts"][0] == null else str(c["carts"][0].count), "none" if c["carts"][1] == null else str(c["carts"][1].count),
			str(c["incoming"]), str(c["outgoing"]), "drop:%s pickup:%s" % [c["drop"] != null, c["pickup"] != null], _amr_status(n), c["tug"].status_text()])
	for b in boxes:
		print("DUMP box %d %s stuck=%s reserved=%s" % [b.id, _box_where(b.id), b.stuck, b.reserved])
	var eyes_on: Array[String] = []
	for i in EYES.size():
		if _eye_blocked(i) != null:
			eyes_on.append("%d.%d" % [EYES[i][0], EYES[i][1]])
	print("DUMP eyes blocked (word.bit): %s  room lane1=%s lane2=%s except=%s" % [", ".join(PackedStringArray(eyes_on)),
		_room_at_entry(Track.LANE1, 0.8), _room_at_entry(Track.LANE2, 0.8), _room_at_entry(Track.EXCEPT, 0.8)])


## Diagnostics for jams: every box on or being pushed off the sorter, and both pushers.
func _dump_sorter() -> void:
	print("JAMDUMP pushers ext=%s cmd=%s sorter_running=%s infeed_running=%s" % [str(pusher_ext), str(pusher_cmd_last), _motor_running(Track.SORTER), _motor_running(Track.INFEED)])
	for b in boxes:
		if b.track in [Track.SORTER, Track.PUSH, Track.INFEED]:
			print("JAMDUMP box %d %s push_k=%.2f dest=%d stuck=%s" % [b.id, _box_where(b.id), b.push_k, b.push_dest, b.stuck])
	print("JAMDUMP room lane1=%s except=%s lane2=%s" % [_room_at_entry(Track.LANE1, 0.5), _room_at_entry(Track.EXCEPT, 0.8), _room_at_entry(Track.LANE2, 0.8)])


func _print_status() -> void:
	var ir := plc_ir
	var cells_txt := ""
	for n in cells:
		var c: Dictionary = cells[n]
		var dock: String = "%s/%s" % ["full" if c["drop"] != null else "free", "empty" if c["pickup"] != null else "none"]
		cells_txt += " c%d=%s/A%d,B%d/amr:%s/dock:%s" % [n, c["robot"].status_text(), ir[_cart_reg(n, 0)], ir[_cart_reg(n, 1)], _amr_status(n).replace(" ", "_"), dock]
	var queued := boxes.filter(func(x): return x.track in [Track.INFEED, Track.LANE1, Track.LANE2]).size()
	print("STATUS t=%.0f state=%s fault=%d lane1=%d lane2=%d except=%d queued=%d noread=%d jams=%d shipped=%d loaded=%d boxes=%d%s prof=%s fps=%d phys_ms=%.2f mem_mb=%.1f nodes=%d overlaps=%d ps_back=%d ps_out=%d link=%s" % [
		sim_time, IoMap.state_name(ir[IR.PACKML_STATE]), ir[IR.FIRST_FAULT],
		ir[IR.LANE1_COUNT], ir[IR.LANE2_COUNT], ir[IR.EXCEPT_COUNT], queued, ir[IR.NOREAD_COUNT], ir[IR.JAM_COUNT],
		ir[IR.CARTS_SHIPPED], carts_loaded, boxes.size(), cells_txt, "/".join(_prof.map(func(x): return "%.1f" % x)), Engine.get_frames_per_second(),
		Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1000.0,
		Performance.get_monitor(Performance.MEMORY_STATIC) / 1048576.0,
		Performance.get_monitor(Performance.OBJECT_NODE_COUNT), overlap_pairs.size(), ps_returned, ps_rejected, "up" if plc_alive else "DOWN"])


## --soak=N: the full stress test, everything going wrong in turn while the line keeps shipping:
##   25 %  an AMR at cell 1 reports a fault (finishes its job, out of service, others cover)
##   32 %  robot arm 1 breaks down (cell 1 stops, boxes go to cell 2, technician repairs it)
##   40 %  problem-solve station 1 goes down (the other stations take its boxes, technician)
##   48 %  an AMR stops dead in the charger lanes (the others route round it, remote reset)
##   55 %  an AMR at cell 2 reports a fault
## Pass: never aborted, every repair done, carts still shipping in the last stretch, line running
## (in Execute) at least 60 % of the last quarter, no box interpenetrated and no two AMRs touched.
var soak_events := {}
var soak_shipped_mid := -1
var soak_exec_late := 0.0
var soak_time_late := 0.0


func _soak_event(key: String, at: float) -> bool:
	if soak_events.has(key) or sim_time < soak_len * at:
		return false
	soak_events[key] = true
	return true


func _soak_step() -> void:
	var st: int = plc_ir[IR.PACKML_STATE]
	if st == IoMap.PackML.SUSPENDED:
		soak_saw_suspend = true
	elif st == IoMap.PackML.EXECUTE and soak_saw_suspend:
		soak_saw_resume = true
	elif st == IoMap.PackML.ABORTED and sim_time > 10.0:
		soak_saw_abort = true
	if _soak_event("amr1", 0.25):
		_log("SOAK: an AMR at cell 1 reports a fault")
		fail_amr(1)
	if _soak_event("arm1", 0.32):
		_log("SOAK: robot arm 1 breaks down")
		arm_breakdown(1)
	if _soak_event("ps1", 0.40):
		_log("SOAK: problem-solve station 1 goes down")
		ps_station_down(0)
	if not soak_events.has("stall") and sim_time > soak_len * 0.48 and stall_amr_in_lanes():
		soak_events["stall"] = true
	if _soak_event("amr2", 0.55):
		_log("SOAK: an AMR at cell 2 reports a fault")
		fail_amr(2)
	if soak_shipped_mid < 0 and sim_time > soak_len * 0.75:
		soak_shipped_mid = plc_ir[IR.CARTS_SHIPPED]
	if sim_time > soak_len * 0.75:
		var step := get_physics_process_delta_time()
		soak_time_late += step
		if st == IoMap.PackML.EXECUTE:
			soak_exec_late += step
	soak_banner = "STRESS TEST  %.0f s left   AMR faults %d  robot/PS repairs %d  detours %d  overlaps %d  AMR clashes %d  wrong carts %d  mismatches %d  aborted %s" % [
		soak_len - sim_time, fleet_failures, repairs_done, fleet_detours, overlap_pairs.size(), amr_clashes.size(), wrong_cart, cart_mismatch, soak_saw_abort]
	if sim_time > soak_len:
		var state: int = plc_ir[IR.PACKML_STATE]
		var shipped_late: int = plc_ir[IR.CARTS_SHIPPED] - soak_shipped_mid
		var ok: bool = (overlap_pairs.is_empty() and amr_clashes.is_empty() and static_hits.is_empty() and wrong_cart == 0 and cart_mismatch == 0
			and not soak_saw_abort and repairs_done >= 2 and techs.is_empty() and shipped_late > 0
			and soak_exec_late >= 0.6 * soak_time_late)
		print("SOAK done: %.0f s, state %s (first fault %d), lane1=%d lane2=%d except=%d shipped=%d loaded=%d, AMR faults=%d repairs=%d detours=%d shipped_last_quarter=%d running_last_quarter=%d%%, ps back=%d out=%d, suspended seen=%s aborted=%s, boxes %d, overlapping pairs %d, AMR clashes %d -> %s" % [
			sim_time, IoMap.state_name(state), plc_ir[IR.FIRST_FAULT], plc_ir[IR.LANE1_COUNT], plc_ir[IR.LANE2_COUNT],
			plc_ir[IR.EXCEPT_COUNT], plc_ir[IR.CARTS_SHIPPED], carts_loaded, fleet_failures, repairs_done, fleet_detours, shipped_late,
			int(100.0 * soak_exec_late / maxf(soak_time_late, 0.001)), ps_returned, ps_rejected, soak_saw_suspend, soak_saw_abort, boxes.size(), overlap_pairs.size(), amr_clashes.size(), "PASS" if ok else "FAIL"])
		if not ok:
			_dump_line_state()
		soak_len = 0.0
		soak_banner = "STRESS TEST RESULT: %s   AMR faults %d  repairs %d  detours %d  overlaps %d  AMR clashes %d  aborted %s  carts shipped %d  (still running)" % [
			"PASS" if ok else "FAIL", fleet_failures, repairs_done, fleet_detours, overlap_pairs.size(), amr_clashes.size(), soak_saw_abort, plc_ir[IR.CARTS_SHIPPED]]
		if DisplayServer.get_name() == "headless":
			get_tree().quit(0 if ok else 1)


## --scenario=NAME: one failure test, PASS / FAIL on its own line.
##   arm1   main robot arm (cell 1) down: line keeps running on cell 2, technician repairs, cell 1 back
##   arms   both robot arms down: line suspends, two technicians, line resumes and both cells work
##   ps1    problem-solve station 1 down: other stations take the no-reads, technician, PS-1 back
##   psall  every problem-solve station down: no-reads queue at the separator, three technicians,
##          queue drains afterwards
## No-reads run at 35 % in the problem-solve scenarios so the stations are kept busy.
var scenario := ""
var sc_stage := 0
var sc_mark := 0.0
var sc_note := {}


func _scenario_step() -> void:
	var state: int = plc_ir[IR.PACKML_STATE]
	if state == IoMap.PackML.ABORTED and sim_time > 10.0:
		_scenario_end(false, "line aborted (fault %d)" % plc_ir[IR.FIRST_FAULT]); return
	var t := sim_time - sc_mark
	var fail_at := 45.0
	match sc_stage:
		0:
			if scenario.begins_with("ps"):
				noread_rate = 0.5 if scenario == "psall" else 0.35
			if sim_time >= fail_at:
				sc_mark = sim_time
				sc_stage = 1
				sc_note["lane2"] = plc_ir[IR.LANE2_COUNT]
				sc_note["handled"] = ps_handled
				match scenario:
					"arm1": arm_breakdown(1)
					"arms":
						arm_breakdown(1)
						arm_breakdown(2)
					"ps1": ps_station_down(0)
					"psall":
						for i in ps_stations.size():
							ps_station_down(i)
				_log("SCENARIO %s: failure injected" % scenario)
		1:
			# while down: the line must cope the way the design says
			match scenario:
				"arm1":
					if t > 20.0 and not sc_note.has("coped"):
						if state != IoMap.PackML.EXECUTE:
							_scenario_end(false, "line not running with cell 1 down (%s)" % IoMap.state_name(state)); return
						if plc_ir[IR.LANE2_COUNT] <= sc_note["lane2"]:
							_scenario_end(false, "no boxes went to cell 2 while cell 1 was down"); return
						sc_note["coped"] = true
						_log("SCENARIO arm1: line running on cell 2 (%d boxes since the fault)" % (plc_ir[IR.LANE2_COUNT] - sc_note["lane2"]))
				"arms":
					if state == IoMap.PackML.SUSPENDED and not sc_note.has("coped"):
						sc_note["coped"] = true
						_log("SCENARIO arms: no cell can take a box, line suspended after %.0f s" % t)
				"ps1":
					if ps_handled > sc_note["handled"] and not sc_note.has("coped") and not ps_stations[0].up:
						sc_note["coped"] = true
						_log("SCENARIO ps1: other stations handling no-reads while PS-1 is down")
				"psall":
					var waiting := boxes.filter(func(x): return x.track == Track.PS_RET and x.ps_state == "queued").size()
					if waiting >= 1 and not sc_note.has("coped"):
						sc_note["coped"] = true
						_log("SCENARIO psall: %d no-reads waiting at the separator" % waiting)
			if techs.is_empty() and t > TECH_DISPATCH + 1.0:
				if not sc_note.has("coped"):
					_scenario_end(false, "repaired before the expected degraded behaviour was seen"); return
				sc_mark = sim_time
				sc_stage = 2
				sc_note["cart1"] = _cart_total(1)
				sc_note["cart2"] = _cart_total(2)
				sc_note["handled2"] = ps_handled
				sc_note["ps1_count"] = ps_stations[0].lines.size()
				_log("SCENARIO %s: repaired after %.0f s" % [scenario, sim_time - fail_at])
			elif t > 240.0:
				_scenario_end(false, "not repaired within 240 s"); return
		2:
			# back in service: the repaired machines must be doing work again
			var good := state == IoMap.PackML.EXECUTE
			match scenario:
				"arm1":
					good = good and _cart_total(1) != sc_note["cart1"]
				"arms":
					good = good and _cart_total(1) != sc_note["cart1"] and _cart_total(2) != sc_note["cart2"]
				"ps1":
					good = good and ps_stations[0].box != null
				"psall":
					var waiting := boxes.filter(func(x): return x.track == Track.PS_RET and x.ps_state == "queued").size()
					good = good and ps_handled >= sc_note["handled2"] + 2 and waiting <= 1
			if good:
				_scenario_end(true, "recovered %.0f s after the repair" % t); return
			if t > 150.0:
				_scenario_end(false, "repaired machine not back at work within 150 s (state %s)" % IoMap.state_name(state)); return


func _cart_total(n: int) -> int:
	var total := 0
	for st in 2:
		total += plc_ir[_cart_reg(n, st)]
	return total * 100 + plc_ir[IR.CARTS_SHIPPED]


func _scenario_end(ok: bool, why: String) -> void:
	if ok and not overlap_pairs.is_empty():
		ok = false
		why = "boxes interpenetrated"
	if ok and not static_hits.is_empty():
		ok = false
		why = "an AMR or its cart touched the plant (see STATIC HIT lines)"
	if ok and not amr_clashes.is_empty():
		ok = false
		why = "AMRs touched"
	print("SCENARIO %s %s: %s  (t=%.0f s, overlaps %d, AMR clashes %d, repairs %d)" % [scenario, "PASS" if ok else "FAIL", why, sim_time, overlap_pairs.size(), amr_clashes.size(), repairs_done])
	soak_banner = "SCENARIO %s: %s  %s" % [scenario, "PASS" if ok else "FAIL", why]
	if not ok:
		_dump_line_state()
	scenario = ""
	if DisplayServer.get_name() == "headless":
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
				_at("after %.0f s: lane1=%d lane2=%d except=%d cart1 A%d B%d cart2 A%d B%d shipped=%d loaded=%d" % [t, plc_ir[IR.LANE1_COUNT],
					plc_ir[IR.LANE2_COUNT], plc_ir[IR.EXCEPT_COUNT], plc_ir[IR.CART1A_COUNT], plc_ir[IR.CART1B_COUNT],
					plc_ir[IR.CART2A_COUNT], plc_ir[IR.CART2B_COUNT], plc_ir[IR.CARTS_SHIPPED], carts_loaded])
				var wrong := boxes.filter(func(x): return x.track in [Track.LANE1, Track.PICK1, Track.LANE2, Track.PICK2] and x.kind == IoMap.BoxType.NONE).size()
				if wrong > 0:
					for x in boxes:
						if x.track in [Track.LANE1, Track.PICK1, Track.LANE2, Track.PICK2] and x.kind == IoMap.BoxType.NONE:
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
				_at("e-stop -> ABORTED, fault 100, motors and robots safe")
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
				_autotest_end(false, "a robot fault must stop its cell only, the line aborted (fault %d)" % fault); return
			var f1 := IoMap.fault_active(plc_ir, IoMap.Fault.ROBOT1_FAULT)
			var f2 := IoMap.fault_active(plc_ir, IoMap.Fault.ROBOT2_FAULT)
			if f1 or f2:
				_at_cell = 1 if f1 else 2
				_at("vacuum loss -> fault %d after %.1f s, line still %s" % [600 + _at_cell - 1, t, IoMap.state_name(state)])
				for n in cells:
					cells[n]["robot"].vacuum_fail_armed = false
				_at_next()
			elif t > 60.0:
				_autotest_end(false, "robot fault not detected")
		7:
			if state == IoMap.PackML.ABORTED:
				_autotest_end(false, "line aborted while cell %d was down (fault %d)" % [_at_cell, fault]); return
			var down := IoMap.fault_active(plc_ir, IoMap.Fault.ROBOT1_FAULT if _at_cell == 1 else IoMap.Fault.ROBOT2_FAULT) or \
				IoMap.fault_active(plc_ir, IoMap.Fault.CELL1_GATE_OPEN if _at_cell == 1 else IoMap.Fault.CELL2_GATE_OPEN)
			if not down and techs.is_empty() and not _dropped_in_cell(_at_cell):
				_at("technician cleared cell %d and reset it after %.0f s; line state %s" % [_at_cell, t, IoMap.state_name(state)])
				_at_next()
			elif t > 150.0:
				_autotest_end(false, "cell %d not repaired within 150 s" % _at_cell)
		8:
			if t > 1.0:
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
	_at("collision check: %d overlapping pair(s), %d pair-frames" % [overlap_pairs.size(), overlap_count])
	if ok and not overlap_pairs.is_empty():
		ok = false
		why = "boxes interpenetrated (see OVERLAP lines)"
	if ok and not static_hits.is_empty():
		ok = false
		why = "an AMR or its cart touched the plant (see STATIC HIT lines)"
	_at("PASS" if ok else "FAIL: " + why)
	autotest = false
	get_tree().quit(0 if ok else 1)
