## Materials, procedural textures and mesh helpers for the plant scene.
## Everything is generated in code (no imported assets), so the repo stays small.
extends RefCounted


# ------------------------------------------------------------------ meshes

static func box(parent: Node, size: Vector3, pos: Vector3, mat: Material) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	mi.mesh = mesh
	mi.position = pos
	mi.material_override = mat
	parent.add_child(mi)
	return mi


## Cylinder along local Y. rot rotates it (e.g. Vector3(PI/2, 0, 0) lays it along Z).
static func cyl(parent: Node, radius: float, height: float, pos: Vector3, mat: Material, rot := Vector3.ZERO, sides := 20) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var mesh := CylinderMesh.new()
	mesh.top_radius = radius
	mesh.bottom_radius = radius
	mesh.height = height
	mesh.radial_segments = sides
	mi.mesh = mesh
	mi.position = pos
	mi.rotation = rot
	mi.material_override = mat
	parent.add_child(mi)
	return mi


## A box-section link whose length runs from local point a to b (both in parent space).
static func link(parent: Node, a: Vector3, b: Vector3, thickness: Vector2, mat: Material) -> MeshInstance3D:
	var mi := box(parent, Vector3(thickness.x, thickness.y, 1.0), Vector3.ZERO, mat)
	place_link(mi, a, b)
	return mi


static func place_link(mi: MeshInstance3D, a: Vector3, b: Vector3) -> void:
	var length := maxf(a.distance_to(b), 0.001)
	var up := Vector3.UP if absf((b - a).normalized().y) < 0.95 else Vector3.RIGHT
	mi.position = (a + b) / 2.0
	mi.basis = Basis.looking_at(b - a, up)
	mi.scale = Vector3(1, 1, length)


static func label3d(parent: Node, text: String, pos: Vector3, size := 64, billboard := true) -> Label3D:
	var l := Label3D.new()
	l.text = text
	l.position = pos
	l.font_size = size
	l.pixel_size = 0.006
	l.outline_size = 10
	l.billboard = BaseMaterial3D.BILLBOARD_ENABLED if billboard else BaseMaterial3D.BILLBOARD_DISABLED
	parent.add_child(l)
	return l


# -------------------------------------------------------------- textures

static func noise_texture(freq: float, c0: Color, c1: Color, seed := 1, size := 512) -> NoiseTexture2D:
	var n := FastNoiseLite.new()
	n.seed = seed
	n.frequency = freq
	n.fractal_octaves = 5
	var g := Gradient.new()
	g.set_color(0, c0)
	g.set_color(1, c1)
	var t := NoiseTexture2D.new()
	t.width = size
	t.height = size
	t.seamless = true
	t.noise = n
	t.color_ramp = g
	return t


## Dark rubber with a light splice line, U runs along the belt so scrolling U moves it.
static func belt_texture() -> ImageTexture:
	var img := Image.create(128, 32, false, Image.FORMAT_RGB8)
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	for y in 32:
		for x in 128:
			var v := 0.07 + rng.randf() * 0.035
			if x < 3:
				v = 0.22
			elif x % 16 == 0:
				v += 0.03  # faint fabric ribs
			img.set_pixel(x, y, Color(v, v, v * 1.08))
	return ImageTexture.create_from_image(img)


## Shipping label: white sticker, header bar, barcode, text blocks.
static func label_texture(seed: int) -> ImageTexture:
	var w := 96
	var h := 64
	var img := Image.create(w, h, false, Image.FORMAT_RGB8)
	img.fill(Color(0.96, 0.96, 0.94))
	var rng := RandomNumberGenerator.new()
	rng.seed = seed
	for x in range(4, w - 4):
		for y in range(4, 10):
			img.set_pixel(x, y, Color(0.1, 0.1, 0.1))
	var x := 8
	while x < w - 8:
		var bar := rng.randi_range(1, 3)
		if rng.randf() < 0.6:
			for bx in bar:
				for y in range(16, 40):
					if x + bx < w - 8:
						img.set_pixel(x + bx, y, Color.BLACK)
		x += bar + rng.randi_range(1, 2)
	for row in 3:
		var len := rng.randi_range(30, 70)
		for xx in range(8, 8 + len):
			for y in range(46 + row * 5, 48 + row * 5):
				img.set_pixel(xx, y, Color(0.35, 0.35, 0.35))
	return ImageTexture.create_from_image(img)


## Welded wire mesh for safety fence panels (alpha-scissored).
static func fence_texture() -> ImageTexture:
	var img := Image.create(32, 32, false, Image.FORMAT_RGBA8)
	img.fill(Color(0, 0, 0, 0))
	for i in 32:
		img.set_pixel(i, 0, Color(0.16, 0.16, 0.17, 1))
		img.set_pixel(0, i, Color(0.16, 0.16, 0.17, 1))
	return ImageTexture.create_from_image(img)


# ------------------------------------------------------------- materials

static func pbr(color: Color, roughness := 0.7, metallic := 0.0) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = color
	m.roughness = roughness
	m.metallic = metallic
	return m


static func emissive(color: Color, energy := 2.0) -> StandardMaterial3D:
	var m := pbr(color, 0.4)
	m.emission_enabled = true
	m.emission = color
	m.emission_energy_multiplier = energy
	return m


static func build_materials() -> Dictionary:
	var m := {}
	var concrete := pbr(Color.WHITE, 0.85)
	concrete.albedo_texture = noise_texture(0.004, Color(0.42, 0.42, 0.41), Color(0.56, 0.56, 0.54), 3)
	concrete.uv1_triplanar = true
	concrete.uv1_scale = Vector3(0.12, 0.12, 0.12)
	m.concrete = concrete
	var wall := pbr(Color.WHITE, 0.8)
	wall.albedo_texture = noise_texture(0.01, Color(0.70, 0.72, 0.74), Color(0.80, 0.81, 0.83), 9)
	wall.uv1_triplanar = true
	wall.uv1_scale = Vector3(0.2, 0.2, 0.2)
	m.wall = wall
	m.wall_trim = pbr(Color(0.25, 0.32, 0.42), 0.6)
	m.line_yellow = pbr(Color(0.95, 0.78, 0.08), 0.6)
	m.line_white = pbr(Color(0.9, 0.9, 0.88), 0.6)
	m.line_green = pbr(Color(0.15, 0.55, 0.25), 0.6)
	m.frame = pbr(Color(0.30, 0.38, 0.48), 0.45, 0.5)       # painted steel conveyor frame
	m.steel = pbr(Color(0.62, 0.64, 0.66), 0.35, 0.85)      # galvanized / stainless
	m.steel_dark = pbr(Color(0.18, 0.19, 0.21), 0.5, 0.6)
	m.roller = pbr(Color(0.75, 0.76, 0.78), 0.2, 0.95)
	m.motor = pbr(Color(0.16, 0.24, 0.36), 0.45, 0.4)
	m.gearbox = pbr(Color(0.35, 0.36, 0.38), 0.5, 0.5)
	m.yellow = pbr(Color(0.98, 0.74, 0.05), 0.5, 0.1)
	m.black = pbr(Color(0.05, 0.05, 0.06), 0.8)
	m.rubber = pbr(Color(0.06, 0.06, 0.07), 0.9)
	m.robot = pbr(Color(0.93, 0.47, 0.10), 0.4, 0.2)        # industrial robot orange
	m.robot_dark = pbr(Color(0.14, 0.14, 0.15), 0.5, 0.4)
	m.amr = pbr(Color(0.94, 0.55, 0.12), 0.45, 0.1)
	m.amr_dark = pbr(Color(0.08, 0.08, 0.09), 0.6, 0.2)
	m.amr_supply = pbr(Color(0.15, 0.62, 0.45), 0.45, 0.1)   # empty-cart supply robots
	m.amr_dock = pbr(Color(0.18, 0.36, 0.80), 0.45, 0.1)     # dock / trailer robots
	var asphalt := pbr(Color.WHITE, 0.95)
	asphalt.albedo_texture = noise_texture(0.02, Color(0.035, 0.035, 0.04), Color(0.07, 0.07, 0.075), 41)
	asphalt.uv1_triplanar = true
	asphalt.uv1_scale = Vector3(0.2, 0.2, 0.2)
	m.asphalt = asphalt
	m.blade = pbr(Color(0.95, 0.75, 0.05), 0.35, 0.6)
	m.pick_rollers = pbr(Color(0.55, 0.57, 0.6), 0.25, 0.9)
	m.cart = pbr(Color(0.55, 0.57, 0.60), 0.4, 0.8)
	m.cart_deck = pbr(Color(0.30, 0.31, 0.33), 0.6, 0.5)
	m.rack_upright = pbr(Color(0.12, 0.30, 0.62), 0.5, 0.3)
	m.rack_beam = pbr(Color(0.92, 0.42, 0.08), 0.5, 0.3)
	m.trailer = pbr(Color(0.05, 0.05, 0.06), 0.9)
	m.trailer_floor = pbr(Color(0.25, 0.20, 0.15), 0.9)
	m.dock_door = pbr(Color(0.55, 0.58, 0.62), 0.5, 0.6)
	m.cabinet = pbr(Color(0.78, 0.78, 0.74), 0.55, 0.2)
	m.scanner = pbr(Color(0.20, 0.22, 0.25), 0.4, 0.5)
	m.tape = pbr(Color(0.80, 0.68, 0.48), 0.25)
	m.label_bad = pbr(Color(0.55, 0.55, 0.52), 0.8)
	var cardboard: Array[StandardMaterial3D] = []
	for i in 3:
		var c := pbr(Color.WHITE, 0.95)
		var base := Color(0.62, 0.45, 0.27).darkened(i * 0.06)
		c.albedo_texture = noise_texture(0.03, base, base.lightened(0.12), 20 + i, 128)
		c.uv1_triplanar = true
		cardboard.append(c)
	m.cardboard = cardboard
	var labels: Array[StandardMaterial3D] = []
	for i in 4:
		var l := pbr(Color.WHITE, 0.6)
		l.albedo_texture = label_texture(100 + i)
		labels.append(l)
	m.labels = labels
	var fence := pbr(Color.WHITE, 0.6, 0.4)
	fence.albedo_texture = fence_texture()
	fence.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_SCISSOR
	fence.alpha_scissor_threshold = 0.5
	fence.cull_mode = BaseMaterial3D.CULL_DISABLED
	fence.uv1_triplanar = true
	fence.uv1_scale = Vector3(5, 5, 5)
	fence.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST
	m.fence = fence
	var curtain := pbr(Color(0.65, 0.75, 0.85, 0.35), 0.2)
	curtain.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	curtain.cull_mode = BaseMaterial3D.CULL_DISABLED
	m.curtain = curtain
	var beam_ok := emissive(Color(0.1, 1.0, 0.3), 1.5)
	beam_ok.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	beam_ok.albedo_color.a = 0.35
	m.beam_ok = beam_ok
	var beam_blocked := emissive(Color(1.0, 0.1, 0.05), 3.0)
	beam_blocked.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	beam_blocked.albedo_color.a = 0.7
	m.beam_blocked = beam_blocked
	var lc := emissive(Color(1.0, 0.15, 0.1), 1.2)
	lc.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	lc.albedo_color.a = 0.25
	m.light_curtain = lc
	m.lamp_off = pbr(Color(0.18, 0.18, 0.18), 0.3)
	m.green = emissive(Color(0.1, 1.0, 0.25), 3.0)
	m.amber = emissive(Color(1.0, 0.6, 0.0), 3.0)
	m.red = emissive(Color(1.0, 0.08, 0.05), 3.0)
	m.blue = emissive(Color(0.15, 0.45, 1.0), 2.5)
	m.white_light = emissive(Color(1.0, 0.97, 0.9), 4.0)
	m.btn_start = pbr(Color(0.1, 0.65, 0.2), 0.4)
	m.btn_stop = pbr(Color(0.85, 0.08, 0.08), 0.4)
	m.btn_reset = pbr(Color(0.15, 0.35, 0.9), 0.4)
	return m


## Belt material per conveyor (own instance so each belt scrolls on its own).
static func belt_material(length: float) -> StandardMaterial3D:
	var b := pbr(Color.WHITE, 0.9)
	b.albedo_texture = belt_texture()
	b.uv1_scale = Vector3(length / 2.0, 1, 1)
	return b


## Cardboard shipping box. Length runs along local X.
static func make_box(mats: Dictionary, kind: int, length: float, width: float, height: float, seed: int) -> Node3D:
	var root := Node3D.new()
	var cardboard: Array = mats.cardboard
	box(root, Vector3(length, height, width), Vector3.ZERO, cardboard[seed % cardboard.size()])
	box(root, Vector3(length + 0.004, 0.003, 0.07), Vector3(0, height / 2.0 + 0.001, 0), mats.tape)
	box(root, Vector3(0.004, height * 0.35, 0.07), Vector3(length / 2.0 + 0.001, height * 0.32, 0), mats.tape)
	box(root, Vector3(0.004, height * 0.35, 0.07), Vector3(-length / 2.0 - 0.001, height * 0.32, 0), mats.tape)
	if kind != 0:
		var labels: Array = mats.labels
		var lbl := MeshInstance3D.new()
		var q := QuadMesh.new()
		q.size = Vector2(0.17, 0.11)
		lbl.mesh = q
		lbl.material_override = labels[seed % labels.size()]
		lbl.rotation = Vector3(-PI / 2.0, 0, 0)
		lbl.position = Vector3(length * 0.22, height / 2.0 + 0.004, width * 0.22)
		root.add_child(lbl)
	else:
		# no-read: label torn off, only a scrap of grey backing left
		box(root, Vector3(0.08, 0.003, 0.05), Vector3(length * 0.25, height / 2.0 + 0.002, width * 0.2), mats.label_bad)
	return root
