extends Node3D
## The pendulum-cart rig, for watching (docs/plans-and-designs/pendulum_cart_bench_plan.md, stage P0).
##
## A cart on a stepper-driven belt and a freely turning weighted pole.  Nothing is simulated here: PendulumCartNode
## steps the same C++ session the headless bench scores (cpp_core/include/ogma/body/PendulumCart*.hpp), and this script
## draws it.  Keys 1-5 are the bench's INSTRUMENTS (the reference and the floors of plan §5), given the true model; none
## of them is a brain.  Key 6 is the stage P4 BRAIN (plan §11.8): it moves the cart at random and learns from the step
## count and the encoder, then chooses its own commands.  It learns while it babbles and while it acts; under an instrument it only watches.
##
## Keys   1 cart at rest   2 random   3 one-tick greedy   4 reference (true state)   5 reference (encoder only)
##        6 the brain (babbles first if it has not yet)   7 the brain's random motion, learning
##        H hang the pole   P place it near upright   T tap the pole   R restart the metrics
##        W weight (pole length 0.40 / 0.20 / 0.30 m)   K the motor skips 2 cm   E the encoder goes silent for 0.4 s
##        G run 1 / 2 / 4 / 8 times faster than the clock
##        brain_m2 only:   M the meta loop off / on   N the sign of the effort it descends, right / wrong (the control)
##                         [ ] knock the setting an octave down / up; the loop carries on from there
##
## Env    OGMA_PCART_CONTROLLER  rest|random|greedy|reference|reference_encoder|brain|brain_swingup|brain_p6|brain_p7|brain_p8|brain_m2|brain_demo|babble   (default reference_encoder)
##        OGMA_PCART_BABBLE      seconds the brain moves at random before it acts  (default 60)
##        OGMA_PCART_RELEARN     re-learning gain of the pole rule (plan §11.12)    (default 0: off; 0.02 is the measured setting and brain_demo's default); [L] toggles it live
##        OGMA_PCART_REACH       the look-ahead from the pole rule's reach (plan §11.14): the forecast error, degrees, at which it ends
##                               (default 0: the fixed look-ahead; 17 is the measured setting and brain_p7's default); [F] toggles it live
##        OGMA_PCART_REACH_SPIKE the reach leaves out windows in which the pole rule's surprise spiked past this many of its own spreads
##                               (plan §11.18; default 0: every window counts; 4 for brain_p7)
##        OGMA_PCART_REACH_FRESH 1 = the reach's curve starts again when the brain takes the cart (default 0; 1 for brain_p7)
##        OGMA_PCART_RATE_SCALE  multiplier on the scale of the error's rate term, the meta loop's first handle (plan §11.20)
##                               (default 1: as it was); [ and ] halve and double it live
##                               brain_m2: the setting the meta loop starts from; its search range is 5 octaves each side of it
##        OGMA_PCART_LOOP        brain_m2: 0 = the meta loop starts switched off (it still models; [M] turns it on)   (default 1)
##        OGMA_PCART_TAP_EVERY   seconds between taps of 3 rad/s, alternating sides, while the brain acts   (default 0: none; 10 for brain_m2)
##        OGMA_PCART_SPEED       1, 2, 4 or 8: how many times faster than the clock the run starts ([G] changes it)   (default 1)
##        OGMA_PCART_SHOT        a .png path: the window is saved there when the run ends (OGMA_PCART_MAX_TICKS; needs a display)
##        OGMA_PCART_GRAPH_CONFIG  the bus graph to load (default: the stage P4 graph; the stage P7 graph for brain_p7; the stage M0
##                               graph, which adds the episode reader, for brain_p8; the stage M2 graph, which adds the meta
##                               loop's model and selection, for brain_m2)
##        OGMA_PCART_PLACED      1 = start with the pole placed near upright       (default 0: hanging, 1 s jostle)
##                               with the brain: the pole is placed when its random motion ends
##        OGMA_PCART_HZ          brain tick rate                                   (default 50)
##        OGMA_PCART_MAX_TICKS   stop after N ticks, print one JSON line with the trace hash and the metrics, quit
##        OGMA_PCART_DISTURBANCE random walk of the pole's rate, rad/s per sqrt(s)  (default 0: a quiet rig)
##        OGMA_PCART_SEED        seed; falls back to OGMA_SEED                      (default 0)
##        OGMA_PCART_GRAPH       0 = no bus graph (the run alone, as before 2026-12-11)   (default 1)
##        The launcher's "Pendulum cart" entry sets these same keys.  ESC opens the pause overlay (back to the launcher).

const CONTROLLERS: Array[String] = ["rest", "random", "greedy", "reference", "reference_encoder", "brain", "babble"]
const LABELS: Dictionary = {
	"rest": "cart at rest (floor)",
	"random": "random commands (floor)",
	"greedy": "one-tick greedy on the true model (floor)",
	"reference": "reference: swing-up + regulator, true state (ceiling)",
	"reference_encoder": "reference: swing-up + regulator, encoder only (ceiling with the brain's sensor)",
	"brain": "THE BRAIN: its own learned rules, looking half a second ahead",
	"babble": "the brain's random motion (learning)",
	"brain_swingup": "THE BRAIN, swing-up setting: looking 0.64 s ahead, stillness asked only where the pole is up",
	"brain_demo": "THE BRAIN, demo: it takes the cart with the pole wherever it is; swing-up, re-learning on, carries a missing reading",
	"brain_p8": "THE BRAIN, stage P8: no random phase; it has the cart from the first second, learns while it acts, and scales its error from its own rule",
	"brain_m2": "THE BRAIN, stage M2: the stage P8 brain, and a second, slower loop that sets the scale of its rate term from what each setting cost and held",
	"brain_p7": "THE BRAIN, stage P7: the P6 brain with its look-ahead from the reach of its own rule, knocks left out; a second EPM watches",
	"brain_p6": "THE BRAIN, perturbation setting: swing-up, and it carries the angle on its own prediction when a reading is missing",
}

var rig: PendulumCartNode
## The experiment's parts on a bus, for the inspector (tools/run_inspector.sh): the sensing stage, an EPM over the pole's
## reading, a BeliefFilter over its nodes, and the brain.  The brain module owns the brain this scene's run steps, so the
## inspector shows the brain that acts.  The EPM and the filter watch; they are not in the control loop (plan §11.5).
const GRAPH_CONFIG: String = "res://addons/ami_ogma/configs/pendulum_cart_p4.json"
const GRAPH_CONFIG_P7: String = "res://addons/ami_ogma/configs/pendulum_cart_p7.json"   # brain_p7: the same brain, three more instruments
const GRAPH_CONFIG_M0: String = "res://addons/ami_ogma/configs/pendulum_cart_m0.json"   # brain_p8: the P7 graph and the meta loop's episode reader
const GRAPH_CONFIG_M2: String = "res://addons/ami_ogma/configs/pendulum_cart_m2.json"   # brain_m2: the M0 graph and the meta loop (gen_rate, select_rate)
const GEN_ID: String = "gen_rate"
const SEL_ID: String = "select_rate"
const SPEEDS: Array = [1, 2, 4, 8]
var _m2: bool = false           # the stage M2 mode: the meta loop's modules are in the graph
var _loop_on: bool = true       # select_rate.enabled ([M])
var _wrong: bool = false        # select_rate.secondary_sign = +1 ([N]): the control that climbs the effort
var _start_mult: float = 1.0
var _speed_i: int = 0           # [G]
var _poll_at: int = -1000       # the tick the meta loop's snapshots were last read at
var _sel: Dictionary = {}
var _gen: Dictionary = {}
var _epi: Dictionary = {}
var _chart: Control = null
var _path: PackedVector2Array = PackedVector2Array()   # (seconds, log2 of the rate scale), one point a second, thinned as it grows
var _path_every: int = 1
var _shot: String = ""
var ogma: OgmaBrain = null
var _graph: String = ""
var _tap_every: float = 0.0     # seconds between scripted taps while the brain acts (0 = none)
var _tap_at: int = 0
var _tap_sign: float = 1.0
var controller: String = "reference_encoder"
var _acc: float = 0.0
var _max_ticks: int = 0
var _done: bool = false
var _length0: float = 0.30
const WEIGHT_LENGTHS: Array = [0.40, 0.20, 0.30]   # [W] cycles the pole's effective length through these
var _weight_i: int = 0
var _relearn: float = 0.0
var _relearn_on: float = 0.02   # the gain [L] switches back to
var _reach: float = 0.0
var _reach_on: float = 17.0     # the error level, degrees, [F] switches back to
var _reach_spike: float = 0.0
var _rate_mult: float = 1.0     # multiplier on the rate term's scale ([ and ] move it)

var _cart: MeshInstance3D
var _pole_pivot: Node3D
var _est_pivot: Node3D
var _sw_lo: MeshInstance3D
var _sw_hi: MeshInstance3D
var _label: Label
var _mat_sw_off: StandardMaterial3D
var _mat_sw_on: StandardMaterial3D

func _env(key: String, fallback: String) -> String:
	var v: String = OS.get_environment(key)
	return fallback if v == "" else v

func _ready() -> void:
	controller = _env("OGMA_PCART_CONTROLLER", controller)
	var placed: bool = _env("OGMA_PCART_PLACED", "0") == "1"
	var hz: int = int(_env("OGMA_PCART_HZ", "50"))
	var run_seed: int = int(_env("OGMA_PCART_SEED", _env("OGMA_SEED", "0")))
	var disturbance: float = float(_env("OGMA_PCART_DISTURBANCE", "0"))
	_max_ticks = int(_env("OGMA_PCART_MAX_TICKS", "0"))
	_tap_every = float(_env("OGMA_PCART_TAP_EVERY", "0"))
	_m2 = controller == "brain_m2"
	_shot = _env("OGMA_PCART_SHOT", "")
	_speed_i = maxi(0, SPEEDS.find(int(_env("OGMA_PCART_SPEED", "1"))))
	if _m2:
		_tap_every = float(_env("OGMA_PCART_TAP_EVERY", "10"))
		_loop_on = _env("OGMA_PCART_LOOP", "1") != "0"
	rig = PendulumCartNode.new()
	rig.set_brain_babble(float(_env("OGMA_PCART_BABBLE", "60")))
	_relearn = float(_env("OGMA_PCART_RELEARN", "0.02" if controller == "brain_demo" or _m2 else "0"))
	if _relearn > 0.0:
		_relearn_on = _relearn
	rig.set_brain_relearn(_relearn)
	var p7: bool = controller == "brain_p7"
	_reach = float(_env("OGMA_PCART_REACH", "17" if p7 else "0"))
	_reach_spike = float(_env("OGMA_PCART_REACH_SPIKE", "4" if p7 else "0"))
	rig.set_brain_reach_spike(_reach_spike)
	rig.set_brain_reach_fresh(_env("OGMA_PCART_REACH_FRESH", "1" if p7 else "0") == "1")
	if _reach > 0.0:
		_reach_on = _reach
	rig.set_brain_reach(_reach)
	_rate_mult = float(_env("OGMA_PCART_RATE_SCALE", "1"))
	_start_mult = _rate_mult
	rig.set_brain_rate_scale(_rate_mult)
	if _env("OGMA_PCART_GRAPH", "1") != "0":
		ogma = OgmaBrain.new()
		ogma.name = "Brain"
		add_child(ogma)
		ogma.set_master_seed(run_seed)
		_graph = _env("OGMA_PCART_GRAPH_CONFIG", GRAPH_CONFIG_M2 if _m2 else GRAPH_CONFIG_M0 if controller == "brain_p8" else GRAPH_CONFIG_P7 if controller == "brain_p7" else GRAPH_CONFIG)
		if not ogma.setup(_graph) or not rig.attach_brain("brain"):
			push_warning("pendulum cart: the bus graph did not come up; running without it (no inspector)")
			ogma.queue_free()
			ogma = null
	if _m2:
		if ogma == null:
			push_warning("pendulum cart: brain_m2 needs the bus graph; without it this is the stage P8 brain at a fixed setting")
		else:
			# The search starts at the launcher's setting and reaches 5 octaves each side of it: a range that is not
			# symmetric about the start drifts toward its roomier side (plan §11.26).
			_patch(SEL_ID, "start", _rate_mult)
			_patch(SEL_ID, "lo", _rate_mult / 32.0)
			_patch(SEL_ID, "hi", _rate_mult * 32.0)
			_patch(SEL_ID, "enabled", _loop_on)
	rig.configure("brain_p8" if _m2 else controller, placed, run_seed, hz, disturbance)   # the meta loop sits on the stage P8 brain
	print(JSON.stringify({"event": "WORLD_READY", "scene": "the_pendulum_cart", "seed": run_seed,
		"controller": controller, "placed": placed, "hz": hz, "disturbance": disturbance, "max_ticks": _max_ticks, "graph": _graph.get_file()}))
	_build()
	_draw()

func _physics_process(delta: float) -> void:
	if _done:
		return
	var speed: int = SPEEDS[_speed_i]
	_acc += delta * speed
	var dt: float = rig.tick_dt()
	var began: int = Time.get_ticks_usec()
	while _acc >= dt - 1e-9:
		_acc -= dt
		if speed > 1 and Time.get_ticks_usec() - began > 14000:
			_acc = 0.0          # faster than this machine can step: run as fast as it can and drop the rest
			break
		if _tap_every > 0.0 and rig.brain_driver() == "brain":
			_tap_at += 1
			if _tap_at >= int(round(_tap_every / dt)):
				_tap_at = 0
				rig.tap(3.0 * _tap_sign)
				_tap_sign = -_tap_sign
		var sent: float = rig.tick(0.0)
		if ogma != null:
			ogma.publish_proprio(PackedFloat64Array([float(rig.steps()), float(rig.encoder()),
				1.0 if rig.switch_low() else 0.0, 1.0 if rig.switch_high() else 0.0, sent]), "pcart")
			ogma.tick(dt)
		_track()
		if _max_ticks > 0 and rig.ticks() >= _max_ticks:
			_finish()
			return
	_draw()

func _exit_tree() -> void:
	if rig != null:
		rig.detach_brain()   # the module that owns the brain goes with the OgmaBrain node

func _patch(module: String, key: String, value) -> void:
	var res = ogma.apply_patch({"op": "set_param", "id": module, "key": key, "value": value})
	if res is Dictionary and str(res.get("status", "ok")) == "error":
		push_warning("pendulum cart: %s.%s was not set: %s" % [module, key, str(res.get("message", ""))])

func _snap(module: String) -> Dictionary:
	var j = JSON.parse_string(str(ogma.get_module_snapshot(module)))
	return j if j is Dictionary else {}

## Once a second of the rig's time: one point of the rate scale's path, and the meta loop's own state for the HUD.
func _track() -> void:
	if not _m2 or ogma == null:
		return
	var t: int = rig.ticks()
	var per_s: int = int(round(1.0 / rig.tick_dt()))
	if t % (per_s * _path_every) == 0 and rig.brain_rate_scale() > 0.0:
		_path.append(Vector2(t * rig.tick_dt(), log(rig.brain_rate_scale()) / log(2.0)))
		if _path.size() > 1800:      # keep the whole life on screen: drop every other point and sample half as often
			var thin := PackedVector2Array()
			for i in range(0, _path.size(), 2):
				thin.append(_path[i])
			_path = thin
			_path_every *= 2
	if t - _poll_at >= per_s / 2:
		_poll_at = t
		_sel = _snap(SEL_ID)
		_gen = _snap(GEN_ID)
		_epi = _snap("episode")
		if _chart != null:
			_chart.queue_redraw()

func _finish() -> void:
	_done = true
	if _m2 and ogma != null:
		_sel = _snap(SEL_ID)
		_gen = _snap(GEN_ID)
		print(JSON.stringify({"event": "META_LOOP", "enabled": _sel.get("enabled", false), "setting": _sel.get("setting", 0.0),
			"rate_scale": rig.brain_rate_scale(), "brain_mult": rig.brain_rate_mult(), "choices": _sel.get("choices", 0),
			"mean_best": _sel.get("mean_best", 0.0), "lo": _sel.get("lo", 0.0), "hi": _sel.get("hi", 0.0),
			"samples": _gen.get("samples", 0), "mse": _gen.get("mse", []), "mse_mean_baseline": _gen.get("mse_mean_baseline", [])}))
	if _shot != "" and DisplayServer.get_name() != "headless":
		_draw()
		if _chart != null:
			_chart.queue_redraw()
		await RenderingServer.frame_post_draw
		get_viewport().get_texture().get_image().save_png(_shot)
	print(JSON.stringify({"event": "RUN_END", "ticks": rig.ticks(), "trace_hash": rig.trace_hash(),
		"brain_driver": rig.brain_driver(), "brain_learned": rig.brain_learned(),
		"upright_share": rig.upright_share(), "band_share": rig.band_share(), "longest_hold_s": rig.longest_hold_s(),
		"first_hold_s": rig.first_hold_s(), "holds": rig.holds(), "falls": rig.falls(), "rms_x": rig.rms_x(),
		"rms_accel": rig.rms_accel(), "stop_hits": rig.stop_hits()}))
	get_tree().quit()

func _unhandled_key_input(event: InputEvent) -> void:
	if not (event is InputEventKey) or not event.pressed or event.echo:
		return
	var k: int = event.keycode
	if k >= KEY_1 and k <= KEY_7:
		controller = CONTROLLERS[k - KEY_1]
		rig.set_controller(controller)
	elif k == KEY_H:
		rig.hang()
	elif k == KEY_P:
		rig.place()
	elif k == KEY_T:
		rig.tap(3.0 if randf() < 0.5 else -3.0)
	elif k == KEY_W:
		rig.set_pole_length(WEIGHT_LENGTHS[_weight_i])
		_weight_i = (_weight_i + 1) % WEIGHT_LENGTHS.size()
	elif k == KEY_K:
		rig.skip_steps(0.02 if randf() < 0.5 else -0.02)
	elif k == KEY_E:
		rig.dropout(0.4)
	elif k == KEY_L:
		_relearn = 0.0 if _relearn > 0.0 else _relearn_on
		rig.set_brain_relearn(_relearn)
	elif k == KEY_F:
		_reach = 0.0 if _reach > 0.0 else _reach_on
		rig.set_brain_reach(_reach)
	elif k == KEY_BRACKETLEFT or k == KEY_BRACKETRIGHT:
		if _m2:
			_rate_mult = rig.brain_rate_mult()      # the loop has been moving it
		var most: float = 1024.0 if _m2 else 64.0
		_rate_mult = clampf(_rate_mult * (0.5 if k == KEY_BRACKETLEFT else 2.0), 1.0 / most, most)
		rig.set_brain_rate_scale(_rate_mult)
		if _m2 and ogma != null:
			_patch(SEL_ID, "start", _rate_mult)   # the loop carries on from the knocked setting
	elif k == KEY_M and _m2 and ogma != null:
		_loop_on = not _loop_on
		if _loop_on:
			_patch(SEL_ID, "start", rig.brain_rate_mult())
		_patch(SEL_ID, "enabled", _loop_on)
	elif k == KEY_N and _m2 and ogma != null:
		_wrong = not _wrong
		_patch(SEL_ID, "secondary_sign", 1.0 if _wrong else -1.0)
	elif k == KEY_G:
		_speed_i = (_speed_i + 1) % SPEEDS.size()
	elif k == KEY_R:
		rig.reset_metrics()

# --------------------------------------------------------------------------------------------------------------------
# Drawing
# --------------------------------------------------------------------------------------------------------------------
func _mat(c: Color, emit: bool = false) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = c
	if c.a < 1.0:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	if emit:
		m.emission_enabled = true
		m.emission = c
	return m

func _box(parent: Node3D, size: Vector3, pos: Vector3, c: Color) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var b := BoxMesh.new()
	b.size = size
	mi.mesh = b
	mi.position = pos
	mi.material_override = _mat(c)
	parent.add_child(mi)
	return mi

func _disc(parent: Node3D, radius: float, depth: float, pos: Vector3, c: Color) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var cy := CylinderMesh.new()
	cy.top_radius = radius
	cy.bottom_radius = radius
	cy.height = depth
	mi.mesh = cy
	mi.rotation = Vector3(PI / 2.0, 0.0, 0.0)
	mi.position = pos
	mi.material_override = _mat(c)
	parent.add_child(mi)
	return mi

func _pole(parent: Node3D, length: float, c: Color, thick: float) -> Node3D:
	var pivot := Node3D.new()
	parent.add_child(pivot)
	_box(pivot, Vector3(thick, length, thick), Vector3(0.0, length / 2.0, 0.0), c)
	var w := MeshInstance3D.new()
	var s := SphereMesh.new()
	s.radius = thick * 2.2
	s.height = thick * 4.4
	w.mesh = s
	w.position = Vector3(0.0, length, 0.0)
	w.material_override = _mat(c)
	pivot.add_child(w)
	return pivot

func _build() -> void:
	var stop: float = rig.stop()
	var travel: float = rig.travel()
	var L: float = rig.pole_length()
	_length0 = L
	var end: float = stop + 0.06
	# Rail, belt (two runs) and the two pulleys.
	_box(self, Vector3(2.0 * end, 0.012, 0.03), Vector3(0.0, -0.03, 0.0), Color(0.35, 0.37, 0.42))
	_box(self, Vector3(2.0 * end, 0.004, 0.012), Vector3(0.0, -0.058, -0.03), Color(0.12, 0.12, 0.14))
	_box(self, Vector3(2.0 * end, 0.004, 0.012), Vector3(0.0, -0.092, -0.03), Color(0.12, 0.12, 0.14))
	_disc(self, 0.019, 0.014, Vector3(-end, -0.075, -0.03), Color(0.55, 0.55, 0.6))
	_disc(self, 0.019, 0.014, Vector3(end, -0.075, -0.03), Color(0.85, 0.55, 0.2))      # the driven pulley
	_box(self, Vector3(0.05, 0.05, 0.05), Vector3(end, -0.075, -0.07), Color(0.2, 0.2, 0.22))  # the stepper
	# Hard stops and limit switches.
	_box(self, Vector3(0.01, 0.05, 0.04), Vector3(-stop - 0.035, -0.005, 0.0), Color(0.5, 0.5, 0.55))
	_box(self, Vector3(0.01, 0.05, 0.04), Vector3(stop + 0.035, -0.005, 0.0), Color(0.5, 0.5, 0.55))
	_mat_sw_off = _mat(Color(0.25, 0.3, 0.25))
	_mat_sw_on = _mat(Color(1.0, 0.25, 0.2), true)
	_sw_lo = _box(self, Vector3(0.012, 0.012, 0.012), Vector3(-travel - 0.03, -0.045, 0.02), Color.WHITE)
	_sw_hi = _box(self, Vector3(0.012, 0.012, 0.012), Vector3(travel + 0.03, -0.045, 0.02), Color.WHITE)
	# Upright band (the metric's +/- 10 degrees), drawn behind the pole's reach.
	_cart = _box(self, Vector3(0.06, 0.035, 0.05), Vector3.ZERO, Color(0.25, 0.5, 0.85))
	_disc(_cart, 0.008, 0.06, Vector3.ZERO, Color(0.9, 0.9, 0.95))                        # the pivot and its encoder
	_pole_pivot = _pole(_cart, L, Color(0.92, 0.88, 0.75), 0.008)
	_est_pivot = _pole(_cart, L, Color(0.3, 1.0, 0.5, 0.35), 0.004)                        # the estimator's pole
	_est_pivot.position = Vector3(0.0, 0.0, -0.03)
	for sgn in [-1.0, 1.0]:
		var tick := Node3D.new()
		_cart.add_child(tick)
		tick.position = Vector3(0.0, 0.0, -0.035)
		tick.rotation = Vector3(0.0, 0.0, sgn * deg_to_rad(10.0))
		_box(tick, Vector3(0.002, L * 1.1, 0.002), Vector3(0.0, L * 0.55, 0.0), Color(0.4, 0.45, 0.6, 0.5))
	# HUD.
	var layer := CanvasLayer.new()
	add_child(layer)
	_label = Label.new()
	_label.position = Vector2(16, 12)
	_label.add_theme_font_size_override("font_size", 14)
	layer.add_child(_label)
	if _m2:
		_chart = Control.new()
		_chart.mouse_filter = Control.MOUSE_FILTER_IGNORE
		_chart.set_anchors_preset(Control.PRESET_FULL_RECT)
		_chart.draw.connect(_draw_chart)
		layer.add_child(_chart)

# The meta loop's charts (brain_m2), top right, clear of the rig and of the HUD's long lines: the rate scale over the whole life against the band the fixed-setting
# sweep found cheapest (plan §11.20), and under it what each episode held and cost.
const CH_W: float = 430.0
const CH_H1: float = 150.0
const CH_H2: float = 84.0
const SCALE_LO: float = 0.0      # log2 of the rate scale at the chart's foot (1)
const SCALE_HI: float = 12.0     # and at its top (4096)

func _draw_chart() -> void:
	var c: Control = _chart
	var vp: Vector2 = c.get_viewport_rect().size
	var font: Font = ThemeDB.fallback_font
	var o1 := Vector2(vp.x - CH_W - 16.0, 30.0)
	var o2 := Vector2(o1.x, o1.y + CH_H1 + 38.0)
	var grey := Color(0.6, 0.63, 0.7)
	c.draw_rect(Rect2(o1 - Vector2(40, 24), Vector2(CH_W + 50, CH_H1 + CH_H2 + 82)), Color(0.05, 0.06, 0.08, 0.82))
	# --- the rate scale's path
	var t_end: float = maxf(60.0, rig.ticks() * rig.tick_dt())
	c.draw_string(font, o1 + Vector2(0, -8), "scale of the rate term over this life (green band: cheapest when fixed)", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, grey)
	var y_of := func(l2: float) -> float: return o1.y + CH_H1 * (1.0 - clampf((l2 - SCALE_LO) / (SCALE_HI - SCALE_LO), 0.0, 1.0))
	c.draw_rect(Rect2(Vector2(o1.x, y_of.call(log(40.0) / log(2.0))), Vector2(CH_W, y_of.call(log(20.0) / log(2.0)) - y_of.call(log(40.0) / log(2.0)))), Color(0.15, 0.7, 0.45, 0.28))
	for v in [1.0, 10.0, 100.0, 1000.0]:
		var y: float = y_of.call(log(v) / log(2.0))
		c.draw_line(Vector2(o1.x, y), Vector2(o1.x + CH_W, y), Color(1, 1, 1, 0.10))
		c.draw_string(font, Vector2(o1.x - 40, y + 4), "%d" % int(v), HORIZONTAL_ALIGNMENT_LEFT, -1, 11, grey)
	c.draw_rect(Rect2(o1, Vector2(CH_W, CH_H1)), Color(1, 1, 1, 0.25), false)
	if _sel.has("lo") and rig.brain_rate_mult() > 0.0:      # the ends of the search, as rate scales
		var own: float = rig.brain_rate_scale() / rig.brain_rate_mult()
		for e in [float(_sel["lo"]), float(_sel["hi"])]:
			var ye: float = y_of.call(log(maxf(1e-9, e * own)) / log(2.0))
			c.draw_dashed_line(Vector2(o1.x, ye), Vector2(o1.x + CH_W, ye), Color(0.9, 0.4, 0.4, 0.45), 1.0, 6.0)
		var mb: float = float(_sel.get("mean_best", 0.0)) * own
		if mb > 0.0 and int(_gen.get("samples", 0)) > 3:    # where the model's mean puts the best setting
			var ym: float = y_of.call(log(mb) / log(2.0))
			c.draw_colored_polygon(PackedVector2Array([Vector2(o1.x + CH_W + 9, ym - 6), Vector2(o1.x + CH_W + 9, ym + 6), Vector2(o1.x + CH_W + 1, ym)]), Color(0.3, 0.6, 1.0))
	if _path.size() >= 2:
		var pts := PackedVector2Array()
		for p in _path:
			pts.append(Vector2(o1.x + CH_W * p.x / t_end, y_of.call(p.y)))
		c.draw_polyline(pts, Color(1.0, 0.82, 0.0), 2.0)
	c.draw_string(font, Vector2(o1.x + CH_W - 60, o1.y + CH_H1 + 13), "%.0f s" % t_end, HORIZONTAL_ALIGNMENT_LEFT, -1, 11, grey)
	c.draw_string(font, Vector2(o1.x, o1.y + CH_H1 + 13), "0", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, grey)
	c.draw_string(font, Vector2(o1.x + 40, o1.y + CH_H1 + 13), "blue mark: the model's best   red dashes: ends of the search", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, grey)
	# --- the episodes: what each held (green, 0 to 100 %) and cost (orange, 0 to 40)
	c.draw_string(font, o2 + Vector2(0, -6), "each episode: pole up (green, 0 to 100 %), effort (orange, 0 to 40)", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, grey)
	c.draw_rect(Rect2(o2, Vector2(CH_W, CH_H2)), Color(1, 1, 1, 0.25), false)
	var rec: Array = _gen.get("recent", [])
	var n: int = rec.size()
	if n >= 2:
		var up := PackedVector2Array()
		var ef := PackedVector2Array()
		for i in range(n):
			var r: Array = rec[i]
			var x: float = o2.x + CH_W * float(i) / float(maxi(1, n - 1))
			up.append(Vector2(x, o2.y + CH_H2 * (1.0 - clampf(float(r[1]), 0.0, 1.0))))
			ef.append(Vector2(x, o2.y + CH_H2 * (1.0 - clampf(exp(float(r[2])) / 40.0, 0.0, 1.0))))
		c.draw_polyline(ef, Color(1.0, 0.55, 0.2), 1.5)
		c.draw_polyline(up, Color(0.2, 0.85, 0.5), 1.5)
	c.draw_string(font, Vector2(o2.x, o2.y + CH_H2 + 13), "the last %d episodes" % n, HORIZONTAL_ALIGNMENT_LEFT, -1, 11, grey)

func _loop_lines() -> Array:
	if not _m2:
		return []
	if ogma == null:
		return ["meta loop:        no bus graph, so no meta loop", ""]
	var own: float = rig.brain_rate_scale() / rig.brain_rate_mult() if rig.brain_rate_mult() > 0.0 else 0.0
	var mse: Array = _gen.get("mse", [0.0, 0.0])
	var base: Array = _gen.get("mse_mean_baseline", [0.0, 0.0])
	var grade := func(i: int) -> String:
		if int(_gen.get("scored", 0)) < 5 or float(base[i]) <= 0.0:
			return "not yet graded"
		return "%.2f x the error of guessing the usual (%s)" % [float(mse[i]) / float(base[i]), "better" if float(mse[i]) < float(base[i]) else "no better"]
	return [
		"meta loop:        %s   descending the effort with the %s sign   started at x %.4f   search from x %.4f to x %.4f   ([M] off / on, [N] sign, [ ] knock the setting)" % [
			"ON" if _loop_on else "OFF (it models and reports; nothing is written)", "WRONG" if _wrong else "right", _start_mult,
			float(_sel.get("lo", 0.0)), float(_sel.get("hi", 0.0))],
		"  episodes:       %d, each %.1f s   last: up %.0f %% of it, effort %.1f   recent mean: up %.0f %%, effort %.1f" % [int(_epi.get("episodes", 0)),
			float(_epi.get("episode_s", 0.0)), float(_epi.get("last_up_pct", 0.0)), float(_epi.get("last_effort", 0.0)),
			float(_epi.get("recent_up_pct", 0.0)), float(_epi.get("recent_effort", 0.0))],
		"  selection:      the hold fell short by %.0f %%, so the step may be up to %.2f octaves; last step %+.2f   the drawn hypothesis's best: scale %.0f   the mean model's best: scale %.0f   %d settings still hold" % [
			100.0 * float(_sel.get("width", 0.0)), float(_sel.get("step_limit", 0.0)), float(_sel.get("step", 0.0)),
			float(_sel.get("drawn_best", 0.0)) * own, float(_sel.get("mean_best", 0.0)) * own, int(_sel.get("admissible", 0))],
		"  the model:      %d episodes learned   its forecast of the hold: %s   of the effort: %s" % [int(_gen.get("samples", 0)), grade.call(0), grade.call(1)],
		"",
	]

func _draw() -> void:
	_cart.position = Vector3(rig.x(), 0.0, 0.0)
	# theta is from upright, positive toward +x; a rotation about +z turns +y toward -x.
	_pole_pivot.rotation = Vector3(0.0, 0.0, -rig.theta())
	_pole_pivot.scale = Vector3(1.0, rig.pole_length() / _length0, 1.0)      # [W]: the weight sits further out or in
	_est_pivot.rotation = Vector3(0.0, 0.0, -rig.est_theta())
	_sw_lo.material_override = _mat_sw_on if rig.switch_low() else _mat_sw_off
	_sw_hi.material_override = _mat_sw_on if rig.switch_high() else _mat_sw_off
	var th: float = rad_to_deg(wrapf(rig.theta(), -PI, PI))
	var first: float = rig.first_hold_s()
	var phase: String = "random jostle" if rig.jostling() else ("regulator holding" if rig.holding() else "")
	_label.text = "\n".join([
		"PENDULUM CART   %s" % LABELS.get(controller, controller),
		"t = %.1f s   %s   disturbance %.2f rad/s per sqrt(s)%s%s" % [rig.ticks() * rig.tick_dt(), phase, rig.disturbance(),
			("   a tap of 3 rad/s every %.0f s" % _tap_every) if _tap_every > 0.0 else "",
			("   RUNNING %d x THE CLOCK ([G])" % SPEEDS[_speed_i]) if _speed_i > 0 else ""],
		"",
		"brain may read:   steps %d   encoder %d%s   switches %s %s" % [rig.steps(), rig.encoder(),
			"  (NO READING)" if rig.encoder_missing() else "",
			"LO" if rig.switch_low() else "--", "HI" if rig.switch_high() else "--"],
		"truth:            angle %+7.1f deg   rate %+6.2f rad/s   cart %+.3f m  %+.2f m/s   command %+5.1f m/s^2" % [
			th, rig.omega(), rig.x(), rig.v(), rig.accel()],
		"estimator:        rate %+6.2f rad/s  (green pole)" % rig.est_omega(),
		"perturbations:    pole length %.2f m   step count ahead of the cart by %+.1f mm   ticks the brain carried on its own prediction %d" % [
			rig.pole_length(), 1000.0 * rig.lost_steps(), rig.brain_coasted()],
		"re-learning:      %s" % ("off  ([L] turns it on)" if _relearn <= 0.0 else "gain %.3f   the pole rule's squared error is %.1f x its usual level   %s" % [
			_relearn, rig.brain_relearn_level(), "FORGETTING, keeps %.3f a tick" % rig.brain_relearn_keep() if rig.brain_relearn_keep() < 1.0 else "not forgetting"]),
		"look-ahead:       %d ticks (%.2f s)   %s" % [rig.brain_horizon(), rig.brain_horizon() * rig.tick_dt(),
			"fixed  ([F] sets it from the pole rule's reach)" if _reach <= 0.0 else "from the pole rule's reach: its forecasts are wrong by %.0f deg that far ahead (now %.1f)%s" % [
				_reach, rig.brain_reach_deg(rig.brain_horizon()),
				"   %.0f %% of windows left out (the rule was surprised in them)" % (100.0 * rig.brain_reach_left_out()) if _reach_spike > 0.0 else ""]],
		"rate scale:       x %.3f of the brain's own   (the rate term's scale is %.1f; [ halves it, ] doubles it)" % [rig.brain_rate_mult(), rig.brain_rate_scale()],
		"",
		_brain_line(),
		"",
	] + _loop_lines() + [
		"upright share %5.1f %%   (within 10 deg, no rate condition: %5.1f %%)" % [100.0 * rig.upright_share(), 100.0 * rig.band_share()],
		"hold now %.1f s   longest %.1f s   holds %d   falls %d   first hold at %s" % [rig.current_hold_s(), rig.longest_hold_s(),
			rig.holds(), rig.falls(), ("%.1f s" % first) if first >= 0.0 else "never"],
		"cart rms %.3f m   command rms %.2f m/s^2   stop hits %d" % [rig.rms_x(), rig.rms_accel(), rig.stop_hits()],
		"",
		("inspector: tools/run_inspector.sh  (sense, epm_pole, bf_pole, brain%s)" % (", meta, epm_meta, reach_by_node, episode, gen_rate, select_rate" if _graph == GRAPH_CONFIG_M2 else ", meta, epm_meta, reach_by_node, episode" if _graph == GRAPH_CONFIG_M0 else ", meta, epm_meta, reach_by_node" if _graph == GRAPH_CONFIG_P7 else "")) if ogma != null else "no bus graph (OGMA_PCART_GRAPH=0)",
		"[1] rest  [2] random  [3] greedy  [4] reference, true  [5] reference, encoder  [6] BRAIN  [7] brain babble     [H] hang  [P] place  [R] restart metrics",
		"perturb:  [T] tap the pole 3 rad/s   [W] weight: pole length 0.40 / 0.20 / 0.30 m   [K] motor skips 2 cm   [E] encoder silent 0.4 s   [L] re-learning on/off   [F] look-ahead fixed / from the rule's reach   [ ] rate scale down / up   [G] run faster",
	])

func _brain_line() -> String:
	var d: String = rig.brain_driver()
	var what: String = "watching"
	if d == "babble":
		var left: float = rig.brain_babble_left_s()
		what = "moving at random, learning" + ((" (%.0f s left, then it acts)" % left) if left > 0.0 else "")
	elif d == "brain":
		what = "CHOOSING its own commands (plan error %.1f)" % rig.brain_cost()
	return "brain:            %s   learned from %d readings   its rate %+6.2f rad/s%s" % [what, rig.brain_learned(),
		rig.brain_rate(), "" if rig.brain_has_spread() else "   (has not moved at random yet)"]
