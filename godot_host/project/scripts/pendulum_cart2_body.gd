extends Node3D
## The pendulum-cart rig with a second link, for watching (docs/plans-and-designs/pendulum_cart_bench_plan.md §12).
##
## A cart on a stepper-driven belt, a freely turning rod on it, and a second rod hinged freely on the end of the first.
## Nothing is simulated here: PendulumCart2Node steps the same C++ session the headless bench scores
## (cpp_core/include/ogma/body/PendulumCart2*.hpp) and this script draws it.
##
## A hand places both links near upright at the start and again after every fall (a named scaffold).  The unit is the
## stretch from a placing to the fall.  One mode per stage of the plan:
##   d0_rest               stage D0  no command (floor)
##   d0_one_link           stage D0  the single rig's regulator on the lower link, blind to the upper (true model)
##   d0_reference          stage D0  the two-link regulator on the true state (ceiling)
##   d0_reference_encoder  stage D0  the same on the encoders and the step count
##   d1_babble             stage D1  random commands; the brain's rule learns from the falls and its error is shown
##   d2_brain              stage D2  THE BRAIN: random commands for a minute, then its own learned rules
##   d2_no_coupling        stage D2  the brain whose rule is not given the angle between the links (the control)
##   d3_value_handed       stage D3  the brain with the value of where its plan ends HANDED OVER from the true model (an instrument)
##   d3_value_followed     stage D3  the brain with a second rule that predicts its own later error, taught on what followed
##   d3_value_plans        stage D3  the same second rule taught on the brain's own plans
##   d4_recall             stage D4  the brain with a memory of what it did in each situation and what followed
##   d4_recall_teacher     stage D4  that memory filled with the true model's regulator's commands (an instrument)
##   d5_stretch_credit     stage D5  the memory adjusted by pairs of whole attempts (launcher only; no key)
##   d6_imagined_attempts  stage D6  the memory adjusted by attempts rolled through the brain's own prediction rule (launcher only; no key)
##   d7_imagined_every_tick  stage D7  the same, the imagined memory renewing its command every tick as the real one does (launcher only; no key)
##   d8_veteran            stage D8  a saved four-hour-old stage D7 brain put back on its rig (launcher only; OGMA_PCART2_BRAIN = another file)
##   d8_veteran_heavier    stage D8  the same saved brain on a rig whose upper weight is 85% of the two (OGMA_PCART2_MASS_SHARE = another share)
##
## Keys   1-9, 0, minus and equals the modes above, in that order (the life starts again)   P place the links   T tap both links 0.2 rad/s
##        G run 1 / 2 / 4 / 8 times faster than the clock
##
## Env    OGMA_PCART2_MODE        one of the modes above                              (default d2_brain)
##        OGMA_PCART2_START_DEG   the hand places each link within this of upright     (default 2)
##        OGMA_PCART2_HORIZON     the brain's look-ahead, ticks                        (default 16)
##        OGMA_PCART_BABBLE       seconds of random commands before the brain acts     (default 60)
##        OGMA_PCART_DISTURBANCE  random walk of each link's rate, rad/s per sqrt(s)   (default 0.3)
##        OGMA_PCART_SEED         seed; falls back to OGMA_SEED                        (default 0)
##        OGMA_PCART_SPEED        1, 2, 4 or 8                                         (default 1)
##        OGMA_PCART_MAX_TICKS    stop after N ticks, print one JSON line with the trace hash and the life's numbers, quit
##        OGMA_PCART_SHOT         a .png path: the window is saved there when the run ends (needs a display)
##        The launcher's "Pendulum cart" entry sets these same keys.  ESC opens the pause overlay (back to the launcher).

const MODES: Array[String] = ["d0_rest", "d0_one_link", "d0_reference", "d0_reference_encoder", "d1_babble", "d2_brain", "d2_no_coupling",
	"d3_value_handed", "d3_value_followed", "d3_value_plans", "d4_recall", "d4_recall_teacher", "d5_stretch_credit", "d6_imagined_attempts", "d7_imagined_every_tick", "d8_veteran", "d8_veteran_heavier"]
const DRIVER: Dictionary = {"d0_rest": "rest", "d0_one_link": "one_link", "d0_reference": "reference",
	"d0_reference_encoder": "reference_encoder", "d1_babble": "babble", "d2_brain": "brain", "d2_no_coupling": "brain",
	"d3_value_handed": "brain", "d3_value_followed": "brain", "d3_value_plans": "brain", "d4_recall": "brain", "d4_recall_teacher": "brain", "d5_stretch_credit": "brain", "d6_imagined_attempts": "brain", "d7_imagined_every_tick": "brain", "d8_veteran": "brain", "d8_veteran_heavier": "brain"}
# Stage D4: which memory of what was done the brain has (PendulumCart2Node.set_brain_recall).
const RECALL_KIND: Dictionary = {"d4_recall": 1, "d4_recall_teacher": 2, "d5_stretch_credit": 3, "d6_imagined_attempts": 4, "d7_imagined_every_tick": 5, "d8_veteran": 5, "d8_veteran_heavier": 5}
# Stage D8: a brain from a file takes over at the start (PendulumCart2Node.load_brain), and the upper weight's share of
# the two weights it then meets (0 = the rig as it was, 0.5).
const VETERAN_SHARE: Dictionary = {"d8_veteran": 0.0, "d8_veteran_heavier": 0.85}
const VETERAN_FILE: String = "res://assets/pcart2/veteran_best.bin"
# Stage D3: which longer view the brain has (PendulumCart2Node.set_brain_value) and the look-ahead measured with it.
const VALUE_KIND: Dictionary = {"d3_value_followed": 1, "d3_value_plans": 2, "d3_value_handed": 3}
const VALUE_HORIZON: Dictionary = {"d3_value_handed": 8}
const LABELS: Dictionary = {
	"d0_rest": "stage D0: no command (floor)",
	"d0_one_link": "stage D0: the single rig's regulator on the lower link, blind to the upper (given the true model)",
	"d0_reference": "stage D0: two-link regulator on the true state (ceiling, given the true model)",
	"d0_reference_encoder": "stage D0: two-link regulator on the encoders and step count (given the true model)",
	"d1_babble": "stage D1: random commands; the brain's one rule learns both links from the falls",
	"d2_brain": "stage D2: THE BRAIN, on its own learned rule, looking ahead and choosing the lowest summed error",
	"d2_no_coupling": "stage D2, control: the brain whose rule is not given the angle between the links",
	"d3_value_handed": "stage D3, instrument: the brain's own rule and search, with the value of where its plan ends HANDED OVER from the true model",
	"d3_value_followed": "stage D3: THE BRAIN with a second rule predicting its own later error, taught on what in fact followed",
	"d3_value_plans": "stage D3: THE BRAIN with that second rule taught on its own plans",
	"d4_recall": "stage D4: THE BRAIN with a memory of what it did in each situation, weighted by what followed",
	"d4_recall_teacher": "stage D4, instrument: that memory filled with the commands of the true model's regulator, and always used",
	"d5_stretch_credit": "stage D5: THE BRAIN's memory adjusted by pairs of whole attempts, keeping the side that was followed by less error",
	"d6_imagined_attempts": "stage D6: THE BRAIN's memory adjusted on every tick by attempts imagined one second ahead through its own prediction rule",
	"d7_imagined_every_tick": "stage D7: THE SAME, and in the imagined attempts the memory renews its command every tick, as it does on the rig",
	"d8_veteran": "stage D8: A SAVED BRAIN, four hours old (the stage D7 brain of the best seed), put back on the rig it grew up on",
	"d8_veteran_heavier": "stage D8: THE SAME SAVED BRAIN on a changed rig: the upper weight is 85% of the two weights (it grew up with 50%)",
}
# What the bench measured for each mode (plan §12.1 to §12.3; disturbance 0.3, placed within 2 degrees).
const MEASURED: Dictionary = {
	"d0_rest": "bench: both links fall in 0.55 s",
	"d0_one_link": "bench: falls in 0.63 s; ignoring the upper link is worth a tenth of a second",
	"d0_reference": "bench: holds 20 lives of 20 for 60 s",
	"d0_reference_encoder": "bench: holds 20 lives of 20 for 60 s, with larger commands",
	"d1_babble": "bench: after a minute of falls the rule is 0.68 deg off 5 ticks ahead (the disturbance alone leaves 0.31)",
	"d2_brain": "bench: median stretch 1.50 s against 0.52 s with no command, on every seed; none past 5 s",
	"d2_no_coupling": "bench: median stretch 0.44 s, shorter than with no command",
	"d3_value_handed": "bench: holds to the 60 s cap on every seed; the learned rule is good enough, the missing part is this value",
	"d3_value_followed": "bench: most lives worse than stage D2 (median about 0.9 s), a few hold for 30 to 60 s",
	"d3_value_plans": "bench: no better than stage D2 (median 1.34 s)",
	"d4_recall": "bench: no improvement over 30 minutes (median about 1.4 s); the memory is used on four ticks in ten",
	"d4_recall_teacher": "bench: improves steadily on every seed, from 1.4 s to about 4.6 s over 30 minutes and still rising",
	"d5_stretch_credit": "bench: stretches shorten slowly (about 1.1 s to 0.9 s over 30 minutes); the rules wander more than they learn",
	"d6_imagined_attempts": "bench: stretches lengthen steadily on every seed, from 1.5 s to 2.1 s over 30 minutes and 3.1 s over 90, still rising",
	"d7_imagined_every_tick": "bench: stretches lengthen faster, from 1.7 s to 4.8 s over 90 minutes (stage D6: 3.1 s), at about twice the cart effort",
	"d8_veteran": "bench: (being measured, plan section 12.9)",
	"d8_veteran_heavier": "bench: (being measured, plan section 12.9)",
}
const SPEEDS: Array = [1, 2, 4, 8]
const REST_S: float = 0.52       # the median stretch with no command (plan §12.3), drawn on the chart

var rig: PendulumCart2Node
var mode: String = "d2_brain"
var _seed: int = 0
var _disturbance: float = 0.3
var _babble: float = 60.0
var _start_deg: float = 2.0
var _horizon: int = 16
var _speed_i: int = 0
var _acc: float = 0.0
var _max_ticks: int = 0
var _done: bool = false
var _shot: String = ""
var _tap_sign: float = 1.0
var _brain_note: String = ""

var _cart: MeshInstance3D
var _p1: Node3D
var _p2: Node3D
var _g1: Node3D
var _g2: Node3D
var _label: Label
var _chart: Control

func _env(key: String, fallback: String) -> String:
	var v: String = OS.get_environment(key)
	return fallback if v == "" else v

func _ready() -> void:
	mode = _env("OGMA_PCART2_MODE", mode)
	if not DRIVER.has(mode):
		mode = "d2_brain"
	_seed = int(_env("OGMA_PCART_SEED", _env("OGMA_SEED", "0")))
	_disturbance = float(_env("OGMA_PCART_DISTURBANCE", "0.3"))
	_babble = float(_env("OGMA_PCART_BABBLE", "60"))
	_start_deg = float(_env("OGMA_PCART2_START_DEG", "2"))
	_horizon = int(_env("OGMA_PCART2_HORIZON", "16"))
	_max_ticks = int(_env("OGMA_PCART_MAX_TICKS", "0"))
	_shot = _env("OGMA_PCART_SHOT", "")
	_speed_i = maxi(0, SPEEDS.find(int(_env("OGMA_PCART_SPEED", "1"))))
	_start()
	_build()

func _start() -> void:
	rig = PendulumCart2Node.new()
	rig.set_brain_options(int(VALUE_HORIZON.get(mode, _horizon)), 400, mode != "d2_no_coupling")
	rig.set_brain_value(int(VALUE_KIND.get(mode, 0)))
	rig.set_brain_recall(int(RECALL_KIND.get(mode, 0)))
	var veteran: bool = VETERAN_SHARE.has(mode)
	rig.set_rig(float(_env("OGMA_PCART2_MASS_SHARE", str(VETERAN_SHARE.get(mode, 0.0)))), 0.0)
	rig.configure(DRIVER[mode], _seed + (5000 if veteran else 0), _disturbance, 0.0 if veteran else _babble, _start_deg, 60.0)
	_brain_note = ""
	if veteran:
		var path: String = ProjectSettings.globalize_path(_env("OGMA_PCART2_BRAIN", VETERAN_FILE))
		if not rig.load_brain(path):
			_brain_note = "NO SAVED BRAIN at %s: this is a newborn stage D7 brain" % path
			push_warning(_brain_note)
			rig.configure(DRIVER[mode], _seed, _disturbance, _babble, _start_deg, 60.0)
	_acc = 0.0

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
		rig.tick()
		if _max_ticks > 0 and rig.ticks() >= _max_ticks:
			_finish()
			return
	_draw()

func _finish() -> void:
	_done = true
	if _shot != "" and DisplayServer.get_name() != "headless":
		_draw()
		await RenderingServer.frame_post_draw
		get_viewport().get_texture().get_image().save_png(_shot)
	print(JSON.stringify({"event": "RUN_END", "mode": mode, "ticks": rig.ticks(), "trace_hash": rig.trace_hash(),
		"stretches": rig.stretches(), "median_stretch_s": rig.median_stretch_s(), "longest_stretch_s": rig.longest_stretch_s(),
		"falls": rig.falls(), "up_share": rig.up_share(), "effort": rig.effort(), "brain_learned": rig.brain_learned(),
		"brain_error_deg": rig.brain_error_deg()}))
	get_tree().quit()

func _unhandled_key_input(event: InputEvent) -> void:
	if not (event is InputEventKey) or not event.pressed or event.echo:
		return
	var k: int = event.keycode
	if k >= KEY_1 and k <= KEY_9:
		mode = MODES[k - KEY_1]
		_start()
	elif k == KEY_0 or k == KEY_MINUS or k == KEY_EQUAL:
		mode = MODES[9 if k == KEY_0 else (10 if k == KEY_MINUS else 11)]
		_start()
	elif k == KEY_P:
		rig.place()
	elif k == KEY_T:
		rig.tap(0.2 * _tap_sign, 0.2 * _tap_sign)
		_tap_sign = -_tap_sign
	elif k == KEY_G:
		_speed_i = (_speed_i + 1) % SPEEDS.size()

func _mat(c: Color) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = c
	if c.a < 1.0:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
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

func _link(parent: Node3D, length: float, c: Color, thick: float) -> Node3D:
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
	var end: float = stop + 0.06
	var L1: float = rig.length1()
	var L2: float = rig.length2()
	_box(self, Vector3(2.0 * end, 0.012, 0.03), Vector3(0.0, -0.03, 0.0), Color(0.35, 0.37, 0.42))
	_box(self, Vector3(0.01, 0.05, 0.04), Vector3(-stop - 0.035, -0.005, 0.0), Color(0.5, 0.5, 0.55))
	_box(self, Vector3(0.01, 0.05, 0.04), Vector3(stop + 0.035, -0.005, 0.0), Color(0.5, 0.5, 0.55))
	_box(self, Vector3(0.05, 0.05, 0.05), Vector3(end, -0.075, -0.07), Color(0.2, 0.2, 0.22))
	_cart = _box(self, Vector3(0.06, 0.035, 0.05), Vector3.ZERO, Color(0.25, 0.5, 0.85))
	_p1 = _link(_cart, L1, Color(0.92, 0.88, 0.75), 0.008)
	_p2 = _link(_p1, L2, Color(0.95, 0.65, 0.35), 0.008)
	_p2.position = Vector3(0.0, L1, 0.0)
	# The brain's plan: where it expects each link at the end of its look-ahead (stage D2), drawn behind the rig.
	_g1 = _link(_cart, L1, Color(0.3, 1.0, 0.5, 0.35), 0.004)
	_g1.position = Vector3(0.0, 0.0, -0.03)
	_g2 = _link(_g1, L2, Color(0.3, 1.0, 0.5, 0.35), 0.004)
	_g2.position = Vector3(0.0, L1, 0.0)
	var layer := CanvasLayer.new()
	add_child(layer)
	_label = Label.new()
	_label.position = Vector2(16, 12)
	_label.add_theme_font_size_override("font_size", 14)
	layer.add_child(_label)
	_chart = Control.new()
	_chart.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_chart.set_anchors_preset(Control.PRESET_FULL_RECT)
	_chart.draw.connect(_draw_chart)
	layer.add_child(_chart)

# Top right: the last 200 stretches, one bar each, on a log axis from 0.1 s to 60 s.  The dashed line is the median
# stretch with no command.
const CH_W: float = 430.0
const CH_H: float = 150.0

func _chart_y(seconds: float, top: float) -> float:
	var f: float = clampf((log(maxf(seconds, 0.1)) - log(0.1)) / (log(60.0) - log(0.1)), 0.0, 1.0)
	return top + CH_H * (1.0 - f)

func _draw_chart() -> void:
	var font: Font = ThemeDB.fallback_font
	var vp: Vector2 = _chart.get_viewport_rect().size
	var left: float = vp.x - CH_W - 24.0
	var top: float = 40.0
	_chart.draw_rect(Rect2(left, top, CH_W, CH_H), Color(0.0, 0.0, 0.0, 0.35))
	_chart.draw_string(font, Vector2(left, top - 8.0), "seconds from each placing to the fall (last 200, log scale)", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, Color(0.85, 0.85, 0.9))
	for s in [0.1, 1.0, 10.0, 60.0]:
		var y: float = _chart_y(s, top)
		_chart.draw_line(Vector2(left, y), Vector2(left + CH_W, y), Color(1, 1, 1, 0.12))
		_chart.draw_string(font, Vector2(left - 30.0, y + 4.0), ("%.1f" % s) if s < 1.0 else ("%d" % int(s)), HORIZONTAL_ALIGNMENT_LEFT, -1, 11, Color(0.7, 0.7, 0.75))
	var yr: float = _chart_y(REST_S, top)
	_chart.draw_dashed_line(Vector2(left, yr), Vector2(left + CH_W, yr), Color(1.0, 0.45, 0.4), 1.0, 5.0)
	_chart.draw_string(font, Vector2(left + CH_W - 96.0, yr + 13.0), "no command", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, Color(1.0, 0.45, 0.4))
	var st: PackedFloat64Array = rig.recent_stretches()
	var w: float = CH_W / 200.0
	for i in st.size():
		var y: float = _chart_y(st[i], top)
		_chart.draw_rect(Rect2(left + i * w, y, maxf(1.0, w - 0.5), top + CH_H - y), Color(0.45, 0.8, 1.0, 0.9))
	if not rig.babbling():
		var yn: float = _chart_y(rig.stretch_s(), top)
		_chart.draw_rect(Rect2(left + st.size() * w, yn, maxf(2.0, w), top + CH_H - yn), Color(1.0, 0.9, 0.4))

func _draw() -> void:
	_cart.position = Vector3(rig.x(), 0.0, 0.0)
	# The angles are from upright, positive toward +x; a rotation about +z turns +y toward -x.
	_p1.rotation = Vector3(0.0, 0.0, -rig.theta1())
	_p2.rotation = Vector3(0.0, 0.0, -(rig.theta2() - rig.theta1()))
	var plan1: PackedFloat64Array = rig.plan_theta1()
	var plan2: PackedFloat64Array = rig.plan_theta2()
	var show_plan: bool = DRIVER[mode] == "brain" and not rig.babbling() and plan1.size() > 0
	_g1.visible = show_plan
	if show_plan:
		_g1.rotation = Vector3(0.0, 0.0, -plan1[plan1.size() - 1])
		_g2.rotation = Vector3(0.0, 0.0, -(plan2[plan2.size() - 1] - plan1[plan1.size() - 1]))
	var dt: float = rig.tick_dt()
	var phase: String = ""
	if DRIVER[mode] == "brain":
		phase = ("random commands, %.0f s left before the brain acts" % rig.babble_left_s()) if rig.babbling() else "THE BRAIN HAS THE CART"
	var efold: float = rig.brain_efold_ticks()
	_label.text = "\n".join([
		"PENDULUM CART, TWO LINKS   %s" % LABELS.get(mode, mode),
		"%s" % (MEASURED.get(mode, "") if _brain_note == "" else _brain_note),
		"t = %.1f s   %s   disturbance %.2f rad/s per sqrt(s)   placed within %.1f deg%s" % [rig.ticks() * dt, phase, rig.disturbance(), _start_deg,
			("   RUNNING %d x THE CLOCK ([G])" % SPEEDS[_speed_i]) if _speed_i > 0 else ""],
		"",
		"brain may read:   steps %d   pivot encoder %d   joint encoder %d (upper link against lower)" % [rig.steps(), rig.encoder1(), rig.encoder2()],
		"truth:            lower %+6.1f deg  %+5.2f rad/s   upper %+6.1f deg  %+5.2f rad/s   cart %+.3f m  %+.2f m/s   command %+5.1f m/s^2" % [
			rad_to_deg(wrapf(rig.theta1(), -PI, PI)), rig.omega1(), rad_to_deg(wrapf(rig.theta2(), -PI, PI)), rig.omega2(), rig.x(), rig.v(), rig.command()],
		"",
		"the brain's rule: learned from %d readings   one tick ahead it is off by %.3f deg   by it a small lean grows e-fold in %s" % [
			rig.brain_learned(), rig.brain_error_deg(), ("%.1f ticks" % efold) if efold > 0.0 else "(not yet)"],
		("its plan:         where the memory has a rule it imagines 50 ticks ahead   summed error of the attempt it favoured %.3f   mean over its attempts %.3f   (green: the first %d ticks)" % [
			rig.brain_cost(), rig.brain_candidate_mean(), rig.brain_horizon()]) if show_plan and int(RECALL_KIND.get(mode, 0)) >= 4 else
		("its plan:         looks %d ticks ahead   summed error of the plan it chose %.3f   of a candidate at random %.3f   (green: where it expects the links)" % [
			rig.brain_horizon(), rig.brain_cost(), rig.brain_candidate_mean()]) if show_plan else "its plan:         (the brain is not driving)",
		("longer view:      of the plan's summed error, %.3f is the prediction of what follows where the plan ends%s" % [rig.brain_plan_tail(),
			("   the second rule predicts %.1f from here and is usually off by %.1f" % [rig.brain_value_now(), rig.brain_value_error()]) if int(VALUE_KIND.get(mode, 0)) in [1, 2] else "   (handed over from the true model)"]) if VALUE_KIND.has(mode) and show_plan else (("memory:           %d situations (%d baked), %d with a rule for the command; its proposal was sent on %d%% of recent ticks" % [rig.recall_situations(), rig.recall_baked(), rig.recall_with_rule(), int(round(100.0 * rig.recall_used_share()))]) if RECALL_KIND.has(mode) else "longer view:      none: the plan's cost ends with its look-ahead"),
		"",
		"this stretch %.2f s   last %.2f s   median of the last 50: %.2f s   longest %.2f s   stretches %d" % [
			rig.stretch_s(), rig.last_stretch_s(), rig.median_stretch_s(), rig.longest_stretch_s(), rig.stretches()],
		"both links within 10 deg for %.1f %% of the acting time   mean squared command %.1f" % [100.0 * rig.up_share(), rig.effort()],
		"",
		"[1] no command  [2] one-link regulator  [3] regulator, true state  [4] regulator, encoders  [5] random commands  [6] THE BRAIN  [7] brain without the coupling inputs",
		"[8] brain, value handed over  [9] brain, value learned from what followed  [0] brain, value learned from its plans",
		"[-] brain with a memory of what it did  [=] that memory filled by the true model's regulator",
		"[P] place the links   [T] tap both links 0.2 rad/s   [G] run faster",
	])
	_chart.queue_redraw()
