"""Educational per-module documentation shown in the inspector.

The xaq inspector doubles as a teaching surface: one of AMI-Ogma's stated
purposes is to explain *active inference* as a design pattern for robotics.
So every module widget gets a description panel keyed by the C++ module
``type_name`` (the same keys as ``WIDGET_REGISTRY`` in ``__init__.py``).

Each entry is a :class:`ModuleDoc`:

  * ``title``    — a friendly one-line name for the module.
  * ``summary``  — a LAYMAN, non-expert explanation (always visible).
  * ``formulas`` — the exact math used to derive the module's outputs,
    with every abbreviation expanded at least once (collapsed by default).

Both ``summary`` and ``formulas`` accept the small HTML subset that Qt's
``QLabel`` understands (``<b> <i> <br> <code> <sub> <sup> &nbsp;`` and named
entities). Formula fragments are wrapped in ``<code>`` (rendered monospace);
literal ``<`` / ``>`` inside a formula must be written ``&lt;`` / ``&gt;``.
Greek and math glyphs (α β γ λ μ ω π θ σ ε · − × √ Σ ≤ ≥ ≠ → ∈ ½) are written
as UTF-8 literals. Keep formulas faithful to the C++ source in
``cpp_core/src/ogma/modules/`` (a handful — SIGReg, JEPA, HDC — are
training-time or conceptual and are described, not read live).
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ModuleDoc:
    title: str
    summary: str      # HTML — layman summary, shown by default
    formulas: str      # HTML — exact formulas + glossary, collapsed by default


# Keyed by C++ module type_name (see WIDGET_REGISTRY). Each value pairs a
# plain-language summary with the exact formulas the module uses.
DOCS: dict[str, ModuleDoc] = {

    # ---------------------------------------------------------------- substrate
    "EPM": ModuleDoc(
        title="EPM — Episodic Predictive Module (one “sense”)",
        summary=(
            "Each EPM is a single sense. It squeezes its raw input into a small "
            "code, matches that code to the closest memory in a bank of "
            "prototypes it grows over time (new prototypes sprout when something "
            "genuinely novel appears), and reports how <i>surprised</i> it was — "
            "the gap between what it expected and what it got. That surprise, the "
            "Time-Loop Error, is this module's learning signal and the currency "
            "the rest of the brain trades in."
        ),
        formulas=(
            "<b>How it works.</b> The encoder makes a latent vector <code>z</code>; "
            "a Growing Neural Gas (GNG) picks the nearest prototype and returns the "
            "distance to it. Two errors are combined into one surprise value.<br><br>"
            "<code>quant_error = ‖z − p<sub>winner</sub>‖</code> — distance to nearest prototype<br>"
            "<code>transition_surp = ‖p<sub>winner</sub>(t) − p<sub>winner</sub>(t−1)‖</code> — jump between winners<br>"
            "<code>TLE = α·quant_error + β·transition_surp</code><br>"
            "<code>ema_tle ← (1−λ)·ema_tle + λ·TLE</code><br>"
            "<code>novelty_threshold = max(floor, ema_tle·mult·scale)</code><br>"
            "<code>z ← z − ẑ</code> (optional: subtract a descending prediction before quantizing)<br><br>"
            "<b>SIGReg</b> (training only, Python): project the latent buffer onto P "
            "random unit directions and push each 1-D projection toward a unit "
            "Gaussian — <code>loss = mean(μ²) + mean((σ²−1)²)</code> — which stops the "
            "latent from collapsing.<br><br>"
            "<b>Terms.</b> EPM = Episodic Predictive Module; latent = compressed "
            "feature vector; GNG = Growing Neural Gas (prototype bank that grows "
            "nodes); TLE = Time-Loop Error (prediction-error surprise); EMA = "
            "Exponential Moving Average; SIGReg = Sketched Isotropic Gaussian "
            "Regularization; JEPA = Joint-Embedding Predictive Architecture (learn "
            "in latent space, never rebuild pixels)."
        ),
    ),

    "NeurochemState": ModuleDoc(
        title="NeurochemState — dopamine & serotonin (the brain's mood)",
        summary=(
            "Two chemical dials set the brain's mood: dopamine (reward / curiosity) "
            "and serotonin (comfort / patience). Each tick they drift back toward a "
            "resting level and get nudged by events — eating and rising smell raise "
            "dopamine; bumping walls, getting stuck, or going hungry lower "
            "serotonin. Crucially, downstream learners don't credit raw dopamine; "
            "they credit how much it beat its own recent average, so only "
            "<i>surprising</i> good news teaches."
        ),
        formulas=(
            "<code>DA ← DA<sub>base</sub> + (DA − DA<sub>base</sub>)·decay</code> — decay to baseline (5-HT analogous)<br>"
            "<code>Δ = TLE(t−1) − TLE(t); if Δ&gt;0: DA ← clamp01(DA + g·Δ)</code> — reward for predicting better<br>"
            "<code>DA / 5-HT ← clamp01( ± rate·count )</code> — per event (hit, miss, wall, whisker, hunger, scent-rise…)<br>"
            "<code>DA_baseline_ema ← (1−a)·DA_baseline_ema + a·DA</code> — slow reference<br>"
            "<code>reward_signal = DA − DA_baseline_ema</code> — the reward-prediction error broadcast to learners<br><br>"
            "<b>Terms.</b> DA = dopamine; 5-HT / HT = serotonin "
            "(5-hydroxytryptamine); RPE = reward-prediction error; TLE = Time-Loop "
            "Error; EMA = Exponential Moving Average; clamp01 = clip to [0, 1]. The "
            "baseline-subtraction is the classic Schultz dopamine model."
        ),
    ),

    "HomeostaticDrive": ModuleDoc(
        title="HomeostaticDrive — internal needs & urgency",
        summary=(
            "The body's “how am I doing?” gauge. Each internal variable (chiefly "
            "energy) has a target level (setpoint); the module reports the signed "
            "gap to that target and boils all the gaps down to one number — "
            "<i>urgency</i> — equal to the worst normalized deviation. Eating "
            "refills energy toward its setpoint. This is the interoception that "
            "makes the agent hungry, and hunger is what drives foraging."
        ),
        formulas=(
            "<code>err<sub>c</sub> = current<sub>c</sub> − setpoint<sub>c</sub></code> — signed gap per channel c<br>"
            "<code>urgency = clamp( max<sub>c</sub> |err<sub>c</sub>| / normalizer<sub>c</sub>, lo, hi )</code><br>"
            "<code>current ← min(setpoint, current + hits·replenish·(setpoint − current))</code> — refill on eat<br><br>"
            "<b>Terms.</b> setpoint = target value of an internal variable; urgency "
            "= worst normalized deficit (0 = content, 1 = critical); interoception "
            "= sensing the body's own state; proprio = proprioceptive (body-motion) "
            "input."
        ),
    ),

    "FaderController": ModuleDoc(
        title="FaderController — how much the “brain” drives vs. reflexes",
        summary=(
            "A single fader that decides how much authority the deliberative brain "
            "gets versus the fast reflexes. When the world is surprising or the "
            "plan is uncertain it hands control to reflexes (low α); when things "
            "are familiar and the policy is confident it lets the brain steer "
            "(high α). It also nudges α upward when bored, so a settled agent "
            "gradually starts trusting itself."
        ),
        formulas=(
            "<code>α ← (1−λ<sub>s</sub>)·α + λ<sub>s</sub>·α_target</code> — smooth toward the target<br><br>"
            "α_target has several modes:<br>"
            "<code>surprise: clamp( (1 − max(s, familiarity·coupling)) + boredom_gain·(1 − α_long_ema) )</code><br>"
            "<code>learned:  clamp( setpoint·(1 − s) )</code><br>"
            "<code>premotor: α_min + (α_max−α_min)·(1 − H/ln N)</code> — confident policy → brain<br>"
            "<code>chunk:    α_min + (α_max−α_min)·σ(k·(q − midpoint))</code><br><br>"
            "<b>Terms.</b> α = blend weight (0 = reflex-only, 1 = brain-only); s = "
            "surprise scalar; H = Shannon entropy of the policy; N = number of "
            "intents; σ = logistic sigmoid; EMA = Exponential Moving Average."
        ),
    ),

    "LateralVoter": ModuleDoc(
        title="LateralVoter — cross-modal consensus (the senses vote)",
        summary=(
            "The senses vote on one shared reality. Each modality's opinion is "
            "trusted in proportion to how precise and informative it is right now — "
            "a crisp, well-learned channel outvotes a confused one. The trusted "
            "opinions are averaged into a single fused code, and channels that fire "
            "together wire together in a Hebbian association matrix — the system's "
            "cross-modal memory."
        ),
        formulas=(
            "<code>precision<sub>i</sub> = 1 / (|quant_error<sub>i</sub>| + ε)</code><br>"
            "<code>info<sub>i</sub> = floor + (1−floor)·ci<sub>i</sub></code> — informativeness from baked-node count<br>"
            "<code>raw<sub>i</sub> = precision<sub>i</sub> · info<sub>i</sub><sup>gain</sup></code> &nbsp;(legacy: <code>1/(|TLE<sub>i</sub>|+ε)</code>)<br>"
            "<code>trust<sub>i</sub> = raw<sub>i</sub> / Σ<sub>j</sub> raw<sub>j</sub></code> — normalize<br>"
            "<code>T = max(0.01, T₀·(1 + 0.5·DA)); trust<sub>i</sub> ← trust<sub>i</sub><sup>1/T</sup></code> — dopamine sharpens the vote<br>"
            "<code>fused = Σ<sub>i</sub> trust<sub>i</sub>·latent<sub>i</sub></code>, &nbsp;<code>fused_TLE = Σ<sub>i</sub> trust<sub>i</sub>·TLE<sub>i</sub></code><br>"
            "<code>A ← decay·A; &nbsp; A[win<sub>i</sub>][win<sub>j</sub>] += trust<sub>i</sub>·trust<sub>j</sub></code> (i≠j) — Hebbian update<br><br>"
            "<b>Terms.</b> trust = normalized reliability weight; precision = "
            "inverse error; ci = crystallized informativeness; DA = dopamine; TLE = "
            "Time-Loop Error; Hebbian = “fire together, wire together.” HDC "
            "(Hyperdimensional Computing) is the design vision; this path is plain "
            "trust-weighted linear fusion."
        ),
    ),

    "Premotor": ModuleDoc(
        title="Premotor — graded policy actor (perception → action)",
        summary=(
            "A one-layer policy that turns the fused perception into a probability "
            "distribution over action “intents,” then blends those intents into a "
            "motor push. It learns online — intents that preceded reward get their "
            "weights strengthened — and dopamine sets a temperature that makes it "
            "commit more or less decisively. It can also imitate the reflexes "
            "(behavioral cloning) to bootstrap."
        ),
        formulas=(
            "<code>scores = (W·z + b)·gain</code><br>"
            "<code>T = t_base·(1 + g_path·familiarity) / (1 + DA·g_DA)</code>, floored at 0.05 — temperature<br>"
            "<code>p = softmax(scores / T)</code><br>"
            "<code>accel = Σ<sub>i</sub> p<sub>i</sub>·a<sub>i</sub></code>, &nbsp;<code>H = −Σ<sub>i</sub> p<sub>i</sub>·ln p<sub>i</sub></code><br>"
            "<code>Hebbian:   ΔW<sub>i</sub> = lr·r·p<sub>i</sub>·zᵀ</code><br>"
            "<code>REINFORCE: ΔW<sub>i</sub> = lr·advantage·(𝟙{i=chosen} − p<sub>i</sub>)·zᵀ</code><br>"
            "<code>BC:        ΔW = lr_bc·gate·zᵀ</code> — imitate the reflex demonstration<br><br>"
            "<b>Terms.</b> W = policy weights; z = latent input; b = bias; T = "
            "softmax temperature; H = entropy; N = #intents; DA = dopamine; lr = "
            "learning rate; BC = behavioral cloning; REINFORCE = score-function "
            "policy gradient; advantage = return − value baseline V(s); CPG = "
            "Central Pattern Generator (phase context)."
        ),
    ),

    "SequenceGNG": ModuleDoc(
        title="SequenceGNG — temporal chunker (learns recurring motifs)",
        summary=(
            "Watches the stream of “which node won” over a sliding window and "
            "learns to name recurring little sequences — motifs — the way you hear "
            "a repeated drum pattern. It grows a new motif whenever the window "
            "doesn't match anything it knows, reports how well the current window "
            "fits a known motif, and predicts which motif tends to follow."
        ),
        formulas=(
            "<code>encode: window of W winner-ids → hash each → concatenate</code><br>"
            "<code>qe = ‖encoded − nearest prototype‖</code><br>"
            "<code>match_conf = clamp(1 − qe / (5·min_ins_error), 0, 1)</code><br>"
            "<code>predicted_next = argmax<sub>next</sub> successor_count[motif][next]</code><br><br>"
            "Underlying GNG (shared engine):<br>"
            "<code>node.error += d₁²; &nbsp; ema_error ← 0.9·ema_error + 0.1·d₁²</code><br>"
            "<code>stability = max(visits/bake_thr, min(1, 0.02·health))</code><br>"
            "<code>Δp = ε·(1 − 0.9·stability)·(x − p)</code> — move winner (ε_b) & neighbours (ε_n)<br>"
            "<code>grow: q = argmax error; insert if q.ema_error ≥ min_ins_error; new p = ½(p_q + p_f)</code><br><br>"
            "<b>Terms.</b> GNG = Growing Neural Gas (Fritzke); qe = quantization "
            "error; motif = a crystallized recurring sub-sequence; baking = "
            "freezing a well-visited node; ε_b / ε_n = winner / neighbour learn "
            "rates; EMA = Exponential Moving Average."
        ),
    ),

    "CPGOscillator": ModuleDoc(
        title="CPGOscillator — spinal rhythm generator",
        summary=(
            "A built-in rhythm generator: it produces the leg's basic gait wave and "
            "standing bias — the “spinal cord” beat that moves the body before the "
            "brain has learned anything. As the brain proves it can predict and "
            "reward its own motion, a competence gate fades the oscillator out so "
            "the learned controller takes over."
        ),
        formulas=(
            "<code>φ ← φ + 2π/period</code> (wrapped) — fixed-frequency phase clock (not a Hopf oscillator)<br>"
            "<code>A_eff = floor + (amplitude − floor)·sin(π·gate)</code> — walking amplitude bell<br>"
            "<code>standing = standing_amp·(1 − gate)²</code><br>"
            "<code>bias = A_eff·sin(φ + leg_off + joint_off)·sign + standing·sign</code>; &nbsp;<code>out = clamp(brain + bias)</code><br>"
            "<code>gate = ratchet( √(g_tle·g_reward) )</code>, &nbsp;<code>g_tle = clamp(1 − ema_TLE/max_TLE)</code>, &nbsp;<code>g_reward = clamp(ema_reward/scale)</code><br><br>"
            "<b>Terms.</b> CPG = Central Pattern Generator; φ = phase; gate = "
            "competence fade (0 = CPG drives, 1 = brain drives); TLE = Time-Loop "
            "Error; EMA = Exponential Moving Average; ratchet = climbs fast, decays "
            "slowly."
        ),
    ),

    "CruseCoordinator": ModuleDoc(
        title="CruseCoordinator — inter-leg gait coordination (Walknet)",
        summary=(
            "Coordinates the legs so they don't all lift at once, using Holk "
            "Cruse's insect “Walknet” rules. It reads each foot's height to tell "
            "stance from swing, then nudges each leg's rhythm: hold your stance if "
            "a neighbour is swinging, release to swing when the leg ahead just "
            "landed, and firm up when the opposite leg is in the air. The result is "
            "an organized gait instead of a scramble."
        ),
        formulas=(
            "<code>span = high − low; plant when foot_y ≤ low + low_frac·span; lift when ≥ low + high_frac·span</code> (hysteresis)<br>"
            "<code>Rule 1</code> neighbour swinging → +1 to stance (×boost if illegally co-swinging)<br>"
            "<code>Rule 2</code> anterior just landed within window → −1 to swing<br>"
            "<code>Rule 3</code> contralateral swinging → += rule3_weight to stance<br>"
            "<code>Rule 6</code> swing overran → +1 to stance; stance overran → −1 to swing<br>"
            "<code>bias<sub>i</sub> = magnitude·Σ(rule factors)·stance_sign·(accel<sub>i</sub> − mean)/max_abs</code><br>"
            "<code>φ ← φ + ω; φ += K·(target − φ) at touchdown/liftoff; ω = 2π/(swing_ema + stance_ema)</code><br><br>"
            "<b>Terms.</b> Cruse / Walknet = insect inter-leg coordination rules; "
            "anterior = leg ahead in the chain; contralateral = opposite-side leg; "
            "ω = angular velocity; Kuramoto = phase entrainment; EMA = Exponential "
            "Moving Average."
        ),
    ),

    # ---------------------------------------------------- Cell perception / nav
    "ScentCompass": ModuleDoc(
        title="ScentCompass — the chemical-gradient sense",
        summary=(
            "Turns the ring of “nostrils” around the body into one arrow pointing "
            "up the food-smell gradient — which way food is. The arrow's length is "
            "how confident that direction is (the gradient strength); a separate "
            "proximity number says how much food is nearby regardless of "
            "direction. This is the perception half of the chemotaxis loop."
        ),
        formulas=(
            "<code>θ<sub>i</sub> = 2π·i/N</code> — angle of nostril i on the body ring<br>"
            "<code>gx = Σ<sub>i</sub> cos(θ<sub>i</sub>)·s<sub>i</sub></code>, &nbsp;<code>gz = Σ<sub>i</sub> sin(θ<sub>i</sub>)·s<sub>i</sub></code> — vector-sum the concentrations<br>"
            "<code>cx = gx</code> (right), &nbsp;<code>cy = −gz</code> (forward)<br>"
            "<code>mag = √(cx² + cy²)</code> — gradient strength = confidence<br>"
            "<code>if normalize & mag&gt;min: [cx,cy] ← [cx,cy]/mag</code><br>"
            "<code>prox = proximity_gain·(1/N)·Σ<sub>i</sub> s<sub>i</sub></code> — mean concentration<br><br>"
            "<b>Terms.</b> cx / cy = bearing components (+right / +forward); mag = "
            "gradient magnitude (confidence); prox = proximity (mean scalar "
            "concentration); N = nostril_count; s<sub>i</sub> = nostril i "
            "concentration; chemotaxis = movement along a chemical gradient."
        ),
    ),

    "MotorEPM": ModuleDoc(
        title="MotorEPM — homeokinetic sensorimotor self-model",
        summary=(
            "The one always-on motor loop. Per limb (for the Cell, two flagella) it "
            "learns a little forward model — “if I send this command, this is the "
            "sensor reading I'll get next” — and then drives itself to stay "
            "maximally responsive to its own actions. That homeokinetic rule "
            "produces self-sustaining swimming with no reward at all; the cognitive "
            "brain just adds steering and thrust on top."
        ),
        formulas=(
            "<code>x̂(t+1) = A·y(t) + b</code> — forward self-model; &nbsp;<code>ξ = x − x̂</code> — motor TLE<br>"
            "<code>A ← A + η_M·ξ·yᵀ, &nbsp; b ← b + η_M·ξ</code> — learn the model<br>"
            "<code>y = tanh(C·x + h)</code> — controller output (× gains)<br>"
            "<code>G = diag(1 − tanh²(z)), &nbsp; L = A·G·C</code> — loop Jacobian<br>"
            "<code>P = (LLᵀ + εI)⁻¹, &nbsp; q = P·ξ</code><br>"
            "<code>ΔC = 2η_K·(AG)ᵀq·(qᵀL); &nbsp; h ← h + η_h·G·(Aᵀq)</code> — homeokinetic descent<br>"
            "<code>cell: (y₀,y₁) += (+1,∓1)·gain·cmd·(1 − boredom)</code> — steer/thrust injection<br><br>"
            "<b>Terms.</b> EPM = Episodic Predictive Module; TLE = Time-Loop Error "
            "(self-model surprise); HK / homeokinesis = Der–Martius stability-"
            "seeking control; A / C = forward-model / controller matrices; L = loop "
            "Jacobian; η = learning rate; ε = regularizer."
        ),
    ),

    "MotorPlanner": ModuleDoc(
        title="MotorPlanner — the motor piano roll (probability cone, shadow)",
        summary=(
            "A zero-authority observer that treats the near future as a piano "
            "roll: the executed past is immutable, the present column belongs to "
            "the reflexes, and the future columns hold a probability cone — "
            "“where will my body most likely be in n ticks?” — learned online "
            "from the body-pose token stream, conditioned on stride phase. It "
            "verifies its own predictions when the future arrives, and the GOLD "
            "LINE is the payoff: the authority horizon, the deepest depth at "
            "which its verified accuracy still beats the do-nothing baseline "
            "(persistence). Planning loops may only suppress reflexes left of "
            "that line — authority is earned by prediction, never asserted."
        ),
        formulas=(
            "<code>T[s, bin(φ)][s'] += 1</code> — phase-conditioned transition counts (online)<br>"
            "<code>row₀ = δ(s_now); &nbsp; row_{n+1} = topK(mask(row_n · T[·, bin(φ + n·ω)]))</code> — the cone<br>"
            "<code>mask (mode 1): drop s where occupancy(s, bin)/occupancy(s) &lt; floor</code> — precision withdrawal<br>"
            "<code>pose(row)[j] = Σ_s p_s·μ_s[j]; &nbsp; σ² = Σ p_s(σ²_s + μ_s²) − pose²</code> — joint-space decode (fan)<br>"
            "<code>authority = max{k : top1(k) &gt; 1.05·persist(k), n(k) ≥ 200}</code> — the gold line<br><br>"
            "<b>Terms.</b> s = body-pose token (EPM winner); φ, ω = stride phase / "
            "rate from the rhythm reference; top1(k) = verified argmax accuracy at "
            "depth k; persist(k) = accuracy of predicting “still s_now” scored "
            "under the identical protocol; μ_s, σ_s = per-token Welford pose "
            "readout (instrument, not percept)."
        ),
    ),

    "ActionDecoder": ModuleDoc(
        title="ActionDecoder — the coxswain (deliberate actor)",
        summary=(
            "The deliberate decision-maker. It works out which discrete “state” it "
            "believes it's in, then scores possible motor actions by how much each "
            "would bring about its preferred observation — more food-smell, more "
            "food-in-view — using a learned model of what actions lead to. It can "
            "score by expected free energy, by learned value, or by rolling a short "
            "plan forward, and outputs a turn plus a thrust."
        ),
        formulas=(
            "<code>a_b = accel_min + b·(accel_max − accel_min)/(bins−1)</code> — bin → accel (P-control)<br>"
            "<code>EFE: S(b) = gain·Σ<sub>s'</sub> P(s'|s,b)·V(s') + epi_scale·(−Σ P·ln P)</code><br>"
            "<code>value-RL: S(b) = gain·Q(s,p,b) + epi_gain/(1 + visits)</code><br>"
            "<code>plan: V_H(s) = max<sub>a</sub> [ node_value(next) + γ·V_{H−1}(next) ]</code><br>"
            "<code>node_value = w_scent·scent + w_green·green</code> — the preferred-observation prior<br>"
            "<code>ε = clamp(1 − serotonin, 0.05, 0.30)</code> — exploration rate<br>"
            "<code>turn_bin = idx / thrust_bins, &nbsp; thrust_bin = idx mod thrust_bins</code><br><br>"
            "<b>Terms.</b> EFE = Expected Free Energy (pragmatic value + epistemic "
            "info-gain); TD / Q = temporal-difference state-action value; TLE / "
            "action_tle = forward-model surprise; P-control = proportional bin→accel "
            "map; γ = discount; ε-greedy = explore with probability ε; “C prior” = "
            "active-inference preference over observations."
        ),
    ),

    "MotorBus": ModuleDoc(
        title="MotorBus — the motor mixing console",
        summary=(
            "A mixing desk for the body's muscles. Every channel that wants to move "
            "the agent — reflexes, klino, planner, vision — submits a left/right or "
            "steer/thrust vote; the bus applies each channel's fader, sums them, "
            "and compresses the result into a final drive. A turn-priority mix "
            "gives turning the road first (so the body pivots to face rather than "
            "orbiting), and each channel's “authority share” shows who's really "
            "steering."
        ),
        formulas=(
            "<code>steer_thrust → L = thrust + steer, R = thrust − steer; &nbsp; lr → L=a, R=b</code> (÷scale)<br>"
            "<code>eff_gain = base·max(0, 1 + boredom_resp·mod)·arb_gain</code><br>"
            "<code>sum_L = Σ eff_gain·cl, &nbsp; sum_R = Σ eff_gain·cr</code><br>"
            "<code>common = ½(sum_L+sum_R); &nbsp; diff = clamp(½(sum_L−sum_R), ±1)</code><br>"
            "<code>head = max(0, 1 − turn_brake·|diff|); &nbsp; common ← clamp(common, ±head)</code><br>"
            "<code>out = common ± diff</code> &nbsp;(legacy compressor: <code>out = limit·tanh(sum)</code>)<br>"
            "<code>authority ← EMA( eff_gain / Σ eff_gain )</code><br><br>"
            "<b>Terms.</b> fader / gain = per-channel volume; turn_brake = "
            "forward-yields-to-turn damping (the pivot-vs-orbit knob); GR = gain "
            "reduction (compression); arb_gain = the L2 arbiter's winner-take-all "
            "gate; EMA = Exponential Moving Average."
        ),
    ),

    "HeadingController": ModuleDoc(
        title="HeadingController — learned heading follower",
        summary=(
            "Takes a desired direction (say, the scent bearing) and actually turns "
            "the body toward it — but instead of a hand-tuned steering gain it "
            "learns how sharply <i>this</i> body rotates per unit of steering "
            "command and inverts that, so the same controller transfers across "
            "bodies and friction. It also learns when to thrust: charge when facing "
            "the target, brake or turn-in-place when it's off to the side."
        ),
        formulas=(
            "<code>β = atan2(cx, cy)/π ∈ [−1,1]</code> — heading error (gated on |compass| &gt; min_signal)<br>"
            "<code>k_body ← k_body + lr·(|ω|/|steer_prev| − k_body)</code> — learn body turn-response<br>"
            "<code>g = clamp(turn_fraction / k_body, g_min, g_max)</code>; &nbsp;<code>steer = clamp(g·β, ±max)</code><br>"
            "<code>thrust = max_thrust·clamp( (cos(πβ) − cos(align)) / (1 − cos(align)) )</code> — advance gate<br>"
            "<code>reward = max(0, v_fwd)·cos(β) − effort·|v_fwd|</code>; &nbsp;<code>UCB = c·√(ln(N+1)/(n_a+1))</code><br><br>"
            "<b>Terms.</b> β = normalized heading error (0 = dead-ahead); k_body = "
            "learned turn-response (rad/tick per steer); ω = yaw rate; P-control = "
            "proportional control; UCB = Upper Confidence Bound (exploration bonus); "
            "orthokinesis = slowing near the source; EMA = Exponential Moving Average."
        ),
    ),

    "PlaceGraphPlanner": ModuleDoc(
        title="PlaceGraphPlanner — cognitive map & route planner",
        summary=(
            "The original mental map. As the agent forages it crystallizes discrete "
            "“places,” learns the compass heading between adjacent places, and tags "
            "where it ate. It value-iterates a “which way to food” gradient over "
            "that graph (with curiosity and boredom mixed in) and steers along the "
            "learned edges toward a remembered cache — falling back to raw "
            "scent-following when it has no route, and letting vision take over for "
            "the final approach."
        ),
        formulas=(
            "<code>local = hunger·food[n] + tle_gain·TLE[n] (+coverage in patrol)</code><br>"
            "<code>V[n] = local·(1 − hab[n]) + γ·max<sub>m</sub> V[m]</code> — value iteration<br>"
            "<code>on hit: food[cur] += reward</code> (accumulates); &nbsp;<code>decay: food ×= 0.9995</code><br>"
            "<code>disconfirm: food[cur] ×= (1 − clamp(disc·hunger·hab))</code><br>"
            "<code>steered(n) = V[n] − escape_gain·hunger·stale·hab[n]</code> — confinement escape<br>"
            "<code>precision = 1 − H/ln(nf), &nbsp; H = −Σ p<sub>i</sub>·ln p<sub>i</sub>, &nbsp; p<sub>i</sub> = food<sub>i</sub>/Σfood</code><br>"
            "<code>novelty = clamp(frontier_TLE / tle_peak)</code>; &nbsp;<code>if |vis|&gt;floor: home to [vis_x, vis_y]</code><br><br>"
            "<b>Terms.</b> V = route value; hab = habituation (boredom); γ = "
            "discount; TLE = Time-Loop Error (novelty); H = Shannon entropy; nf = "
            "number of food caches. plan_value / plan_precision / plan_novelty feed "
            "the L2 EFE arbiter."
        ),
    ),

    "PlaceNav": ModuleDoc(
        title="PlaceNav — honest region navigator (the planner, reframed)",
        summary=(
            "The cleaned-up successor to the planner. It uses the same map but "
            "treats food memory honestly: a place gets a bounded food tag set to 1 "
            "when you actually eat there (never an ever-growing super-magnet), and "
            "that tag is disconfirmed if you arrive hungry and find nothing. It "
            "routes toward a remembered food region, marks edges that turn out to "
            "be walls as costly, and only advertises a food route to the arbiter "
            "when that route is real and executable."
        ),
        formulas=(
            "<code>local = hunger·food_tag[n] (+coverage if no tag anywhere)</code><br>"
            "<code>V[n] = local·(1 − hab[n]) + γ·max<sub>m</sub> (V[m] − block[n][m])</code> — wall-aware value iteration<br>"
            "<code>on eat: food_tag[cur] := 1</code> (SET, capped); &nbsp;<code>fade: ×= 0.999</code><br>"
            "<code>honest forget: hungry(&gt;0.3) departure without eating → food_tag ×= 0.1</code><br>"
            "<code>cede a stalled hop when route_stall &gt; stall_factor·max(hop_ema, 8), then block += 0.5</code><br>"
            "<code>plan_value = planning ? clamp(V[next]) : 0</code>; &nbsp;<code>plan_novelty = clamp(1 − hab[next])</code> when exploring<br><br>"
            "<b>Terms.</b> food_tag = bounded honest food memory (vs the planner's "
            "accumulating cache); block = learned per-edge wall cost; hab = "
            "habituation; γ = discount; hop_ema = EMA of successful hop durations; "
            "ceded = route ruled unreachable."
        ),
    ),

    "PlayLoop": ModuleDoc(
        title="PlayLoop — epistemic play (grow the map)",
        summary=(
            "Curiosity as a policy. Where the planner descends a value field toward "
            "known food, PlayLoop <i>ascends novelty</i> toward the least-modelled "
            "frontier — and when the mapped graph stops growing it runs-and-tumbles "
            "beyond it into unexplored ground. It is “planner minus exploit”: both "
            "are thin overlays on the same place-EPM, but this one is driven by how "
            "badly the world-model still fails (novelty), not by food."
        ),
        formulas=(
            "<code>V_play[n] = novelty[n]·(1 − hab[n]) + γ·max<sub>m</sub> V_play[m]</code> — novelty value iteration<br>"
            "<code>novelty[n] ← novelty[n] + α·(TLE_place − novelty[n])</code> — place-EPM surprise<br>"
            "<code>hab_cur ← hab_cur + rise·(1 − hab_cur); &nbsp; all hab ×= (1 − decay)</code><br>"
            "<code>climb ⟺ a strictly-more-novel neighbour exists AND not forced_wander</code><br>"
            "<code>forced_wander ⟺ ticks-since-map-grew ≥ wander_stall_ticks</code><br>"
            "<code>play_value = max(climb_v, wander_v)</code>, &nbsp;<code>climb_v = clamp(V_play[next]/ref)</code>, &nbsp;<code>wander_v = clamp(1 − hab_cur)</code><br>"
            "<code>frontier: steer outward from the habituation-weighted visited centroid, blended by clamp(frontier_bias·max_hab)</code><br><br>"
            "<b>Terms.</b> TLE = Time-Loop Error (model degradation = novelty); hab "
            "= habituation (boredom); γ = discount; frontier = highest-novelty "
            "(least-modelled) node. play_value feeds the L2 EFE arbiter as the "
            "epistemic (explore) term."
        ),
    ),

    "Klinotaxis": ModuleDoc(
        title="Klinotaxis — weaving gradient follower",
        summary=(
            "A gradient-climber that can't read the gradient's direction directly, "
            "so it does what a maggot does: weave side to side and correlate “is "
            "the smell rising?” against its own turning. When rising smell lines up "
            "with turning one way, that way is uphill — it steers the weave's "
            "centreline toward it. The dial also shows a known failure: if the "
            "commanded target lands behind the nose, the body can pin (turn without "
            "advancing)."
        ),
        formulas=(
            "<code>phase ← wrap(phase + 2π/period)</code>; &nbsp;<code>heading = base + weave_eff·sin(phase)</code><br>"
            "<code>g = cov / √(var_ddt·var_om)</code> — lock-in (Pearson r of scent-change ddt vs yaw ω)<br>"
            "<code>base_heading ← wrap(base_heading + mode·steer_gain·g·align)</code><br>"
            "<code>align = clamp(v_forward/|v|)</code>; &nbsp;<code>cap = clamp((s − s_min)/(s_peak − s_min))</code><br>"
            "<code>weave_eff = weave_amp·(1 − cap)</code>; &nbsp;<code>[vx,vy] = [sin δ, cos δ], δ = wrap(base + weave − heading)</code><br><br>"
            "<b>Terms.</b> ddt = scent change per tick; ω = yaw rate; g = lock-in "
            "correlation (−1..1, the recovered gradient sign+strength); cap = "
            "self-calibrated proximity; align = forward-motion gate; mode = +1 seek "
            "/ −1 flee; klinotaxis = weave-and-correlate gradient ascent."
        ),
    ),

    "RunTumbleNav": ModuleDoc(
        title="RunTumbleNav — E. coli run-and-tumble chemotaxis",
        summary=(
            "Bacterial foraging. It runs in a committed direction and, like "
            "E. coli, only re-orients (tumbles) when the smell stops climbing above "
            "a slowly-adapting memory of recent smell (methylation). Rising smell → "
            "keep going; flat or falling → randomly pick a new heading. An "
            "orthokinesis crank makes it tumble more often when it's already near "
            "food, and an optional directional belief biases new headings toward "
            "the way that has been paying off."
        ),
        formulas=(
            "<code>error = s − baseline; &nbsp; baseline ← baseline + α·(s − baseline); &nbsp; error_n = error/error_scale</code><br>"
            "<code>p_tumble = clamp(base·(1 + level_gain·cap) − gain·error_n, min, max)</code><br>"
            "<code>tumble if U(0,1) &lt; p_tumble</code> (or forced when stuck: |v_fwd| &lt; thresh for stuck_ticks)<br>"
            "<code>cap = clamp(s / eat_scent)</code> — eat-calibrated proximity<br>"
            "<code>KF6: outcome_n = clamp(run_delta/error_scale, ±4); &nbsp; g = EMA(outcome_n·unit(run_dir))</code><br>"
            "<code>R = |g|/EMA(|outcome_n|); &nbsp; μ = atan2(g)</code> — belief precision / mean heading<br>"
            "<code>new heading: centre = circ_lerp(heading → μ, R); &nbsp; u ~ U(±range)·(1 − ½R)</code><br><br>"
            "<b>Terms.</b> methylation baseline = adaptive smell memory (the "
            "prediction); cap = proximity (0 far → 1 at source); orthokinesis = "
            "tumble-rate rises with proximity; KF = Keyframe-feature ladder (opt-in "
            "mechanisms, not Kalman filter); R / μ = directional-belief precision / "
            "mean heading; EFE = the L2 arbiter it feeds."
        ),
    ),

    "RunTumbleNavV2": ModuleDoc(
        title="RunTumbleNavV2 — clean-room run-and-tumble (KF ladder)",
        summary=(
            "A rebuilt run-and-tumble with the doctrine “ladder” of mechanisms on "
            "by default and validated by a single ablation switch — and, "
            "deliberately, no orthokinesis crank. Its new trick is a learned noise "
            "floor: while sitting still it measures its own sensor jitter, so the "
            "tumble threshold comes from the body's own dynamics rather than a "
            "hand-set constant."
            "<br><br><b>Loop, or baseline?</b> Inside the full agent this is the "
            "<i>klino</i> loop — one of four Markov-blanket loops the EFE arbiter "
            "selects among. Run <i>alone</i> (the chemotaxis-baseline config: no "
            "arbiter, no map, no play, no vision, no cross-loop model), the very same "
            "controller is the report's <b>reactive external baseline</b> — the "
            "hand-designed <i>E. coli</i> yardstick the composition must beat (§6), "
            "not a component of the AI system. What makes it a baseline is the "
            "<i>wiring</i> (one reflex steering the body directly), not the module."
        ),
        formulas=(
            "<code>vel_scale = max(|v_fwd|, vel_scale·(1 − decay))</code>; &nbsp;<code>stationary if |v_fwd| &lt; 0.15·vel_scale</code><br>"
            "<code>when stationary: noise_floor ← + α·(|error| − noise_floor)</code><br>"
            "<code>eff_scale = max(error_scale, noise_floor); &nbsp; error_n = error/eff_scale</code><br>"
            "<code>p_tumble = clamp(base − gain·error_n, min, max)</code> — no orthokinesis term<br>"
            "<code>KF2 stuck: blocked if |v_fwd| &lt; stuck_frac·vel_scale for stuck_ticks</code><br>"
            "<code>KF6 directional belief identical to V1; ablation ∈ {None, Shuffle, Kinesis, WrongSign, ShuffleDir}</code><br><br>"
            "<b>Terms.</b> KF = Keyframe-feature ladder (KF4 = the new noise floor + "
            "speed scale); nfloor = learned stationary noise floor; vscale = learned "
            "forward-speed scale; eff_scale = max(error_scale, noise floor); taxis "
            "vs kinesis = directed vs undirected movement."
        ),
    ),

    "CylinderBuilder": ModuleDoc(
        title="CylinderBuilder — place-code panorama",
        summary=(
            "As the agent spins, this bins the first-person camera colour around "
            "the heading circle, storing the average colour seen while facing each "
            "direction. The finished “panorama” is a colour signature of where the "
            "agent is — view-invariant because it's indexed by absolute heading, "
            "not by whatever is momentarily ahead. That signature feeds a "
            "place-EPM, whose surprise becomes the explorer's novelty drive."
        ),
        formulas=(
            "<code>bin = floor( wrap(heading, 0..2π)/2π · n_bins )</code><br>"
            "<code>each tick: frame mean (R,G,B) over all pixels → add to current bin's sums, count++</code><br>"
            "<code>finalize: panorama[bin] = (Σ frame-means / count)/255</code> per channel; unfilled bins carry over<br>"
            "<code>output length = n_bins·3</code><br><br>"
            "<b>Terms.</b> FPV = First-Person View; panorama / place-code = "
            "heading-indexed colour signature; EPM = Episodic Predictive Module; "
            "view-invariant = keyed by absolute heading; the downstream place-EPM's "
            "TLE is the novelty the explorer chases."
        ),
    ),

    "EFEArbiter": ModuleDoc(
        title="EFEArbiter — active-inference policy selector (L2)",
        summary=(
            "The referee that decides which navigation loop drives the body each "
            "moment, by scoring each as an Expected Free Energy: a pragmatic term "
            "(how likely this loop is to reach food, weighted by hunger) plus an "
            "epistemic term (how much uncertainty it would resolve, weighted by "
            "not-hunger). Hungry → exploit the loop most likely to feed you; sated "
            "→ explore the one that would teach you most. The winner takes the whole "
            "motor bus (gain 1), losers get 0, with an adaptive margin so channels "
            "don't chatter. On the MicroDuck it runs in <i>precision</i> mode: each "
            "loop's score is the preference times how far the voter trusts that "
            "loop's own predictions, and the race is between play (wander), vision "
            "(on the duck, the seek loop) and the look (stop and look around)."
        ),
        formulas=(
            "<code>raw_klino = hunger·scent; &nbsp; raw_planner = plan_value</code><br>"
            "<code>g_prag_klino = hunger·cap_klino; &nbsp; g_prag_planner = hunger·clamp(plan_value)</code><br>"
            "<code>g_prag_vision = vision_w·hunger·vision_value</code><br>"
            "<code>gate = clamp(1 − max(g_prag_klino, g_prag_planner, g_prag_vision))</code> — reach-gated precision (R1)<br>"
            "<code>g_epist_klino = gate·z_spike_norm; &nbsp; g_epist_planner = gate·plan_novelty; &nbsp; g_epist_play = play_w·gate·play_value</code><br>"
            "<code>G<sub>x</sub> = g_prag<sub>x</sub> + g_epist<sub>x</sub></code> — total score per policy x<br>"
            "<code>keep incumbent unless v_challenger − v_incumbent &gt; margin; &nbsp; margin = k·std(gap)</code><br>"
            "<code>winner gain = 1.0, all others = 0.0</code><br>"
            "<b>precision mode</b>: <code>G<sub>x</sub> = preference · trust<sub>x</sub></code>, trust = the "
            "LateralVoter's weight for loop x (hunger for klino, planner and vision; play's preference is 1 − hunger); "
            "<code>G_look = look_w · (1 − max(hunger, mover in mind)) · look_need · trust_look</code><br><br>"
            "<b>Terms.</b> EFE = Expected Free Energy (here scored so higher value "
            "wins); L2 = second-level arbiter; g_prag / g_epist = pragmatic "
            "(exploit) / epistemic (explore) terms; reach = P(reach food | policy); "
            "z-spike = standardized scent surprise; WTA = winner-take-all; hunger = "
            "the preference precision that trades off exploit vs explore."
        ),
    ),

    "VisualBearing": ModuleDoc(
        title="VisualBearing — the visual food-bearing sense",
        summary=(
            "The eyes' version of the scent compass. It scans the first-person "
            "frame for food-coloured pixels (a green scaffold, or a learned food "
            "colour), finds their average screen column, and turns that into an "
            "arrow pointing toward the food — plus a green-fraction number for how "
            "much food fills the view (a looming / proximity cue). When no food is "
            "in view it reads zero: the “searching…” state."
        ),
        formulas=(
            "<code>food pixel: R &lt; r_max AND B &lt; b_max AND G &gt; g_min</code> &nbsp;(or <code>‖RGB − proto‖² &lt; dist²</code>)<br>"
            "<code>u = −1 + 2·(i+0.5)/width</code>; &nbsp;<code>u_c = (Σ u over food px)/green_count</code><br>"
            "<code>green_frac = green_count/(w·h)</code>; proceed only if <code>green_frac &gt; min_conf</code><br>"
            "<code>offset = u_c·tan(fov/2)</code><br>"
            "<code>[vx,vy] = [offset, 1]/√(offset²+1) = [sin θ, cos θ]</code>; &nbsp;<code>mag = √(vx²+vy²)</code><br>"
            "<code>lesioned window → output [0,0]</code><br><br>"
            "<b>Terms.</b> FOV = camera Field Of View; vx / vy = bearing (+right / "
            "+forward); u = normalized screen column ∈ [−1,1]; green_frac = fraction "
            "of the view that is food (graded confidence); RGB = red/green/blue; "
            "lesioned = vision knocked out (an ablation control)."
        ),
    ),

    "VisualHomingNav": ModuleDoc(
        title="VisualHomingNav — close on a SEEN source (loop #4)",
        summary=(
            "The sight-driven forager. It takes the visual food-bearing, checks the "
            "food isn't occluded and that its vision food-memory is trustworthy, "
            "and steers toward it — advertising a distance-independent “I can see "
            "food this way” value to the arbiter. Optionally it remembers the "
            "food's world-direction so it keeps homing for a moment while the food "
            "is briefly hidden (object permanence), though that is off by default."
        ),
        formulas=(
            "<code>have_food ⟺ green_frac &gt; min_conf</code> — occlusion gate<br>"
            "<code>cap_vision = clamp(green_frac / eat_green)</code> — eat-calibrated reach<br>"
            "<code>informativeness = clamp(node_count / node_ref)</code><br>"
            "<code>value = have_food ? informativeness : 0</code> — detection·direction, NOT distance<br>"
            "<code>persistence: world_bearing = wrap(atan2(vx,vy) + heading)</code><br>"
            "<code>while occluded: tgt_conf ×= (1 − decay); ego = wrap(world_bearing − heading); value = tgt_conf</code><br><br>"
            "<b>Terms.</b> EPM = Episodic Predictive Module (the vision-food "
            "memory); informativeness = food-structure trust; cap_vision = "
            "eat-calibrated reach (telemetry only); allocentric / egocentric = "
            "world-frame / body-frame. Its value feeds the arbiter's pragmatic "
            "vision term hunger·vision_weight·value."
        ),
    ),

    # ------------------------------------------------------- reflexes / detectors
    "CellReflex": ModuleDoc(
        title="CellReflex — bilateral swim + stuck-escape reflex",
        summary=(
            "The Cell's built-in swim. It pushes both flagella forward with a "
            "little noise (so it wanders), adds a scent-gated turn pulse to twist "
            "free when it's stuck, and fires “miss” and “wall-stuck” events. When "
            "smell is climbing it suppresses the aversive turning — don't flee the "
            "thing you're trying to reach."
        ),
        formulas=(
            "<code>EMA ← (1−α)·EMA + α·s</code> — short & long scent averages<br>"
            "<code>scent_factor = clamp((EMA_short − EMA_long)/EMA_long, 0, cap)</code><br>"
            "<code>deficit = clamp(1 − mean_speed/ref, 0, 1)</code><br>"
            "<code>t = tanh(|diff_sum|)·(1 − scent_factor); &nbsp; magnitude = |rand|·(1 − t) + t; &nbsp; pulse = clamp(dir·magnitude)</code><br>"
            "<code>steer = clamp(diff_max·gain·(1 − 2·scent_factor) + deficit·pulse, ±1)</code><br>"
            "<code>al = clamp(thrust + noise + steer_amp·steer); &nbsp; ar = clamp(thrust + noise − steer_amp·steer)</code><br><br>"
            "<b>Terms.</b> EMA = Exponential Moving Average; al / ar = accel left / "
            "right; deficit = fraction of reference speed missing; diff_max / "
            "diff_sum = whisker left−right; scent_factor = suppress aversion when "
            "smell is rising."
        ),
    ),

    "WhiskerSteerReflex": ModuleDoc(
        title="WhiskerSteerReflex — contact turn-away",
        summary=(
            "On a whisker touch it kicks a held turn away from the contact — a "
            "single-side push if one side is blocked, or a common-mode reverse "
            "“back out” if both sides are wedged — then falls silent for a "
            "refractory period so the brain has to learn the manoeuvre itself."
        ),
        formulas=(
            "<code>per side: sum = Σ(v·w) over whiskers with v &gt; threshold; activate if max(left,right) &gt; threshold</code><br>"
            "<code>single-side: al = clamp(gain·left_sum), ar = clamp(gain·right_sum)</code> → curve away<br>"
            "<code>wedge (both): al = min(−gain·left_sum, −reverse), ar = min(−gain·right_sum, −reverse)</code><br>"
            "<code>single-channel body: accel = clamp(al − ar)</code><br><br>"
            "<b>Terms.</b> al / ar = accel left / right; max_w = max contact; w = "
            "per-whisker position weight; refractory = enforced silence after a "
            "kick; wedge / head-on = both sides in contact. (A documented scent "
            "gate is cached but not applied to al/ar in the current code.)"
        ),
    ),

    "WhiskerAversionReflex": ModuleDoc(
        title="WhiskerAversionReflex — contact event detector",
        summary=(
            "A detection-only whisker sensor. It fires a “wall-stuck” event every "
            "tick a whisker is pressed hard, and a “miss” event when contact "
            "crosses a threshold (then stays quiet for a refractory window). A "
            "scent gate can soften the miss when smell is rising."
        ),
        formulas=(
            "<code>max_w = max<sub>i</sub> v<sub>i</sub></code><br>"
            "<code>wall_stuck: fire each tick max_w &gt; wall_thresh, intensity = max_w</code><br>"
            "<code>miss: if not refractory AND max_w &gt; thresh → intensity = max_w·(1 − gate), then refractory = refractory_ticks</code><br><br>"
            "<b>Terms.</b> max_w = maximum whisker contact; gate = scent-gate "
            "suppression ∈ [0,1]; refractory = quiet period after firing."
        ),
    ),

    "ScentGateReflex": ModuleDoc(
        title="ScentGateReflex — “smell is rising” gate",
        summary=(
            "Publishes a single “smell is climbing” signal used to suppress "
            "wall-aversion when the agent is closing on food. It tracks a fast and "
            "a slow average of the smell and outputs the clamped positive gap "
            "between them — zero unless smell is genuinely rising over its baseline."
        ),
        formulas=(
            "<code>EMA ← (1−α)·EMA + α·x</code> — short & long<br>"
            "<code>gate = clamp((short_ema − long_ema)/long_ema, 0, cap)</code>, and 0 unless <code>long_ema &gt; long_pos_min</code><br><br>"
            "<b>Terms.</b> EMA = Exponential Moving Average; ratio = fractional "
            "scent gradient (rise of short over long baseline); cap = maximum gate "
            "value; α = smoothing coefficient."
        ),
    ),

    "StuckEscapeReflex": ModuleDoc(
        title="StuckEscapeReflex — stuck detector + escape pulse",
        summary=(
            "Notices when the body is commanded to move but isn't (low actual speed "
            "versus intended), and after a sustained window fires a wall-stuck "
            "event and, optionally, a held rotation pulse to twist free. It can be "
            "gated on hunger so a resting agent doesn't thrash."
        ),
        formulas=(
            "<code>|intended| = √(Σ command²); &nbsp; |actual| = √(vx²+vz²)</code><br>"
            "<code>stuckness = clamp(1 − |actual|/|intended|, 0, 1)</code> — efference mode<br>"
            "<code>severity = mean(stuckness over window)</code><br>"
            "<code>hunger = clamp((sated − energy)/sated)</code><br>"
            "<code>fire if not refractory AND window full AND severity &gt; thresh AND hungry</code><br>"
            "<code>pulse: al = dir·rotation + noise, ar = −dir·rotation + noise</code> (dir = ±1 random)<br><br>"
            "<b>Terms.</b> efference (copy) = the internally commanded velocity; "
            "afferent = the actually-sensed velocity; ω = angular speed; severity = "
            "window-mean stuckness; refractory = quiet period after firing."
        ),
    ),

    "ForwardDriveReflex": ModuleDoc(
        title="ForwardDriveReflex — baseline forward pump",
        summary=(
            "The simplest possible drive: every tick, push both sides forward by a "
            "fixed thrust plus a little independent noise, giving a baseline swim "
            "that other reflexes and the brain can override. The independent "
            "left/right noise draws produce gentle turning drift."
        ),
        formulas=(
            "<code>noise ~ Uniform(−amp, +amp)</code><br>"
            "<code>al = thrust + noise_L; &nbsp; ar = thrust + noise_R</code> (independent draws)<br><br>"
            "<b>Terms.</b> thrust = symmetric forward accel command; amp = noise "
            "amplitude; al / ar = accel left / right."
        ),
    ),

    "DualEMADetector": ModuleDoc(
        title="DualEMADetector — trend-acceleration detector",
        summary=(
            "A general-purpose “something is ramping up” detector. It keeps a fast "
            "and a slow average of a scalar and fires an event when the fast one "
            "pulls far enough above the slow one — optionally only while the body "
            "is actually moving, with a refractory so it doesn't machine-gun."
        ),
        formulas=(
            "<code>EMA ← (1−α)·EMA + α·x</code> — short & long<br>"
            "<code>fire if initialized AND (optional long_ema&gt;0) AND not refractory AND motion ≥ floor AND short_ema &gt; long_ema·ratio_thresh</code><br>"
            "<code>intensity = short_ema</code><br><br>"
            "<b>Terms.</b> EMA = Exponential Moving Average; ratio_threshold = the "
            "multiplicative fire ratio (short must exceed long by this factor); "
            "motion floor = optional “must be moving” gate; refractory = quiet "
            "period."
        ),
    ),

    "AdaptiveThresholdTracker": ModuleDoc(
        title="AdaptiveThresholdTracker — self-calibrating threshold",
        summary=(
            "Instead of a hand-set alarm level, this watches a scalar's own running "
            "mean and spread and publishes a threshold that floats at “mean plus N "
            "standard deviations.” Detectors downstream compare against it, so the "
            "alarm level self-tunes to whatever the signal's normal range turns out "
            "to be."
        ),
        formulas=(
            "<code>mean ← (1−α)·mean + α·x</code><br>"
            "<code>var ← (1−α)·var + α·(x − mean_prev)²</code><br>"
            "<code>stddev = max(√max(0,var), min_stddev)</code><br>"
            "<code>threshold = mean + n_stddev·stddev</code><br>"
            "<code>warm = (samples_seen ≥ warmup_ticks)</code><br><br>"
            "<b>Terms.</b> EMA = Exponential Moving Average; var / stddev = variance "
            "/ standard deviation; n_stddev = standard deviations above the mean; "
            "warm = warmup-complete flag."
        ),
    ),

    "MotorFader": ModuleDoc(
        title="MotorFader — brain↔reflex blend + clash meter",
        summary=(
            "The mixer that actually blends the brain's motor command with the "
            "reflex command using the fader's α (α·brain + (1−α)·reflex). It can "
            "inject exploration noise scaled by how unsurprised / uncertain the "
            "policy is, and it measures “clash” — how much intent gets cancelled "
            "when brain and reflex pull opposite ways."
        ),
        formulas=(
            "<code>blended = α_eff·brain + (1 − α_eff)·reflex</code> &nbsp;(α_eff = 1 if idle-passthrough & reflex silent)<br>"
            "<code>noise_gain = amp·(1 − surprise)·(1 + entropy_gain·(1 − norm_entropy))</code>; &nbsp;<code>noise = noise_gain·N(0,1)</code><br>"
            "<code>norm_entropy = clamp(H/ln N)</code><br>"
            "<code>clash = max(0, |α·brain| + |(1−α)·reflex| − |α·brain + (1−α)·reflex|)</code><br><br>"
            "<b>Terms.</b> α = brain-vs-reflex blend (0 = reflex, 1 = brain); H = "
            "policy entropy; N = number of intents; N(0,1) = standard-normal noise; "
            "surprise = predictor surprise scalar; clash = intent erased when the "
            "two disagree in sign."
        ),
    ),

    "ActionGate": ModuleDoc(
        title="ActionGate — basal-ganglia priority arbiter",
        summary=(
            "The final gate on what motor command actually leaves the brain. It's a "
            "strict priority: an active exploration directive wins; otherwise the "
            "policy's (premotor's) command passes; if neither has produced yet, "
            "output zero. Think of the basal ganglia deciding which single action "
            "gets released."
        ),
        formulas=(
            "<code>if explore.active: accel = clamp(explore.accel), source = \"explore\"</code><br>"
            "<code>elif policy: accel = clamp(policy.weighted_accel), source = \"premotor\"</code><br>"
            "<code>else: accel = 0</code><br><br>"
            "<b>Terms.</b> explore = the ExplorationDirective pathway; premotor / "
            "policy = the PolicyToken pathway; weighted_accel = the policy's "
            "aggregated action command; clamp bounds the output to "
            "[accel_min, accel_max]."
        ),
    ),
}


# Shown for any module type without a bespoke entry (e.g. types that fall
# through to RawPayloadView). Keeps the panel present everywhere so the
# teaching surface is uniform.
_GENERIC = ModuleDoc(
    title="Live module snapshot",
    summary=(
        "This panel streams the module's raw internal state straight from the "
        "running brain, one update per tick. No bespoke visualisation or formula "
        "sheet has been written for this module type yet, so the fields below are "
        "shown as-is."
    ),
    formulas=(
        "<i>No formula sheet has been authored for this module type.</i><br>"
        "Each row is a scalar the module publishes in its diagnostic snapshot; "
        "consult the module's source in "
        "<code>cpp_core/src/ogma/modules/</code> for the exact update rules."
    ),
)


DOCS["GainEvolver"] = ModuleDoc(
    title="GainEvolver — the robot re-finding its own gains, for life",
    summary=(
        "The high-value gains of a walking brain (how hard a rear leg plants, how "
        "strongly the legs couple, how much the body defends its height) are normally "
        "found by hand and then frozen. This module lets the robot find them "
        "<i>itself</i>, continuously, from sensors it actually has. It holds an "
        "<b>incumbent</b> vector, mutates the whole vector at once into a "
        "<b>candidate</b>, runs each for a long window, and keeps the candidate only "
        "if the body did better — otherwise it reverts. Nothing here is a reward: it "
        "scores <i>error</i> (falls, wobble, distress, unloaded landings, stumbling "
        "flow), so a body that stands still scores badly rather than well.<br><br>"
        "Two things make it more than a hill-climb. It re-measures the incumbent "
        "<i>every</i> generation instead of trusting a remembered score — so a lucky "
        "thrash cannot become a permanent champion, and when the world changes the "
        "incumbent's score decays on its own. And its safety check is <b>separate</b> "
        "from its improvement check: a candidate that scores better overall but drops "
        "a leg or adds a fall is rejected outright, never averaged into a win."
    ),
    formulas=(
        "<code>J = w_falls·falls + w_tilt·var(upright) + w_dis·distress_duty "
        "+ w_unl·unloaded_contact + w_flow·(1 − flow_quality)</code> — lower is better<br>"
        "<code>flow_quality = clamp(flow_ema,0,v*)/v* / (1 + k·flow_vol_ema)</code> "
        "— magnitude × predictability<br>"
        "<code>candidate_k = clamp(incumbent_k + σ·scale_k·(max_k−min_k)·N(0,1), min_k, max_k)</code><br>"
        "<code>accept ⇔ G1 ∧ G2 ∧ (J_cand &lt; J_inc)</code><br>"
        "<code>G1: cand.falls ≤ inc.falls + tol</code> &nbsp; (viability, not criterion)<br>"
        "<code>G2: min_leg(loaded_l) ≥ min_leg(inc.loaded_l) − tol</code> &nbsp; "
        "(per-leg MINIMUM — a group mean hides a dead leg)<br>"
        "<code>σ ← clamp(σ · (accept_rate &gt; target ? up : down), σ_min, σ_max)</code> "
        "— 1/5th-rule anneal<br><br>"
        "<b>Reading the panel.</b> The rack is the live vector: dashed tick = the seed "
        "it started from, filled dot = incumbent, hollow ring = the candidate currently "
        "being tried. The trajectory normalizes every gain into its own range because "
        "the ranges differ by ~30×. The term bars show <i>weighted</i> contributions — "
        "a term pinned at zero is marked DEAD, which is a statement about that "
        "sensor, not about the criterion.<br><br>"
        "<b>Terms.</b> σ = mutation scale (0 ⇒ silent observer, byte-identical); "
        "window = ticks per evaluation, measured over its back half (the front half is "
        "settling); upright = the accelerometer's gravity component; unloaded contact = "
        "a touchdown that never earns foot load (a ghost touch)."
    ),
)


def doc_for(module_type: str) -> ModuleDoc:
    """Return the ModuleDoc for a C++ module type_name (never None)."""
    return DOCS.get(module_type, _GENERIC)


# MotorEPMv2 began as MotorEPM under the differ gate and grew the SELF-MODEL + STATE PRIOR path the duck's walker
# and head brains act through (2026-10-02: its own entry; the gait formulas still apply and are kept in full below).
DOCS["MotorEPMv2"] = ModuleDoc(
    title="MotorEPMv2 — a motor brain that learns its body, then acts to feel what it expects",
    summary=(
        "First the brain <b>identifies</b> its body: it babbles its motors and learns a small linear model of how each "
        "command changes each thing it senses (the <i>self-model</i>, the heatmap on the first tab). Then it "
        "<b>acts</b> through that model: <i>state priors</i> are values it expects to feel on chosen sense elements "
        "(the yellow ticks): the head level, the target straight ahead, the near field clear. The controller moves the "
        "motors in whatever direction the model says will bring those sensations toward what it expects. No trajectory "
        "is scripted: the motion is what reduces the gap between expected and felt. On the duck the walker brain does "
        "this with the walking policy's speed and turn commands; the head brain does it with the neck and head joints. "
        "The second tab is the original gait dashboard (built for the legged picrawler)."
    ),
    formulas=(
        "<b>Self-model.</b> <code>x̂_{t+1} = A·y_t + b</code> (state rows × motors; identified in the babble, refined "
        "online). <code>motor TLE = ‖x_{t+1} − x̂_{t+1}‖</code> — the model's own surprise.<br>"
        "<b>State prior.</b> For each prior index i with target <code>x*_i</code> and precision <code>w_i</code>: "
        "<code>e_i = x_i − x*_i</code>; the step descends <code>Σ w_i·e_i²</code> through the model's authority: "
        "<code>Δy ∝ −Σ_i w_i·e_i·A[i,:]</code> (plus the model-implied feedback rows).<br>"
        "<code>state_prior_err = EMA of mean |x_i − x*_i|</code>; gated targets (the pace gate, the dynamic range) "
        "scale x*_i by another state element.<br><br>"
        + DOCS["MotorEPM"].formulas
    ),
)


# ------------------------------------------------------------------ the duck (2026-10-02)
DOCS["CloudMap"] = ModuleDoc(
    title="CloudMap — the duck's 3-D sketch of what its distance sensor has seen",
    summary=(
        "The duck's time-of-flight sensor measures 64 distances at once. CloudMap drops each return into a "
        "4 cm cube (a <i>voxel</i>) and keeps them: a <b>stop's cloud</b> while the body stands still, a "
        "<b>walking cloud</b> carried along by the duck's own step counting between stops. It then groups the "
        "low voxels into clusters and asks of each one: does it stop rising below about 16 cm and stay narrow? "
        "Then it is a <b>small thing</b> — a ball, a block — something worth walking to. Anything that keeps "
        "rising is <b>structure</b>: a wall, a chair, a table. The nearest small thing is <i>attended</i>, and its "
        "bearing is what the seek loop walks toward. A cluster made of brand-new voxels, standing alone, is a "
        "<i>mover</i> candidate (the train).<br><br>"
        "With <b>free rays</b> on, every beam's empty stretch is recorded too, and a cluster only counts as small "
        "once a beam has passed <i>over</i> it. With the head pitched down, the bottom of a wall looks exactly like a "
        "ball until you have seen that it has no top."
    ),
    formulas=(
        "<b>Voxel.</b> <code>(ix, iy, iz) = ⌊p / 0.04 m⌋</code>, with hits and the mean height of its returns.<br>"
        "<b>Stack rule.</b> Break-band voxels (2–20 cm) form 8-connected column clusters; the cluster's "
        "<code>top</code> climbs its footprint's heights while each step is under "
        "<code>gap = max(gap_min, gap_k·range)</code>.<br>"
        "<code>small ⇔ top &lt; small_top ∧ ext_min ≤ ext ≤ small_ext</code><br>"
        "<code>small_needs_top: small ⇔ … ∧ seen_above ≥ top + voxel</code>, where <code>seen_above</code> is the "
        "highest free sample of any ray through the cluster's columns.<br>"
        "<b>Attended</b> = the nearest small cluster within reach (by body range).<br>"
        "<b>Mover</b> = a cluster whose voxels are young against the cloud's oldest "
        "(<code>age &lt; mover_age_k·oldest</code>), within <code>mover_range</code>, isolated from tall voxels.<br><br>"
        "<b>Reading the plan.</b> Forward is up. Orange voxels are 2–20 cm high, blue are furniture height. Rings: "
        "orange = small; red dashed = small by shape but its top never seen; grey = structure; yellow = attended; "
        "magenta star = mover. Teal (toggle) = where rays have passed and how high."
    ),
)

DOCS["BearingSeekLoop"] = ModuleDoc(
    title="Seek loop — walk to the thing, chase the thing that moves",
    summary=(
        "The seek loop holds one target. When the cloud attends a small thing, the loop pins its position on the "
        "duck's own map (step counting) and walks to it even after the thing has left the sensor's view. Its "
        "<b>need</b> competes with play in the arbiter for who steers. When a <b>mover</b> is confirmed — it was "
        "where the loop predicted it would be — the loop <b>chases</b> it at its predicted position instead. "
        "A target ends when the duck arrives, when it has been unseen too long, when the duck has walked half a "
        "metre without getting closer, at contact, or when the target turns out to stand against tall structure."
    ),
    formulas=(
        "<code>range = ‖target − body‖</code> (odometry frame); <code>bearing = R(−yaw)·(target − body) / range</code><br>"
        "<code>need = confidence</code>, which decays by <code>1/forget_ticks</code> per tick unseen and drops the "
        "target below <code>floor</code>.<br>"
        "<b>Chase.</b> A candidate's velocity is fitted over the last 0.8 s of sightings; a sighting within "
        "<code>chase_gate</code> of the prediction confirms it; the target is the predicted position "
        "<code>p + v·lead</code>.<br>"
        "<b>Progress forget.</b> After <code>progress_walk_m</code> walked with under <code>progress_m</code> gained, "
        "the target is forgotten.<br>"
        "<b>Memory.</b> A lost chase is held <code>chase_memory_ticks</code>; one sighting near where it should now be "
        "re-acquires it."
    ),
)

DOCS["SkillOutcomeLoop"] = ModuleDoc(
    title="Outcome loop — what does a kick, a peck, a push do to this kind of thing?",
    summary=(
        "When the duck arrives at a thing, this loop asks for an intent by name — kick, peck or push — choosing "
        "the one whose answer it knows <i>least</i> for this kind of thing. Then it watches: if the thing is seen "
        "again near where it was, how far it moved is the answer. If it is never seen again the answer is "
        "<i>unknown</i>, not zero. Once a kind has two answers for every intent it is <b>known</b>, its need falls to "
        "zero and the duck stops coming back to it — habituation, earned from its own experiments. A surprising "
        "answer is one far outside that cell's usual spread."
    ),
    formulas=(
        "<code>cell(kind, intent) = (n, mean, M2)</code> — Welford running mean and spread of the displacement<br>"
        "<code>ask = argmin over intents of (n, −sd, last-asked)</code><br>"
        "<code>known ⇔ n ≥ min_samples</code>; <code>need = share of this kind's intents not yet known</code><br>"
        "<code>surprise = |obs − predicted| / (sd + 0.02 m)</code>, predicted = the cell's mean<br>"
        "<b>Kind</b> = the winner of a small EPM over the thing's shape descriptor (at most 4 nodes)."
    ),
)

DOCS["LoopCompetence"] = ModuleDoc(
    title="Loop competence — does the world behave the way this loop says it will?",
    summary=(
        "Every loop makes a prediction about the world while it steers. The seek loop says <i>the range will "
        "close</i>; play says <i>novelty will rise</i>. This module watches one loop. Each time the loop has driven "
        "for a while, it checks once whether that prediction held, and keeps a running success rate (and the "
        "tally as a belief about it). A loop that keeps being right is trusted more by the voter and the arbiter. A loop that is "
        "not driving drifts back to <i>don't know</i> (0.5)."
    ),
    formulas=(
        "<code>check: sign·(objective_t − objective_{t−H}) &gt; 0</code>, once per window H in which the loop drove "
        "(arbiter gain &gt; 0.5)<br>"
        "<code>c ← c + α·(success − c)</code>; beside it the counts <code>a += success, b += failure</code> (a Beta belief)<br>"
        "Not driving: <code>c ← c + forget·(prior − c)</code>, and a, b relax toward 1 (the flat prior).<br>"
        "Published p: <code>c</code> (estimator <i>ema</i>), or <code>a/(a+b) + optimism·sd</code> (estimator <i>beta</i>).<br>"
        "Sent as <code>tle = expected_error = 1 − p</code>, so the voter's trust is <code>1/(1 − p + ε)</code>."
    ),
)

DOCS["MotionField"] = ModuleDoc(
    title="Motion field — something is now where the world was just empty",
    summary=(
        "The duck's always-on motion sense. It remembers the distance sensor's rays for a second and a half. When a new "
        "return lands where, a moment ago, a ray passed straight through and kept going, something has moved into "
        "that space: a wall cannot do that, because a ray that reached past it went through it. A few such points "
        "close together are a <b>blob</b>; a blob seen again in the next cast, near where it was, is a <b>track</b> "
        "with a velocity. A track is published only after it has lasted a few casts (and, if set, travelled), and "
        "edges the sensor has hit for a while are ignored as background. It sees only inside the sensor's 45° cone. "
        "It can also <b>vouch</b> for the 3-D sketch's own idea of a mover: a thing that only just came into view looks "
        "new to the sketch, but it puts no return where a ray just passed, so without this module's evidence near it "
        "the sighting is refused (the ★ stacks run this way, with the module's own tracks unpublished)."
    ),
    formulas=(
        "<code>evidence: return p with a remembered ray r, |p − r| &lt; near_m, r continuing ≥ beyond_m past p</code><br>"
        "<code>blob: ≥ min_points evidence points within cluster_m, one cast</code>; "
        "<code>track: blobs within gate_m cast to cast; published after persist_casts</code><br>"
        "Background (bg_m): a return near a remembered return 1–10 s old is the static world, not motion.<br>"
        "Vouch (vouch_m &gt; 0): the cloud's mover passes only with evidence within vouch_m of it in the last vouch_s, "
        "or as the continuation of a vouched mover (within gate_m, inside drop_s).<br>"
        "Output: <code>[bearing x, bearing y, proximity, salience, casts, cast tick, world vx, world vy]</code>."
    ),
)

DOCS["JointSensorimotorBridge"] = ModuleDoc(
    title="Sensorimotor bridge — exactly what a motor brain gets to feel",
    summary=(
        "A motor brain learns how its commands change what it senses. This bridge builds that sensation, tick by "
        "tick: for each motor, where it is, what it was last told, and how much it just moved. After those it "
        "appends the <b>sense slots</b>, the host's summary of the world for this brain. On the duck's walker that "
        "means the distance sensor's view in the body's frame, how much of the view is too close (contact), the "
        "direction and range of the target, and the head's attitude. If a signal is not in this vector, the motor "
        "brain cannot use it."
    ),
    formulas=(
        "<code>out = [pos_j, act_j, Δpos_j for each joint in the group] ⊕ sense[0 … load_slots−1]</code><br>"
        "<code>Δpos_j = pos_j(t) − pos_j(t−1)</code> (from clean positions; optional coloured noise on position only)."
    ),
)

DOCS["BeliefFilter"] = ModuleDoc(
    title="Belief filter — how sure the brain is of which situation it is in",
    summary=(
        "An EPM names the situation each tick by picking one node. This module keeps a <i>probability</i> for every node "
        "instead. Each tick it first <b>predicts</b>: from the transitions it has counted, where is the body likely to be "
        "next? Then it <b>corrects</b>: each node has learned what the observation looks like when that node is the "
        "situation, and nodes that explain the new observation well gain probability. The result is a belief that is "
        "sharp when the world is familiar and spreads out when it is not. The NIS number checks the filter against "
        "itself: it reads 1 when the doubt it states matches the errors it makes, below 1 when it states too much doubt."
    ),
    formulas=(
        "<code>predict: b⁻ = b · T</code>, &nbsp; <code>T_ij = (C_ij + α) / Σ_j (C_ij + α)</code> (counted transitions)<br>"
        "<code>correct: b_i ∝ b⁻_i · N(obs; μ_i, σ²_i)</code> (each node's head: mean and variance of the observations seen "
        "while it won)<br>"
        "<code>estimate = Σ_i b_i μ_i</code>; &nbsp; <code>NIS = (obs − predicted)² / predicted variance</code>, averaged "
        "over dimensions<br><br>"
        "<b>Glossary</b> — b: the belief; C: transition counts; head: a node's Gaussian over the observation; "
        "MAP: the most probable node; the belief view needs <code>diag_detail: true</code> on the module."
    ),
)

DOCS["PendulumCartBrain"] = ModuleDoc(
    title="Pendulum-cart brain — two learned rules and a look ahead",
    summary=(
        "The brain reads only the cart's step count and the pole's encoder. From a stretch of random motion it learns "
        "two rules: how the pole's reading will change given what the cart does, and how the cart answers a command. "
        "Each rule is held as a <i>belief</i>: a best value and a spread for every weight, and the spreads close as "
        "readings arrive. To act, it tries a few hundred candidate command sequences in its head, rolls each through "
        "its own rules for half a second, and scores them against what it expects to sense: the pole up and still, the "
        "cart away from the ends of the rail. It sends the first command of the best one and repeats next tick. "
        "Nothing rewards it and it is never told the pole's length, gravity or friction. "
        "This module is a window onto the brain the scene's run steps; it is not a copy."
    ),
    formulas=(
        "<code>next change ≈ w · [1, change, a⁺, sin, cos, a⁺·sin, a⁺·cos, own prior, a⁻, a⁻·sin, a⁻·cos]</code> "
        "(a⁺ / a⁻: the cart's acceleration over the tick ahead / behind)<br>"
        "<code>recursive least squares: w ← w + P x e / (1 + xᵀP x)</code>, &nbsp; <code>P ← P − P x xᵀ P / (1 + xᵀP x)</code>; "
        "a weight's spread is <code>√(P_ii · var(e))</code><br>"
        "<code>error = (1 − cos θ)/m₁ + rate²/m₂ + (x/travel)⁴/m₃</code>, each m its term's mean over the babble<br>"
        "<code>plan = argmin over candidates of Σ error along the rolled sequence</code><br><br>"
        "<b>Glossary</b> — babble: the stretch of random motion it learns from; spread (of a term): that term's "
        "running mean, frozen when the babble ends; horizon: how far ahead each candidate is rolled."
    ),
)

DOCS["PendulumCartSense"] = ModuleDoc(
    title="Pendulum-cart sensing — raw counts to the pole's reading",
    summary=(
        "Turns the rig's raw counts into what the rest of the graph reads. The encoder counts from where the pole hung "
        "at power-on; upright is half a turn from there. The pole's angle is published as its sine and cosine, a form "
        "we chose because the pole's physics is simple in it."
    ),
    formulas=(
        "<code>θ = π + 2π · encoder / counts_per_turn</code>; &nbsp; <code>out = (sin θ, cos θ)</code>"
    ),
)

DOCS["PendulumCartMeta"] = ModuleDoc(
    title="Pendulum cart, stage P7 — what the second EPM is shown",
    summary=(
        "An instrument. The first level already publishes facts about its own knowing: where the pole EPM puts the "
        "pole, how surprised that EPM is, how fast the brain thinks the pole is moving, how wrong the brain's pole rule "
        "was a tick ago, and whether the belief over the pole EPM's nodes is sharp. This module puts those in one "
        "vector a tick, for a second EPM to earn its nodes over. The scalars are small and spiky beside the angle, so "
        "each is measured in units of its own usual spread. It reads the brain and changes nothing in it."
    ),
    formulas=(
        "<code>out = [sin, cos, z(rate), z(log(1 + |e| / sd_e)), z(log(1 + TLE / expected TLE)), z(belief surprise), z(belief entropy)]</code><br>"
        "<code>z(x) = weight · clip((x − running mean) / running spread, ±4)</code>, the mean and spread taken before this reading<br><br>"
        "<b>Glossary</b> — e: the pole rule's one-tick prediction error; sd_e: its usual size; TLE: the pole EPM's error "
        "this tick; a spike: the rule's surprise at its clip, which is how a knock from outside shows."
    ),
)

DOCS["PendulumCartReachByNode"] = ModuleDoc(
    title="Pendulum cart, stage P7 — the look-ahead each situation would give",
    summary=(
        "An instrument. Every tick the brain checks a forecast it made 64 ticks ago against what the encoder then read. "
        "This module files each of those checks under the node of the second EPM the brain was in when the forecast "
        "began, so every node keeps its own curve of forecast error against distance ahead. From a curve it reads a "
        "look-ahead: the distance at which the error reaches a set level. It keeps two versions, from every window and "
        "from the windows in which the pole rule was never sharply surprised (a knock from outside is such a surprise). "
        "Nothing reads these numbers yet: the brain's look-ahead is the green line."
    ),
    formulas=(
        "<code>rms_node(k) = √(mean over the node's windows of (forecast k ticks ahead − reading)²)</code><br>"
        "<code>look-ahead_node = first k with rms_node(k) ≥ level</code><br><br>"
        "<b>Glossary</b> — window: one 64-tick forecast and its check; spike-free: no tick in the window had the rule's "
        "surprise at its clip; pooled: every node's windows together."
    ),
)

DOCS["PendulumCartEpisode"] = ModuleDoc(
    title="Pendulum cart, stage M0 — what one setting cost and held, an episode at a time",
    summary=(
        "An instrument, and the sensor of a second, slower loop that is not built yet. While the brain has the cart "
        "this module cuts its life into <b>episodes</b>: stretches at one setting, each about twenty times the pole's "
        "own time constant (5 to 6 seconds on the 0.30 m pole). For every episode it reports the setting in force, "
        "what the brain spent (its mean squared command), and how much of the time the pole was up. It also times "
        "every <b>knock</b>: when the pole rule is sharply surprised while the pole is held, it counts the time until "
        "the pole is next up for a full second. Everything it reads is the brain's own: its command, its angle, its "
        "rule's surprise. Nothing reads these numbers yet."
    ),
    formulas=(
        "<code>episode length = 20 · (ticks a small lean takes to grow e-fold, by the pole rule's own weights)</code><br>"
        "<code>effort = mean(command²)</code> &nbsp; <code>up = share of ticks with |angle| &lt; 10°</code><br>"
        "<code>time down = (start of the next full second within 10°) − (the tick of the spike)</code>, 0 if the pole never left<br><br>"
        "<b>Glossary</b> — setting: the multiplier on the scale of the error's rate term (1 = the brain's own scale); "
        "spike: the rule's surprise at its clip; held: within 10° for the last full second."
    ),
)

DOCS["ActionGenerator"] = ModuleDoc(
    title="Action generator — what each setting of one handle does",
    summary=(
        "A model for a slower loop that sits above another. It watches one <b>setting</b> (a single number some other "
        "module can be given) and a few <b>outcomes</b> that arrive one sample at a time, and it learns a smooth curve "
        "of each outcome against the setting. On the pendulum cart the setting is the scale of the brain's rate term, "
        "and the outcomes are how much of an episode the pole was up and what the brain spent. Every forecast is "
        "graded <b>before</b> the sample is learned, against two cheap guesses: the usual value so far, and the last "
        "value. A model that does not beat the usual value has not yet learned anything about the setting. The blue "
        "band is how unsure the curve is; it is wide where few settings have been tried."
    ),
    formulas=(
        "<code>x = ln(setting)</code> (or the setting itself) &nbsp; <code>f = [1, x, x²]</code><br>"
        "<code>outcome_j ≈ w_j · f</code>, each <code>w_j</code> fitted by recursive least squares with forgetting; "
        "the outcomes share one covariance <code>P</code><br>"
        "<code>var of the mean at x = s²_j · fᵀ P f</code> &nbsp; <code>s²_j</code> = running mean of the squared, "
        "scaled residual<br>"
        "<code>curve turns at x = −w₁ / (2 w₂)</code><br><br>"
        "<b>Glossary</b> — sample: one token of outcomes and the setting they came from; forgetting: each new sample "
        "counts a little more than the last, so the model follows a lower level that is still changing; NIS: squared "
        "error over the model's own predicted variance, 1 when its spread is right."
    ),
)

DOCS["PosteriorSelector"] = ModuleDoc(
    title="Posterior selector — draw one hypothesis, step toward its best setting",
    summary=(
        "The acting half of the slower loop. After every sample it takes the generator's model and draws <b>one "
        "hypothesis</b> from it: one plausible version of the curves, more varied where the model is unsure. Under "
        "that hypothesis it finds the settings that still <b>hold</b> the first outcome (the pole is up), and among "
        "those the one with the least of the second (effort). It then moves the setting a step toward it. Because a "
        "fresh hypothesis is drawn each time, an unsure model makes it try different settings, and a sure one makes "
        "it settle. The step is as wide as the first outcome's own shortfall: wide while the pole is not being held, "
        "narrow once it is. Switched off, it writes nothing and only reports what it would have chosen. Measured on "
        "the cart: it recovers from a setting that cannot hold in most lives, and it lowers effort from a wasteful "
        "setting slowly."
    ),
    formulas=(
        "<code>w̃_j = w_j + draw · √s²_j · L z</code>, <code>L Lᵀ = P</code>, <code>z ~ N(0, I)</code><br>"
        "<code>holds(x): hold̃(x) ≥ max hold̃ − tolerance · sd(x)</code><br>"
        "<code>best = argmin over the settings that hold of effort̃(x)</code><br>"
        "<code>largest step = max(min step, max step · clip(|target − last hold| / span, 0, 1))</code><br>"
        "<code>setting ← setting · 2^clip(log₂(best / setting), ± largest step)</code>, held inside the search<br><br>"
        "<b>Glossary</b> — hypothesis: one draw of the curves' weights from the model's posterior; mean model: the "
        "curves with no draw; octave: a factor of two in the setting; the control: the sign of the second outcome "
        "reversed, so the selector climbs it."
    ),
)

# ------------------------------------------------------------------ the duck's look and chase loops (2026-10-12)
DOCS["LookLoop"] = ModuleDoc(
    title="Look loop — will stopping here to look around pay off?",
    summary=(
        "Standing still to look costs time, so the duck should stop where looking tends to pay. This loop learns where "
        "that is. It splits the situation into a few <b>contexts</b> (how familiar this place is, how much the duck "
        "wants to go somewhere, how much it wants to try a skill), and for each one it keeps a belief: how often a stop "
        "here <b>paid</b>, meaning something worth walking to appeared, or a skill was asked for, while the duck stood. "
        "That belief is the loop's <b>need</b>, and the arbiter weighs it against the other loops. During a stop that "
        "has not paid yet, the need falls as the time a payoff usually takes runs out. In the older <i>surprise</i> "
        "mode a stop instead pays in new things seen."
    ),
    formulas=(
        "<b>yield mode</b> (the ★ stacks): per context c, a Beta belief <code>P(pays) ~ Beta(a_c, b_c)</code>; "
        "a paid stop adds 1 to a_c, an unpaid one to b_c.<br>"
        "Need before a stop: <code>a/(a+b) + optimism·sd</code>. "
        "During one, unpaid at time τ: <code>P·S(τ) / (1 − P + P·S(τ))</code>, S = the learned share of payoffs later "
        "than τ; 0 once it has paid.<br>"
        "<b>surprise mode</b>: a stop delivers <code>∫ new_fraction dt</code> (the share of voxels touched in the last "
        "second never seen before); need = <code>(mean_c + optimism·sd_c/√n_c) / running peak</code>.<br>"
        "The arbiter's score: <code>G_look = weight · (1 − max(seek need, mover in mind)) · need · trust_look</code>."
    ),
)

DOCS["StalkLoop"] = ModuleDoc(
    title="Stalk loop — wait where the mover passes",
    summary=(
        "The duck is slower than the toy train, and a chase that loses it rarely finds it again by following. A hunter "
        "with a slow body waits where the prey passes. This loop remembers where moving things were seen, grouped into "
        "<b>passing places</b>, and how often the mover comes back through each one. After a lost chase, with nothing "
        "else to do, it walks the duck to the best place and waits there for about as long as that place's own return "
        "time. A wait that sees the mover makes that place more promising; a wait that does not makes it less so, and "
        "enough failed waits make the duck lose interest without any timer."
    ),
    formulas=(
        "Sightings further apart than pass_gap_ticks start a new <b>pass</b>; a place with ≥ min_passes passes is a "
        "passing place.<br>"
        "Return time: the median interval between its passes (the last 16).<br>"
        "<code>P(a wait sees the mover) ~ Beta(a, b)</code>: a += 1 when a chase starts during the wait, b += 1 when the "
        "wait outlasts the place's return time.<br>"
        "Output to the seek loop: <code>[have, x, y, need = a/(a+b), waiting]</code>; the wait begins within arrive_m."
    ),
)

DOCS["ThingBelief"] = ModuleDoc(
    title="Thing belief — is the thing I'm walking to still there?",
    summary=(
        "When the duck sees something to walk to, it remembers a <i>place</i>. But things move: the train stops and "
        "starts, and balls roll off after the duck's own kicks. This module keeps a belief about the <i>thing</i> "
        "instead. Every moment the duck's 3-D sketch either sees a small thing at the target (evidence it is there) "
        "or sees its distance rays pass clean through the spot where the thing should be (evidence it has gone). "
        "A thing being chased counts as present. In the ★ stacks nothing acts on this belief yet; it is recorded so "
        "it can be measured first."
    ),
    formulas=(
        "Since the target was set: <code>presence = (1 + confirming) / (2 + confirming + refuting)</code> "
        "(a Laplace estimate over ticks).<br>"
        "Confirming tick: a small thing in the cloud at the target. Refuting tick: free-ray samples through the "
        "target's footprint below the confirmed thing's top.<br>"
        "Output: <code>[presence, confirming, refuting, ticks since set, have a target]</code>."
    ),
)
