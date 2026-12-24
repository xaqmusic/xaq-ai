// =============================================================================
// pendulum_cart2_d1.cpp — the two-link rig, stage D1: a truth reading of prediction (plan §12.2)
// =============================================================================
//
// What do the two encoders and the command pin down about the next readings?  No brain and no EPM: linear rules learned
// by recursive least squares on what the brain may read, graded on other seeds against floors that are given the true
// model.  This is §11.5's question asked of two links.
//
//   pendulum_cart2_d1 [--train falls|tumble|hold] [--test falls|tumble|hold] [--seeds 20] [--seconds 600]
//                     [--disturbance 0.3] [--start_deg 2] [--header]
//
// Regimes (where the data comes from)
//   falls    placed within start_deg of upright, random commands until a link passes 60 degrees, then placed again
//   tumble   from the hang, random commands without a break (both links go round)
//   hold     the reference regulator on the true state plus a random dither of +/- 3 m/s^2; placed again after a fall.
//            An instrument: no brain has this data until it can hold.
//
// Readers (each predicts the next change of both links' angles; rolled forward on its own output for k ticks under the
// commands that were in fact produced)
//   persistence   the angles stay
//   constant rate the last change repeats
//   separate      the single rig's rule, one per link, each blind to the other link
//   coupled       one rule over both links' (sin, cos), both last changes, the two commands and their products
//   coupled_d     the same plus the angle between the links: its (sin, cos), the changes times its cos, and the squared
//                 changes times its sin
//   coupled_d+p   the same plus the rule's own last error on each link (the "own prior" of §11.5)
//   raw           (plan §13.7, E8) one rule over the readings as they come, nothing chosen by hand: the two encoders'
//                 angles, their last changes, the two commands.  No sine, no cosine, no products.
//   raw+p         the same plus the rule's own last error on each link
//   raw+p, by situation   a real EPM over the four readings (each over its own spread, taken from the first teaching
//                 seed) and one raw+p rule per situation; a state whose nearest situation has under 30 readings uses
//                 the one rule.  [--mie 0.3] is the EPM's min_insertion_error.
//   model, read   the true model started from the encoders' angles and differenced rates
//   model, true   the true model started from the true state: the floor that only the disturbance leaves
//
// Half the seeds teach, the other half grade.  Errors are RMS degrees against the TRUE angles.

#include "ogma/body/PendulumCart2.hpp"
#include "ogma/body/PendulumCartReference.hpp"
#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/EPM.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace ogma::body;

namespace {

struct Tick {
    double q1, q2;                 // angles as read: pivot encoder, and pivot + joint encoder (absolute, unwrapped, from upright)
    double t1, t2, w1, w2, x, v;   // truth at the reading
    double u, a;                   // over the tick that FOLLOWS this reading: the command asked, the acceleration produced
    bool   first;                  // first reading of an episode
};

const int HORIZON[3] = {1, 5, 12};
const double FALLEN = 60.0 * M_PI / 180.0;

std::vector<Tick> make_trace(std::string const& regime, uint64_t seed, double seconds, double disturbance, double start_deg) {
    PendulumCart2Params p; p.disturbance = disturbance;
    PendulumCart2 rig(p); rig.seed_disturbance(500 + seed);
    const PendulumCart2Reference ref(p);
    PendulumCartRandom pol(seed, p.accel_max);
    PendulumCartRng rng(9000 + seed);
    const double per = 2.0 * M_PI / p.encoder_counts, a0 = start_deg * M_PI / 180.0;
    const int ticks = static_cast<int>(seconds / p.tick_dt);
    std::vector<Tick> out; out.reserve(ticks);
    bool first = true; int age = 0;
    auto place = [&]() {
        rig.reset((2.0 * rng.uniform() - 1.0) * a0, (2.0 * rng.uniform() - 1.0) * a0);
        first = true; age = 0;
    };
    if (regime != "tumble") place();
    for (int t = 0; t < ticks; ++t) {
        const auto s = rig.truth(); const auto o = rig.observe();
        Tick k;
        k.q1 = M_PI + o.encoder1 * per; k.q2 = k.q1 + o.encoder2 * per;
        k.t1 = s.theta1; k.t2 = s.theta2; k.w1 = s.omega1; k.w2 = s.omega2; k.x = s.x; k.v = s.v;
        k.first = first; first = false;
        double u = pol.next();
        if (regime == "hold") u = ref.command(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v) + 6.0 * (rng.uniform() - 0.5);
        k.u = std::clamp(u, -p.accel_max, p.accel_max);
        rig.step(k.u);
        k.a = rig.truth().accel;
        out.push_back(k);
        ++age;
        if (regime != "tumble") {
            const bool down = std::abs(rig.truth().theta1) > FALLEN || std::abs(rig.truth().theta2) > FALLEN;
            if (down || (regime == "falls" && age >= 100)) place();
        }
    }
    return out;
}

// ---------------------------------------------------------------------------------------------------------------------
// A linear rule with two outputs, learned by recursive least squares.
struct Rls {
    int n = 0; std::vector<double> P, w[2];
    explicit Rls(int n_) : n(n_), P(n_ * n_, 0.0) { for (int i = 0; i < n; ++i) P[i * n + i] = 1e4; w[0].assign(n, 0.0); w[1].assign(n, 0.0); }
    double predict(int o, const double* f) const { double y = 0; for (int i = 0; i < n; ++i) y += w[o][i] * f[i]; return y; }
    void learn(const double* f, double y0, double y1) {
        std::vector<double> Pf(n, 0.0); double fPf = 1.0;
        for (int i = 0; i < n; ++i) { for (int j = 0; j < n; ++j) Pf[i] += P[i * n + j] * f[j]; }
        for (int i = 0; i < n; ++i) fPf += f[i] * Pf[i];
        const double e0 = y0 - predict(0, f), e1 = y1 - predict(1, f);
        for (int i = 0; i < n; ++i) { const double g = Pf[i] / fPf; w[0][i] += g * e0; w[1][i] += g * e1; }
        for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) P[i * n + j] -= Pf[i] * Pf[j] / fPf;
    }
};

enum Kind { SEPARATE, COUPLED, COUPLED_D, COUPLED_DP, RAW, RAW_P, RAW_NODES };
const char* kind_name(Kind k) { return k == SEPARATE ? "separate" : k == COUPLED ? "coupled" : k == COUPLED_D ? "coupled_d" : k == COUPLED_DP ? "coupled_d+p" : k == RAW ? "raw" : k == RAW_P ? "raw+p" : "raw+p, by situation"; }

// Features.  d1, d2: the last change of each angle; a: the acceleration over the coming tick; ap: over the one just ended;
// e1, e2: the rule's own error on the change it has just measured.  `link` selects the link for the separate rule.
int features(Kind k, int link, double q1, double q2, double d1, double d2, double a, double ap, double e1, double e2, double* f) {
    int n = 0;
    if (k >= RAW) {            // the readings as they come: pivot encoder, joint encoder, their last changes, the commands
        f[n++] = 1.0; f[n++] = std::remainder(q1, 2.0 * M_PI); f[n++] = std::remainder(q2 - q1, 2.0 * M_PI); f[n++] = d1; f[n++] = d2 - d1; f[n++] = a; f[n++] = ap;
        if (k != RAW) { f[n++] = e1; f[n++] = e2; }
        return n;
    }
    auto one = [&](double q, double d) {
        const double s = std::sin(q), c = std::cos(q);
        f[n++] = s; f[n++] = c; f[n++] = d; f[n++] = a * s; f[n++] = a * c; f[n++] = ap * s; f[n++] = ap * c;
    };
    f[n++] = 1.0; f[n++] = a; f[n++] = ap;
    if (k == SEPARATE) { if (link == 0) one(q1, d1); else one(q2, d2); return n; }
    one(q1, d1); one(q2, d2);
    if (k == COUPLED) return n;
    const double dd = q1 - q2, s = std::sin(dd), c = std::cos(dd);
    f[n++] = s; f[n++] = c; f[n++] = d1 * c; f[n++] = d2 * c; f[n++] = d1 * d1 * s * 100.0; f[n++] = d2 * d2 * s * 100.0;
    if (k == COUPLED_DP) { f[n++] = e1; f[n++] = e2; }
    return n;
}

// A real EPM over the four readings, and the rule of each situation it earns.
struct Situations {
    static constexpr int Z = 4;
    ogma::InProcessBus bus; ogma::EPM epm; uint64_t tick = 0; double scale[Z] = {1, 1, 1, 1};
    struct Node { float proto[Z] = {}; std::unique_ptr<Rls> rule; double n = 0; };
    std::map<int, Node> nodes; int node_count = 0, baked = 0;
    explicit Situations(double mie) {
        epm.set_id("epm_d1_situation");
        epm.on_setup(&bus, ogma::ParamMap{
            {"modality_group", std::string("pcart2")}, {"modality_name", std::string("d1")},
            {"encoder_kind", std::string("identity")}, {"input_topic", std::string("obs.pcart2.d1")},
            {"projection_dim", int64_t{Z}}, {"subtract_descending_prediction", false},
            {"baking_threshold", int64_t{50}}, {"min_insertion_error", mie},
            {"health_death_spares_baked", true},
        });
    }
    static void z_of(const double* f, double* z) { for (int i = 0; i < Z; ++i) z[i] = f[i + 1]; }
    int observe(const double* f) {
        double z[Z]; z_of(f, z);
        Eigen::VectorXf v(Z); for (int i = 0; i < Z; ++i) v(i) = static_cast<float>(z[i] * scale[i]);
        ++tick; bus.begin_tick(tick);
        auto c = std::make_shared<ogma::ConsensusToken>(); c->tick_id = tick; c->producer_id = "pcart2"; c->fused_embedding = v;
        bus.publish("obs.pcart2.d1", c); epm.tick(tick); bus.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus.last_value("reality.pcart2.d1"));
        if (!tok) return -1;
        for (int id : tok->pruned_ids) nodes.erase(id);
        node_count = tok->node_count; baked = tok->baked_count;
        if (tok->winner_id >= 0 && tok->winner_prototype.size() == Z) { Node& n = nodes[tok->winner_id]; for (int i = 0; i < Z; ++i) n.proto[i] = tok->winner_prototype(i); }
        return tok->winner_id;
    }
    const Node* nearest(const double* f) const {
        double z[Z]; z_of(f, z); const Node* b = nullptr; double bd = 1e300;
        for (auto const& kv : nodes) { if (kv.second.n < 30.0) continue; double d = 0; for (int i = 0; i < Z; ++i) { const double e = z[i] * scale[i] - kv.second.proto[i]; d += e * e; } if (d < bd) { bd = d; b = &kv.second; } }
        return b;
    }
};

struct Reader {
    std::shared_ptr<Situations> sit;             // RAW_NODES only
    Kind kind; Rls a, b;                         // separate: a is link 1's rule, b link 2's; otherwise only a is used
    explicit Reader(Kind k) : kind(k), a(count(k)), b(count(k)) {}
    static int count(Kind k) { double f[40]; return features(k, 0, 0, 0, 0, 0, 0, 0, 0, 0, f); }
    void predict(double q1, double q2, double d1, double d2, double ac, double ap, double e1, double e2, double& n1, double& n2) const {
        double f[40];
        if (kind == RAW_NODES) {
            features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f);
            const Situations::Node* n = sit->nearest(f); const Rls& r = n ? *n->rule : a;
            n1 = r.predict(0, f); n2 = r.predict(1, f); return;
        }
        if (kind == SEPARATE) {
            features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f); n1 = a.predict(0, f);
            features(kind, 1, q1, q2, d1, d2, ac, ap, e1, e2, f); n2 = b.predict(0, f);
        } else { features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f); n1 = a.predict(0, f); n2 = a.predict(1, f); }
    }
    void learn(double q1, double q2, double d1, double d2, double ac, double ap, double e1, double e2, double y1, double y2) {
        double f[40];
        if (kind == RAW_NODES) {
            features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f); a.learn(f, y1, y2);
            const int w = sit->observe(f);
            if (w >= 0) { auto& n = sit->nodes[w]; if (!n.rule) n.rule = std::make_unique<Rls>(count(kind)); n.rule->learn(f, y1, y2); n.n += 1; }
            return;
        }
        if (kind == SEPARATE) {
            features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f); a.learn(f, y1, 0.0);
            features(kind, 1, q1, q2, d1, d2, ac, ap, e1, e2, f); b.learn(f, y2, 0.0);
        } else { features(kind, 0, q1, q2, d1, d2, ac, ap, e1, e2, f); a.learn(f, y1, y2); }
    }
};

struct Err { double s1[3] = {}, s2[3] = {}, n[3] = {};
    void add(int h, double e1, double e2) { s1[h] += e1 * e1; s2[h] += e2 * e2; n[h] += 1; }
    double rms(int link, int h) const { return n[h] > 0 ? std::sqrt((link == 0 ? s1[h] : s2[h]) / n[h]) * 180.0 / M_PI : 0.0; } };

// Largest k such that readings i .. i+k are one episode.
int run_ahead(std::vector<Tick> const& tr, size_t i, int want) {
    int k = 0;
    while (k < want && i + k + 1 < tr.size() && !tr[i + k + 1].first) ++k;
    return k;
}

}  // namespace

int main(int argc, char** argv) {
    std::string train = "falls", test = "falls"; int seeds = 20; double seconds = 600.0, disturbance = 0.3, start_deg = 2.0, mie = 0.3;
    bool header = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--header") header = true;
        else if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); return 2; }
        else if (a == "--train") train = argv[++i];
        else if (a == "--test") test = argv[++i];
        else if (a == "--seeds") seeds = std::atoi(argv[++i]);
        else if (a == "--seconds") seconds = std::atof(argv[++i]);
        else if (a == "--disturbance") disturbance = std::atof(argv[++i]);
        else if (a == "--start_deg") start_deg = std::atof(argv[++i]);
        else if (a == "--mie") mie = std::atof(argv[++i]);
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    const int half = seeds / 2;

    // Teach on the first half of the seeds.
    std::vector<Reader> readers; for (Kind k : {SEPARATE, COUPLED, COUPLED_D, COUPLED_DP, RAW, RAW_P, RAW_NODES}) readers.emplace_back(k);
    {   // the situations' scaling: each reading over its own spread, from the first teaching seed, then fixed
        auto sit = std::make_shared<Situations>(mie);
        const auto tr = make_trace(train, 0, seconds, disturbance, start_deg);
        double ss[Situations::Z] = {}, n = 0;
        for (size_t i = 1; i < tr.size(); ++i) {
            if (tr[i].first) continue;
            double f[40]; features(RAW, 0, tr[i].q1, tr[i].q2, tr[i].q1 - tr[i - 1].q1, tr[i].q2 - tr[i - 1].q2, 0, 0, 0, 0, f);
            for (int j = 0; j < Situations::Z; ++j) ss[j] += f[j + 1] * f[j + 1];
            n += 1;
        }
        for (int j = 0; j < Situations::Z; ++j) sit->scale[j] = 1.0 / std::max(1e-9, std::sqrt(ss[j] / std::max(1.0, n)));
        readers.back().sit = sit;
    }
    size_t taught = 0;
    for (int seed = 0; seed < half; ++seed) {
        const auto tr = make_trace(train, seed, seconds, disturbance, start_deg);
        for (auto& r : readers) {
            double e1 = 0, e2 = 0;
            for (size_t i = 1; i + 1 < tr.size(); ++i) {
                if (tr[i].first || tr[i + 1].first) { e1 = e2 = 0; continue; }
                const double d1 = tr[i].q1 - tr[i - 1].q1, d2 = tr[i].q2 - tr[i - 1].q2;
                const double y1 = tr[i + 1].q1 - tr[i].q1, y2 = tr[i + 1].q2 - tr[i].q2;
                double n1, n2; r.predict(tr[i].q1, tr[i].q2, d1, d2, tr[i].a, tr[i - 1].a, e1, e2, n1, n2);
                r.learn(tr[i].q1, tr[i].q2, d1, d2, tr[i].a, tr[i - 1].a, e1, e2, y1, y2);
                e1 = n1 - y1; e2 = n2 - y2;
            }
        }
        taught += tr.size();
    }

    // Grade on the second half.
    PendulumCart2Params quiet; quiet.disturbance = 0.0;
    std::vector<Err> err(readers.size()); Err persist, rate, model_read, model_true;
    double episodes = 0, graded = 0, lean = 0;
    for (int seed = half; seed < seeds; ++seed) {
        const auto tr = make_trace(test, seed, seconds, disturbance, start_deg);
        std::vector<double> e1(readers.size(), 0.0), e2(readers.size(), 0.0);
        for (size_t i = 1; i + 1 < tr.size(); ++i) {
            if (tr[i].first) { episodes += 1; std::fill(e1.begin(), e1.end(), 0.0); std::fill(e2.begin(), e2.end(), 0.0); continue; }
            const int ahead = run_ahead(tr, i, HORIZON[2]);
            if (ahead < 1) continue;
            graded += 1; lean += std::max(std::abs(tr[i].t1), std::abs(tr[i].t2));
            const double d1 = tr[i].q1 - tr[i - 1].q1, d2 = tr[i].q2 - tr[i - 1].q2;
            const double dt = quiet.tick_dt;

            // The true model, from the true state and from the readings.
            PendulumCart2 mt(quiet), mr(quiet);
            mt.reset(tr[i].t1, tr[i].t2, tr[i].w1, tr[i].w2, tr[i].x, tr[i].v);
            mr.reset(tr[i].q1, tr[i].q2, d1 / dt, d2 / dt, tr[i].x, tr[i].v);

            std::vector<double> q1(readers.size(), tr[i].q1), q2(readers.size(), tr[i].q2), c1(readers.size(), d1), c2(readers.size(), d2);
            for (int k = 1; k <= ahead; ++k) {
                const Tick& now = tr[i + k - 1]; const Tick& next = tr[i + k];
                const double ap = tr[i + k - 2].a;
                mt.step(now.u); mr.step(now.u);
                for (size_t r = 0; r < readers.size(); ++r) {
                    double n1, n2;
                    readers[r].predict(q1[r], q2[r], c1[r], c2[r], now.a, ap, k == 1 ? e1[r] : 0.0, k == 1 ? e2[r] : 0.0, n1, n2);
                    q1[r] += n1; q2[r] += n2; c1[r] = n1; c2[r] = n2;
                    if (k == 1) { e1[r] = n1 - (next.q1 - tr[i].q1); e2[r] = n2 - (next.q2 - tr[i].q2); }
                }
                for (int h = 0; h < 3; ++h) if (k == HORIZON[h]) {
                    persist.add(h, tr[i].q1 - next.t1, tr[i].q2 - next.t2);
                    rate.add(h, tr[i].q1 + k * d1 - next.t1, tr[i].q2 + k * d2 - next.t2);
                    model_true.add(h, mt.truth().theta1 - next.t1, mt.truth().theta2 - next.t2);
                    model_read.add(h, mr.truth().theta1 - next.t1, mr.truth().theta2 - next.t2);
                    for (size_t r = 0; r < readers.size(); ++r) err[r].add(h, q1[r] - next.t1, q2[r] - next.t2);
                }
            }
        }
    }

    if (header) std::printf("train\ttest\tdisturbance\tstart_deg\tseeds\tseconds\ttaught_ticks\tgraded_ticks\tepisodes\tmean_lean_deg\treader\tinputs\t"
                            "link1_1\tlink2_1\tlink1_5\tlink2_5\tlink1_12\tlink2_12\tn_12\n");
    auto row = [&](const char* name, int inputs, Err const& e) {
        std::printf("%s\t%s\t%g\t%g\t%d\t%g\t%zu\t%.0f\t%.0f\t%.2f\t%s\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.2f\t%.2f\t%.0f\n",
                    train.c_str(), test.c_str(), disturbance, start_deg, seeds, seconds, taught, graded, episodes,
                    graded > 0 ? lean / graded * 180.0 / M_PI : 0.0, name, inputs,
                    e.rms(0, 0), e.rms(1, 0), e.rms(0, 1), e.rms(1, 1), e.rms(0, 2), e.rms(1, 2), e.n[2]);
    };
    row("persistence", 0, persist);
    row("constant rate", 0, rate);
    for (size_t r = 0; r < readers.size(); ++r) row(kind_name(readers[r].kind), Reader::count(readers[r].kind), err[r]);
    std::fprintf(stderr, "situations: %d (%d baked)\n", readers.back().sit->node_count, readers.back().sit->baked);
    row("model, read", 0, model_read);
    row("model, true", 0, model_true);
    return 0;
}
