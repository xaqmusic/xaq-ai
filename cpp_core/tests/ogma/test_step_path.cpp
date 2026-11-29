// StepPath: each step's path through the stance vocabulary, for a slow EPM (2026-11-29).
#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include <nlohmann/json.hpp>
#include "ogma/InProcessBus.hpp"
#include "ogma/modules/StepPath.hpp"

namespace {
constexpr int P = 8;
Eigen::VectorXf proto(int node) {   // a node's prototype: a unit vector that moves smoothly with its id
    Eigen::VectorXf v(P);
    for (int i = 0; i < P; ++i) v[i] = float(std::cos(0.4 * node + i));
    return v / v.norm();
}
struct Fix {
    ogma::InProcessBus bus; ogma::StepPath m;
    std::vector<std::vector<float>> paths, outs;
    uint64_t t = 0;
    explicit Fix(ogma::ParamMap p = {}) {
        p["proto_dim"] = int64_t{P}; if (!p.count("warmup")) p["warmup"] = int64_t{0};
        m.set_id("sp"); m.on_setup(&bus, p);
        bus.subscribe("reality.proprio.step_path", ogma::SubscriptionKind::Direct, [this](std::string_view, ogma::MessagePtr q){
            auto pt = std::dynamic_pointer_cast<const ogma::ProprioToken>(q); paths.emplace_back(pt->values.data(), pt->values.data() + pt->values.size()); });
        bus.subscribe("reality.proprio.step_path_outcome", ogma::SubscriptionKind::Direct, [this](std::string_view, ogma::MessagePtr q){
            auto pt = std::dynamic_pointer_cast<const ogma::ProprioToken>(q); outs.emplace_back(pt->values.data(), pt->values.data() + pt->values.size()); });
    }
    void see(int node, int dim = P) {   // one tick on which the stance EPM's winner is `node` (-1: its no-input token)
        bus.begin_tick(t);
        auto r = std::make_shared<ogma::RealityToken>(); r->winner_id = node;
        if (node >= 0) r->winner_prototype = dim == P ? proto(node) : Eigen::VectorXf::Ones(dim);
        bus.publish("reality.stance.features", r); m.tick(t); bus.end_tick(); ++t;
    }
    void land(float hang = 0.0f, float h_pred = 0.0f, float h_touch = 0.002f) {   // a touch: the step's outcome
        bus.begin_tick(t);
        auto o = std::make_shared<ogma::ProprioToken>(); o->values = Eigen::VectorXf::Zero(26);
        o->values[3] = 1.0f; o->values[8] = h_pred; o->values[9] = h_touch; o->values[10] = 30.0f; o->values[11] = hang; o->values[12] = 0.003f; o->values[13] = 0.004f;
        bus.publish("step.outcome", o); m.tick(t); bus.end_tick(); ++t;
    }
    void walk(std::vector<int> nodes, int dwell = 1) { for (int n : nodes) for (int d = 0; d < dwell; ++d) see(n); }
};
std::vector<float> shape(std::vector<float> const& v, int K = 6) { return std::vector<float>(v.begin() + P, v.begin() + P * (K + 1)); }
std::vector<float> mean(std::vector<float> const& v) { return std::vector<float>(v.begin(), v.begin() + P); }
double dist(std::vector<float> const& a, std::vector<float> const& b) { double s = 0; for (size_t i = 0; i < a.size(); ++i) s += (a[i] - b[i]) * (a[i] - b[i]); return std::sqrt(s); }
}  // namespace

TEST(StepPath, OneVectorPerStep_AStallIsOneVisit_NothingWithoutAnObservation) {
    Fix f;
    f.walk({1, 2, 3}); f.see(-1); f.walk({3, 3, 3, 3}, 50); f.land();   // a 200-tick stall on node 3 and a no-input tick
    ASSERT_EQ(f.paths.size(), 1u); ASSERT_EQ(int(f.paths[0].size()), f.m.out_dim()); EXPECT_EQ(f.m.out_dim(), 7 * P + 3);
    ASSERT_EQ(f.outs.size(), 1u); EXPECT_FLOAT_EQ(f.outs[0][6], 3.0f) << "three visits, however long the dwell";
    EXPECT_NEAR(f.outs[0][2], 2.0, 1e-4) << "touch - predicted height, mm"; EXPECT_NEAR(f.outs[0][4], 5.0, 1e-3) << "corrections, mm";
    EXPECT_NEAR(f.outs[0][3], std::log1p(30.0), 1e-5);
    f.land();                                                    // a touch with no visits since the last: counted, not published
    EXPECT_EQ(f.paths.size(), 1u); EXPECT_EQ(f.m.steps(), 2);
}

TEST(StepPath, TheShapeCarriesTheOrderAndNotTheDwell) {
    Fix f;
    for (int r = 0; r < 30; ++r) { f.walk({0, 1, 2, 3, 4}); f.land(); f.walk({4, 3, 2, 1, 0}); f.land(); }   // the normaliser settles
    f.walk({0, 1, 2, 3, 4}); f.land();
    f.walk({0, 1, 2, 3, 4}, 7); f.land();
    f.walk({4, 3, 2, 1, 0}); f.land();
    const size_t n = f.paths.size();
    auto const &fwd = f.paths[n - 3], &slow = f.paths[n - 2], &back = f.paths[n - 1];
    EXPECT_LT(dist(shape(fwd), shape(slow)), 1e-5) << "the same path, dwelt on: the same shape";
    EXPECT_LT(dist(mean(fwd), mean(back)), 1e-5) << "the same nodes: the same mean";
    EXPECT_GT(dist(shape(fwd), shape(back)), 1.0) << "the reverse order: another shape";
    EXPECT_NE(fwd[7 * P + 1], slow[7 * P + 1]) << "the step's length is its own component";
}

TEST(StepPath, AWarmupAndAWrongWidth) {
    ogma::ParamMap p; p["warmup"] = int64_t{3};
    Fix f(p);
    f.see(1, P + 1); f.see(2, P + 1); f.land();
    EXPECT_EQ(f.m.diag_snapshot()["mismatch"].get<int64_t>(), 2); EXPECT_EQ(f.m.diag_snapshot()["empty"].get<int64_t>(), 1);
    for (int r = 0; r < 3; ++r) { f.walk({1, 2}); f.land(); }
    EXPECT_TRUE(f.paths.empty()) << "nothing within the warmup";
    f.walk({1, 2}); f.land();
    EXPECT_EQ(f.paths.size(), 1u);
}

TEST(StepPath, ASnapshotMidStepClosesTheSameStep_ALearnedRestoreDropsTheOpenStep) {
    Fix a;
    for (int r = 0; r < 40; ++r) { a.walk({r % 5, (r + 1) % 5, 7}); a.land(); }
    a.walk({2, 3});
    auto snap = a.m.snapshot_state();
    Fix b; b.t = a.t; b.m.restore_state(snap);
    EXPECT_EQ(b.m.open_visits(), 2);
    for (Fix* f : {&a, &b}) { f->walk({4, 5}); f->land(); }
    ASSERT_FALSE(b.paths.empty());
    EXPECT_EQ(a.paths.back(), b.paths.back());
    snap["persist"].erase("episode");
    Fix c; c.m.restore_state(snap);
    EXPECT_EQ(c.m.open_visits(), 0);
    EXPECT_THROW(c.m.restore_state(nlohmann::json{{"version", 9}}), std::invalid_argument);
}
