// StepSensitivity: does a step still change anything? (2026-11-29)
#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include <nlohmann/json.hpp>
#include "ogma/InProcessBus.hpp"
#include "ogma/modules/StepSensitivity.hpp"

namespace {
struct Fix {
    ogma::InProcessBus bus; ogma::StepSensitivity m;
    std::vector<std::vector<float>> outs;
    uint64_t t = 0;
    double mg[4] = {0.03, -0.02, 0.02, -0.03}, x = 0.0, y = 0.0, yaw = 0.0;
    explicit Fix(ogma::ParamMap p = {}) {
        m.set_id("ss"); m.on_setup(&bus, p);
        bus.subscribe("step.sensitivity", ogma::SubscriptionKind::Direct, [this](std::string_view, ogma::MessagePtr q){
            auto pt = std::dynamic_pointer_cast<const ogma::ProprioToken>(q); outs.emplace_back(pt->values.data(), pt->values.data() + pt->values.size()); });
    }
    void step(int leg, bool support = true, bool odom = true) {   // one touch, with the body's state after it
        bus.begin_tick(t);
        if (support) {
            auto s = std::make_shared<ogma::ProprioToken>(); s->values = Eigen::VectorXf::Zero(26);
            for (int i = 0; i < 4; ++i) s->values[10 + 5 * i] = float(mg[i]);
            bus.publish("support.state", s);
        }
        if (odom) {
            auto o = std::make_shared<ogma::ProprioToken>(); o->values = Eigen::VectorXf(3);
            o->values << float(x), float(y), float(yaw); bus.publish("reality.proprio.odom_seq", o);
        }
        auto oc = std::make_shared<ogma::ProprioToken>(); oc->values = Eigen::VectorXf::Zero(26); oc->values[1] = float(leg);
        bus.publish("step.outcome", oc);
        m.tick(t); bus.end_tick(); ++t;
    }
    int k = 0;
    void walk(int n) {   // ordinary steps: the support shifts from side to side, the body moves forward
        for (int i = 0; i < n; ++i, ++k) {
            const double s = (k % 2) ? 1.0 : -1.0;
            mg[0] = 0.03 * s; mg[1] = -0.02 * s; mg[2] = 0.02 * s; mg[3] = -0.03 * s;
            x += 0.011 + 0.002 * std::sin(0.7 * k); yaw += 0.02 * std::sin(1.3 * k);
            step(k % 4);
        }
    }
    void turn(int n) {   // a turn in place: the support shifts and the heading moves; the place does not
        for (int i = 0; i < n; ++i, ++k) {
            const double s = (k % 2) ? 1.0 : -1.0;
            mg[0] = 0.03 * s; mg[1] = -0.02 * s; mg[2] = 0.02 * s; mg[3] = -0.03 * s;
            yaw += 0.03 + 0.005 * std::sin(0.9 * k);
            step(k % 4);
        }
    }
    void alternate(int n) {   // two legs take turns: the support flips between two poses, the yaw rocks by +-1 cm-rad, the place is still
        for (int i = 0; i < n; ++i, ++k) {
            const double s = (k % 2) ? 1.0 : -1.0;
            mg[0] = -0.04 + 0.03 * s; mg[1] = 0.03; mg[2] = -0.03 - 0.03 * s; mg[3] = 0.04;
            yaw += 0.012 * s + 0.002 * std::sin(0.9 * k);
            step((k % 2) ? 1 : 3);
        }
    }
    void tap(int n, int leg = 2) {   // the deadlock: one leg steps, the margins move by a millimetre, nothing else moves
        for (int i = 0; i < n; ++i, ++k) { mg[2] += (k % 2 ? 0.001 : -0.001); yaw += (k % 2 ? 0.0005 : -0.0005); step(leg); }
    }
};
}  // namespace

TEST(StepSensitivity, OrdinaryStepsAreNotBored_ADeadlockIsOneEpisodeThatDoesNotFade) {
    Fix f;
    f.walk(60);
    EXPECT_FALSE(f.m.bored());
    EXPECT_EQ(f.m.episodes(), 0);
    EXPECT_LT(f.m.boredom(), 0.5);
    f.tap(113);
    EXPECT_TRUE(f.m.bored());
    EXPECT_EQ(f.m.episodes(), 1);              // one entry, however long it lasts
    EXPECT_GE(f.m.episode_steps(), 105);       // fires within a few steps of the deadlock's start
    EXPECT_GT(f.m.boredom(), std::log(20.0));  // the reference did not learn the stuck state
    ASSERT_FALSE(f.outs.empty());
    EXPECT_EQ(f.outs.back().size(), 7u);
    EXPECT_FLOAT_EQ(f.outs.back()[1], 1.0f);
    f.walk(10);                                // the body gets out: the boredom clears
    EXPECT_FALSE(f.m.bored());
    EXPECT_EQ(f.m.episodes(), 1);
}

TEST(StepSensitivity, TwoLegsTakingTurnsAreBored_TheRockingCancelsOverACycle) {
    Fix f;
    f.walk(60);
    f.alternate(80);
    EXPECT_TRUE(f.m.bored());
    EXPECT_EQ(f.m.episodes(), 1);
    EXPECT_GE(f.m.episode_steps(), 70);
    Fix g(ogma::ParamMap{{"window", int64_t{1}}, {"support_topic", std::string("support.state")}});   // the first form: per step, margins in
    g.walk(60);
    g.alternate(80);
    EXPECT_EQ(g.m.episodes(), 0);   // what it missed on the robot (2026-11-30)
}

TEST(StepSensitivity, ATurnInPlaceAfterAWalkIsNotBored_TheHeadingCarriesIt) {
    Fix f;
    f.walk(60);
    f.turn(40);
    EXPECT_EQ(f.m.episodes(), 0);
}

TEST(StepSensitivity, WarmupHoldsTheFlag_AMissingChannelIsLeftOut) {
    Fix f(ogma::ParamMap{{"warmup", int64_t{1000}}});
    f.walk(30); f.tap(40);
    EXPECT_FALSE(f.m.bored());
    EXPECT_GT(f.m.boredom(), std::log(4.0));   // the levels still run
    Fix g;
    for (int i = 0; i < 40; ++i) { g.x += 0.01; g.yaw += 0.02 * std::sin(1.3 * i); g.step(i % 4, false, true); }   // no support channel
    for (int i = 0; i < 30; ++i) g.step(2, false, true);
    EXPECT_TRUE(g.m.bored());
}

TEST(StepSensitivity, AnExactRestoreContinues_ALearnedRestoreStartsNotBoredWithTheReferenceKept) {
    Fix a; a.walk(60); a.tap(20);
    ASSERT_TRUE(a.m.bored());
    auto snap = a.m.snapshot_state();
    Fix b; b.k = a.k; b.t = a.t; for (int i = 0; i < 4; ++i) b.mg[i] = a.mg[i]; b.x = a.x; b.y = a.y; b.yaw = a.yaw;
    b.m.restore_state(snap);
    EXPECT_TRUE(b.m.bored());
    a.tap(5); b.tap(5);
    EXPECT_DOUBLE_EQ(a.m.boredom(), b.m.boredom());
    EXPECT_EQ(a.m.episode_steps(), b.m.episode_steps());
    snap["persist"].erase("episode");
    Fix c; c.m.restore_state(snap);
    EXPECT_FALSE(c.m.bored());
    EXPECT_DOUBLE_EQ(c.m.boredom(), 0.0);
    EXPECT_DOUBLE_EQ(c.m.scale(0), a.m.scale(0));   // what a step usually does is carried
    EXPECT_THROW(c.m.restore_state(nlohmann::json{{"version", 9}}), std::invalid_argument);
}
