// ActionGenerator and PosteriorSelector: a learned model of how outcomes respond to a setting, and the ordered
// selection that reads it (generator_and_belief_filter.md §3.3; pendulum_cart_bench_plan.md §11.22).
#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include "ogma/InProcessBus.hpp"
#include "ogma/modules/ActionGenerator.hpp"

namespace {
std::shared_ptr<ogma::ProprioToken> pv(std::vector<float> v) {
    auto p = std::make_shared<ogma::ProprioToken>(); p->values.resize(int(v.size()));
    for (int i = 0; i < int(v.size()); ++i) p->values[i] = v[size_t(i)];
    return p;
}
// A world with a cliff and a cost: the hold is flat above a setting of 0.25 and falls below it; the cost is least at 0.5.
double hold_of(double u) { const double x = std::log2(u); return x >= -2.0 ? 0.95 : 0.95 + 0.4 * (x + 2.0); }
double cost_of(double u) { const double x = std::log2(u) + 1.0; return 5.0 + 2.0 * x * x; }
}  // namespace

TEST(ActionGenerator, LearnsAQuadraticInTheLogAndBeatsBothBaselines) {
    ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen");
    g.on_setup(&bus, {{"target_topic", std::string("ep")}, {"target_indices", std::vector<double>{1, 2}}});
    std::mt19937 rng(3); std::uniform_real_distribution<double> ux(-3.0, 2.0); std::normal_distribution<double> n(0.0, 0.05);
    for (int i = 0; i < 400; ++i) {
        const double x = ux(rng), u = std::exp(x);
        bus.publish("ep", pv({float(u), float(1.0 + 0.5 * x - 0.25 * x * x + n(rng)), float(2.0 - x + n(rng))}));
    }
    ASSERT_TRUE(g.has_model(-1));
    auto const& m = g.model(-1);
    EXPECT_NEAR(m.W(0, 0), 1.0, 0.03); EXPECT_NEAR(m.W(0, 1), 0.5, 0.03); EXPECT_NEAR(m.W(0, 2), -0.25, 0.03);
    EXPECT_NEAR(m.W(1, 1), -1.0, 0.03); EXPECT_NEAR(m.W(1, 2), 0.0, 0.03);
    for (int j = 0; j < 2; ++j) {
        EXPECT_LT(g.mse(j), 0.1 * g.mse_mean_baseline(j));
        EXPECT_LT(g.mse(j), 0.1 * g.mse_persistence(j));
        EXPECT_GT(g.nis(j), 0.5); EXPECT_LT(g.nis(j), 2.0);        // the stated variance is honest
    }
    EXPECT_NEAR(m.s2[0], 0.0025, 0.0015);
}

TEST(ActionGenerator, OneModelPerNodeWhenGivenAnEpm) {
    ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen");
    g.on_setup(&bus, {{"reality_topic", std::string("reality.x")}, {"target_topic", std::string("out")}, {"target_indices", std::vector<double>{0}},
                      {"action_topic", std::string("act")}, {"action_log", false}});
    std::mt19937 rng(5); std::uniform_real_distribution<double> ux(-1.0, 1.0);
    for (int i = 0; i < 300; ++i) {
        const int node = i % 2; const double x = ux(rng);
        auto r = std::make_shared<ogma::RealityToken>(); r->winner_id = node; bus.publish("reality.x", r);
        bus.publish("act", pv({float(x)}));
        bus.publish("out", pv({float(node == 0 ? 2.0 * x : -3.0 * x)}));
    }
    ASSERT_TRUE(g.has_model(0)); ASSERT_TRUE(g.has_model(1));
    EXPECT_NEAR(g.model(0).W(0, 1), 2.0, 0.02); EXPECT_NEAR(g.model(1).W(0, 1), -3.0, 0.02);
    auto r = std::make_shared<ogma::RealityToken>(); r->winner_id = 0; r->pruned_ids = {1}; bus.publish("reality.x", r);
    EXPECT_FALSE(g.has_model(1));
}

TEST(PosteriorSelector, DisabledPublishesNothing) {
    ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen"); ogma::PosteriorSelector s; s.set_id("sel");
    g.on_setup(&bus, {{"target_topic", std::string("ep")}, {"target_indices", std::vector<double>{1, 2}}});
    s.on_setup(&bus, {{"model_topic", std::string("model.gen")}});
    int out = 0; bus.subscribe("action.sel", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr) { ++out; });
    for (int i = 0; i < 50; ++i) bus.publish("ep", pv({1.0f, 0.9f, 5.0f}));
    EXPECT_EQ(out, 0); EXPECT_EQ(s.choices(), 50); EXPECT_DOUBLE_EQ(s.setting(), 1.0);
}

// The loop closed on a world it is told nothing about: each choice is the next sample's setting.
static double settle(double secondary_sign, int primary, uint64_t seed) {
    ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen"); ogma::PosteriorSelector s; s.set_id("sel");
    g.on_setup(&bus, {{"target_topic", std::string("ep")}, {"target_indices", std::vector<double>{1, 2}}, {"forget", 0.98}});
    s.on_setup(&bus, {{"model_topic", std::string("model.gen")}, {"enabled", true}, {"primary_index", int64_t{primary}}, {"secondary_sign", secondary_sign},
                      {"seed", int64_t(seed)}});
    double u = 1.0;
    bus.subscribe("action.sel", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr p) {
        u = std::dynamic_pointer_cast<const ogma::ProprioToken>(p)->values[0];
    });
    std::mt19937 rng(seed); std::normal_distribution<double> n(0.0, 1.0);
    double late = 0; int k = 0;
    for (int i = 0; i < 300; ++i) {
        if (i >= 200) { late += std::log2(u); ++k; }
        bus.publish("ep", pv({float(u), float(hold_of(u) + 0.02 * n(rng)), float(cost_of(u) + 0.3 * n(rng))}));
    }
    return late / k;
}
// Many hypotheses, the mean of their steps.
static double settle_many(int draws, uint64_t seed, double* early_move) {
    ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen"); ogma::PosteriorSelector s; s.set_id("sel");
    g.on_setup(&bus, {{"target_topic", std::string("ep")}, {"target_indices", std::vector<double>{1, 2}}, {"forget", 0.98}});
    s.on_setup(&bus, {{"model_topic", std::string("model.gen")}, {"enabled", true}, {"draws", int64_t{draws}}, {"seed", int64_t(seed)}});
    double u = 1.0;
    bus.subscribe("action.sel", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr p) {
        u = std::dynamic_pointer_cast<const ogma::ProprioToken>(p)->values[0];
    });
    std::mt19937 rng(seed); std::normal_distribution<double> n(0.0, 1.0);
    double late = 0, move = 0, prev = 0; int k = 0;
    for (int i = 0; i < 400; ++i) {
        if (i >= 300) { late += std::log2(u); ++k; }
        bus.publish("ep", pv({float(u), float(hold_of(u) + 0.02 * n(rng)), float(cost_of(u) + 0.3 * n(rng))}));
        if (i < 3) { move += std::abs(std::log2(u) - prev); prev = std::log2(u); }
    }
    if (early_move) *early_move = move / 3.0;
    return late / k;
}
TEST(PosteriorSelector, ManyDrawsCancelWhenNothingIsKnownAndStillFindTheSetting) {
    double one = 0, many = 0;
    for (uint64_t seed = 0; seed < 5; ++seed) {
        double m1 = 0, m64 = 0;
        settle_many(1, seed, &m1);
        EXPECT_NEAR(settle_many(64, seed, &m64), -1.0, 0.6) << "seed " << seed;
        one += m1; many += m64;
    }
    EXPECT_LT(many, 0.4 * one);          // the first steps, taken on little, are much smaller
}
TEST(PosteriorSelector, TheStepFollowsThePrimarysOwnError) {
    // a held primary (0.98 of a predicted 1) moves the setting by at most the floor; a failed one (0.1) by up to a full step
    for (double hold : {0.98, 0.10}) {
        ogma::InProcessBus bus; ogma::ActionGenerator g; g.set_id("gen"); ogma::PosteriorSelector s; s.set_id("sel");
        g.on_setup(&bus, {{"target_topic", std::string("ep")}, {"target_indices", std::vector<double>{1, 2}}});
        s.on_setup(&bus, {{"model_topic", std::string("model.gen")}, {"enabled", true}, {"width_from_primary", true}, {"min_step_octaves", 0.1}});
        double u = 1.0, biggest = 0.0;
        bus.subscribe("action.sel", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr p) {
            const double v = std::dynamic_pointer_cast<const ogma::ProprioToken>(p)->values[0];
            biggest = std::max(biggest, std::abs(std::log2(v / u))); u = v;
        });
        std::mt19937 rng(1); std::normal_distribution<double> n(0.0, 1.0);
        for (int i = 0; i < 40; ++i) bus.publish("ep", pv({float(u), float(hold), float(5.0 + 0.3 * n(rng))}));
        if (hold > 0.5) { EXPECT_LE(biggest, 0.1 + 1e-6); EXPECT_NEAR(s.width(), 0.02, 1e-3); }
        else            { EXPECT_GT(biggest, 0.5); EXPECT_LE(biggest, 0.9 + 1e-6); }
    }
}
TEST(PosteriorSelector, FindsTheCheapestSettingThatHolds) {
    for (uint64_t seed = 0; seed < 5; ++seed) EXPECT_NEAR(settle(-1.0, 0, seed), -1.0, 0.6) << "seed " << seed;   // the cost's minimum, log2(0.5)
}
TEST(PosteriorSelector, TheWrongSignWithNoPrimaryClimbsTheCost) {
    // the cost is highest at the low end of the range (log2 of 1/32 = -5); with the hold as primary the climb is
    // stopped by the cliff, so the control here has none
    for (uint64_t seed = 0; seed < 5; ++seed) EXPECT_LT(settle(1.0, -1, seed), -3.5) << "seed " << seed;
}
TEST(PosteriorSelector, WithNoPrimaryItStillFindsTheCostsMinimum) {
    for (uint64_t seed = 0; seed < 5; ++seed) EXPECT_NEAR(settle(-1.0, -1, seed), -1.0, 0.6) << "seed " << seed;
}
