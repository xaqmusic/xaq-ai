// The stepper's Phase 2 components standing alone (learned stepper plan, 2026-11-15): SupportFloor, StepperInputs and the support
// triangle, StepExecutor and ScaffoldPlanner wired by hand -- no bus, no module.  The module's own behaviour on the golden traces is
// the split's gate; these pin each component's contract.
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include "ogma/modules/stepper/LiftMargin.hpp"
#include "ogma/modules/stepper/ShadowSense.hpp"
#include "ogma/modules/stepper/YankSense.hpp"
#include "ogma/modules/stepper/FaceRaise.hpp"
#include "ogma/modules/stepper/ScaffoldPlanner.hpp"
#include "ogma/modules/stepper/StepEnergy.hpp"
#include "ogma/modules/stepper/StepExecutor.hpp"
#include "ogma/modules/stepper/StepperCommon.hpp"
#include "ogma/modules/stepper/SupportFloor.hpp"
#include "stepper_fixture.hpp"
namespace {
using namespace ogma::stepper; using ogma::body::LegSolver;

// the components wired as PoseSequencer wires them, on the fixture's leg model, a flat remembered floor and a support state
struct Rig {
    StepperInputs in; LoadBook book; SupportFloor floor; LegSolver kin; uint32_t rng = 12345u;
    StepExecutor ex{in, floor, book, kin, rng};
    ScaffoldPlanner pl{in, floor, book, kin, rng, ex};
    int intents = 0;
    Rig() {
        const auto m = stepper_test::leg_model(); kin.set_model(m.data(), m.size());
        const auto pt = stepper_test::flat_patch(-0.09f); in.patch_.assign(pt.begin(), pt.end()); in.N_ = int(pt[0]); in.cell_ = pt[1]; in.have_patch_ = true;
        const auto s = stepper_test::support(0.03f); for (int i = 0; i < 26; ++i) in.support_[size_t(i)] = s[size_t(i)]; in.have_support_ = true;
        for (int i = 0; i < 4; ++i) in.contact_[size_t(i)] = 1.0f; in.have_contact_ = true;
        ex.intent_hook_ = [this] { ++intents; return pl.decide(); };
        ex.relief_hook_ = [this](int st, double cx, double cz, int b, int& l, Vec3f& L, double& mm) { return pl.plan_relief(st, cx, cz, b, l, L, mm); };
        ex.order_ref_ = &pl.order_;
        ex.engage_now(300);
        for (int i = 0; i < 4; ++i) { ex.toe_tgt_[size_t(i)] = ex.neutral_[size_t(i)]; ex.bear_[size_t(i)] = 1.0; ex.bearing_[size_t(i)] = true; }
        for (int k = 0; k < 20; ++k) ex.solve_ik();   // the commanded angles onto the stance, as the module's tick keeps them
    }
};
}

TEST(SupportFloor, ALegLiftsOnlyWithItsMargin_TheModelVetoingOnlyWhenAllFourToesBear) {
    SupportFloor f;   // margin_min 5 mm
    EXPECT_TRUE(f.lift_safe(0.006, 0.006, 4)); EXPECT_FALSE(f.lift_safe(0.004, 0.02, 4));
    EXPECT_FALSE(f.lift_safe(0.006, 0.001, 4)) << "four bearing: the model's margin vetoes";
    EXPECT_TRUE(f.lift_safe(0.006, 0.001, 3)) << "three bearing: a flickering flag makes the model's margin the floor; the geometry decides";
    StepperInputs in; EXPECT_TRUE(f.upright(in)) << "no up vector yet: upright";
    in.have_up_ = true; in.up_ = {0.0, 0.8, 0.6}; EXPECT_TRUE(f.upright(in)); in.up_ = {0.0, 0.7, 0.71}; EXPECT_FALSE(f.upright(in));
    in.have_contact_ = true; in.have_belly_ = true; in.belly_ = 0.05f;
    EXPECT_TRUE(f.standing(200, in, 3, true)); EXPECT_FALSE(f.standing(199, in, 3, true)); EXPECT_FALSE(f.standing(200, in, 2, true));
    in.belly_ = 0.03f; EXPECT_FALSE(f.standing(200, in, 4, true)); EXPECT_TRUE(f.standing(200, in, 4, false)) << "no belly topic: no belly check";
}

TEST(StepperInputs, ThePatchReadsTheRememberedGroundAndItsRelief_AndTheTriangleSignsItsInside) {
    StepperInputs in; double h = 1.0, sg = 1.0, rel = 1.0;
    EXPECT_FALSE(in.patch_h(0.0, 0.0, h)) << "no patch yet";
    const auto pt = stepper_test::flat_patch(-0.09f); in.patch_.assign(pt.begin(), pt.end()); in.N_ = int(pt[0]); in.cell_ = pt[1]; in.have_patch_ = true;
    ASSERT_TRUE(in.patch_h(0.05, -0.02, h, sg)); EXPECT_NEAR(h, -0.09, 1e-6); EXPECT_NEAR(sg, std::sqrt(1.0 / (9 * 40000.0)), 1e-9);
    ASSERT_TRUE(in.patch_edge(0.05, -0.02, rel)); EXPECT_NEAR(rel, 0.0, 1e-9);
    in.patch_[size_t(4 + 9 * 16 + 9)] = -0.03f;   // one cell 6 cm higher: a riser's edge next to it
    ASSERT_TRUE(in.patch_edge(0.0, 0.0, rel)); EXPECT_NEAR(rel, 0.06, 1e-6);
    double nx, nz; const std::array<std::array<double, 2>, 3> tri{{{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}}};
    EXPECT_GT(tri_margin(tri, 0.2, 0.2, nx, nz), 0.0); EXPECT_LT(tri_margin(tri, 1.0, 1.0, nx, nz), 0.0);
    EXPECT_NEAR(tri_margin(tri, 0.25, 0.1, nx, nz), 0.1, 1e-12); EXPECT_NEAR(nx, 0.0, 1e-12); EXPECT_NEAR(nz, 1.0, 1e-12) << "the nearest edge's inward normal";
}

TEST(ScaffoldPlanner, ThePoseSearchPlansTheWavesNextLeg_AFeasibleShiftAndALandingInReach) {
    Rig r; r.pl.plan_ = 1.0;
    const StepIntent in = r.pl.decide();
    ASSERT_EQ(in.kind, StepIntent::Plan); EXPECT_EQ(in.leg, 2) << "the wave starts with the rear-left";
    EXPECT_TRUE(r.pl.shift_feasible(in.leg, r.ex.toe_tgt_, in.sx, in.sz));
    const Vec3f hip = r.kin.hip1(in.leg); const double rr = std::hypot(in.land.x - hip.x, in.land.z - hip.z);
    EXPECT_GE(rr, r.kin.p.reach_min_m); EXPECT_LE(rr, r.kin.p.reach_max_m - 0.01 + 1e-6);
    EXPECT_EQ(r.pl.plans_, 1); EXPECT_EQ(r.pl.order_pos_, 0);
}

TEST(ScaffoldPlanner, WithoutTheSearchTheOrderChooses_AndAnUnloadedLegIsShiftedOverFirst) {
    Rig r;   // plan 0: the fixed order RL, FL, RR, FR
    for (int want : {2, 0, 3, 1, 2}) { const auto in = r.pl.decide(); EXPECT_EQ(in.kind, StepIntent::Choice); EXPECT_EQ(in.leg, want); }
    Rig u; u.book.unloaded_shift_m_ = 0.01; u.in.have_load_ = true;
    u.book.last_landed_ = 1; u.book.unloaded_landings_[1] = 1; u.book.land_max_load_[1] = 0.0;   // the front-right just landed, its second landing that never bore weight
    const auto in = u.pl.decide();
    ASSERT_EQ(in.kind, StepIntent::Unload); EXPECT_EQ(in.leg, 1);
    EXPECT_NEAR(std::hypot(in.sx, in.sz), 0.01, 1e-12) << "the body shifts unloaded_shift_m";
    EXPECT_GT(in.sx * u.ex.toe_tgt_[1].x, 0.0); EXPECT_GT(in.sz * u.ex.toe_tgt_[1].z, 0.0) << "toward the unloaded toe";
    EXPECT_EQ(u.book.last_landed_, -1); EXPECT_EQ(u.book.unload_cool_[1], 4 * u.book.unloaded_ticks_); EXPECT_EQ(u.pl.unload_shifts_, 1);
}

TEST(StepExecutor, ADecisionAsksTheHookOnce_ClearsThePlanAndAppliesTheIntent) {
    Rig r; r.pl.plan_ = 1.0;
    EXPECT_EQ(r.ex.phase_, Phase::Settle) << "engage starts with the settle";
    r.ex.plan_active_ = true; r.ex.plan_done_x_ = 0.3; r.ex.reloc_active_ = true;
    r.ex.decide_next(r.ex.tick_now_);
    EXPECT_EQ(r.intents, 1);
    EXPECT_EQ(r.ex.reloc_n_[6], 1) << "a step that never landed is counted abandoned";
    EXPECT_EQ(r.ex.leg_, 2); EXPECT_TRUE(r.ex.plan_active_); EXPECT_TRUE(r.ex.plan_pending_); EXPECT_EQ(r.ex.reloc_plan_leg_, 2);
    EXPECT_EQ(r.ex.plan_done_x_, 0.0) << "the walked part of the last plan is cleared";
    StepIntent c; c.kind = StepIntent::Choice; c.leg = 3; r.ex.apply(c);
    EXPECT_EQ(r.ex.leg_, 3) << "a choice sets the leg and leaves the plan's state to the decision's clearing";
}

TEST(StepExecutor, SettledItCrawls_EveryLegLandsAndTheRelocationTagCloses) {
    Rig r; r.pl.plan_ = 1.0;
    for (int t = 301; t < 3300; ++t) {
        r.ex.sense(uint64_t(t));
        // the floor at the stance's depth: a toe below the stance height touches, one above it is in the air
        for (int i = 0; i < 4; ++i) {
            const bool stepping = i == r.ex.leg_ && (r.ex.phase_ == Phase::Lift || r.ex.phase_ == Phase::Swing || r.ex.phase_ == Phase::Lower);
            r.in.contact_[size_t(i)] = (!stepping || r.ex.toe_tgt_[size_t(i)].y <= float(-r.ex.stand_h_m_ - 0.002)) ? 1.0f : 0.0f;
        }
        r.ex.step_machine(); r.ex.hold_stance(); r.ex.solve_ik();
    }
    for (int i = 0; i < 4; ++i) EXPECT_GE(r.ex.steps_[size_t(i)], 2) << "leg " << i;
    EXPECT_GT(r.ex.reloc_n_[0], 4); EXPECT_LT(r.ex.reloc_resid_, 1e-9) << "every move of a landing was tagged";
    EXPECT_LT(r.ex.ik_err_ema_, 0.015) << "the toes track their targets (moving targets lag by the step cap)";
    // the step outcome: one record per landing, the last a planned step whose corrections sum to its offset from the plan
    int total = 0; for (int i = 0; i < 4; ++i) total += r.ex.steps_[size_t(i)];
    EXPECT_EQ(r.ex.outcome_seq_, total);
    const StepOutcome& o = r.ex.outcome_;
    EXPECT_EQ(o.seq, total); EXPECT_EQ(o.kind, 1); EXPECT_TRUE(o.touched); EXPECT_GT(o.ticks, 10); EXPECT_GE(o.leg, 0);
    double mx = 0.0, mz = 0.0; for (auto const& m : o.moves) { mx += m[0]; mz += m[1]; }
    EXPECT_NEAR(double(o.land.x) - o.from.x, mx, 1e-6); EXPECT_NEAR(double(o.land.z) - o.from.z, mz, 1e-6);
    const auto f = o.floats(); ASSERT_EQ(int(f.size()), StepOutcome::kFloats); EXPECT_EQ(f[0], float(total)); EXPECT_EQ(f[6], o.land.x);
}

// THE PLAN PREDICTS ITS GATE (2026-11-17).  The executor lets a planned leg go only if SupportModel's margin agrees; the search
// rated the leg from the commanded toes alone, and a zero-shift plan the model refuses came back unchanged 68 times in 30 s.
TEST(ScaffoldPlanner, WithPlanModelMarginTheSearchAllowsForTheModelsShortfall_AndOffItIsUntouched) {
    auto margin_after = [](Rig& r, const StepIntent& in) {   // the geometric lift margin of the planned leg after the planned shift
        std::array<std::array<double, 2>, 3> t3{}; int kk = 0;
        for (int i = 0; i < 4; ++i) if (i != in.leg && kk < 3) { t3[size_t(kk)] = {double(r.ex.toe_tgt_[size_t(i)].x) - in.sx, double(r.ex.toe_tgt_[size_t(i)].z) - in.sz}; ++kk; }
        double a, b; return tri_margin(t3, double(r.in.support_[3]), double(r.in.support_[2]), a, b);
    };
    auto geo_now = [](Rig& r, int leg) {
        std::array<std::array<double, 2>, 3> t3{}; int kk = 0;
        for (int i = 0; i < 4; ++i) if (i != leg && kk < 3) { t3[size_t(kk)] = {double(r.ex.toe_tgt_[size_t(i)].x), double(r.ex.toe_tgt_[size_t(i)].z)}; ++kk; }
        double a, b; return tri_margin(t3, double(r.in.support_[3]), double(r.in.support_[2]), a, b);
    };
    const double need = 0.005 + 0.005;
    auto rig = [&](double lever, double shortfall) {
        auto r = std::make_unique<Rig>(); r->pl.plan_ = 1.0; r->pl.plan_model_margin_ = lever;
        r->in.support_[1] = 4.0f;   // all four toes bear: the model's veto is live
        for (int i = 0; i < 4; ++i) r->in.support_[size_t(10 + 5 * i)] = float(geo_now(*r, i) - shortfall);   // the model's margin sits `shortfall` below the geometric one
        return r;
    };
    // off: the model's margin is not read by the search at all
    auto a = rig(0.0, 0.0), b = rig(0.0, 0.022);
    const StepIntent ia = a->pl.decide(), ib = b->pl.decide();
    EXPECT_EQ(ia.leg, ib.leg); EXPECT_EQ(ia.sx, ib.sx); EXPECT_EQ(ia.sz, ib.sz); EXPECT_EQ(ia.land.x, ib.land.x); EXPECT_EQ(ia.land.z, ib.land.z); EXPECT_EQ(b->pl.model_bias_n_, 0);
    ASSERT_LT(margin_after(*b, ib) - 0.022, need) << "the off plan would pass the model anyway: the case tests nothing";
    // on, the model agreeing: the same plan as off
    auto c = rig(1.0, 0.0); const StepIntent ic = c->pl.decide();
    EXPECT_EQ(ic.leg, ia.leg); EXPECT_EQ(ic.sx, ia.sx); EXPECT_EQ(ic.sz, ia.sz); EXPECT_EQ(c->pl.model_bias_n_, 0);
    // on, the model 22 mm short: the plan the gate would refuse is not issued -- whatever is planned leaves its leg the margin
    // by the MODEL's count (the geometric margin less the shortfall)
    auto d = rig(1.0, 0.022); const StepIntent id = d->pl.decide();
    EXPECT_GE(d->pl.model_bias_n_, 1);
    EXPECT_FALSE(id.kind == StepIntent::Plan && id.leg == ib.leg && id.sx == ib.sx && id.sz == ib.sz);
    if (id.kind == StepIntent::Plan) { EXPECT_GE(margin_after(*d, id) - 0.022, need - 1e-9); }
    // on, the model hopelessly short for every leg: no leg is planned on a margin the gate will refuse
    auto e = rig(1.0, 0.2); const StepIntent ie = e->pl.decide();
    EXPECT_NE(ie.kind, StepIntent::Plan); EXPECT_GE(e->pl.plan_none_, 1);
}

TEST(ShadowSense, TheStallSenseLearnsTheFreeMoveCurrent_CountsADwellOnce_AndCannotStayOnForEver) {
    ogma::stepper::StallSense q; q.ratio_ = 5.0;
    q.sample(2.0); q.step(true, 2, 1);
    EXPECT_EQ(q.episodes_, 0) << "nothing fires before the free-move current is known";
    for (int t = 0; t < 2000; ++t) { q.sample(0.25 + 0.1 * ((t * 37) % 11) / 11.0); q.step(true, t % 4, t % 4); }
    EXPECT_NEAR(q.med_, 0.30, 0.04);
    EXPECT_EQ(q.episodes_, 0);
    for (int t = 0; t < 4; ++t) { q.sample(3.0); q.step(true, 2, 3); }
    for (int t = 0; t < 100; ++t) { q.sample(0.3); q.step(true, 2, 3); }
    EXPECT_EQ(q.episodes_, 0) << "a spike of four ticks is not a stall";
    const double med0 = q.med_;
    for (int t = 0; t < 150; ++t) { q.sample(2.5); q.step(true, t < 60 ? 2 : 3, 3); }   // a jam that begins in leg 3's swing and lasts into its lowering
    EXPECT_EQ(q.episodes_, 1) << "one dwell is one stall";
    EXPECT_EQ(q.by_[3 * 3 + 1], 1) << "booked to the leg and the phase it began in";
    EXPECT_TRUE(q.on_);
    EXPECT_NEAR(q.med_, med0, 0.01 * med0) << "the median does not learn from the stall";
    for (int t = 0; t < 100; ++t) { q.sample(0.3); q.step(true, 0, 0); }
    EXPECT_FALSE(q.on_);
    for (int t = 0; t < 60; ++t) { q.sample(2.5); q.step(true, 0, 2); }
    EXPECT_EQ(q.shift_[2], 1) << "a stall that begins in a shift is booked to the leg whose turn it was";
    for (int t = 0; t < 100; ++t) { q.sample(2.5); q.step(false, 0, -1); }
    EXPECT_FALSE(q.on_) << "the episode ends when the stepper stops moving the legs";
    for (int t = 0; t < 200; ++t) { q.sample(0.3); q.step(true, 0, 0); }
    for (int t = 0; t < 1500 + 200 + 2000; ++t) { q.sample(2.5); q.step(true, 1, 0); }   // the body's free-move current has changed for good
    EXPECT_EQ(q.relearns_, 1);
    EXPECT_FALSE(q.on_) << "an episode past its bound is a changed body: the median is learned afresh";
    EXPECT_NEAR(q.med_, 2.5, 0.2);
}

TEST(ShadowSense, ThePlantedCornersSagIsBookedByThePadsClass_AndTheCornerThatFallsIsTheOneThatFires) {
    using ogma::stepper::Vec3f;
    ogma::stepper::SagSense g; g.thr_m_ = 0.006; g.ticks_ = 3;
    const std::array<Vec3f, 4> toes{Vec3f(-0.10f, -0.085f, 0.10f), Vec3f(0.10f, -0.085f, 0.10f), Vec3f(-0.10f, -0.085f, -0.10f), Vec3f(0.10f, -0.085f, -0.10f)};
    const std::array<bool, 4> pad{true, true, true, false};   // leg 3's pad is silent
    const std::array<double, 3> level{0.0, 1.0, 0.0};
    for (int t = 0; t < 10; ++t) g.track(level);
    g.start(0, toes, pad);
    for (int t = 0; t < 20; ++t) { g.track(level); g.push(pad); }
    g.finish();
    EXPECT_EQ(g.n_pad_[1] + g.n_pad_[2], 2); EXPECT_EQ(g.n_sil_[3], 1); EXPECT_EQ(g.n_lift_[0], 1);
    EXPECT_EQ(g.fire_pad_[1] + g.fire_pad_[2] + g.fire_sil_[3], 0) << "a level body: no corner fell";
    EXPECT_EQ(g.hist_pad_[0], 2); EXPECT_EQ(g.hist_sil_[0], 1); EXPECT_EQ(g.hist_lift_[0], 1);
    // leg 0 lifts and the body turns about the line through toes 1 and 2: corner 3 comes down 8 mm, corner 0 goes up
    const double a = 0.008 * std::sqrt(2.0) / 0.2;   // corner 3 is at (0.1, -0.1): x ux + z uz = -0.2 a / sqrt(2) = -0.008
    const std::array<double, 3> tipped{-a / std::sqrt(2.0), 1.0, a / std::sqrt(2.0)};
    g.start(0, toes, pad);
    std::array<bool, 4> now = pad;
    for (int t = 0; t < 60; ++t) { if (t == 10) now[3] = true; g.track(tipped); g.push(now); }
    EXPECT_NEAR(g.sag_[3], 0.008, 1e-6); EXPECT_NEAR(g.sag_[0], -0.008, 1e-6); EXPECT_NEAR(g.sag_[1], 0.0, 1e-9);
    g.finish();
    EXPECT_EQ(g.fire_sil_[3], 1) << "the silent toe's corner fell: the evidence a hold would release on";
    EXPECT_EQ(g.woke_sil_[3], 1); EXPECT_EQ(g.fire_woke_[3], 1) << "... and its pad read when the body came down on it";
    EXPECT_EQ(g.fire_pad_[1] + g.fire_pad_[2], 0) << "the corners on the line the body turned about did not move";
    EXPECT_NEAR(g.max_sil_[3], 0.008, 1e-6); EXPECT_NEAR(g.sum_sil_[3], 0.008, 1e-6);
    EXPECT_EQ(g.hist_sil_[2], 1) << "8 mm is booked between 5 and 10";
    EXPECT_EQ(g.max_lift_[0], 0.0) << "the lifted corner rose: its fall is none";
    // one tick of a wild attitude is filtered, not booked as a fall
    for (int t = 0; t < 10; ++t) g.track(level);
    g.start(1, toes, pad);
    for (int t = 0; t < 20; ++t) { g.track(t == 5 ? std::array<double, 3>{-0.05, 1.0, 0.05} : level); g.push(pad); }   // 10 mm for one tick: 3.3 mm through the filter
    g.finish();
    EXPECT_EQ(g.fire_sil_[3], 1) << "no new fire";
    g.start(2, toes, pad); g.track(tipped); g.push(pad); g.drop(); g.finish();
    EXPECT_EQ(g.n_lift_[2], 0) << "a step cut off by the stepper going idle is not booked";
}

TEST(LiftMargin, ALegWhoseCornerFallsAsksForMore_ACleanLiftGivesItBack_AndOffTheFloorIsMarginMinItself) {
    using ogma::stepper::Vec3f; using ogma::stepper::Phase;
    ogma::stepper::LiftMargin lm; ogma::stepper::SupportFloor floor; ogma::stepper::StepperInputs in;
    const std::array<Vec3f, 4> toes{Vec3f(-0.10f, -0.085f, 0.10f), Vec3f(0.10f, -0.085f, 0.10f), Vec3f(-0.10f, -0.085f, -0.10f), Vec3f(0.10f, -0.085f, -0.10f)};
    in.have_up_ = true; in.up_ = {0.0, 1.0, 0.0};
    // off: nothing moves, and min_for is margin_min_m bit for bit
    for (int t = 0; t < 30; ++t) lm.observe(t < 10 ? Phase::Shift : Phase::Lift, 3, toes, in, floor.leg_extra_);
    EXPECT_EQ(floor.leg_extra_[3], 0.0); EXPECT_EQ(lm.n_[3], 0);
    for (int i = -1; i < 5; ++i) EXPECT_EQ(floor.min_for(i), floor.margin_min_m_);
    lm.gain_ = 0.5; lm.fall_ok_m_ = 0.004; lm.max_m_ = 0.025; lm.ticks_ = 1;
    // leg 3 (at x 0.1, z -0.1) lifts and the body tips toward it: its corner falls 10 mm through the lift, swing and lowering
    const double a = 0.010 * std::sqrt(2.0) / 0.2;
    const std::array<double, 3> toward3{-a / std::sqrt(2.0), 1.0, a / std::sqrt(2.0)};   // x ux + z uz = -0.010: the corner above (0.1, -0.1) falls 10 mm (SagSense's sign)
    auto step = [&](int leg, const std::array<double, 3>& tilt) {
        in.up_ = {0.0, 1.0, 0.0};
        for (int t = 0; t < 5; ++t) lm.observe(Phase::Shift, leg, toes, in, floor.leg_extra_);
        for (int t = 0; t < 30; ++t) { in.up_ = t < 3 ? std::array<double, 3>{0.0, 1.0, 0.0} : tilt; lm.observe(t < 10 ? Phase::Lift : t < 20 ? Phase::Swing : Phase::Lower, leg, toes, in, floor.leg_extra_); }
        in.up_ = {0.0, 1.0, 0.0}; lm.observe(Phase::Shift, (leg + 1) % 4, toes, in, floor.leg_extra_);   // landed: the next leg's shift closes the step
    };
    step(3, toward3);
    EXPECT_EQ(lm.n_[3], 1); EXPECT_EQ(lm.tipped_[3], 1); EXPECT_NEAR(lm.last_[3], 0.010, 1e-6);
    EXPECT_NEAR(floor.leg_extra_[3], 0.5 * (0.010 - 0.004), 1e-6) << "the tipping leg asks for 3 mm more";
    EXPECT_NEAR(floor.min_for(3), floor.margin_min_m_ + 0.003, 1e-6);
    EXPECT_EQ(floor.leg_extra_[0], 0.0) << "only the leg that tipped";
    // the same tilt for leg 0 (at x -0.1, z 0.1): its corner RISES -- a lift that tips away is clean, and the floor stays 0
    step(0, toward3);
    EXPECT_EQ(lm.n_[0], 1); EXPECT_EQ(lm.tipped_[0], 0); EXPECT_EQ(floor.leg_extra_[0], 0.0);
    // clean lifts of leg 3 give its margin back, never below 0
    for (int k = 0; k < 4; ++k) step(3, {0.0, 1.0, 0.0});
    EXPECT_EQ(floor.leg_extra_[3], 0.0);
    // repeated tips saturate at max_m
    for (int k = 0; k < 20; ++k) step(3, toward3);
    EXPECT_NEAR(floor.leg_extra_[3], 0.025, 1e-9);
    // a step cut off by idle is not learned from
    const int64_t n3 = lm.n_[3];
    for (int t = 0; t < 10; ++t) lm.observe(Phase::Lift, 3, toes, in, floor.leg_extra_);
    lm.observe(Phase::Idle, -1, toes, in, floor.leg_extra_);
    EXPECT_EQ(lm.n_[3], n3);
}

TEST(YankSense, FreeSwingsTeachTheLevel_ABodyPulledDuringTheSwingFires_AndAFiredSwingTeachesNothing) {
    ogma::stepper::YankSense y; y.ratio_ = 3.0; y.min_deg_ = 3.0; y.ticks_ = 1; y.warm_ = 4;
    const std::array<double, 3> level{0.0, 1.0, 0.0};
    auto tilt = [](double deg) { const double r = deg / 57.29577951308232; return std::array<double, 3>{0.0, std::cos(r), std::sin(r)}; };
    // free swings that rock the body by 1 deg: the median learns ~1 deg, the threshold stays at the 3 deg floor
    for (int s = 0; s < 6; ++s) { y.track(level); y.start(); for (int t = 0; t < 10; ++t) { y.track(t < 5 ? tilt(1.0) : level); EXPECT_FALSE(y.push()); } y.finish(); }
    EXPECT_NEAR(y.med_, 1.0, 0.1); EXPECT_EQ(y.n_, 6); EXPECT_NEAR(y.threshold(), 3.0, 1e-9);
    // a swing in which the body is pulled 10 deg: it fires once, on the tick the error crosses, and does not teach the median
    y.track(level); y.start(); int fires = 0;
    for (int t = 0; t < 10; ++t) { y.track(t < 3 ? level : tilt(10.0)); if (y.push()) ++fires; }
    EXPECT_EQ(fires, 1); EXPECT_NEAR(y.peak_, 10.0, 1e-6);
    const double med = y.med_; y.finish();
    EXPECT_EQ(y.med_, med); EXPECT_EQ(y.n_, 6) << "a yanked swing is not a free swing";
    // the reference is the swing's own first tick: a body already tilted by the lift is not a yank
    y.track(tilt(6.0)); y.track(tilt(6.0)); y.start(); for (int t = 0; t < 10; ++t) { y.track(tilt(6.0)); EXPECT_FALSE(y.push()); }
    y.finish(); EXPECT_EQ(y.n_, 7);
    // the other witness (the current) marks the swing: it does not teach either
    y.start(); y.mark_fired(); y.finish(); EXPECT_EQ(y.n_, 7);
}

TEST(LiftMargin, PadReleaseSource_ALateReleaseAsksForMore_ACleanOneGivesBack_ASilentPadIsNotJudged) {
    using ogma::stepper::Vec3f; using ogma::stepper::Phase;
    ogma::stepper::LiftMargin lm; ogma::stepper::SupportFloor floor; ogma::stepper::StepperInputs in;
    lm.gain_ = 0.5; lm.max_m_ = 0.025; lm.source_ = 1; lm.release_ok_m_ = 0.012; lm.release_ticks_ = 2;
    in.have_contact_ = true; in.have_up_ = true;
    // one step of `leg`: a 30-tick lift rising 1 mm a tick from -0.085; the pad (read at the start if pad0) lets go at rise `rel`
    auto step = [&](int leg, bool pad0, double rel) {
        std::array<Vec3f, 4> toes{Vec3f(-0.10f, -0.085f, 0.10f), Vec3f(0.10f, -0.085f, 0.10f), Vec3f(-0.10f, -0.085f, -0.10f), Vec3f(0.10f, -0.085f, -0.10f)};
        in.contact_ = {1, 1, 1, 1}; if (!pad0) in.contact_[size_t(leg)] = 0;
        for (int t = 0; t < 3; ++t) lm.observe(Phase::Shift, leg, toes, in, floor.leg_extra_);
        for (int t = 0; t < 30; ++t) {
            toes[size_t(leg)].y = float(-0.085 + 0.001 * t);
            if (pad0) in.contact_[size_t(leg)] = (0.001 * t < rel) ? 1.0f : 0.0f;
            lm.observe(Phase::Lift, leg, toes, in, floor.leg_extra_);
        }
        for (int t = 0; t < 10; ++t) lm.observe(Phase::Swing, leg, toes, in, floor.leg_extra_);
    };
    step(3, true, 0.025);   // the toe followed the floor 25 mm: released at the tick 2 off-readings in
    EXPECT_EQ(lm.n_[3], 1); EXPECT_EQ(lm.tipped_[3], 1);
    EXPECT_NEAR(lm.last_[3], 0.026, 1e-6) << "the rise when the pad has read off for release_ticks";
    EXPECT_NEAR(floor.leg_extra_[3], 0.5 * (0.026 - 0.012), 1e-6) << "a late release asks for 7 mm more";
    step(3, true, 0.004);   // a clean release gives some back
    EXPECT_NEAR(lm.last_[3], 0.005, 1e-6); EXPECT_NEAR(floor.leg_extra_[3], 0.007 + 0.5 * (0.005 - 0.012), 1e-6);
    step(2, true, 1.0);     // never let go within the lift: the lift's whole rise is the error
    EXPECT_NEAR(lm.last_[2], 0.029, 1e-6); EXPECT_NEAR(floor.leg_extra_[2], std::min(0.025, 0.5 * (0.029 - 0.012)), 1e-6);
    const auto before = floor.leg_extra_[0];
    step(0, false, 0.0);    // a silent pad at the lift's start is not judged
    EXPECT_EQ(lm.n_[0], 0); EXPECT_EQ(lm.silent_[0], 1); EXPECT_EQ(floor.leg_extra_[0], before);
}

TEST(LiftMargin, StepEnergySource_ALoudStepAsksForMore_AQuietOneGivesBack_ScaleFree_TheTickObserverIsInert) {
    using ogma::stepper::Vec3f; using ogma::stepper::Phase;
    ogma::stepper::LiftMargin lm; ogma::stepper::SupportFloor floor; ogma::stepper::StepperInputs in;
    lm.gain_ = 0.004; lm.max_m_ = 0.010; lm.source_ = 2;
    in.have_up_ = true; in.up_ = {0.3, 0.9, 0.3};   // a tilted body: the fall source would read it, source 2 must not
    std::array<Vec3f, 4> toes{Vec3f(-0.10f, -0.085f, 0.10f), Vec3f(0.10f, -0.085f, 0.10f), Vec3f(-0.10f, -0.085f, -0.10f), Vec3f(0.10f, -0.085f, -0.10f)};
    for (int t = 0; t < 30; ++t) lm.observe(Phase::Lift, 2, toes, in, floor.leg_extra_);
    lm.observe(Phase::Idle, -1, toes, in, floor.leg_extra_);
    EXPECT_EQ(lm.n_[2], 0); EXPECT_EQ(floor.leg_extra_[2], 0.0) << "source 2 learns only from closed step windows";
    lm.energy(2, 0.30, 0.01, floor.leg_extra_);   // a yank: 30x the stance's backward level
    EXPECT_NEAR(floor.leg_extra_[2], 0.004 * (0.29 / 0.31), 1e-12); EXPECT_EQ(lm.tipped_[2], 1);
    const double after_loud = floor.leg_extra_[2];
    lm.energy(2, 0.001, 0.01, floor.leg_extra_);  // a quiet step gives some back
    EXPECT_NEAR(floor.leg_extra_[2], after_loud + 0.004 * (-0.009 / 0.011), 1e-12);
    ogma::stepper::LiftMargin a = lm, b = lm; auto ea = floor.leg_extra_, eb = floor.leg_extra_;
    a.energy(1, 0.05, 0.02, ea); b.energy(1, 5.0, 2.0, eb);
    EXPECT_NEAR(ea[1], eb[1], 1e-15) << "the same ratio, the same step: no constant tuned to the signal's scale";
    for (int k = 0; k < 10; ++k) lm.energy(0, 1.0, 0.0, floor.leg_extra_);
    EXPECT_NEAR(floor.leg_extra_[0], 0.010, 1e-15) << "saturates at max_m";
    lm.energy(0, 0.0, 0.0, floor.leg_extra_); EXPECT_EQ(lm.last_[0], 0.0) << "silence against silence is no error";
    ogma::stepper::LiftMargin off = lm; off.gain_ = 0.0; auto eo = floor.leg_extra_;
    off.energy(3, 1.0, 0.01, eo); EXPECT_EQ(eo, floor.leg_extra_) << "gain 0: nothing moves";
    ogma::stepper::LiftMargin held = lm; auto eh = floor.leg_extra_; eh[3] = 0.004;
    held.energy(3, 0.30, 0.01, eh, false); EXPECT_EQ(eh[3], 0.004) << "a waived margin: a loud step does not ask for more";
    EXPECT_EQ(held.held_[3], 1); EXPECT_EQ(held.tipped_[3], lm.tipped_[3] + 1) << "still counted as loud";
    held.energy(3, 0.001, 0.01, eh, false); EXPECT_LT(eh[3], 0.004) << "a quiet one still gives back";
    ogma::stepper::LiftMargin fall = lm; fall.source_ = 0; auto ef = floor.leg_extra_;
    fall.energy(3, 1.0, 0.01, ef); EXPECT_EQ(ef, floor.leg_extra_) << "another source ignores the energy";
}

TEST(ScaffoldPlanner, InnerRoom_TheMarginShiftKeepsTheOppositeToeOffItsInnerReach_AndOffTheSearchIsUntouched) {
    // the stance of the support deadlock's onset: the front-right toe (opposite the wave's first leg, the rear-left) drawn in
    // toward its hip, so the most forward margin-giving shift for the rear-left takes it close to its inner reach
    auto rig = [](double w) {
        auto r = std::make_unique<Rig>(); r->pl.plan_ = 1.0; r->pl.inner_room_w_ = w;
        const Vec3f hip = r->kin.hip1(1); Vec3f& t = r->ex.toe_tgt_[1];
        const double dx = t.x - hip.x, dz = t.z - hip.z, d = std::hypot(dx, dz), want = r->kin.p.reach_min_m + 0.016;
        t.x = float(hip.x + dx / d * want); t.z = float(hip.z + dz / d * want);
        return r;
    };
    auto margin_after = [](Rig& r, const StepIntent& in) {
        std::array<std::array<double, 2>, 3> t3{}; int kk = 0;
        for (int i = 0; i < 4; ++i) if (i != in.leg && kk < 3) { t3[size_t(kk)] = {double(r.ex.toe_tgt_[size_t(i)].x) - in.sx, double(r.ex.toe_tgt_[size_t(i)].z) - in.sz}; ++kk; }
        double a, b; return tri_margin(t3, double(r.in.support_[3]), double(r.in.support_[2]), a, b);
    };
    auto off = rig(0.0); const StepIntent io = off->pl.decide();
    ASSERT_EQ(io.kind, StepIntent::Plan);
    EXPECT_EQ(off->pl.inner_room_n_, 0) << "off, the instrument counts nothing";
    const double room_off = off->pl.inner_room(off->ex.toe_tgt_, io.leg, io.sx, io.sz);
    ASSERT_LT(room_off, off->pl.inner_room_cap_m_) << "the off plan leaves every toe its room anyway: the case tests nothing";
    auto on = rig(4.0); const StepIntent ion = on->pl.decide();   // well above 1: here a centimetre less forward buys ~3 mm of room (the tightest toe switches between the fronts)
    ASSERT_EQ(ion.kind, StepIntent::Plan); EXPECT_EQ(ion.leg, io.leg) << "the term ranks shifts, not turns";
    const double room_on = on->pl.inner_room(on->ex.toe_tgt_, ion.leg, ion.sx, ion.sz);
    EXPECT_GT(room_on, room_off + 1e-6) << "the chosen margin shift leaves the tucked toe more room";
    EXPECT_TRUE(on->pl.shift_feasible(ion.leg, on->ex.toe_tgt_, ion.sx, ion.sz));
    EXPECT_GE(margin_after(*on, ion), 0.005 + 0.005 - 1e-9) << "and still gives the leg its margin";
    EXPECT_EQ(on->pl.inner_room_n_, 1);
}

TEST(ScaffoldPlanner, Escape_InTheSupportDeadlockTheFreeLegLandsWhereAnotherRefusedLegCanLift_AndOffItIsUntouched) {
    // the block bench's pad-release seed 6, inside its loop (the front-right landed 122 times): the front-right is the one leg the
    // search steps; the wave's leg (the front-left) is refused and no front-right landing frees it, so off, it lands where it frees nothing
    auto rig = [](double esc) {
        auto r = std::make_unique<Rig>(); r->pl.plan_ = 1.0; r->pl.land_r_min_m_ = 0.07; r->pl.escape_ = esc;
        const float T[4][3] = {{-0.072f, -0.089f, 0.095f}, {0.109f, -0.067f, 0.132f}, {-0.072f, -0.079f, -0.088f}, {0.102f, -0.099f, -0.028f}};
        for (int i = 0; i < 4; ++i) r->ex.toe_tgt_[size_t(i)] = Vec3f(T[i][0], T[i][1], T[i][2]);
        r->in.support_[3] = 0.004f; r->in.support_[2] = 0.003f;
        r->pl.order_pos_ = 0;   // the wave's next leg is the front-left
        return r;
    };
    auto liftable_after = [](Rig& r, const StepIntent& in, int R) {   // can R lift (some feasible shift gives it the margin) once the step has landed
        auto t = r.ex.toe_tgt_; for (auto& q : t) { q.x -= float(in.sx); q.z -= float(in.sz); } t[size_t(in.leg)] = in.land;
        double sx, sz; return r.pl.best_margin_over_shifts(R, t, double(r.in.support_[3]), double(r.in.support_[2]), sx, sz, false) >= 0.01;
    };
    auto off = rig(0.0); const StepIntent io = off->pl.decide();
    ASSERT_EQ(io.kind, StepIntent::Plan); ASSERT_EQ(io.leg, 1) << "the case: only the front-right is stepped";
    EXPECT_EQ(off->pl.escape_n_, 0);
    ASSERT_FALSE(liftable_after(*off, io, 0) || liftable_after(*off, io, 2) || liftable_after(*off, io, 3)) << "the case: the step frees no other leg";
    auto on = rig(1.0); const StepIntent ion = on->pl.decide();
    ASSERT_EQ(ion.kind, StepIntent::Plan); EXPECT_EQ(ion.leg, 1);
    EXPECT_EQ(on->pl.escape_n_, 1);
    EXPECT_FALSE(liftable_after(*on, ion, 0)) << "the wave's leg is still refused (no landing frees it)";
    EXPECT_TRUE(liftable_after(*on, ion, 2) || liftable_after(*on, ion, 3)) << "the escape landing leaves the rear-left or the rear-right liftable";
    EXPECT_TRUE(on->pl.landing_ok(1, ion.land));
    EXPECT_EQ(on->pl.escape_pending_, on->pl.pred_leg_) << "and that leg is the one the plan expects next";
    // the step done (the shift walked, the toe landed; a substitute does not consume the wave's turn): the next decision steps the freed leg
    const int freed = on->pl.escape_pending_;
    for (auto& q : on->ex.toe_tgt_) { q.x -= float(ion.sx); q.z -= float(ion.sz); }
    on->ex.toe_tgt_[size_t(ion.leg)] = ion.land;
    const StepIntent nx = on->pl.decide();
    ASSERT_EQ(nx.kind, StepIntent::Plan); EXPECT_EQ(nx.leg, freed);
    EXPECT_EQ(on->pl.escape_next_[0], 1); EXPECT_EQ(on->pl.escape_next_[2], 0);
}

TEST(ScaffoldPlanner, Explore_ARefusedLegOpensAnEpisode_TheFreeLegLandsWhereThePlannerPredictsItMostMargin_TriedOnce_PredictionChecked) {
    // the escape's stance (block bench pad-release seed 6, inside its loop): the front-left is refused, the front-right steps
    auto rig = [](double ex) {
        auto r = std::make_unique<Rig>(); r->pl.plan_ = 1.0; r->pl.land_r_min_m_ = 0.07;
        r->pl.explore_ = ex; r->pl.explore_after_ = 1; r->pl.explore_bored_ = 0.0;
        const float T[4][3] = {{-0.072f, -0.089f, 0.095f}, {0.109f, -0.067f, 0.132f}, {-0.072f, -0.079f, -0.088f}, {0.102f, -0.099f, -0.028f}};
        for (int i = 0; i < 4; ++i) r->ex.toe_tgt_[size_t(i)] = Vec3f(T[i][0], T[i][1], T[i][2]);
        r->in.support_[3] = 0.004f; r->in.support_[2] = 0.003f;
        r->pl.order_pos_ = 0;   // the wave's next leg is the front-left
        return r;
    };
    auto after = [](Rig& r, const StepIntent& in) { auto t = r.ex.toe_tgt_; for (auto& q : t) { q.x -= float(in.sx); q.z -= float(in.sz); } t[size_t(in.leg)] = in.land; return t; };
    const double cx = 0.004, cz = 0.003;
    auto off = rig(0.0); const StepIntent io = off->pl.decide();
    ASSERT_EQ(io.kind, StepIntent::Plan); ASSERT_EQ(io.leg, 1);
    EXPECT_EQ(off->pl.ex_episodes_, 0); EXPECT_EQ(off->pl.ex_R_, -1);
    const double m_before = off->pl.explore_margin(0, off->ex.toe_tgt_, cx, cz, 0.0);
    const double m_off = off->pl.explore_margin(0, after(*off, io), cx, cz, 0.0);
    auto on = rig(1.0);
    const auto t0 = std::chrono::steady_clock::now(); const StepIntent ion = on->pl.decide(); const auto t1 = std::chrono::steady_clock::now();
    { auto o2 = rig(0.0); const auto u0 = std::chrono::steady_clock::now(); o2->pl.decide(); const auto u1 = std::chrono::steady_clock::now();
      std::printf("explore test: a decision with the hypothesis search %.2f ms, without %.2f ms\n", std::chrono::duration<double, std::milli>(t1 - t0).count(), std::chrono::duration<double, std::milli>(u1 - u0).count()); }
    ASSERT_EQ(ion.kind, StepIntent::Plan);
    EXPECT_EQ(on->pl.ex_episodes_, 1); EXPECT_EQ(on->pl.ex_R_, 0) << "the refused front-left opens the episode";
    ASSERT_EQ(on->pl.ex_hyps_, 1) << "and the free leg's landing is a hypothesis";
    EXPECT_NE(ion.leg, 0);
    EXPECT_TRUE(on->pl.landing_ok(ion.leg, ion.land)) << "bounded by the ordinary landing checks";
    const double m_hyp = on->pl.explore_margin(0, after(*on, ion), cx, cz, 0.0);
    EXPECT_GT(m_hyp, m_off + 1e-3) << "the hypothesis predicts the refused leg more margin than the ordinary landing";
    EXPECT_GT(m_hyp, m_before + 1e-3);
    EXPECT_NEAR(on->pl.ex_pred_m_, m_hyp, 1e-9);
    // the step done: the next decision checks the prediction against the margin the refused leg has now
    const int key0 = on->pl.ex_tried_.at(0);
    on->ex.toe_tgt_ = after(*on, ion);
    const StepIntent nx = on->pl.decide();
    ASSERT_EQ(nx.kind, StepIntent::Plan);
    EXPECT_EQ(on->pl.ex_err_n_, 1);
    EXPECT_NEAR(on->pl.ex_last_err_, 0.0, 1e-9) << "the world did as the geometry predicts here (a still body, the same centre of mass)";
    if (on->pl.ex_R_ == 0) { ASSERT_EQ(on->pl.ex_tried_.size(), 2u); EXPECT_NE(on->pl.ex_tried_[1], key0) << "a tried hypothesis is not tried again"; }
    else { EXPECT_EQ(nx.leg, 0); EXPECT_EQ(on->pl.ex_freed_, 1) << "or the refused leg is free and steps"; }
    std::printf("explore test: before %.4f ordinary %.4f hypothesis %.4f (leg %d, two %lld); next leg %d, freed %lld\n", m_before, m_off, m_hyp, ion.leg,
                (long long)on->pl.ex_two_, nx.leg, (long long)on->pl.ex_freed_);
}

TEST(ScaffoldPlanner, EscapeModel_TheEscapeDoesNotFreeALegTheModelVetoes_AndOffItStillDoes) {
    // the escape's case (the block bench's pad-release seed 6 stance), with the support model's margin for the leg the plain escape
    // frees far below the geometry's: the next decision refuses that leg (plan_model_margin), as on the robot (7 of 14 escapes)
    auto rig = [](double em, int veto) {
        auto r = std::make_unique<Rig>(); r->pl.plan_ = 1.0; r->pl.land_r_min_m_ = 0.07; r->pl.escape_ = 1.0; r->pl.escape_model_ = em;
        r->pl.plan_model_margin_ = 1.0;
        const float T[4][3] = {{-0.072f, -0.089f, 0.095f}, {0.109f, -0.067f, 0.132f}, {-0.072f, -0.079f, -0.088f}, {0.102f, -0.099f, -0.028f}};
        for (int i = 0; i < 4; ++i) r->ex.toe_tgt_[size_t(i)] = Vec3f(T[i][0], T[i][1], T[i][2]);
        r->in.support_[3] = 0.004f; r->in.support_[2] = 0.003f; r->in.support_[1] = 4.0f;
        for (int i = 0; i < 4; ++i) r->in.support_[size_t(10 + 5 * i)] = 0.05f;   // the model agrees with the geometry (never lowers a margin) ...
        if (veto >= 0) r->in.support_[size_t(10 + 5 * veto)] = -0.05f;          // ... except for the vetoed leg
        r->pl.order_pos_ = 0;
        return r;
    };
    auto step_done = [](Rig& r, const StepIntent& in) { for (auto& q : r.ex.toe_tgt_) { q.x -= float(in.sx); q.z -= float(in.sz); } r.ex.toe_tgt_[size_t(in.leg)] = in.land; };
    auto probe = rig(0.0, -1); const StepIntent ip = probe->pl.decide();   // which leg the plain escape frees, the model silent
    ASSERT_EQ(ip.kind, StepIntent::Plan); ASSERT_EQ(probe->pl.escape_n_, 1);
    const int F = probe->pl.escape_pending_; ASSERT_GE(F, 0);
    auto off = rig(0.0, F); const StepIntent io = off->pl.decide();
    ASSERT_EQ(io.kind, StepIntent::Plan); ASSERT_EQ(off->pl.escape_n_, 1);
    EXPECT_EQ(off->pl.escape_pending_, F) << "off, the escape judges by the geometry alone and frees the vetoed leg";
    step_done(*off, io); (void)off->pl.decide();
    EXPECT_EQ(off->pl.escape_next_[2], 1) << "and the next decision refuses it";
    auto on = rig(1.0, F); const StepIntent ion = on->pl.decide();
    ASSERT_EQ(ion.kind, StepIntent::Plan);
    EXPECT_NE(on->pl.escape_pending_, F) << "on, the escape does not free the leg the model vetoes";
    if (on->pl.escape_n_ == 1) {
        EXPECT_TRUE(on->pl.landing_ok(ion.leg, ion.land));
        step_done(*on, ion); const StepIntent nx = on->pl.decide();
        EXPECT_EQ(on->pl.escape_next_[2], 0) << "the leg it frees instead is not refused";
        EXPECT_EQ(on->pl.escape_next_[0], 1); EXPECT_EQ(nx.kind, StepIntent::Plan);
    }
    std::printf("escape_model test: plain escape frees %d; on: escape_n %lld pending %d\n", F, (long long)on->pl.escape_n_, on->pl.escape_pending_);
}


TEST(StepEnergy, GravityAloneIsSilent_ASlowSurgePassesAndABuzzDoesNot_TheWindowEndsByItsTail) {
    const double dt = 0.02, up_z = 0.1;   // a body pitched so its forward axis carries a tenth of gravity
    auto run = [&](double amp, double hz, int air_ticks, int ground_ticks, StepEnergy& e) {
        for (int k = 0; k < air_ticks + ground_ticks; ++k) {
            const double a = 9.81 * up_z + amp * std::sin(2.0 * M_PI * hz * k * dt);
            e.observe(a, up_z, k < air_ticks, 2, dt);
        }
    };
    StepEnergy quiet; run(0.0, 1.0, 100, 50, quiet);
    EXPECT_EQ(quiet.steps_, 1) << "one lift, one window";
    EXPECT_LT(quiet.last_ms_, 1e-9) << "gravity along the pitched axis is removed by the body's up";
    StepEnergy slow; run(1.0, 1.0, 150, 50, slow);
    StepEnergy buzz; run(1.0, 10.0, 150, 50, buzz);
    EXPECT_GT(slow.last_ms_, 0.3) << "a 1 Hz surge passes the 2 Hz low-pass (ms " << slow.last_ms_ << ")";
    EXPECT_LT(buzz.last_ms_, 0.03) << "a 10 Hz buzz does not (ms " << buzz.last_ms_ << ")";
    EXPECT_NEAR(slow.last_back_, 0.5 * slow.last_ms_, 0.15 * slow.last_ms_) << "a symmetric surge: half its energy backward";
    EXPECT_EQ(slow.last_leg_, 2);
    EXPECT_EQ(slow.last_n_, 150 + 25) << "the lift through 0.5 s after the landing";
    StepEnergy two;   // a second lift inside the tail closes the first window there
    for (int k = 0; k < 60; ++k) two.observe(9.81 * up_z, up_z, k < 40 || k >= 50, k < 40 ? 0 : 1, dt);
    EXPECT_EQ(two.steps_, 1); EXPECT_EQ(two.last_leg_, 0); EXPECT_EQ(two.last_n_, 50) << "40 air + 10 ground, then the next lift";
}


TEST(FaceRaise, FreeSwingsSetTheLevel_AStoppedSwingRaisesItsLeg_AClimbClearsIt_AStopAtFullRaiseIsRefused) {
    using ogma::stepper::FaceRaise;
    const double dt = 0.02;
    int64_t tick = 0, seq = 0, esteps = 0;
    // one front swing of `leg`: `air` ticks in the air at `amps` (the stance at 0.3 A), a touch `dh` above its lift-off, then its
    // step energy (`en` x the stance baseline) closes 10 ticks later
    auto swing = [&](FaceRaise& f, int leg, int air, double amps, double dh, double en) {
        for (int k = 0; k < 20; ++k) { f.sample(0.3); f.observe(++tick, false, false, leg, 0.0, seq, leg, true, 0.0, esteps, leg, 1.0, 1.0, dt); }
        for (int k = 0; k < air; ++k) { f.sample(amps); f.observe(++tick, false, true, leg, -0.08, seq, leg, true, 0.0, esteps, leg, 1.0, 1.0, dt); }
        ++seq; f.sample(0.3); f.observe(++tick, false, false, leg, -0.08, seq, leg, true, -0.08 + dh, esteps, leg, 1.0, 1.0, dt);
        for (int k = 0; k < 10; ++k) { f.sample(0.3); f.observe(++tick, false, false, leg, -0.08, seq, leg, true, -0.08 + dh, esteps, leg, 1.0, 1.0, dt); }
        ++esteps; f.observe(++tick, false, false, leg, -0.08, seq, leg, true, -0.08 + dh, esteps, leg, en, 1.0, dt);
    };
    FaceRaise off; swing(off, 0, 50, 0.4, 0.0, 0.6);
    EXPECT_EQ(off.judged_, 0) << "off: nothing is tracked";
    EXPECT_EQ(off.raise_[0], 0.0);

    FaceRaise f; f.step_m_ = 0.01; f.max_m_ = 0.02; f.warm_ = 4;
    for (int i = 0; i < 4; ++i) swing(f, i % 2, 50, 0.4, 0.0, 0.6);   // the warm-up: 1 s swings, 0.1 A over the stance, 0.6 x the stance's shake
    EXPECT_EQ(f.judged_, 4); EXPECT_EQ(f.flagged_, 0) << "the warm-up judges none";
    EXPECT_NEAR(f.medc_[0][1], 50 * dt, 3 * dt) << "the time's median from the warm-up (" << f.medc_[0][1] << " s)";
    EXPECT_NEAR(f.medc_[0][2], 0.6, 1e-9);
    swing(f, 0, 50, 0.4, 0.0, 0.6);
    EXPECT_EQ(f.flagged_, 0); EXPECT_EQ(f.raise_[0], 0.0) << "a free swing raises nothing";
    swing(f, 0, 120, 0.4, 0.0, 0.6);   // 2.4 s: the time witness
    EXPECT_EQ(f.flagged_, 1); EXPECT_EQ(f.by_dur_, 1); EXPECT_NEAR(f.raise_[0], 0.01, 1e-12) << "the stopped leg's next swings are raised";
    EXPECT_EQ(f.raise_[1], 0.0) << "per leg";
    swing(f, 0, 50, 0.4, 0.0, 6.0);    // 10 x the median shake
    EXPECT_EQ(f.by_en_, 1); EXPECT_NEAR(f.raise_[0], 0.02, 1e-12);
    swing(f, 0, 50, 1.2, 0.0, 0.6);    // a 0.9 A rise: the current witness, at the full raise
    EXPECT_EQ(f.by_cur_, 1); EXPECT_EQ(f.refused_[0], 1) << "a stop at the full raise is refused";
    EXPECT_NEAR(f.raise_[0], 0.02, 1e-12) << "never over max_m";
    swing(f, 0, 50, 0.4, 0.0, 0.6);
    EXPECT_NEAR(f.raise_[0], 0.02 - 0.25 * 0.01, 1e-12) << "a swing nothing flagged lowers the raise by decay x step";
    swing(f, 0, 120, 1.2, 0.03, 9.0);  // loud, but the toe landed 3 cm up: it climbed
    EXPECT_EQ(f.climbs_, 1); EXPECT_EQ(f.climbs_raised_, 1); EXPECT_EQ(f.raise_[0], 0.0) << "a climb clears the leg's raise";
    swing(f, 2, 120, 1.2, 0.0, 9.0);   // a rear leg is not judged (legs 3 = the front pair)
    EXPECT_EQ(f.raise_[2], 0.0); EXPECT_EQ(f.judged_, 9) << "4 warm-up + 5 judged; the climb is not judged and the rear leg not seen";
    // the snapshot: the medians and books are carried, the raise is the episode
    f.raise_[1] = 0.01;
    nlohmann::json k, e; f.save(k, e);
    FaceRaise g; g.step_m_ = 0.01; g.load(k, nullptr);
    EXPECT_EQ(g.medc_, f.medc_); EXPECT_EQ(g.judged_, f.judged_); EXPECT_EQ(g.raise_[1], 0.0) << "a carried brain starts with no raise";
    FaceRaise h; h.step_m_ = 0.01; h.load(k, &e);
    EXPECT_EQ(h.raise_[1], 0.01) << "an exact continuation keeps it";
}


TEST(FaceRaise, TheRaiseStopsAtTheReach_ALiftShortOfItIsNotAStopOnTime_TheRaisesOwnTimeIsNotCounted) {
    using ogma::stepper::FaceRaise;
    const double dt = 0.02;
    int64_t tick = 0, seq = 0, esteps = 0;
    auto swing = [&](FaceRaise& f, int air, double en, bool short_lift, double raise_dt, double cap) {
        for (int k = 0; k < 20; ++k) { f.sample(0.3); f.observe(++tick, false, false, 0, 0.0, seq, 0, true, 0.0, esteps, 0, 1.0, 1.0, dt); }
        for (int k = 0; k < air; ++k) { f.sample(0.4); f.observe(++tick, false, true, 0, -0.08, seq, 0, true, 0.0, esteps, 0, 1.0, 1.0, dt); }
        ++seq; f.observe(++tick, false, false, 0, -0.08, seq, 0, true, -0.08, esteps, 0, 1.0, 1.0, dt, short_lift, raise_dt, cap);
        ++esteps; f.observe(++tick, false, false, 0, -0.08, seq, 0, true, -0.08, esteps, 0, en, 1.0, dt);
    };
    FaceRaise f; f.step_m_ = 0.01; f.max_m_ = 0.04; f.warm_ = 2;
    swing(f, 50, 0.6, false, 0.0, 1.0); swing(f, 50, 0.6, false, 0.0, 1.0);
    swing(f, 50, 9.0, false, 0.0, 1.0);
    EXPECT_NEAR(f.raise_[0], 0.01, 1e-12);
    swing(f, 70, 0.6, false, 0.4, 1.0);   // 1.4 s of which 0.4 s is the raise's own: 1.0 s, a free swing
    EXPECT_EQ(f.by_dur_, 0) << "the raise's own time is not a stop";
    swing(f, 140, 0.6, true, 0.2, 0.012); // a lift that waited out its timeout short of the reach
    EXPECT_EQ(f.by_dur_, 0) << "a lift short of its reach is not a stop on time";
    const double r = f.raise_[0];
    swing(f, 50, 9.0, false, 0.0, 0.012); // a stop: the raise climbs only to the reach
    EXPECT_NEAR(f.raise_[0], 0.012, 1e-12) << "never past the reach (raise was " << r << ")";
    swing(f, 50, 9.0, false, 0.0, 0.012);
    EXPECT_EQ(f.refused_[0], 1) << "a stop at the reach is refused";
}


TEST(FaceRaise, TheHold_AClimbedRaiseSurvivesTheStepBackDown_ARearClimbReleasesIt_OffTheClimbClears) {
    using ogma::stepper::FaceRaise;
    const double dt = 0.02;
    int64_t tick = 0, seq = 0, esteps = 0;
    // one swing of `leg` lifting off at h0 and touching at h0 + dh, then its step energy `en` x the stance
    auto swing = [&](FaceRaise& f, int leg, int air, double en, double h0, double dh) {
        for (int k = 0; k < 20; ++k) { f.sample(0.3); f.observe(++tick, false, false, leg, h0, seq, leg, true, h0, esteps, leg, 1.0, 1.0, dt); }
        for (int k = 0; k < air; ++k) { f.sample(0.4); f.observe(++tick, false, true, leg, h0, seq, leg, true, h0, esteps, leg, 1.0, 1.0, dt); }
        ++seq; f.observe(++tick, false, false, leg, h0, seq, leg, true, h0 + dh, esteps, leg, 1.0, 1.0, dt);
        ++esteps; f.observe(++tick, false, false, leg, h0, seq, leg, true, h0 + dh, esteps, leg, en, 1.0, dt);
    };
    auto face = [&](FaceRaise& f) {   // warm up, then two stops raise leg 0 to 2 cm, then it climbs 3 cm
        swing(f, 0, 50, 0.6, -0.08, 0.0); swing(f, 1, 50, 0.6, -0.08, 0.0);
        swing(f, 0, 50, 9.0, -0.08, 0.0); swing(f, 0, 50, 9.0, -0.08, 0.0);
        EXPECT_NEAR(f.raise_[0], 0.02, 1e-12);
        swing(f, 0, 50, 9.0, -0.08, 0.03);
        EXPECT_EQ(f.climbs_, 1);
    };
    FaceRaise off; off.step_m_ = 0.01; off.warm_ = 2; face(off);
    EXPECT_EQ(off.raise_[0], 0.0) << "hold off: the climb clears the raise, as before";
    EXPECT_EQ(off.holds_, 0);

    FaceRaise f; f.step_m_ = 0.01; f.warm_ = 2; f.hold_n_ = 3; face(f);
    EXPECT_NEAR(f.raise_[0], 0.02, 1e-12) << "the climbed raise is held";
    EXPECT_EQ(f.holds_, 1); EXPECT_EQ(f.hold_left_[0], 3);
    swing(f, 0, 50, 0.6, -0.05, -0.03);   // the toe sets down on the floor again, a free swing
    EXPECT_NEAR(f.raise_[0], 0.02, 1e-12) << "a held raise does not decay";
    EXPECT_EQ(f.hold_left_[0], 2);
    swing(f, 2, 50, 0.6, -0.08, 0.0);     // a rear leg's flat step releases nothing
    EXPECT_NEAR(f.raise_[0], 0.02, 1e-12);
    swing(f, 3, 50, 0.6, -0.08, 0.03);    // a rear leg climbs: the body is crossing
    EXPECT_EQ(f.raise_[0], 0.0); EXPECT_EQ(f.hold_left_[0], 0); EXPECT_EQ(f.releases_, 1) << "a rear climb releases the hold";
    swing(f, 3, 50, 0.6, -0.05, 0.03);    // another rear climb with nothing held counts no release
    EXPECT_EQ(f.releases_, 1);

    FaceRaise g; g.step_m_ = 0.01; g.warm_ = 2; g.hold_n_ = 2; face(g);
    swing(g, 0, 50, 0.6, -0.05, 0.0); swing(g, 0, 50, 0.6, -0.05, 0.0);
    EXPECT_NEAR(g.raise_[0], 0.02, 1e-12); EXPECT_EQ(g.hold_expired_, 1) << "the hold runs out its swings";
    swing(g, 0, 50, 0.6, -0.05, 0.0);
    EXPECT_NEAR(g.raise_[0], 0.02 - 0.25 * 0.01, 1e-12) << "then decays as before";
}
