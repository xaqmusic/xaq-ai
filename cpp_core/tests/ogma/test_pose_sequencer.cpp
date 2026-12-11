// PoseSequencer: the shared FK on a published leg model, the IK, and the crawl's state machine on flat ground.
#include <functional>
#include <gtest/gtest.h>
#include <cmath>
#include "ogma/InProcessBus.hpp"
#include "ogma/modules/PoseSequencer.hpp"
#include "stepper_fixture.hpp"
namespace {
using ogma::PoseSequencer; using ogma::body::Vec3f;
using namespace stepper_test;
struct Fix {
    ogma::InProcessBus bus; PoseSequencer m; std::vector<float> out;
    Fix(ogma::ParamMap p = {}) {
        std::vector<std::string> acts; for (auto l : {"fl", "fr", "rl", "rr"}) for (auto j : {"hip1", "hip2", "knee"}) acts.push_back(std::string("action.") + l + "_" + j);
        p.emplace("gait_action_topics", ogma::ParamValue{acts});
        m.set_id("pose_sequencer"); m.on_setup(&bus, p);
        bus.subscribe("pose.targets", ogma::SubscriptionKind::Direct, [this](std::string_view, ogma::MessagePtr msg){ auto t = std::dynamic_pointer_cast<const ogma::ProprioToken>(msg); out.assign(t->values.data(), t->values.data() + t->values.size()); });
    }
    void run(uint64_t t, std::vector<float> contact, float margin = 0.03f, std::vector<float> up = {0, 1, 0}) {
        bus.begin_tick(t);
        bus.publish("reality.proprio.leg_model", pv(leg_model())); bus.publish("support.state", pv(support(margin))); bus.publish("terrain.patch", pv(flat_patch(-0.09f)));
        bus.publish("reality.proprio.up_body", pv(up)); bus.publish("reality.proprio.foot_contact", pv(contact));
        for (int k = 0; k < 12; ++k) { auto a = std::make_shared<ogma::ActionOut>(); a->accel = (k % 3 == 2) ? 0.5f : 0.0f; static const char* nm[12] = {"action.fl_hip1","action.fl_hip2","action.fl_knee","action.fr_hip1","action.fr_hip2","action.fr_knee","action.rl_hip1","action.rl_hip2","action.rl_knee","action.rr_hip1","action.rr_hip2","action.rr_knee"}; bus.publish(nm[k], a); }
        m.tick(t); bus.end_tick();
    }
};
}

TEST(PoseSequencer, EngageZeroPublishesZeroAndTheModelLoads) {
    Fix f; for (uint64_t t = 0; t < 20; ++t) f.run(t, {1, 1, 1, 1});
    ASSERT_EQ(f.out.size(), 13u); EXPECT_FLOAT_EQ(f.out[0], 0.0f);
    EXPECT_TRUE(f.m.model_ready()); EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle);
}

TEST(PoseSequencer, TheForwardKinematicsStandOnTheFloorAndTheInverseConverges) {
    Fix f; f.run(0, {1, 1, 1, 1});
    // the rest pose (knee u 0.3): the toes sit below the body and splayed to their corners
    for (int i = 0; i < 4; ++i) {
        const auto t = f.m.angles_of_u(i, {0.0, 0.0, 0.3});
        const Vec3f toe = f.m.toe_of(i, t);
        EXPECT_LT(toe.y, -0.05f) << "leg " << i; EXPECT_GT(std::fabs(toe.x), 0.07f); EXPECT_GT(std::fabs(toe.z), 0.07f);
        EXPECT_EQ(toe.x < 0, i == 0 || i == 2) << "legs 0 and 2 at -x"; EXPECT_EQ(toe.z > 0, i == 0 || i == 1) << "legs 0 and 1 forward";
        // a nearby target: the IK reaches it
        const Vec3f target(toe.x + 0.012f, toe.y + 0.02f, toe.z - 0.015f);
        auto a = t; bool done = false; int k = 0;
        for (; k < 40 && !done; ++k) done = f.m.ik_step(i, target, a);
        EXPECT_TRUE(done) << "leg " << i << " did not converge";
        const Vec3f got = f.m.toe_of(i, a);
        EXPECT_NEAR(got.x, target.x, 0.005); EXPECT_NEAR(got.y, target.y, 0.005); EXPECT_NEAR(got.z, target.z, 0.005);
        // and the round trip through action units is the identity within the ranges
        const auto u = f.m.u_of_angles(i, a); const auto back = f.m.angles_of_u(i, u);
        for (int j = 0; j < 3; ++j) EXPECT_NEAR(back[size_t(j)], a[size_t(j)], 1e-9);
    }
}

TEST(PoseSequencer, EngagedOnFlatGroundItCrawls_EveryLegStepsAndTheIkTracks) {
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}});
    std::vector<float> contact = {1, 1, 1, 1};
    std::vector<int> visited;
    for (uint64_t t = 0; t < 2500; ++t) {
        // the ground: a lowering toe touches when its target is at or below the floor (-0.09 in the body frame)
        const int leg = f.m.active_leg();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) {
            auto d = f.m.diag_snapshot(); const double y = d["toe_tgt"][leg][1].get<double>();
            contact[size_t(leg)] = y <= -0.09 ? 1.0f : 0.0f;
        }
        f.run(t, contact);
        if (leg >= 0 && (visited.empty() || visited.back() != leg)) visited.push_back(leg);
    }
    EXPECT_NEAR(f.m.engage_level(), 1.0f, 1e-6);
    int total = 0; for (int i = 0; i < 4; ++i) { EXPECT_GE(f.m.steps(i), 1) << "leg " << i << " never stepped"; total += f.m.steps(i); }
    EXPECT_GE(total, 4);
    auto d = f.m.diag_snapshot();
    EXPECT_LT(d["ik_err"].get<double>(), 0.015) << "the toes track their targets (moving targets lag by the step cap)";
    EXPECT_LE(d["shift_exhausted"].get<int>(), 2) << "with positive margins almost no shift is spent";
    EXPECT_EQ(d["deadlock_ticks"].get<int>(), 0);
    EXPECT_EQ(d["disengaged_tilt"].get<int>(), 0);
    // the commanded pose is published with the blend at 1 and within the action range
    ASSERT_EQ(f.out.size(), 13u); EXPECT_FLOAT_EQ(f.out[0], 1.0f);
    for (int k = 1; k < 13; ++k) { EXPECT_LE(f.out[size_t(k)], 1.0f); EXPECT_GE(f.out[size_t(k)], -1.0f); }
}

TEST(PoseSequencer, AToeThatMeetsSomethingMidSwingIsPutDownWhereItIs_AndAResetDropsToIdle) {
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}});
    std::vector<float> contact = {1, 1, 1, 1};
    // run until the first LIFT has the toe off the ground, then pretend it hits a wall: the flag comes back on in the air
    uint64_t t = 0; bool hit = false; int obstacle_before = 0;
    for (; t < 3000; ++t) {
        const int leg = f.m.active_leg(); const auto ph = f.m.phase();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (ph == PoseSequencer::Phase::Lift || ph == PoseSequencer::Phase::Swing)) {
            auto d = f.m.diag_snapshot(); const double y = d["toe_tgt"][leg][1].get<double>();
            contact[size_t(leg)] = (y > -0.06) ? 1.0f : 0.0f;   // once the toe is 2.5 cm up it "touches the wall": the flag returns
            if (ph == PoseSequencer::Phase::Swing) { hit = true; obstacle_before = d["obstacle_hits"].get<int>(); }
        }
        if (leg >= 0 && ph == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
        f.run(t, contact);
        if (f.m.diag_snapshot()["obstacle_hits"].get<int>() > 0) break;
    }
    auto d = f.m.diag_snapshot();
    EXPECT_GE(d["obstacle_hits"].get<int>(), 1) << "the swing must end on a contact in the air";
    EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Lower) << "and the toe is lowered where it is";
    // a reset event: the sequencer drops to idle with the blend at 0, then re-engages from the standing conditions
    f.bus.begin_tick(t + 1); auto ev = std::make_shared<ogma::EnvEvent>(); ev->name = "reset"; f.bus.publish("events.reset", ev); f.m.tick(t + 1); f.bus.end_tick();
    EXPECT_EQ(f.m.diag_snapshot()["resets_seen"].get<int>(), 1);
    EXPECT_LE(f.m.engage_level(), 0.1f) << "the blend dropped to zero on the reset (one ramp step may follow in the same tick)";
    EXPECT_TRUE(f.m.phase() == PoseSequencer::Phase::Idle || f.m.phase() == PoseSequencer::Phase::Settle) << "back to the start: idle, or already settling again from the standing conditions";
    for (uint64_t k = t + 2; k < t + 40; ++k) f.run(k, {1, 1, 1, 1});
    EXPECT_NE(f.m.phase(), PoseSequencer::Phase::Idle) << "re-engaged";
}

TEST(PoseSequencer, TheHeadingHoldTurnsThePlantedToesAgainstAYawError_AndTheOdometryIntegratesTheShift) {
    // a strong hold so the rotation dominates the shift's own motion within a few ticks
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}},
           {"heading_gain", ogma::ParamValue{5.0}}, {"yaw_rate_max", ogma::ParamValue{1.0}}});
    std::vector<float> contact = {1, 1, 1, 1}; std::vector<float> odom = {0.5f, 0.1f, 0.0f};
    // engage and settle with the body's yaw at 0; the odometry out passes the body's through until engaged
    std::vector<float> od_out;
    f.bus.subscribe("reality.proprio.odom_seq", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr msg){ auto t = std::dynamic_pointer_cast<const ogma::ProprioToken>(msg); od_out.assign(t->values.data(), t->values.data() + 3); });
    uint64_t t = 0;
    for (; t < 400 && f.m.phase() != PoseSequencer::Phase::Shift; ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
    ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Shift);
    EXPECT_NEAR(od_out[0], 0.5f, 1e-5); EXPECT_NEAR(od_out[1], 0.1f, 1e-5);
    // now the body reads a yaw of +0.2 (turned toward +x): during the shift a forward toe must move toward +x in the body frame
    auto d0 = f.m.diag_snapshot(); const double x_fl0 = d0["toe_tgt"][0][0].get<double>(), z_fl0 = d0["toe_tgt"][0][2].get<double>();
    odom[2] = 0.2f;
    for (int k = 0; k < 20 && f.m.phase() == PoseSequencer::Phase::Shift; ++k, ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
    auto d1 = f.m.diag_snapshot(); const double x_fl1 = d1["toe_tgt"][0][0].get<double>(), z_fl1 = d1["toe_tgt"][0][2].get<double>();
    EXPECT_NEAR(f.m.yaw_err(), 0.2, 1e-6);
    // the toe's bearing about the body's vertical swings toward +x: the body turns back toward -x
    const double b0 = std::atan2(x_fl0, z_fl0), b1 = std::atan2(x_fl1, z_fl1);
    EXPECT_GT(b1 - b0, 0.05) << "the front-left toe (at -x, +z) rotates toward +x so the body turns back toward -x";
    // the odometry advanced with the shift along the heading, not merely passing the body's through
    EXPECT_GT(f.m.odom_x(), 0.5) << "the body advanced over the toes";
}

TEST(PoseSequencer, ATurnTargetTurnsTheBodyAsAYawErrorWould_AndItsReadbackAppearsOnceSet) {
    // heading_offset -0.2 with the body at yaw 0 is the same error as the body at +0.2 with no target: the toes turn alike
    auto turn = [](double yaw, double offset, bool set_offset, nlohmann::json& d_end) {
        Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}},
               {"heading_gain", ogma::ParamValue{5.0}}, {"yaw_rate_max", ogma::ParamValue{1.0}}});
        std::vector<float> contact = {1, 1, 1, 1}; std::vector<float> odom = {0.5f, 0.1f, 0.0f};
        uint64_t t = 0;
        for (; t < 400 && f.m.phase() != PoseSequencer::Phase::Shift; ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
        EXPECT_FALSE(f.m.diag_snapshot().contains("heading")) << "no readback before a target is set (the default diag is unchanged)";
        if (set_offset) f.m.on_param_change("heading_offset", ogma::ParamValue{offset});
        odom[2] = float(yaw);
        for (int k = 0; k < 20 && f.m.phase() == PoseSequencer::Phase::Shift; ++k, ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
        d_end = f.m.diag_snapshot();
        return f.m.yaw_err();
    };
    nlohmann::json da, db;
    const double ea = turn(0.2, 0.0, false, da), eb = turn(0.0, -0.2, true, db);
    EXPECT_NEAR(ea, 0.2, 1e-6); EXPECT_NEAR(eb, 0.2, 1e-6);
    for (int i = 0; i < 4; ++i) for (int c : {0, 2})
        EXPECT_NEAR(da["toe_tgt"][i][c].get<double>(), db["toe_tgt"][i][c].get<double>(), 1e-6) << "leg " << i << " axis " << c;
    ASSERT_TRUE(db.contains("heading"));
    EXPECT_NEAR(db["heading"][0].get<double>(), -0.2, 1e-9);   // [target, yaw, reference, room skips]
    EXPECT_NEAR(db["heading"][2].get<double>(), 0.0, 1e-9);
    // a target past pi is wrapped
    Fix g; g.m.on_param_change("heading_offset", ogma::ParamValue{4.0});
    EXPECT_NEAR(std::get<double>(g.m.current_params().at("heading_offset")), 4.0 - 2 * M_PI, 1e-9);
}

TEST(PoseSequencer, TheRoomsSlackStopsTheTurnShortOfTheSectorEdge_AndZeroSlackIsTheGateAsBuilt) {
    // a large turn target with the room gate on: with slack the gate tests the turn carried further, so it stops turning
    // the toes earlier (more skipped ticks, less rotation) and leaves them inside their sectors rather than at the edge
    auto run = [](double slack, double& rot, int64_t& skips) {
        Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}},
               {"heading_gain", ogma::ParamValue{5.0}}, {"yaw_rate_max", ogma::ParamValue{3.0}}, {"advance_m", ogma::ParamValue{0.0}}, {"plan", ogma::ParamValue{0.0}}});
        std::vector<float> contact = {1, 1, 1, 1}; std::vector<float> odom = {0.5f, 0.1f, 0.0f};
        uint64_t t = 0;
        for (; t < 400 && f.m.phase() != PoseSequencer::Phase::Shift; ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
        const auto d0 = f.m.diag_snapshot(); const double a0 = std::atan2(d0["toe_tgt"][0][0].get<double>(), d0["toe_tgt"][0][2].get<double>());
        f.m.on_param_change("heading_room", ogma::ParamValue{1.0});
        if (slack > 0.0) f.m.on_param_change("heading_room_rad", ogma::ParamValue{slack});
        f.m.on_param_change("heading_offset", ogma::ParamValue{-1.2});
        for (int k = 0; k < 40 && f.m.phase() == PoseSequencer::Phase::Shift; ++k, ++t) { f.bus.begin_tick(t); f.bus.publish("reality.proprio.odom", pv(odom)); f.bus.end_tick(); f.run(t, contact); }
        const auto d = f.m.diag_snapshot(); const double a1 = std::atan2(d["toe_tgt"][0][0].get<double>(), d["toe_tgt"][0][2].get<double>());
        rot = std::fabs(a1 - a0); skips = int64_t(d["heading"][3].get<double>());
    };
    double r0, r1; int64_t s0, s1;
    run(0.0, r0, s0); run(0.3, r1, s1);
    EXPECT_GT(s1, s0) << "the slack makes the gate skip sooner";
    EXPECT_LT(r1, r0 - 0.05) << "and the toes turn less before it does (rad: " << r0 << " vs " << r1 << ")";
    Fix g; g.m.on_param_change("heading_room_rad", ogma::ParamValue{2.0});
    EXPECT_NEAR(std::get<double>(g.m.current_params().at("heading_room_rad")), 0.5, 1e-12) << "clamped";
    EXPECT_NEAR(std::get<double>(Fix().m.current_params().at("heading_room_rad")), 0.0, 1e-12) << "default off";
}

TEST(PoseSequencer, TheHoldKeepsACrawlInPlaceWhereItStarted_AndZeroIsTheSearchAsBuilt) {
    // the pose search with no advance commanded still walks (the wave's landings and shifts carry the body on); the hold
    // pulls each landing back by the body's drift, so the sequencer's own odometry stays nearer where it began
    auto drift = [](double w) {
        Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}},
               {"plan", ogma::ParamValue{1.0}}, {"advance_m", ogma::ParamValue{0.0}}, {"hold_w", ogma::ParamValue{w}}});
        std::vector<float> contact = {1, 1, 1, 1};
        for (uint64_t t = 0; t < 4000; ++t) {
            const int leg = f.m.active_leg();
            for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
            if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
            if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
            f.run(t, contact);
        }
        auto d = f.m.diag_snapshot();
        return std::make_pair(std::hypot(d["odom"][0].get<double>(), d["odom"][1].get<double>()), d["landings"].get<int64_t>());
    };
    const auto [d0, n0] = drift(0.0); const auto [d1, n1] = drift(1.0);
    EXPECT_GT(n1, 8) << "it still steps";
    EXPECT_LT(d1, 0.5 * d0) << "the hold keeps the body nearer its start (m: " << d0 << " off, " << d1 << " on)";
    Fix g; g.m.on_param_change("hold_w", ogma::ParamValue{-1.0});
    EXPECT_NEAR(std::get<double>(g.m.current_params().at("hold_w")), 0.0, 1e-12) << "clamped at 0";
    EXPECT_NEAR(std::get<double>(Fix().m.current_params().at("hold_w")), 0.0, 1e-12) << "default off";
    g.m.on_param_change("hold_back_m", ogma::ParamValue{-0.1});
    EXPECT_NEAR(std::get<double>(g.m.current_params().at("hold_back_m")), 0.0, 1e-12) << "the back-off clamped at 0";
    EXPECT_NEAR(std::get<double>(Fix().m.current_params().at("hold_back_m")), 0.0, 1e-12) << "the back-off default off";
}

TEST(PoseSequencer, ThePoseSearchCrawlsOnFlatGround_EveryLegStepsAndEveryPlanIsFeasible) {
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"plan", ogma::ParamValue{1.0}}});
    std::vector<float> contact = {1, 1, 1, 1};
    int plans_checked = 0;
    for (uint64_t t = 0; t < 2500; ++t) {
        const int leg = f.m.active_leg();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) {
            auto d = f.m.diag_snapshot(); const double y = d["toe_tgt"][leg][1].get<double>();
            contact[size_t(leg)] = y <= -0.09 ? 1.0f : 0.0f;
        }
        f.run(t, contact);
        if (f.m.phase() == PoseSequencer::Phase::Shift && (t % 50) == 0) {   // the planner, asked again from the standing geometry: a feasible step within its grid and the leg's reach
            int l; Vec3f L; double sx, sz, sc;
            if (f.m.plan_step(l, L, sx, sz, sc)) {
                ++plans_checked;
                EXPECT_GE(l, 0); EXPECT_LE(l, 3);
                EXPECT_LE(std::fabs(sx), 0.03 + 1e-9); EXPECT_GE(sz, -0.03 - 1e-9); EXPECT_LE(sz, 0.04 + 1e-9);
                const double hx = (l == 1 || l == 3) ? 0.0383 : -0.0383, hz = (l == 0 || l == 1) ? 0.033 : -0.033;
                const double r = std::hypot(L.x - hx, L.z - hz);
                EXPECT_GE(r, 0.06); EXPECT_LE(r, 0.14) << "the landing stays within the leg's reach";
            }
        }
    }
    EXPECT_GT(plans_checked, 3);
    int total = 0; for (int i = 0; i < 4; ++i) { EXPECT_GE(f.m.steps(i), 1) << "leg " << i << " never stepped"; total += f.m.steps(i); }
    EXPECT_GE(total, 4);
    auto d = f.m.diag_snapshot();
    EXPECT_GT(d["plans"].get<int>(), 0); EXPECT_EQ(d["plan_none"].get<int>(), 0) << "on flat ground the search always has a step";
    EXPECT_EQ(d["deadlock_ticks"].get<int>(), 0); EXPECT_EQ(d["disengaged_tilt"].get<int>(), 0);
    EXPECT_LT(d["ik_err"].get<double>(), 0.015);
}

TEST(PoseSequencer, TheMultiStartSolveLeavesTheWrongBranch_WhereTheSingleSeedSitsAtAStop) {
    Fix f({{"ik_multistart", ogma::ParamValue{1.0}}}); f.run(0, {1, 1, 1, 1});
    for (int leg = 0; leg < 4; ++leg) {
        // a reachable target: the toe of a knee-forward, femur-down pose, low under the hip
        const auto good = f.m.angles_of_u(leg, {0.1, -0.5, 0.1});
        const Vec3f target = f.m.toe_of(leg, good);
        // the single-seed solve from the folded-up branch (femur fully up, knee folded) is left far from it
        auto a_single = f.m.angles_of_u(leg, {0.1, 1.0, -1.0});
        for (int k = 0; k < 40; ++k) f.m.ik_step(leg, target, a_single);
        const double e_single = std::hypot(std::hypot(f.m.toe_of(leg, a_single).x - target.x, f.m.toe_of(leg, a_single).y - target.y), f.m.toe_of(leg, a_single).z - target.z);
        // the multi-start from the same seed reaches it
        auto a_multi = f.m.angles_of_u(leg, {0.1, 1.0, -1.0});
        for (int k = 0; k < 10; ++k) f.m.ik_solve(leg, target, a_multi, true);
        const Vec3f got = f.m.toe_of(leg, a_multi);
        const double e_multi = std::hypot(std::hypot(got.x - target.x, got.y - target.y), got.z - target.z);
        EXPECT_LT(e_multi, 0.004) << "leg " << leg << ": the multi-start did not reach the target (single-seed residual " << e_single << ")";
        EXPECT_LE(e_multi, e_single + 1e-9) << "leg " << leg;
    }
    auto d = f.m.diag_snapshot(); EXPECT_GT(d["branch_switches"].get<int>(), 0);
}

TEST(PoseSequencer, TheFrontDropHoldsTheFrontToesShallowerOnANoseUpBody) {
    // two sequencers on the same nose-up body (the up vector leaning back by 0.2 rad): with the front drop the FRONT toes' targets
    // sit higher by gain x (pitch - deadband), the rear toes' where the levelling alone puts them
    Fix a({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}});
    Fix b({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"front_drop_gain", ogma::ParamValue{0.2}}});
    const float s = std::sin(0.2f), c = std::cos(0.2f);
    for (uint64_t t = 0; t < 40; ++t) { a.run(t, {1, 1, 1, 1}, 0.03f, {0, c, s}); b.run(t, {1, 1, 1, 1}, 0.03f, {0, c, s}); }
    ASSERT_NE(a.m.phase(), PoseSequencer::Phase::Idle); ASSERT_NE(b.m.phase(), PoseSequencer::Phase::Idle);
    auto da = a.m.diag_snapshot(), db = b.m.diag_snapshot();
    const double expect = 0.2 * (0.2 - 0.05);
    EXPECT_NEAR(db["front_drop"].get<double>(), expect, 1e-3);
    for (int i = 0; i < 4; ++i) {
        const double ya = da["toe_tgt"][i][1].get<double>(), yb = db["toe_tgt"][i][1].get<double>(), z = da["toe_tgt"][i][2].get<double>();
        if (z > 0) EXPECT_NEAR(yb - ya, expect, 2e-3) << "front toe " << i; else EXPECT_NEAR(yb - ya, 0.0, 2e-3) << "rear toe " << i;
    }
}


TEST(PoseSequencer, TheExtensionMarginRefusesAShiftThatStraightensAPlantedLeg) {
    Fix f; f.run(0, {1, 1, 1, 1});
    // the slack: a straight knee (u 0) has none, a bent one (u 0.5) has centimetres; the plane estimate matches the true FK
    for (int leg = 0; leg < 4; ++leg) {
        for (double h2u : {-0.6, -0.3, 0.0}) {
            const Vec3f straight = f.m.toe_of(leg, f.m.angles_of_u(leg, {0.2, h2u, 0.0}));
            EXPECT_NEAR(f.m.ext_slack(leg, straight), 0.0, 0.003) << "leg " << leg << " hip2 u " << h2u;
            EXPECT_GT(f.m.ext_slack(leg, f.m.toe_of(leg, f.m.angles_of_u(leg, {0.2, h2u, 0.5}))), 0.02) << "leg " << leg;
        }
    }
    // a stance with the rear-left toe 1.5-2 cm short of full extension: a forward shift of 2 cm stretches it past a 1.5 cm margin
    const double hd[4][2] = {{-0.7071, 0.7071}, {0.7071, 0.7071}, {-0.7071, -0.7071}, {0.7071, -0.7071}};
    auto place = [&](int i, double r) { const double hx = (hd[i][0] > 0 ? 1 : -1) * 0.0383, hz = (hd[i][1] > 0 ? 1 : -1) * 0.033;
                                        return Vec3f(float(hx + hd[i][0] * r), -0.085f, float(hz + hd[i][1] * r)); };
    std::array<Vec3f, 4> toes{place(0, 0.08), place(1, 0.08), place(2, 0.08), place(3, 0.08)};
    double r2 = 0.08; while (r2 < 0.14 && f.m.ext_slack(2, place(2, r2)) > 0.019) r2 += 0.001;
    toes[2] = place(2, r2);
    const double s0 = f.m.ext_slack(2, toes[2]);
    ASSERT_GT(s0, 0.015); ASSERT_LT(s0, 0.02);
    ASSERT_TRUE(f.m.shift_feasible(1, toes, 0.0, 0.02)) << "with the margin off the forward shift is within the horizontal reach";
    f.m.on_param_change("ext_margin_m", ogma::ParamValue{0.015});
    EXPECT_FALSE(f.m.shift_feasible(1, toes, 0.0, 0.02)) << "the forward shift leaves the rear-left toe inside the margin";
    EXPECT_TRUE(f.m.shift_feasible(1, toes, 0.0, -0.01)) << "a backward shift bends it";
    EXPECT_TRUE(f.m.shift_feasible(2, toes, 0.0, 0.02)) << "the stretched leg's own lift is not refused by its own toe";
    toes[2] = place(2, r2 + 0.01);   // already inside the margin: a shift that does not stretch it further stays feasible
    ASSERT_LT(f.m.ext_slack(2, toes[2]), 0.015);
    EXPECT_TRUE(f.m.shift_feasible(1, toes, 0.0, -0.005));
    EXPECT_FALSE(f.m.shift_feasible(1, toes, 0.0, 0.005));
    EXPECT_GT(f.m.diag_snapshot()["ext_rejects"].get<int>(), 0);
}

TEST(PoseSequencer, TheLiftingLegFormHoldsTheLegAboutToLiftToTheMarginToo) {
    Fix f({{"ext_margin_m", ogma::ParamValue{0.015}}}); f.run(0, {1, 1, 1, 1});
    const double hd[4][2] = {{-0.7071, 0.7071}, {0.7071, 0.7071}, {-0.7071, -0.7071}, {0.7071, -0.7071}};
    auto place = [&](int i, double r) { const double hx = (hd[i][0] > 0 ? 1 : -1) * 0.0383, hz = (hd[i][1] > 0 ? 1 : -1) * 0.033;
                                        return Vec3f(float(hx + hd[i][0] * r), -0.085f, float(hz + hd[i][1] * r)); };
    std::array<Vec3f, 4> toes{place(0, 0.08), place(1, 0.08), place(2, 0.08), place(3, 0.08)};
    double r2 = 0.08; while (r2 < 0.14 && f.m.ext_slack(2, place(2, r2)) > 0.019) r2 += 0.001;
    toes[2] = place(2, r2);
    EXPECT_TRUE(f.m.shift_feasible(2, toes, 0.0, 0.02)) << "first form: the lifting toe is exempt";
    f.m.on_param_change("ext_lifting", ogma::ParamValue{1.0});
    EXPECT_FALSE(f.m.shift_feasible(2, toes, 0.0, 0.02)) << "held to the full margin, its own forward shift stretches it past";
    EXPECT_TRUE(f.m.shift_feasible(2, toes, 0.0, -0.01)) << "a backward shift bends it";
    f.m.on_param_change("ext_lifting", ogma::ParamValue{0.3});   // the floor 4.5 mm: a short forward shift is allowed, a long one is not
    EXPECT_TRUE(f.m.shift_feasible(2, toes, 0.0, 0.005));
    EXPECT_FALSE(f.m.shift_feasible(2, toes, 0.0, 0.03));
    EXPECT_GT(f.m.diag_snapshot()["ext_lift_rejects"].get<int>(), 0);
    f.m.on_param_change("ext_margin_m", ogma::ParamValue{0.0});
    EXPECT_TRUE(f.m.shift_feasible(2, toes, 0.0, 0.02)) << "with the margin off the switch does nothing";
}

TEST(PoseSequencer, TheOverdueLegCrawlsOnFlatGround_EveryLegStepsAndNoDecisionIsEmpty) {
    // the pose search with the overdue protection and the urgent jump (at a slack threshold that fires on flat ground): it still
    // crawls with every leg stepping, never runs out of a step, and publishes its counters and the skip reasons
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}},
           {"plan", ogma::ParamValue{1.0}}, {"overdue", ogma::ParamValue{1.0}}, {"ext_urgent_m", ogma::ParamValue{0.035}}});
    std::vector<float> contact = {1, 1, 1, 1};
    for (uint64_t t = 0; t < 2500; ++t) {
        const int leg = f.m.active_leg();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
        f.run(t, contact);
    }
    int lo = 1 << 30, hi = 0; for (int i = 0; i < 4; ++i) { EXPECT_GE(f.m.steps(i), 1) << "leg " << i << " never stepped"; lo = std::min(lo, f.m.steps(i)); hi = std::max(hi, f.m.steps(i)); }
    EXPECT_LE(hi, 2 * lo + 2) << "a jump does not starve the wave: one per turn";
    auto d = f.m.diag_snapshot();
    EXPECT_EQ(d["plan_none"].get<int>(), 0); EXPECT_EQ(d["deadlock_ticks"].get<int>(), 0);
    ASSERT_TRUE(d.contains("overdue")); ASSERT_EQ(d["overdue"].size(), 4u); ASSERT_EQ(d["skip_nomargin"].size(), 4u);
    EXPECT_GT(d["overdue"][2].get<int>() + d["overdue"][3].get<int>(), 0) << "at 3.5 cm the urgent rule is consulted on flat ground";
}

TEST(PoseSequencer, TheBlockerMirrorsTheShiftTest_ARefusalExactlyWhereTheTestRefuses) {
    Fix f; f.run(0, {1, 1, 1, 1});
    const double hd[4][2] = {{-0.7071, 0.7071}, {0.7071, 0.7071}, {-0.7071, -0.7071}, {0.7071, -0.7071}};
    auto place = [&](int i, double r, double turn) { const double hx = (hd[i][0] > 0 ? 1 : -1) * 0.0383, hz = (hd[i][1] > 0 ? 1 : -1) * 0.033;
                                                     const double c = std::cos(turn), s = std::sin(turn), dx = hd[i][0] * c - hd[i][1] * s, dz = hd[i][0] * s + hd[i][1] * c;
                                                     return Vec3f(float(hx + dx * r), -0.085f, float(hz + dz * r)); };
    int n = 0, refused = 0; std::array<int, 7> by{};
    for (double margin : {0.0, 0.02}) {
        f.m.on_param_change("ext_margin_m", ogma::ParamValue{margin});
        for (int k = 0; k < 6; ++k) {   // stances from compact to stretched, some toes turned toward their sector's edge
            std::array<Vec3f, 4> toes{place(0, 0.065 + 0.012 * k, 0.3), place(1, 0.09, -0.2 * k / 5.0), place(2, 0.07 + 0.012 * k, 0.0), place(3, 0.13 - 0.01 * k, 0.6)};
            for (int lifting = 0; lifting < 4; ++lifting)
                for (int ix = -3; ix <= 3; ++ix) for (int iz = -3; iz <= 4; ++iz) {
                    int toe; const int r = f.m.shift_refusal(lifting, toes, ix * 0.01, iz * 0.01, toe);
                    EXPECT_EQ(r == 0, f.m.shift_feasible(lifting, toes, ix * 0.01, iz * 0.01)) << "stance " << k << " lifting " << lifting << " shift " << ix << "," << iz;
                    if (r != 0) { EXPECT_GE(toe, 0); EXPECT_LE(toe, 3); ++refused; ++by[size_t(r)]; }
                    ++n;
                }
        }
    }
    EXPECT_GT(refused, 0); EXPECT_LT(refused, n);
    EXPECT_GT(by[1] + by[2], 0) << "reach refusals exercised"; EXPECT_GT(by[4], 0) << "sector refusals exercised"; EXPECT_GT(by[5], 0) << "extension refusals exercised";
}

TEST(PoseSequencer, NextLegLiftableFirst_TheSearchStrandsTheNextLegNoMoreOftenAndStillCrawls) {
    auto crawl = [](double on) {
        auto f = std::make_unique<Fix>(ogma::ParamMap{{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}},
                                                      {"belly_topic", ogma::ParamValue{std::string("")}}, {"plan", ogma::ParamValue{1.0}}, {"plan_next_first", ogma::ParamValue{on}}});
        std::vector<float> contact = {1, 1, 1, 1};
        for (uint64_t t = 0; t < 2500; ++t) {
            const int leg = f->m.active_leg();
            for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
            if (leg >= 0 && (f->m.phase() == PoseSequencer::Phase::Lift || f->m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
            if (leg >= 0 && f->m.phase() == PoseSequencer::Phase::Lower) { auto d = f->m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
            f->run(t, contact);
        }
        return f;
    };
    auto off = crawl(0.0), on = crawl(1.0);
    for (int i = 0; i < 4; ++i) EXPECT_GE(on->m.steps(i), 1) << "leg " << i << " never stepped";
    auto d0 = off->m.diag_snapshot(), d1 = on->m.diag_snapshot();
    EXPECT_EQ(d1["plan_none"].get<int>(), 0); EXPECT_EQ(d1["deadlock_ticks"].get<int>(), 0);
    const int lift_on = d1["next_lift"][0].get<int>(), strand_on = d1["next_lift"][1].get<int>(), strand_off = d0["next_lift"][1].get<int>();
    EXPECT_GT(lift_on, 0);
    EXPECT_LE(strand_on, strand_off) << "with the lever the search strands the next leg no more often";
}

TEST(PoseSequencer, ThePlanDriftChecksEveryPredictionAndItsCountsAddUp) {
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"plan", ogma::ParamValue{1.0}}});
    std::vector<float> contact = {1, 1, 1, 1};
    for (uint64_t t = 0; t < 2500; ++t) {
        const int leg = f.m.active_leg();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
        f.run(t, contact);
    }
    auto d = f.m.diag_snapshot(); auto dr = d["drift"]; auto dc = d["drift_cause"];
    EXPECT_GT(dr[0].get<int>(), 3) << "the predictions are checked";
    EXPECT_EQ(dr[1].get<int>() + dr[3].get<int>(), dr[0].get<int>());
    EXPECT_LE(dr[2].get<int>(), dr[1].get<int>());
    EXPECT_LE(dc[3].get<int>(), dr[2].get<int>());
    EXPECT_GE(d["drift_mag_all"][0].get<double>(), 0.0);
}

TEST(PoseSequencer, TheRelocationTagClosesAtEveryTouch_TheRulesSumToTheLandingsOffset) {
    // an obstacle-free flat crawl with the edge move and a reach that clamps: every landing's offset from where its step set out
    // is the sum of the tagged moves, and the counts add up
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"plan", ogma::ParamValue{1.0}}});
    std::vector<float> contact = {1, 1, 1, 1};
    for (uint64_t t = 0; t < 2500; ++t) {
        const int leg = f.m.active_leg();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
        f.run(t, contact);
    }
    auto d = f.m.diag_snapshot(); auto n = d["reloc_n"];
    EXPECT_GT(n[0].get<int>(), 3) << "landings are tracked";
    EXPECT_EQ(n[1].get<int>() + n[2].get<int>() + n[3].get<int>(), n[0].get<int>());
    EXPECT_GT(n[1].get<int>(), 0) << "the pose search plans steps";
    EXPECT_LT(d["reloc_resid"].get<double>(), 1e-5) << "every move of a landing is tagged";
    int top = 0; for (auto const& v : d["reloc_top"]) top += v.get<int>();
    EXPECT_LE(top, n[4].get<int>());
    double sum = 0.0; for (auto const& v : d["reloc_sum"]) sum += v.get<double>();
    EXPECT_GE(sum + 1e-9, d["reloc_off"].get<double>()) << "the offsets are no larger than the moves that made them";
    // the drift instrument's landed-toe offset is the same quantity, so they agree on planned landings
    EXPECT_GE(d["drift_mag_all"][0].get<double>(), 0.0);
}

TEST(PoseSequencer, ThePrunesOffSwitchesTakeTheirRuleOut_TheObstacleReflexAndTheSettle) {
    // the obstacle reflex off: a toe stopped in the air is not lowered where it is (the same wall as the reflex's own test)
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"obstacle_ticks", ogma::ParamValue{int64_t{0}}}});
    std::vector<float> contact = {1, 1, 1, 1}; int swings = 0;
    for (uint64_t t = 0; t < 3000; ++t) {
        const int leg = f.m.active_leg(); const auto ph = f.m.phase();
        for (int i = 0; i < 4; ++i) contact[size_t(i)] = 1.0f;
        if (leg >= 0 && (ph == PoseSequencer::Phase::Lift || ph == PoseSequencer::Phase::Swing)) {
            auto d = f.m.diag_snapshot(); contact[size_t(leg)] = (d["toe_tgt"][leg][1].get<double>() > -0.06) ? 1.0f : 0.0f; swings += ph == PoseSequencer::Phase::Swing;
        }
        if (leg >= 0 && ph == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f; }
        f.run(t, contact);
    }
    EXPECT_GT(swings, 0);
    EXPECT_EQ(f.m.diag_snapshot()["obstacle_hits"].get<int>(), 0) << "with obstacle_ticks 0 the reflex never fires";
    // the settle off: the crawl starts without the slide (no settle ticks beyond the ten-tick wait)
    Fix g({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"settle", ogma::ParamValue{0.0}}});
    for (uint64_t t = 0; t < 200; ++t) g.run(t, {1, 1, 1, 1});
    EXPECT_LE(g.m.diag_snapshot()["settle_ticks"].get<int>(), 12);
    EXPECT_NE(g.m.phase(), PoseSequencer::Phase::Settle);
}

TEST(PoseSequencer, TheStepOutcomeIsPublishedOncePerLanding_AndTheDiagCarriesTheRoom) {
    Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}},
           {"belly_topic", ogma::ParamValue{std::string("")}}, {"outcome_topic", ogma::ParamValue{std::string("step.outcome")}}});
    int published = 0; float last_seq = 0.0f;
    f.bus.subscribe("step.outcome", ogma::SubscriptionKind::Direct, [&](std::string_view, ogma::MessagePtr msg) {
        auto t = std::dynamic_pointer_cast<const ogma::ProprioToken>(msg); ASSERT_EQ(int(t->values.size()), ogma::stepper::StepOutcome::kFloats);
        EXPECT_EQ(t->values[0], last_seq + 1.0f) << "one record per landing, in order"; last_seq = t->values[0]; ++published; });
    std::vector<float> contact = {1, 1, 1, 1};
    for (uint64_t t = 0; t < 2500; ++t) {
        const int leg = f.m.active_leg(); contact = {1, 1, 1, 1};
        if (leg >= 0 && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing)) contact[size_t(leg)] = 0.0f;
        if (leg >= 0 && f.m.phase() == PoseSequencer::Phase::Lower) { auto d = f.m.diag_snapshot(); contact[size_t(leg)] = d["toe_tgt"][leg][1].get<double>() < -0.087 ? 1.0f : 0.0f; }
        f.run(t, contact);
    }
    int total = 0; for (int i = 0; i < 4; ++i) total += f.m.steps(i);
    EXPECT_GT(total, 4); EXPECT_EQ(published, total);
    auto d = f.m.diag_snapshot();
    ASSERT_EQ(d["room"].size(), 4u); ASSERT_EQ(d["room"][0].size(), 5u);
    for (int i = 0; i < 4; ++i) { EXPECT_GT(d["room"][i][3].get<double>(), 0.0) << "hip1 inside its stops"; EXPECT_LE(d["room"][i][1].get<double>(), 1.0); }
    EXPECT_EQ(d["outcome"][0].get<double>(), double(total));
}

// ---- the hand-back from a stand (2026-11-19) ----
namespace {
// the test's ground: a toe in the air has no contact; a toe coming down touches at the floor (-0.09 in the body frame)
std::vector<float> ground_contact(Fix& f) {
    std::vector<float> c = {1, 1, 1, 1}; const int leg = f.m.active_leg(); const auto ph = f.m.phase();
    if (leg >= 0 && (ph == PoseSequencer::Phase::Lift || ph == PoseSequencer::Phase::Swing)) c[size_t(leg)] = 0.0f;
    if (leg >= 0 && (ph == PoseSequencer::Phase::Lower || ph == PoseSequencer::Phase::Return)) c[size_t(leg)] = f.m.diag_snapshot()["toe_tgt"][leg][1].get<double>() <= -0.09 ? 1.0f : 0.0f;
    return c;
}
// crawl until a toe is in the air mid-swing; returns the tick reached
uint64_t crawl_to_a_swing(Fix& f, uint64_t t0 = 0) {
    uint64_t t = t0; int in_swing = 0;
    for (; t < t0 + 3000; ++t) { f.run(t, ground_contact(f)); if (f.m.phase() == PoseSequencer::Phase::Swing && ++in_swing >= 5) break; }
    return t + 1;
}
ogma::ParamMap hb_params(double stand) {
    return {{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{10}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}}, {"belly_topic", ogma::ParamValue{std::string("")}}, {"handback_stand", ogma::ParamValue{stand}}};
}
}

TEST(PoseSequencer, HandbackStandOff_TheLegsGoBackFromWhereverTheCrawlIs) {
    Fix f(hb_params(0.0));
    uint64_t t = crawl_to_a_swing(f); ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Swing);
    f.m.on_param_change("engage", ogma::ParamValue{0.0});
    f.run(t, ground_contact(f));
    EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle) << "off: idle on the next tick, a toe still in the air";
    EXPECT_LT(f.m.engage_level(), 1.0f);
    EXPECT_FALSE(f.m.diag_snapshot().contains("handback")) << "the default diag is unchanged";
}

TEST(PoseSequencer, HandbackStandOne_TheToeComesDownAndTheToesGoToTheirPlacesBeforeTheBlendRampsOut) {
    Fix f(hb_params(1.0));
    uint64_t t = crawl_to_a_swing(f); ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Swing);
    const int leg = f.m.active_leg(); ASSERT_GE(leg, 0);
    f.m.on_param_change("engage", ogma::ParamValue{0.0});
    int ret_ticks = 0; bool lowered_seen = false;
    for (int k = 0; k < 600 && (k == 0 || f.m.phase() != PoseSequencer::Phase::Idle); ++k, ++t) {
        f.run(t, ground_contact(f));
        if (f.m.phase() == PoseSequencer::Phase::Return) { ++ret_ticks; EXPECT_FLOAT_EQ(f.m.engage_level(), 1.0f) << "the sequencer holds the legs until it stands"; if (f.m.active_leg() < 0) lowered_seen = true; }
    }
    ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Idle);
    EXPECT_GT(ret_ticks, 10); EXPECT_TRUE(lowered_seen);
    auto d = f.m.diag_snapshot();
    ASSERT_TRUE(d.contains("handback"));
    EXPECT_EQ(d["handback"][0].get<double>(), 1.0); EXPECT_EQ(d["handback"][2].get<double>(), 0.0) << "it arrived, no timeout"; EXPECT_EQ(d["handback"][3].get<double>(), 1.0) << "one toe was lowered";
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(d["toe_tgt"][i][0].get<double>(), d["neutral"][i][0].get<double>(), 1e-4) << "toe " << i;
        EXPECT_NEAR(d["toe_tgt"][i][2].get<double>(), d["neutral"][i][1].get<double>(), 1e-4) << "toe " << i;
        EXPECT_NEAR(d["toe_tgt"][i][1].get<double>(), d["toe_tgt"][0][1].get<double>(), 0.012) << "the four toes stand at one height on a flat floor (toe " << i << ")";
    }
    // only now the blend ramps out, over engage_ramp_ticks
    for (int k = 0; k < 12; ++k, ++t) f.run(t, {1, 1, 1, 1});
    EXPECT_FLOAT_EQ(f.m.engage_level(), 0.0f);
}

TEST(PoseSequencer, HandbackStandTwo_TheStandIsTheRhythmsOwnPose_LearnedFromItsCommand) {
    auto p = hb_params(2.0); p["engage"] = ogma::ParamValue{0.0};
    Fix f(p);
    uint64_t t = 0; for (; t < 150; ++t) f.run(t, {1, 1, 1, 1});   // the rhythm drives (the fixture's command: knees at 0.5, hips at 0)
    f.m.on_param_change("engage", ogma::ParamValue{1.0});
    t = crawl_to_a_swing(f, t); ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Swing);
    f.m.on_param_change("engage", ogma::ParamValue{0.0});
    for (int k = 0; k < 600 && (k == 0 || f.m.phase() != PoseSequencer::Phase::Idle); ++k, ++t) f.run(t, ground_contact(f));
    ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Idle);
    auto d = f.m.diag_snapshot();
    EXPECT_EQ(d["handback"][2].get<double>(), 0.0) << "it arrived";
    EXPECT_GE(d["handback"][5].get<double>(), 100.0) << "the pose was learned while the rhythm drove";
    ASSERT_EQ(f.out.size(), 13u);
    for (int k = 0; k < 12; ++k) EXPECT_NEAR(f.out[size_t(1 + k)], (k % 3 == 2) ? 0.5f : 0.0f, 0.08f) << "joint " << k << ": the pose handed back is the one the rhythm commands";
}

TEST(PoseSequencer, HandbackStand_ABodyGoingOverIsHandedBackAtOnce) {
    Fix f(hb_params(1.0));
    uint64_t t = crawl_to_a_swing(f); ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Swing);
    f.m.on_param_change("engage", ogma::ParamValue{0.0});
    f.run(t++, ground_contact(f)); ASSERT_EQ(f.m.phase(), PoseSequencer::Phase::Return);
    f.run(t++, ground_contact(f), 0.03f, {0.8f, 0.6f, 0.0f});   // the body's up at 53 deg from vertical: past tilt_disengage
    EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle) << "the return does not hold the legs of a body going over";
}

// THE SELECTION'S AUTHORITY (2026-11-20): engage_topic is followed only with engage_follow 1.
TEST(PoseSequencer, EngageTopicInShadow_TheWantIsHeardAndNotFollowed) {
    ogma::ParamMap p = hb_params(0.0); p["engage"] = ogma::ParamValue{0.0}; p["engage_topic"] = ogma::ParamValue{std::string("select.walker")};
    Fix f(p);
    auto want = std::make_shared<ogma::ProprioToken>(); want->values.resize(1); want->values[0] = 1.0f;
    for (uint64_t t = 0; t < 200; ++t) { f.bus.begin_tick(t); f.bus.publish("select.walker", want); f.bus.end_tick(); f.run(t, ground_contact(f)); }
    EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle); EXPECT_EQ(f.m.engage_level(), 0.0f);
    const auto d = f.m.diag_snapshot(); ASSERT_TRUE(d.contains("follow"));
    EXPECT_EQ(d["follow"][1].get<double>(), 1.0) << "heard"; EXPECT_EQ(d["follow"][2].get<double>(), 0.0) << "not followed";
}
TEST(PoseSequencer, EngageFollow_TheSelectionTakesAndGivesBackTheLegs) {
    ogma::ParamMap p = hb_params(0.0); p["engage"] = ogma::ParamValue{0.0}; p["engage_topic"] = ogma::ParamValue{std::string("select.walker")}; p["engage_follow"] = ogma::ParamValue{1.0};
    Fix f(p);
    auto want = std::make_shared<ogma::ProprioToken>(); want->values.resize(1); want->values[0] = 1.0f;
    uint64_t t = 0;
    for (; t < 200; ++t) { f.bus.begin_tick(t); f.bus.publish("select.walker", want); f.bus.end_tick(); f.run(t, ground_contact(f)); }
    EXPECT_NE(f.m.phase(), PoseSequencer::Phase::Idle) << "the sequencer has the legs"; EXPECT_GT(f.m.engage_level(), 0.9f);
    want = std::make_shared<ogma::ProprioToken>(); want->values.resize(1); want->values[0] = 0.0f;
    for (; t < 400; ++t) { f.bus.begin_tick(t); f.bus.publish("select.walker", want); f.bus.end_tick(); f.run(t, ground_contact(f)); }
    EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle); EXPECT_EQ(f.m.engage_level(), 0.0f);
    EXPECT_EQ(f.m.diag_snapshot()["follow"][2].get<double>(), 2.0) << "two sets: on, off";
}

// ---- THE TEMPO (2026-11-21): one handle over the five rates ----
namespace { double steps_of(Fix& f) { const auto d = f.m.diag_snapshot(); double n = 0; for (auto const& v : d["steps"]) n += v.get<double>(); return n; } }   // the snapshot is held: a range-for over a temporary's member reads freed memory
TEST(PoseSequencer, Tempo_TwoIsTheFiveRatesDoubled_AndTheConfigsRatesAreReportedAsGiven) {
    ogma::ParamMap pa = hb_params(0.0); pa["lower_fast_v_mps"] = ogma::ParamValue{0.15}; pa["tempo"] = ogma::ParamValue{2.0};
    ogma::ParamMap pb = hb_params(0.0);
    pb["shift_v_mps"] = ogma::ParamValue{0.06}; pb["lift_v_mps"] = ogma::ParamValue{0.20}; pb["swing_v_mps"] = ogma::ParamValue{0.24};
    pb["lower_v_mps"] = ogma::ParamValue{0.12}; pb["lower_fast_v_mps"] = ogma::ParamValue{0.30};
    Fix a(pa), b(pb);
    for (uint64_t t = 0; t < 1500; ++t) {
        a.run(t, ground_contact(a)); b.run(t, ground_contact(b));
        ASSERT_EQ(a.out.size(), b.out.size());
        for (size_t k = 0; k < a.out.size(); ++k) ASSERT_EQ(a.out[k], b.out[k]) << "tick " << t << " value " << k;
    }
    EXPECT_GT(steps_of(a), 0.0) << "the comparison covered real steps";
    const auto cp = a.m.current_params();
    EXPECT_EQ(std::get<double>(cp.at("tempo")), 2.0);
    EXPECT_EQ(std::get<double>(cp.at("shift_v_mps")), 0.03); EXPECT_EQ(std::get<double>(cp.at("lift_v_mps")), 0.10);
    EXPECT_EQ(std::get<double>(cp.at("swing_v_mps")), 0.12); EXPECT_EQ(std::get<double>(cp.at("lower_v_mps")), 0.06);
    EXPECT_EQ(std::get<double>(cp.at("lower_fast_v_mps")), 0.15);
}
TEST(PoseSequencer, Tempo_OneIsTheRatesAsGiven_AndTwoStepsMoreInTheSameTime) {
    ogma::ParamMap p1 = hb_params(0.0); p1["tempo"] = ogma::ParamValue{1.0};
    Fix a(hb_params(0.0)), b(p1), c(hb_params(0.0));
    for (uint64_t t = 0; t < 1500; ++t) {
        if (t == 300) c.m.on_param_change("tempo", ogma::ParamValue{2.0});          // live: the handle a higher loop would hold
        a.run(t, ground_contact(a)); b.run(t, ground_contact(b)); c.run(t, ground_contact(c));
        for (size_t k = 0; k < a.out.size(); ++k) ASSERT_EQ(a.out[k], b.out[k]) << "tick " << t << " value " << k;
    }
    EXPECT_GT(steps_of(a), 0.0);
    EXPECT_GT(steps_of(c), steps_of(a)) << "tempo 2 from tick 300: " << steps_of(c) << " steps against " << steps_of(a);
}

// ---- the lift touch (2026-11-22): a toe whose pad is blind is found by the body's rise above it ------------------------
namespace {
// A floor at -0.09 m in the body frame.  The pads of the legs in `blind` never read.  A toe commanded below the floor
// raises the body point above it by the depth (a rigid leg on a rigid floor): the up vector tilts by exactly that.
struct LiftRun { double sunk = 0, missed = 0, landings = 0, lift = 0, creep_lift = 0, pad_first = 0, shadow = 0, shadow_creep = 0, deepest = 0; std::vector<float> last_out; std::vector<float> touch; int steps = 0; int cycles = 0; int front_steps = 0, hind_steps = 0; nlohmann::json diag; };
LiftRun lift_run(ogma::ParamMap p, std::vector<int> blind, int ticks = 4000, std::vector<int> flicker = {}, std::function<float(uint64_t, int, PoseSequencer::Phase)> current = nullptr,
                 std::vector<int> soft = {}, double soft_m = 0.0) {
    p.emplace("engage", ogma::ParamValue{1.0}); p.emplace("engage_ramp_ticks", ogma::ParamValue{int64_t{10}}); p.emplace("engage_min_tick", ogma::ParamValue{int64_t{0}});
    p.emplace("belly_topic", ogma::ParamValue{std::string("")}); p.emplace("engage_min_contacts", ogma::ParamValue{int64_t{2}});
    Fix f(p); LiftRun r;
    f.bus.subscribe("reality.proprio.foot_touch", ogma::SubscriptionKind::Direct, [&r](std::string_view, ogma::MessagePtr msg){ auto t = std::dynamic_pointer_cast<const ogma::ProprioToken>(msg); r.touch.assign(t->values.data(), t->values.data() + t->values.size()); });
    std::vector<float> contact = {1, 1, 1, 1}, up = {0, 1, 0};
    std::array<int, 4> planted{1000, 1000, 1000, 1000};   // ticks since each toe came down (a flickering pad reads for its first 15 only; silent at the stand)
    std::array<double, 4> lift_y0{}; std::array<bool, 4> was_air{};   // a SOFT leg (the robot's compressed stance) keeps its pad reading for the first soft_m of a lift
    for (uint64_t t = 0; t < uint64_t(ticks); ++t) {
        const int leg = f.m.active_leg(); auto d = f.m.diag_snapshot();
        double ux = 0.0, uz = 0.0;
        for (int i = 0; i < 4; ++i) {
            const double x = d["toe_tgt"][i][0].get<double>(), y = d["toe_tgt"][i][1].get<double>(), z = d["toe_tgt"][i][2].get<double>();
            const bool in_air = i == leg && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing);
            const bool is_blind = std::find(blind.begin(), blind.end(), i) != blind.end();
            const bool lowering = i == leg && f.m.phase() == PoseSequencer::Phase::Lower;
            const bool down = !in_air && (!lowering || y <= -0.09);
            if (in_air) planted[size_t(i)] = -1; else if (down && planted[size_t(i)] < 1000) ++planted[size_t(i)]; else if (lowering && planted[size_t(i)] < 0) planted[size_t(i)] = -1;
            const bool flick = std::find(flicker.begin(), flicker.end(), i) != flicker.end();
            contact[size_t(i)] = (down && !is_blind && (!flick || (planted[size_t(i)] >= 0 && planted[size_t(i)] < 15))) ? 1.0f : 0.0f;
            if (in_air && !was_air[size_t(i)]) lift_y0[size_t(i)] = y;
            was_air[size_t(i)] = in_air;
            if (in_air && !is_blind && std::find(soft.begin(), soft.end(), i) != soft.end() && y - lift_y0[size_t(i)] < soft_m) contact[size_t(i)] = 1.0f;
            const double depth = in_air ? 0.0 : std::max(0.0, -0.09 - y);
            if (depth > 0.0 && (x * x + z * z) > 1e-6) { ux += depth * x / (x * x + z * z); uz += depth * z / (x * x + z * z); r.deepest = std::max(r.deepest, depth); }
        }
        up = {float(ux), 1.0f, float(uz)};
        if (current) { auto c = std::make_shared<ogma::ProprioToken>(); c->tick_id = t; c->producer_id = "host"; c->sensor = "servo_current"; c->values = Eigen::VectorXf(1); c->values[0] = current(t, leg, f.m.phase()); f.bus.publish("sense.servo_current", c); }
        f.run(t, contact, 0.03f, up);
    }
    auto d = f.m.diag_snapshot();
    r.sunk = d["lower_sunk"].get<double>(); r.missed = d["missed"].get<double>(); r.landings = d["landings"].get<double>();
    if (d.contains("lift_touch")) {
        r.lift = d["lift_touch"][0].get<double>(); r.creep_lift = d["lift_touch"][1].get<double>(); r.pad_first = d["lift_touch"][2].get<double>();
        r.shadow = d["lift_touch"][3].get<double>(); r.shadow_creep = d["lift_touch"][6].get<double>();
    }
    for (int i = 0; i < 4; ++i) { r.steps += f.m.steps(i); (i < 2 ? r.front_steps : r.hind_steps) += f.m.steps(i); }
    r.cycles = d["cycles"].get<int>();
    r.last_out = f.out; r.diag = d;
    return r;
}
}

TEST(PoseSequencer, LiftTouch_ABlindPadSinksTheToeToTheBound_AndTheBodysRiseEndsTheLoweringAtTheFloor) {
    const std::vector<int> front = {0, 1};
    const LiftRun off = lift_run({}, front);
    EXPECT_GT(off.sunk, 0) << "with no reading from the pad every front lowering runs to the bound";
    EXPECT_GT(off.deepest, 0.03) << "... several centimetres below the floor";
    EXPECT_EQ(off.lift + off.creep_lift + off.shadow, 0) << "off: the lift touch counts nothing";
    const LiftRun on = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}}, front);
    EXPECT_GT(on.lift, 0) << "the body's rise ends the front toes' lowerings";
    EXPECT_EQ(on.sunk, 0) << "... none runs to the bound";
    EXPECT_LT(on.deepest, 0.008) << "... and no toe is pressed more than the threshold and a few ticks of travel below the floor";
    EXPECT_GT(on.pad_first, 0) << "the rear pads still end their own lowerings";
    EXPECT_GE(on.steps, off.steps) << "the crawl is not slower for it";
}

TEST(PoseSequencer, LiftTouch_WithTheCreepRuleOffItEndsLoweringsOnly) {
    const std::vector<int> front = {0, 1};
    const LiftRun both = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}}, front);
    const LiftRun low = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}, {"lift_touch_creep", ogma::ParamValue{0.0}}}, front);
    EXPECT_EQ(low.creep_lift, 0) << "no creep is ended by the rise";
    EXPECT_GT(low.lift, 0) << "the lowerings still are";
    EXPECT_EQ(low.sunk, 0) << "... and none runs to the bound";
    EXPECT_GE(low.shadow_creep, both.creep_lift > 0 ? 1 : 0) << "the creeps it would have ended are counted";
    EXPECT_GE(low.steps, both.steps - 1) << "the crawl is not slower without the creep rule";
}

TEST(PoseSequencer, TouchHold_APadThatGoesSilentUnderAPlantedToeIsNotPressedDown) {
    const std::vector<int> front = {0, 1};
    const LiftRun off = lift_run({}, {}, 4000, front);   // the front pads read for 15 ticks after each landing, then nothing
    EXPECT_GT(off.deepest, 0.010) << "off: the silent pad is taken as lost contact and the toe is pressed toward the creep's bound";
    EXPECT_GT(off.front_steps, off.hind_steps + 4) << "... and re-stepped as if it hung in the air";
    const LiftRun on = lift_run({{"touch_hold", ogma::ParamValue{1.0}}}, {}, 4000, front);
    EXPECT_LT(on.deepest, 0.004) << "on: the landed toe is held as bearing and is not pressed";
    EXPECT_LE(std::abs(on.front_steps - on.hind_steps), 3) << "... nor re-stepped: the four legs step in turn";
    EXPECT_GE(on.cycles, off.cycles) << "... and the crawl is not slower for it";
    EXPECT_EQ(on.sunk, 0);
    const LiftRun same = lift_run({{"touch_hold", ogma::ParamValue{1.0}}}, {}, 2500);   // every pad reads all the time
    const LiftRun base = lift_run({}, {}, 2500);
    EXPECT_EQ(same.steps, base.steps) << "with pads that never go silent the hold has nothing to override";
}

TEST(PoseSequencer, ShadowSenses_TheStallIsCountedOncePerEpisodeByLegAndPhase_AndNothingMoves) {
    // the free-move current is 0.3 A; every swing of leg 3 after tick 1500 draws 2.5 A (a toe driven against a ledge)
    auto cur = [](uint64_t t, int leg, PoseSequencer::Phase ph) { return (t > 1500 && leg == 3 && ph == PoseSequencer::Phase::Swing) ? 2.5f : 0.3f + 0.05f * float((t * 7) % 5) / 5.0f; };
    const ogma::ParamMap on_p{{"current_topic", ogma::ParamValue{std::string("sense.servo_current")}}, {"stall_ratio", ogma::ParamValue{5.0}}, {"stall_ticks", ogma::ParamValue{int64_t{5}}}, {"stall_tau_ticks", ogma::ParamValue{3.0}}, {"sag_m", ogma::ParamValue{0.004}}};
    const LiftRun off = lift_run({}, {}, 4000, {}, cur);
    const LiftRun on = lift_run(on_p, {}, 4000, {}, cur);
    EXPECT_FALSE(off.diag.contains("stall")) << "off: the default diag is unchanged";
    EXPECT_FALSE(off.diag.contains("sag_n_pad"));
    ASSERT_TRUE(on.diag.contains("stall")); ASSERT_TRUE(on.diag.contains("sag_n_pad"));
    ASSERT_EQ(on.last_out.size(), off.last_out.size());
    for (size_t k = 0; k < off.last_out.size(); ++k) EXPECT_FLOAT_EQ(on.last_out[k], off.last_out[k]) << "in shadow the commanded pose is the same to the last tick";
    EXPECT_EQ(on.steps, off.steps);
    const double episodes = on.diag["stall"][0].get<double>();
    EXPECT_GT(episodes, 2.0) << "the jammed swings are seen";
    EXPECT_NEAR(on.diag["stall"][4].get<double>(), 0.32, 0.06) << "the free-move current is learned from the body's own";
    EXPECT_EQ(on.diag["stall_by"][3 * 3 + 1].get<double>(), episodes) << "every episode is booked to leg 3's swing, once";
    double n = 0; for (int i = 0; i < 4; ++i) n += on.diag["sag_n_pad"][i].get<double>() + on.diag["sag_n_sil"][i].get<double>();
    EXPECT_GE(n, 3.0 * (on.steps - 1)) << "each step is one observation of each planted corner";
    double fires = 0; for (int i = 0; i < 4; ++i) fires += on.diag["sag_fire_pad"][i].get<double>() + on.diag["sag_fire_sil"][i].get<double>();
    EXPECT_EQ(fires, 0.0) << "a body that stays level has no sag";
    const LiftRun quiet = lift_run(on_p, {}, 2500, {}, [](uint64_t, int, PoseSequencer::Phase) { return 0.3f; });
    EXPECT_EQ(quiet.diag["stall"][0].get<double>(), 0.0) << "a steady current is no stall";
}

// ---- the stall takes the shift back (2026-11-23) --------------------------------------------------------------------
namespace {
// The floor of lift_run, every pad reading, and a WALL on leg `jam`'s turn: the servo current is 2.5 A while the body stands more
// than wall_m ahead of where that turn began (the body's shift presses the leg into something), and 0.3 A otherwise.
struct WallRun { double stall_ticks = 0, episodes = 0, backs = 0, from_shift = 0, went = 0, stood_down = 0, back_m = 0, pressed_ticks = 0; int steps = 0, jam_steps = 0; std::vector<float> last_out; nlohmann::json diag; };
WallRun wall_run(ogma::ParamMap p, int jam = 3, double wall_m = 0.0105, int ticks = 5000, int from_tick = 1500) {
    p.emplace("engage", ogma::ParamValue{1.0}); p.emplace("engage_ramp_ticks", ogma::ParamValue{int64_t{10}}); p.emplace("engage_min_tick", ogma::ParamValue{int64_t{0}});
    p.emplace("belly_topic", ogma::ParamValue{std::string("")}); p.emplace("engage_min_contacts", ogma::ParamValue{int64_t{2}});
    p.emplace("current_topic", ogma::ParamValue{std::string("sense.servo_current")}); p.emplace("stall_ratio", ogma::ParamValue{5.0});
    p.emplace("stall_ticks", ogma::ParamValue{int64_t{5}}); p.emplace("stall_tau_ticks", ogma::ParamValue{3.0});
    Fix f(p); WallRun r;
    std::vector<float> contact = {1, 1, 1, 1};
    int turn_leg = -1, turn_steps = -1; double x0 = 0.0;
    for (uint64_t t = 0; t < uint64_t(ticks); ++t) {
        const int leg = f.m.active_leg(); auto d = f.m.diag_snapshot();
        const double x = d["odom"][0].get<double>();
        const int st = leg >= 0 ? f.m.steps(leg) : -1;
        if (leg != turn_leg || st != turn_steps) { turn_leg = leg; turn_steps = st; x0 = x; }   // a turn begins: the leg changed, or it landed
        for (int i = 0; i < 4; ++i) {
            const double y = d["toe_tgt"][i][1].get<double>();
            const bool in_air = i == leg && (f.m.phase() == PoseSequencer::Phase::Lift || f.m.phase() == PoseSequencer::Phase::Swing);
            const bool lowering = i == leg && f.m.phase() == PoseSequencer::Phase::Lower;
            contact[size_t(i)] = (!in_air && (!lowering || y <= -0.09)) ? 1.0f : 0.0f;
        }
        const bool pressed = int(t) > from_tick && leg == jam && x - x0 > wall_m;
        if (pressed) ++r.pressed_ticks;
        auto c = std::make_shared<ogma::ProprioToken>(); c->tick_id = t; c->producer_id = "host"; c->sensor = "servo_current"; c->values = Eigen::VectorXf(1);
        c->values[0] = pressed ? 2.5f : 0.3f + 0.05f * float((t * 7) % 5) / 5.0f; f.bus.publish("sense.servo_current", c);
        f.run(t, contact, 0.03f, {0, 1, 0});
    }
    auto d = f.m.diag_snapshot();
    r.episodes = d["stall"][0].get<double>(); r.stall_ticks = d["stall"][1].get<double>();
    if (d.contains("stall_back")) { r.backs = d["stall_back"][0].get<double>(); r.from_shift = d["stall_back"][1].get<double>(); r.stood_down = d["stall_back"][3].get<double>(); r.went = d["stall_back"][5].get<double>(); r.back_m = d["stall_back"][7].get<double>(); }
    for (int i = 0; i < 4; ++i) r.steps += f.m.steps(i);
    r.jam_steps = f.m.steps(jam); r.last_out = f.out; r.diag = d;
    return r;
}
}

TEST(PoseSequencer, StallBack_TheBodyReturnsAlongItsShift_TheStallIsShorter_AndTheLegStillSteps) {
    const WallRun off = wall_run({});
    EXPECT_FALSE(off.diag.contains("stall_back")) << "off: the diag is the shadow's";
    EXPECT_GT(off.episodes, 2.0) << "the wall is met on the jammed leg's turns";
    const WallRun zero = wall_run({{"stall_back", ogma::ParamValue{0.0}}});
    ASSERT_EQ(zero.last_out.size(), off.last_out.size());
    for (size_t k = 0; k < off.last_out.size(); ++k) EXPECT_FLOAT_EQ(zero.last_out[k], off.last_out[k]) << "at 0 the commanded pose is the same to the last tick";
    const WallRun on = wall_run({{"stall_back", ogma::ParamValue{1.0}}});
    ASSERT_TRUE(on.diag.contains("stall_back"));
    EXPECT_GT(on.backs, 2.0) << "each stall is answered (the sense is a few ticks late, so most are met in the lift and the toe is set down first)";
    EXPECT_EQ(on.stood_down, 0.0) << "... once each: behind the wall the margin's own shift is free";
    EXPECT_GT(on.back_m, 0.004 * on.backs) << "the body goes back by what it had moved";
    EXPECT_GT(on.went, 0.0) << "the leg's lift is tried again after the back";
    EXPECT_LT(on.pressed_ticks, 0.5 * off.pressed_ticks) << "the action reduces its own error: the body stands against the wall for less than half the time (" << on.pressed_ticks << " against " << off.pressed_ticks << " ticks)";
    EXPECT_GE(on.jam_steps, off.jam_steps - 2) << "the jammed leg still takes its steps (" << on.jam_steps << " against " << off.jam_steps << ")";
    EXPECT_GE(on.steps, off.steps - 6) << "... and the crawl goes on (" << on.steps << " against " << off.steps << ")";
    // a wall INSIDE the shift the margin itself needs (the fixture's rear leg needs 9.5 mm of it): the retry presses again, the
    // second stall is answered, the third is left to the ordinary rules, and the crawl goes on -- no loop
    const WallRun near_off = wall_run({}, 3, 0.008);
    const WallRun near = wall_run({{"stall_back", ogma::ParamValue{1.0}}}, 3, 0.008);
    EXPECT_GT(near.stood_down, 0.0) << "a third stall of the same leg before it lands is left alone";
    EXPECT_LE(near.backs, 2.0 * (near.jam_steps + 1)) << "at most two backs for each step of the jammed leg";
    EXPECT_GE(near.jam_steps, near_off.jam_steps - 4) << "the leg still steps (" << near.jam_steps << " against " << near_off.jam_steps << ")";
    const WallRun free = wall_run({{"stall_back", ogma::ParamValue{1.0}}}, 3, 1.0);   // a wall a metre ahead is never met
    const WallRun free_off = wall_run({}, 3, 1.0);
    EXPECT_EQ(free.backs, 0.0);
    ASSERT_EQ(free.last_out.size(), free_off.last_out.size());
    for (size_t k = 0; k < free_off.last_out.size(); ++k) EXPECT_FLOAT_EQ(free.last_out[k], free_off.last_out[k]) << "with no stall the lever changes nothing";
}

// ---- the stepping toe's stall (2026-11-23) ---------------------------------------------------------------------------
namespace {
// The floor of lift_run, every pad reading, and a LEDGE in the way of leg `jam`'s swing: the servo current is 2.5 A while that
// toe, in its swing or its lowering, is commanded more than ledge_m ahead of where it lifted off (it is driven into something
// it cannot pass), and 0.3 A otherwise.  The ledge stands for two spells of `spell` ticks (two of the leg's steps each), a free
// spell between them: a third stall in a row on one leg is left to the ordinary rules, and a free step clears the count.
struct LedgeRun { double responses = 0, in_swing = 0, left = 0, pressed_ticks = 0, past = 0, landed_past_max = 0; int steps = 0, jam_steps = 0; std::vector<float> last_out; nlohmann::json diag; };
LedgeRun ledge_run(ogma::ParamMap p, int jam = 3, double ledge_m = 0.015, int ticks = 5000, int from_tick = 1500, int spell = 700) {
    p.emplace("engage", ogma::ParamValue{1.0}); p.emplace("engage_ramp_ticks", ogma::ParamValue{int64_t{10}}); p.emplace("engage_min_tick", ogma::ParamValue{int64_t{0}});
    p.emplace("belly_topic", ogma::ParamValue{std::string("")}); p.emplace("engage_min_contacts", ogma::ParamValue{int64_t{2}});
    p.emplace("current_topic", ogma::ParamValue{std::string("sense.servo_current")}); p.emplace("stall_ratio", ogma::ParamValue{5.0});
    p.emplace("stall_ticks", ogma::ParamValue{int64_t{5}}); p.emplace("stall_tau_ticks", ogma::ParamValue{3.0}); p.emplace("stall_toe_ticks", ogma::ParamValue{int64_t{5}});
    Fix f(p); LedgeRun r;
    std::vector<float> contact = {1, 1, 1, 1};
    double z_off = 0.0; PoseSequencer::Phase prev = PoseSequencer::Phase::Idle; int prev_steps = 0; bool met = false;
    for (uint64_t t = 0; t < uint64_t(ticks); ++t) {
        const int leg = f.m.active_leg(); auto d = f.m.diag_snapshot(); const auto ph = f.m.phase();
        const double zj = d["toe_tgt"][jam][2].get<double>();
        if (leg == jam && ph == PoseSequencer::Phase::Lift && prev != PoseSequencer::Phase::Lift) z_off = zj;   // the lift-off place
        const bool ledge = (int(t) > from_tick && int(t) <= from_tick + spell) || (int(t) > from_tick + 2 * spell && int(t) <= from_tick + 3 * spell);
        if (f.m.steps(jam) != prev_steps) { prev_steps = f.m.steps(jam); if (met) r.landed_past_max = std::max(r.landed_past_max, zj - z_off); met = false; }   // where a step that met the ledge was taken as landed
        prev = leg == jam ? ph : PoseSequencer::Phase::Idle;
        for (int i = 0; i < 4; ++i) {
            const double y = d["toe_tgt"][i][1].get<double>();
            const bool in_air = i == leg && (ph == PoseSequencer::Phase::Lift || ph == PoseSequencer::Phase::Swing);
            const bool lowering = i == leg && ph == PoseSequencer::Phase::Lower;
            contact[size_t(i)] = (!in_air && (!lowering || y <= -0.09)) ? 1.0f : 0.0f;
        }
        const bool pressed = ledge && leg == jam && (ph == PoseSequencer::Phase::Swing || ph == PoseSequencer::Phase::Lower) && zj - z_off > ledge_m;
        if (pressed) { ++r.pressed_ticks; met = true; }
        auto c = std::make_shared<ogma::ProprioToken>(); c->tick_id = t; c->producer_id = "host"; c->sensor = "servo_current"; c->values = Eigen::VectorXf(1);
        c->values[0] = pressed ? 2.5f : 0.3f + 0.05f * float((t * 7) % 5) / 5.0f; f.bus.publish("sense.servo_current", c);
        f.run(t, contact, 0.03f, {0, 1, 0});
    }
    auto d = f.m.diag_snapshot();
    if (d.contains("stall_toe")) { r.responses = d["stall_toe"][0].get<double>(); r.in_swing = d["stall_toe"][2].get<double>(); r.left = d["stall_toe"][4].get<double>(); }
    for (int i = 0; i < 4; ++i) r.steps += f.m.steps(i);
    r.jam_steps = f.m.steps(jam); r.last_out = f.out; r.diag = d;
    return r;
}
}

TEST(PoseSequencer, StallToe_TheToeReturnsToWhereItLastMovedFreely_AndIsSetDownThere) {
    const LedgeRun off = ledge_run({});
    EXPECT_FALSE(off.diag.contains("stall_toe")) << "off: the diag is the shadow's";
    EXPECT_GT(off.pressed_ticks, 100.0) << "the ledge is met: the toe is driven on against it";
    EXPECT_GT(off.landed_past_max, 0.04) << "... and the stepper takes the toe as landed well beyond the ledge";
    const LedgeRun zero = ledge_run({{"stall_toe", ogma::ParamValue{0.0}}});
    ASSERT_EQ(zero.last_out.size(), off.last_out.size());
    for (size_t k = 0; k < off.last_out.size(); ++k) EXPECT_FLOAT_EQ(zero.last_out[k], off.last_out[k]) << "at 0 the commanded pose is the same to the last tick";
    const LedgeRun on = ledge_run({{"stall_toe", ogma::ParamValue{1.0}}});
    ASSERT_TRUE(on.diag.contains("stall_toe"));
    EXPECT_GE(on.responses, 2.0) << "the stalled swings are answered";
    EXPECT_EQ(on.left, 0.0) << "... each one: no leg stalls three times in a row here";
    EXPECT_GE(on.in_swing, on.responses - 1.0) << "... in the swing, where the ledge is met (a short swing can end before the sense has held)";
    EXPECT_LT(on.pressed_ticks, 0.5 * off.pressed_ticks) << "the action reduces its own error: " << on.pressed_ticks << " ticks against the ledge, against " << off.pressed_ticks;
    EXPECT_LT(on.landed_past_max, 0.03) << "the toe is set down at the ledge, where it last moved freely (" << on.landed_past_max << " m past its lift-off; a short swing that ends at the ledge meets it in the lowering, and the landing is taken there)";
    EXPECT_GE(on.steps, off.steps - 8) << "the crawl goes on (" << on.steps << " steps against " << off.steps << ")";
    const LedgeRun free = ledge_run({{"stall_toe", ogma::ParamValue{1.0}}}, 3, 1.0);   // a ledge a metre ahead is never met
    const LedgeRun free_off = ledge_run({}, 3, 1.0);
    EXPECT_EQ(free.responses, 0.0);
    ASSERT_EQ(free.last_out.size(), free_off.last_out.size());
    for (size_t k = 0; k < free_off.last_out.size(); ++k) EXPECT_FLOAT_EQ(free.last_out[k], free_off.last_out[k]) << "with no stall the lever changes nothing";
}

TEST(PoseSequencer, LiftTouch_InShadowItCountsAndMovesNothing) {
    const std::vector<int> front = {0, 1};
    const LiftRun off = lift_run({}, front, 2500);
    const LiftRun sh = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}, {"lift_touch_act", ogma::ParamValue{0.0}}}, front, 2500);
    EXPECT_GT(sh.shadow + sh.shadow_creep, 0) << "the shadow sees what it would have ended";
    EXPECT_EQ(sh.lift + sh.creep_lift, 0);
    EXPECT_EQ(sh.sunk, off.sunk); EXPECT_EQ(sh.steps, off.steps);
    ASSERT_EQ(sh.last_out.size(), off.last_out.size());
    for (size_t k = 0; k < off.last_out.size(); ++k) EXPECT_FLOAT_EQ(sh.last_out[k], off.last_out[k]) << "the commanded pose is the same to the last tick";
}

TEST(PoseSequencer, LiftTouch_WithEveryPadReadingItChangesNothing_AndTheTouchTopicCarriesTheLatch) {
    const LiftRun off = lift_run({}, {}, 2500);
    const LiftRun on = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}}, {}, 2500);
    EXPECT_EQ(on.lift + on.creep_lift, 0) << "a pad that reads ends the lowering before the body rises";
    ASSERT_EQ(on.last_out.size(), off.last_out.size());
    for (size_t k = 0; k < off.last_out.size(); ++k) EXPECT_FLOAT_EQ(on.last_out[k], off.last_out[k]);
    const LiftRun pub = lift_run({{"lift_touch_m", ogma::ParamValue{0.003}}, {"touch_topic", ogma::ParamValue{std::string("reality.proprio.foot_touch")}}}, {0, 1}, 2500);
    ASSERT_EQ(pub.touch.size(), 4u);
    EXPECT_GT(pub.lift, 0);
    EXPECT_GE(pub.touch[0] + pub.touch[1], 1.0f) << "a front toe found by the rise is published as touching though its pad never read";
}

// THE STANCE AT ENGAGE (2026-11-24, the robot's floor run): engage_stance 1 takes the stance from the body's own toes
// (feet_xz), not from the gait's command; 0 keeps the gait's (byte-identical default).
TEST(PoseSequencer, EngageStanceFromTheBodyTakesTheBodysToesNotTheGaitsCommand) {
    auto first_engaged_toes = [](double stance, std::vector<float>& xz_out) {
        Fix f({{"engage", ogma::ParamValue{1.0}}, {"engage_ramp_ticks", ogma::ParamValue{int64_t{1}}}, {"engage_min_tick", ogma::ParamValue{int64_t{0}}},
               {"belly_topic", ogma::ParamValue{std::string("")}}, {"engage_stance", ogma::ParamValue{stance}}, {"settle", ogma::ParamValue{0.0}}});
        f.run(0, {0, 0, 0, 0});                                  // the model loads; no contact yet, so no engage
        EXPECT_EQ(f.m.phase(), PoseSequencer::Phase::Idle);
        std::vector<float> xz(8);                                // the body's toes: hip1 turned 0.15, not what the gait commands
        for (int i = 0; i < 4; ++i) { const Vec3f toe = f.m.toe_of(i, f.m.angles_of_u(i, {0.15, 0.0, 0.3})); xz[size_t(2 * i)] = toe.x; xz[size_t(2 * i + 1)] = toe.z; }
        xz_out = xz;
        std::vector<Vec3f> toes;
        for (uint64_t t = 1; t < 400 && toes.empty(); ++t) {
            f.bus.publish("reality.proprio.feet_xz", pv(xz));
            f.run(t, {1, 1, 1, 1});
            if (f.m.phase() != PoseSequencer::Phase::Idle) {
                EXPECT_FLOAT_EQ(f.out[0], 1.0f) << "full level on the engaging tick (ramp 1)";
                for (int i = 0; i < 4; ++i) toes.push_back(f.m.toe_of(i, f.m.angles_of_u(i, {f.out[size_t(1 + 3 * i)], f.out[size_t(2 + 3 * i)], f.out[size_t(3 + 3 * i)]})));
            }
        }
        return toes;
    };
    std::vector<float> xz;
    const auto body = first_engaged_toes(1.0, xz);
    ASSERT_EQ(body.size(), 4u);
    for (int i = 0; i < 4; ++i) {   // within the centimetre of room the sector clamp may give, plus the IK's tolerance
        EXPECT_NEAR(body[size_t(i)].x, xz[size_t(2 * i)], 0.013) << "leg " << i;
        EXPECT_NEAR(body[size_t(i)].z, xz[size_t(2 * i + 1)], 0.013) << "leg " << i;
    }
    const auto gait = first_engaged_toes(0.0, xz);
    ASSERT_EQ(gait.size(), 4u);
    double far = 0.0;
    for (int i = 0; i < 4; ++i) far = std::max(far, double(std::hypot(gait[size_t(i)].x - xz[size_t(2 * i)], gait[size_t(i)].z - xz[size_t(2 * i + 1)])));
    EXPECT_GT(far, 0.02) << "with engage_stance 0 the stance is the gait's, not the body's toes";
}

TEST(PoseSequencer, Release_ASoftLegsLiftGoesOnUntilItsPadLetsGo_AndTheClearanceCountsFromThere) {
    const std::vector<int> rear = {2, 3};   // the robot's soft legs carry ~5+ mm of compression; here the rear pads read for the first 8 mm of a lift
    const LiftRun off = lift_run({}, {}, 4000, {}, nullptr, rear, 0.008);
    EXPECT_FALSE(off.diag.contains("release")) << "off: no diag, nothing judged";
    const LiftRun on = lift_run({{"release_lift", ogma::ParamValue{1.0}}}, {}, 4000, {}, nullptr, rear, 0.008);
    ASSERT_TRUE(on.diag.contains("release"));
    const auto& rl = on.diag["release"];
    EXPECT_GT(rl[0].get<double>(), 10) << "lifts judged: every leg's pad reads as its lift begins";
    EXPECT_EQ(rl[1].get<double>(), rl[0].get<double>()) << "every judged toe let go before the cap";
    EXPECT_EQ(rl[4].get<double>(), 0) << "none capped";
    const LiftRun stiff = lift_run({{"release_lift", ogma::ParamValue{1.0}}}, {}, 4000);   // every pad lets go at once
    const double rise_soft = on.diag["release"][5].get<double>(), rise_stiff = stiff.diag["release"][5].get<double>();
    EXPECT_GT(rise_soft, rise_stiff + 0.002) << "the soft rear toes release higher: the mean rise at release carries their compression";
    EXPECT_LT(rise_stiff, 0.004) << "a stiff toe lets go within a tick or two of travel";
    EXPECT_GT(on.diag["release"][6].get<double>(), stiff.diag["release"][6].get<double>()) << "... so their tops are raised more";
    EXPECT_LE(on.diag["release"][6].get<double>(), 0.03 + 1e-9) << "never more than release_max_m";
    EXPECT_GE(on.steps, int(0.85 * off.steps)) << "the higher rear lifts cost time (the extra rise at the same lift speed: 39 v 44 steps when built), not the crawl";
    const LiftRun blind = lift_run({{"release_lift", ogma::ParamValue{1.0}}}, {2, 3}, 2500);
    const LiftRun all = lift_run({{"release_lift", ogma::ParamValue{1.0}}}, {}, 2500);
    EXPECT_LT(blind.diag["release"][0].get<double>(), all.diag["release"][0].get<double>()) << "a leg whose pad is silent at the lift is not judged";
}

TEST(PoseSequencer, PadReleaseMargin_TheSoftLegsLearnMoreMargin_AndTheCrawlStillSteps) {
    const std::vector<int> rear = {2, 3};   // the rear pads read for the first 20 mm of a lift: the toe follows the floor
    ogma::ParamMap p{{"lm_gain", ogma::ParamValue{0.5}}, {"lm_source", ogma::ParamValue{int64_t{1}}}, {"lm_max_m", ogma::ParamValue{0.02}}};
    const LiftRun on = lift_run(p, {}, 4000, {}, nullptr, rear, 0.020);
    ASSERT_TRUE(on.diag.contains("lm_extra")); ASSERT_TRUE(on.diag.contains("lm_silent"));
    const auto& x = on.diag["lm_extra"]; const auto& n = on.diag["lm_n"];
    for (int i = 0; i < 4; ++i) EXPECT_GT(n[i].get<double>(), 2) << "every leg's lifts are judged (all pads read at the stand), leg " << i;
    EXPECT_GT(x[2].get<double>(), x[0].get<double>() + 0.005) << "the soft rear legs ask for more margin than the front";
    EXPECT_GT(x[3].get<double>(), x[1].get<double>() + 0.005);
    EXPECT_LE(x[2].get<double>(), 0.02 + 1e-12) << "never more than lm_max_m";
    const LiftRun off = lift_run({}, {}, 4000, {}, nullptr, rear, 0.020);
    EXPECT_GE(on.steps, int(0.8 * off.steps)) << "the crawl still steps: the margin is waived where the body cannot deliver it";
}
