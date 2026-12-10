// PowerWatch -- benchd's stuck-current watchdog, the decision half (2026-12-05).  Pure logic: no I/O, no clock of its
// own, so it is tested here (tests/test_hw.cpp) and benchd only carries out what it returns.
//
// ⚠ WHY A DAEMON THAT HOLDS SERVOS NEEDS A WAY TO CUT ITS OWN POWER.  The Robot HAT holds every servo while it is
// powered and has no slack state.  Run e10 (2026-12-02) ended in a 3 A jam; the lead's sag read as low battery, the run
// froze, and a frozen body keeps every servo pushing -- the jammed rear-right hip2 held ~2.9 A until the operator came
// back, and burned out.  The only way to make a jammed leg let go is to cut the power, so benchd can switch off the smart
// plug on the bench supply's mains (--power-cut-url).  OFF unless that flag is given.
//
// The sequence, agreed with the operator: the robot NOT running (bench mode outside a calibration, or STOPPED in a brain
// mode), no pose move in flight, and the bus current above stuck_a for stuck_ms -> try the stand pose -> still above
// after it lands and settles (median over the settle window) -> the rescue pose -> still above -> CUT.  The robot
// running again at any point abandons the sequence.  Measured currents: standing idle 0.2-0.5 A, walking 0.4-1.1 A, a
// leg stall 2.5-3.1 A.
#pragma once

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace ogma::hw {

struct PowerWatchConfig {
    double  stuck_a         = 1.5;      // A: above this, held stuck_ms while not running, is a jam
    int64_t stuck_ms        = 5000;
    int64_t settle_ms       = 2000;     // after a move lands, before judging it
    int64_t move_timeout_ms = 30000;    // a move that has not landed by then counts as landed (and judged)
    int64_t move_show_ms    = 400;      // a move just commanded may not show as moving for a tick or two
    int64_t retry_ms        = 10000;    // still alive this long after a cut: the plug did not switch off -- cut again
};

struct PowerWatchInput {
    int64_t now_ms      = 0;
    bool    not_running = false;        // benchd holds the servos with no brain driving
    bool    moving      = false;        // a pose move, a rescue or a HAT recovery in flight
    bool    have_i      = false;
    double  i_a         = 0.0;
    bool    can_stand   = false;        // the stand pose is loaded
};

enum class PowerAction { None, Stand, Rescue, Cut, Cleared, Abandoned };

class PowerWatch {
public:
    enum class State { Watch, Stand, Rescue, Cut };

    explicit PowerWatch(PowerWatchConfig c = {}) : c_(c) {}

    PowerAction step(const PowerWatchInput& in) {
        const bool high = in.have_i && in.i_a > c_.stuck_a;
        if (in.have_i) last_i_ = in.i_a;
        switch (st_) {
        case State::Watch:
            if (in.not_running && !in.moving && high) {
                if (over_since_ < 0) over_since_ = in.now_ms;
                if (in.now_ms - over_since_ >= c_.stuck_ms) {
                    held_ms_ = in.now_ms - over_since_;
                    detected_i_ = in.i_a;
                    if (in.can_stand) return begin(State::Stand, in.now_ms, PowerAction::Stand, "stuck: trying the stand pose");
                    return begin(State::Rescue, in.now_ms, PowerAction::Rescue, "stuck, no stand pose: trying the rescue pose");
                }
            } else {
                over_since_ = -1;
            }
            return PowerAction::None;
        case State::Stand:
        case State::Rescue: {
            const char* step = st_ == State::Stand ? "stand" : "rescue";
            if (!in.not_running) {
                note_ = std::string("the robot is running again: abandoned during the ") + step;
                reset();
                return PowerAction::Abandoned;
            }
            const bool timed_out = in.now_ms - t_step_ > c_.move_timeout_ms;
            if ((in.moving || in.now_ms - t_step_ < c_.move_show_ms) && !timed_out) {
                land_at_ = -1;
                window_.clear();
                return PowerAction::None;
            }
            if (land_at_ < 0) land_at_ = in.now_ms;
            if (in.have_i) window_.push_back(in.i_a);
            if (in.now_ms - land_at_ < c_.settle_ms) return PowerAction::None;
            judged_i_ = median();
            if (judged_i_ >= 0.0 && judged_i_ <= c_.stuck_a) {
                note_ = std::string("cleared by the ") + step;
                cleared_by_ = step;
                reset();
                return PowerAction::Cleared;
            }
            if (st_ == State::Stand)
                return begin(State::Rescue, in.now_ms, PowerAction::Rescue, "still stuck after the stand: trying the rescue pose");
            ++cuts_;
            cut_at_ = in.now_ms;
            st_ = State::Cut;
            note_ = "still stuck after the stand and the rescue: cutting the power";
            return PowerAction::Cut;
        }
        case State::Cut:
            // Alive after a cut means the plug did not switch off.  Cut again while the jam lasts; if it has
            // cleared meanwhile, go back to watching (and say so).
            if (!(in.not_running && high)) {
                note_ = "the cut did not land, and the current has cleared";
                reset();
                return PowerAction::Cleared;
            }
            if (in.now_ms - cut_at_ >= c_.retry_ms) {
                ++cuts_;
                cut_at_ = in.now_ms;
                note_ = "alive after the cut: the plug did not switch off -- cutting again";
                return PowerAction::Cut;
            }
            return PowerAction::None;
        }
        return PowerAction::None;
    }

    State state() const { return st_; }
    const char* state_name() const {
        switch (st_) { case State::Watch: return "watch"; case State::Stand: return "stand";
                       case State::Rescue: return "rescue"; case State::Cut: return "cut"; }
        return "?";
    }
    const std::string& note() const { return note_; }
    const std::string& cleared_by() const { return cleared_by_; }
    double  last_i() const { return last_i_; }
    double  detected_i() const { return detected_i_; }
    double  judged_i() const { return judged_i_; }      // the settle window's median at the last judgement, -1 if none
    int64_t held_ms() const { return held_ms_; }
    int64_t over_ms(int64_t now) const { return over_since_ < 0 ? 0 : now - over_since_; }
    int     cuts() const { return cuts_; }
    const PowerWatchConfig& config() const { return c_; }

private:
    PowerAction begin(State s, int64_t now, PowerAction a, const char* note) {
        st_ = s; t_step_ = now; land_at_ = -1; window_.clear(); note_ = note;
        return a;
    }
    void reset() { st_ = State::Watch; over_since_ = -1; land_at_ = -1; window_.clear(); }
    double median() const {
        if (window_.empty()) return -1.0;
        std::vector<double> w = window_;
        std::nth_element(w.begin(), w.begin() + long(w.size() / 2), w.end());
        return w[w.size() / 2];
    }

    PowerWatchConfig c_;
    State   st_ = State::Watch;
    int64_t over_since_ = -1, t_step_ = 0, land_at_ = -1, cut_at_ = 0, held_ms_ = 0;
    std::vector<double> window_;
    std::string note_, cleared_by_;
    double  last_i_ = 0.0, detected_i_ = 0.0, judged_i_ = -1.0;
    int     cuts_ = 0;
};

} // namespace ogma::hw
