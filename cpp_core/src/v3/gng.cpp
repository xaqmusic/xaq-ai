/**
 * GNG — Growing Neural Gas implementation (v3 C++ port of gng.py)
 */

#include "v3/gng.hpp"
#include "v3/ordered_replay.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
#include <iostream>

namespace ami_ogma {
namespace v3 {

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

GNG::GNG(const Config& cfg) : cfg_(cfg) {}

// ---------------------------------------------------------------------------
// Node management
// ---------------------------------------------------------------------------

int GNG::add_node(const Eigen::VectorXf& prototype) {
    int id = next_id_++;
    GNGNode& n = nodes_[id];
    n.prototype         = prototype;
    n.error             = 0.0;
    n.ema_error         = 0.0;
    n.visits            = 0;
    n.last_visited_step = step_;
    n.health            = 1.0f;  // born young — must earn resilience through visits
    n.p                 = cfg_.kalman_p0;
    adj_[id];           // ensure adjacency entry exists (empty set)
    return id;
}

void GNG::kill_node(int id) {
    // Remove all edges
    auto it = adj_.find(id);
    if (it != adj_.end()) {
        for (int nb : it->second) {
            edges_.erase(edge_key(id, nb));
            auto nb_it = adj_.find(nb);
            if (nb_it != adj_.end())
                nb_it->second.erase(id);
        }
        adj_.erase(it);
    }
    nodes_.erase(id);
}

void GNG::add_edge(int a, int b) {
    if (a == b) return;
    edges_[edge_key(a, b)] = 0;
    adj_[a].insert(b);
    adj_[b].insert(a);
}

void GNG::remove_edge(int a, int b) {
    edges_.erase(edge_key(a, b));
    auto it_a = adj_.find(a);
    if (it_a != adj_.end()) it_a->second.erase(b);
    auto it_b = adj_.find(b);
    if (it_b != adj_.end()) it_b->second.erase(a);
}

// ---------------------------------------------------------------------------
// Find two nearest nodes — O(N) scan
// ---------------------------------------------------------------------------

GNG::NearestResult GNG::find_two_nearest(const Eigen::VectorXf& x) const {
    NearestResult r{-1, -1,
        std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::infinity()};

    for (const auto& [id, node] : nodes_) {
        float d = (node.prototype - x).norm();
        if (d < r.d1) {
            r.d2 = r.d1; r.s2_id = r.s1_id;
            r.d1 = d;    r.s1_id = id;
        } else if (d < r.d2) {
            r.d2 = d;    r.s2_id = id;
        }
    }
    return r;
}

// ---------------------------------------------------------------------------
// step() — one GNG update tick
// ---------------------------------------------------------------------------

std::pair<int, float> GNG::step(const Eigen::VectorXf& x) {
    // Inference-only: answer the query, change nothing learned.  The winner and
    // distance are what the learning path below reports (it also takes them
    // from find_two_nearest before any update).  Before bootstrap the input is
    // NOT buffered: a frozen GNG must not be seeded by the input it is judging.
    // last_x_ is left alone too, since it places the next baked-q insertion.
    if (!cfg_.learning_enabled) {
        last_pruned_ids_.clear();
        last_step_baked_ = false;
        if (!bootstrapped_) return {0, 0.0f};
        auto r = find_two_nearest(x);
        if (r.s1_id < 0) return {0, 0.0f};
        return {r.s1_id, r.d1};
    }

    // Bootstrap: collect first 2 real inputs before running normal GNG
    if (!bootstrapped_) {
        bootstrap_buf_.push_back(x);
        if (static_cast<int>(bootstrap_buf_.size()) >= 2) {
            add_node(bootstrap_buf_[0]);
            add_node(bootstrap_buf_[1]);
            bootstrapped_ = true;
            bootstrap_buf_.clear();
        }
        return {0, 0.0f};
    }

    last_pruned_ids_.clear();
    ++step_;
    last_x_ = x;

    // 1. Find winner (s1) and runner-up (s2)
    auto [s1_id, s2_id, d1, d2] = find_two_nearest(x);
    if (s1_id < 0) return {0, 0.0f};  // no nodes (shouldn't happen post-bootstrap)

    GNGNode& s1 = nodes_.at(s1_id);
    // THE WINNER OUTLIVES ITS OWN STEP (2026-11-21).  `s1` is written until the end of this function, and two of the
    // removals below could free it first: the stale prune (its last_visited_step is refreshed only in step 12, so a node
    // returning after a long absence was pruned on the tick it won) and the health death (its boost also comes in step 12,
    // so the weakest node was killed on the tick it was revisited).  Both then wrote to a freed node: a heap corruption
    // that aborted about one run in two hundred ("corrupted size vs. prev_size") and, unseen, reported a dead winner.
    // A node being visited now is neither stale nor dying: the removals skip it.
    step_winner_ = s1_id;

    // 2. Accumulate error at winner; update short-term EMA
    double d1_sq = static_cast<double>(d1) * d1;
    s1.error     += d1_sq;
    s1.ema_error  = 0.9 * s1.ema_error + 0.1 * d1_sq;

    // Insertion-gate self-tuning: remember this step's squared quantisation
    // error so the gate can be set from the signal's OWN error distribution.
    // Accumulated only when enabled, so the off-path allocates nothing.
    if (cfg_.insertion_autotune) {
        autotune_hist_.push_back(d1_sq);
        if (autotune_hist_.size() > kAutotuneHistoryMax) autotune_hist_.pop_front();
    }

    // 3. Move winner toward input.
    if (cfg_.gain_kind == GainKind::Linear) {
        // Legacy: health-dampened plasticity.  High-health nodes move less
        // (consolidated). Fully consolidated (visits >= baking_threshold AND
        // low error) are frozen.
        if (s1.visits < cfg_.baking_threshold) {
            // Stability from both visits AND health: health adds smooth damping
            float visit_stability = static_cast<float>(s1.visits) / cfg_.baking_threshold;
            float health_damping = std::min(1.0f, s1.health * 0.02f); // health=50 → 100% damped
            float stability = std::max(visit_stability, health_damping);
            float eff_eb    = cfg_.epsilon_b * (1.0f - 0.9f * stability);
            s1.prototype   += eff_eb * (x - s1.prototype);
        }
    } else {
        // Kalman: the node's own scalar filter (see Config).  A baked node
        // moves only when process noise is declared (kalman_q > 0).
        const bool baked = s1.visits >= cfg_.baking_threshold;
        if (!baked || cfg_.kalman_q > 0.0f) {
            s1.p += cfg_.kalman_q;
            float K = s1.p / (s1.p + 1.0f);
            if (K > cfg_.kalman_gain_cap) K = cfg_.kalman_gain_cap;
            s1.prototype += K * (x - s1.prototype);
            s1.p *= (1.0f - K);
        }
    }

    // 4. Move neighbours toward input (skip consolidated neighbours)
    if (adj_.count(s1_id)) {
        for (int nb_id : adj_.at(s1_id)) {
            auto it = nodes_.find(nb_id);
            if (it == nodes_.end()) continue;
            GNGNode& nb = it->second;
            if (nb.visits >= cfg_.baking_threshold) continue;
            float nb_visit_stab = static_cast<float>(nb.visits) / cfg_.baking_threshold;
            float nb_health_damp = std::min(1.0f, nb.health * 0.02f);
            float nb_stab = std::max(nb_visit_stab, nb_health_damp);
            float eff_en  = cfg_.epsilon_n * (1.0f - 0.9f * nb_stab);
            nb.prototype += eff_en * (x - nb.prototype);
        }
    }

    // 5. Age s1's edges; remove old ones.
    //    Edges connected to high-health, consolidated, or near-baked nodes
    //    are exempt — they form the stable skeleton of crystallized memory.
    {
        const int near_baked_visits =
            static_cast<int>(cfg_.baking_threshold * cfg_.near_baked_fraction);
        auto is_protected = [&](int id) {
            auto it = nodes_.find(id);
            if (it == nodes_.end()) return false;
            const auto& n = it->second;
            return n.visits >= cfg_.baking_threshold
                || n.visits >= near_baked_visits
                || n.health > 20.0f;
        };
        std::vector<std::pair<int,int>> to_remove;
        bool s1_consolidated = is_protected(s1_id);
        if (adj_.count(s1_id)) {
            for (int nb_id : adj_.at(s1_id)) {
                uint64_t ek = edge_key(s1_id, nb_id);
                auto it = edges_.find(ek);
                if (it == edges_.end()) continue;
                // Skip age-out if either endpoint is consolidated / near-baked
                if (s1_consolidated || is_protected(nb_id)) continue;
                ++(it->second);
                if (it->second > cfg_.max_age)
                    to_remove.emplace_back(s1_id, nb_id);
            }
        }
        for (auto [a, b] : to_remove)
            remove_edge(a, b);
    }

    // 6. Refresh / create s1–s2 edge
    if (s2_id >= 0 && s1_id != s2_id)
        add_edge(s1_id, s2_id);

    // 7. Remove isolated non-baked nodes (keep ≥ 2)
    remove_isolated();

    // 8. Periodic: insertion + stale prune
    if (step_ % cfg_.lambda_new == 0) {
        if (node_count() < cfg_.max_nodes)
            insert_node();
        prune_stale_unbaked();
    }

    // 9. Biological health decay — per-node, non-linear.
    //    Mature nodes (high health) decay much slower than young nodes.
    //    decay_rate = base_decay ^ (1 / (1 + health * resilience_k))
    //    At health=0:  decay ≈ base_decay (fast, volatile)
    //    At health=50: decay ≈ base_decay^0.2 (very slow, consolidated)
    //
    //    This replaces the binary baked/unbaked utility system with a
    //    smooth gradient that mirrors synaptic consolidation.
    {
        int deaths = 0;
        float worst_health = 1e9f;
        int worst_id = -1;
        const int near_baked_visits =
            static_cast<int>(cfg_.baking_threshold * cfg_.near_baked_fraction);

        for (auto& [id, node] : nodes_) {
            node.error *= (1.0 - cfg_.beta);

            // Non-linear decay: exponent shrinks as health grows
            float exponent = 1.0f / (1.0f + node.health * cfg_.health_resilience_k);
            float decay = std::pow(cfg_.health_base_decay, exponent);
            // (3) Near-baked nodes decay at half speed — partially consolidated
            // concepts get time to finish forming rather than being culled as
            // "acquired then forgotten".
            if (node.visits >= near_baked_visits && node.visits < cfg_.baking_threshold) {
                decay = 0.5f * (1.0f + decay);  // halve the distance from 1.0
            }
            node.health *= decay;

            // Track the weakest node for potential death (near-baked nodes
            // remain eligible, but near-baked decay is halved above, so they
            // rarely reach the threshold).  With the spares-baked guard on,
            // BAKED nodes are exempt — see the config note: earned regimes are
            // permanent facts, not casualties of a long absence.
            if (cfg_.health_death_spares_baked
                && node.visits >= cfg_.baking_threshold) continue;
            if (id == step_winner_) continue;   // visited this step: boosted below, not a candidate
            if (node.health < worst_health) {
                worst_health = node.health;
                worst_id = id;
            }
        }

        // 10. Per-node death: only the weakest, one at a time.
        //     No mass culling — smooth, gradual attrition.
        //     Gated by (2) population floor and (5) cooldown so a burst of
        //     low-health nodes can't snowball into a collapse.
        bool above_floor = node_count() > cfg_.health_death_min_nodes;
        bool cooldown_ok = (step_ - last_death_step_) >= cfg_.death_cooldown_steps;
        if (worst_id >= 0 && worst_health < cfg_.health_death_threshold
            && node_count() > 2 && deaths < cfg_.max_deaths_per_tick
            && above_floor && cooldown_ok) {
            last_pruned_ids_.push_back(worst_id);
            kill_node(worst_id);
            deaths++;
            last_death_step_ = step_;
        }
    }

    // 11. Running mean squared QE (EMA α=0.05)
    running_mean_error_ = 0.95f * running_mean_error_ + 0.05f * static_cast<float>(d1_sq);

    // 12. Update winner stats: visits, last-visited, health boost
    if (cfg_.bake_min_entries > 0) {                  // entries to bake (Config): a run of wins is one entry
        if (s1_id != prev_winner_) ++s1.entries;
        prev_winner_ = s1_id;
    }
    s1.visits++;
    if (cfg_.bake_min_entries > 0 && s1.entries < cfg_.bake_min_entries && s1.visits >= cfg_.baking_threshold)
        s1.visits = cfg_.baking_threshold - 1;        // held short of baking until it has been re-entered enough
    s1.last_visited_step = step_;
    s1.health = std::min(100.0f, s1.health + cfg_.health_boost); // Activity-dependent potentiation

    history_.push_back(s1_id);
    if (static_cast<int>(history_.size()) > 32)
        history_.erase(history_.begin());

    // 12. Consistency gate (fires once when node first reaches baking_threshold)
    last_step_baked_ = false;
    if (!s1.bake_checked && s1.visits >= cfg_.baking_threshold) {
        s1.bake_checked = true;
        if (s1.ema_error >= (cfg_.bake_gate > 0.0f ? cfg_.bake_gate : effective_min_insertion_error())) {
            // Demotion: concept not tight enough
            s1.bake_checked = false;  // allow re-check after demotion
            s1.visits     = std::max(0, cfg_.baking_threshold - 3);
            s1.ema_error *= 0.5;
            s1.error     *= 0.5;
        } else {
            last_step_baked_ = true;
        }
    }

    // 13. Post-bake tracking for Mitosis Gatekeeper
    if (s1.visits > cfg_.baking_threshold) {
        s1.post_bake_visits++;
        s1.post_bake_error += static_cast<double>(d1_sq);
        if (cfg_.drift_ratio > 0.0f) {                      // Stage 4: innovation sum
            if (s1.post_bake_resid_sum.size() != x.size())
                s1.post_bake_resid_sum = Eigen::VectorXf::Zero(x.size());
            s1.post_bake_resid_sum += (x - s1.prototype);
        }
    }

    step_winner_ = -1;
    return {s1_id, d1};
}

// ---------------------------------------------------------------------------
// Remove isolated non-baked nodes (keep ≥ 2)
// ---------------------------------------------------------------------------

void GNG::remove_isolated() {
    if (node_count() <= 2) return;

    const int near_baked_visits =
        static_cast<int>(cfg_.baking_threshold * cfg_.near_baked_fraction);
    std::vector<int> to_kill;
    for (const auto& [id, node] : nodes_) {
        // Consolidated, near-baked, or high-health nodes survive isolation
        if (node.visits >= cfg_.baking_threshold) continue;
        if (node.visits >= near_baked_visits) continue;
        if (node.health > 5.0f) continue;
        if (id == step_winner_) continue;   // the step's winner is still being written (see step())
        auto it = adj_.find(id);
        if (it == adj_.end() || it->second.empty())
            to_kill.push_back(id);
    }
    for (int id : to_kill) {
        if (node_count() <= 2) break;
        kill_node(id);
    }
}

// ---------------------------------------------------------------------------
// Stale-prune: remove non-baked nodes not visited recently
// ---------------------------------------------------------------------------

void GNG::prune_stale_unbaked() {
    if (!cfg_.stale_prune_enabled || node_count() <= 2) return;

    // stale_window is an absolute step count — independent of baking_threshold
    int stale_window = static_cast<int>(cfg_.stale_window_factor);
    int cutoff = step_ - stale_window;

    const int near_baked_visits =
        static_cast<int>(cfg_.baking_threshold * cfg_.near_baked_fraction);
    std::vector<int> to_kill;
    for (const auto& [id, node] : nodes_) {
        // Baked, near-baked, or high-health nodes are immune to stale pruning
        if (node.visits >= cfg_.baking_threshold) continue;
        if (node.visits >= near_baked_visits) continue;
        if (node.health > 5.0f) continue;
        if (id == step_winner_) continue;   // visited this step: its last_visited_step is refreshed at the step's end
        if (node.last_visited_step < cutoff)
            to_kill.push_back(id);
    }
    for (int id : to_kill) {
        if (node_count() <= 2) break;
        last_pruned_ids_.push_back(id);
        kill_node(id);
    }
}

// ---------------------------------------------------------------------------
// Node insertion (Fritzke + baked-q extension)
// ---------------------------------------------------------------------------

// Recompute the self-tuned insertion floor from the recent squared-TLE
// distribution.  Linear-interpolated quantile, matching numpy's default so the
// C++ tracks the v3 Python reference rather than merely resembling it.
void GNG::update_autotune_threshold() {
    if (!cfg_.insertion_autotune) return;
    if (autotune_hist_.size() < kAutotuneWarmup) return;   // stays < 0 until warm
    std::vector<double> sorted(autotune_hist_.begin(), autotune_hist_.end());
    std::sort(sorted.begin(), sorted.end());
    const double q   = std::clamp(double(cfg_.insertion_autotune_quantile), 0.0, 1.0);
    const double pos = q * double(sorted.size() - 1);
    const size_t lo  = static_cast<size_t>(pos);
    const size_t hi  = std::min(lo + 1, sorted.size() - 1);
    const double frac = pos - double(lo);
    autotune_value_ = static_cast<float>(sorted[lo] * (1.0 - frac) + sorted[hi] * frac);
}

void GNG::insert_node() {
    if (static_cast<int>(nodes_.size()) < 2) return;

    // Refresh the gate at the same cadence as the insertion check itself
    // (every lambda_new steps), which is where the reference put it.
    update_autotune_threshold();

    // q = node with maximum accumulated error
    int q_id = -1;
    double max_err = -1.0;
    for (const auto& [id, node] : nodes_) {
        if (node.error > max_err) {
            max_err = node.error;
            q_id    = id;
        }
    }
    if (q_id < 0) return;

    // Convergence guard: skip if ema_error is below threshold
    if (nodes_.at(q_id).ema_error < effective_min_insertion_error()) return;

    // f = neighbour of q with maximum accumulated error
    int f_id = -1;
    double f_max_err = -1.0;
    if (adj_.count(q_id)) {
        for (int nb_id : adj_.at(q_id)) {
            auto it = nodes_.find(nb_id);
            if (it == nodes_.end()) continue;
            if (it->second.error > f_max_err) {
                f_max_err = it->second.error;
                f_id      = nb_id;
            }
        }
    }
    if (f_id < 0) return;

    GNGNode& q = nodes_.at(q_id);
    GNGNode& f = nodes_.at(f_id);

    bool q_is_baked = (q.visits >= cfg_.baking_threshold);

    // Determine insertion position
    Eigen::VectorXf new_proto;
    if (q_is_baked && last_x_.has_value()) {
        new_proto = last_x_.value();  // insert at current input
    } else {
        new_proto = 0.5f * (q.prototype + f.prototype);  // midpoint
    }

    int r_id = add_node(new_proto);

    // Connect new node and redistribute errors
    if (q_is_baked) {
        add_edge(r_id, q_id);
        if (f_id != q_id)
            add_edge(r_id, f_id);
    } else {
        remove_edge(q_id, f_id);
        add_edge(q_id, r_id);
        add_edge(r_id, f_id);
    }

    // Need to re-fetch references since nodes_ may have reallocated
    nodes_.at(q_id).error *= cfg_.alpha;
    nodes_.at(f_id).error *= cfg_.alpha;
    nodes_.at(r_id).error  = nodes_.at(q_id).error;
}

// ---------------------------------------------------------------------------
// Public accessors
// ---------------------------------------------------------------------------

int GNG::node_count() const {
    return static_cast<int>(nodes_.size());
}

int GNG::baked_count() const {
    int count = 0;
    for (const auto& [id, node] : nodes_)
        if (node.visits >= cfg_.baking_threshold) ++count;
    return count;
}

float GNG::crystallization_ratio() const {
    int n = node_count();
    if (n == 0) return 0.0f;
    return static_cast<float>(baked_count()) / n;
}

float GNG::context_novelty(const Eigen::VectorXf& x) const {
    float min_d = std::numeric_limits<float>::infinity();
    for (const auto& [id, node] : nodes_) {
        if (node.visits < cfg_.baking_threshold) continue;
        float d = (node.prototype - x).norm();
        if (d < min_d) min_d = d;
    }
    return min_d;
}

std::optional<Eigen::VectorXf> GNG::get_prototype(int node_id) const {
    auto it = nodes_.find(node_id);
    if (it == nodes_.end()) return std::nullopt;
    return it->second.prototype;
}

int GNG::get_visit_count(int node_id) const {
    auto it = nodes_.find(node_id);
    return (it != nodes_.end()) ? it->second.visits : 0;
}

double GNG::get_ema_error(int node_id) const {
    auto it = nodes_.find(node_id);
    return (it != nodes_.end()) ? it->second.ema_error : 0.0;
}

bool GNG::is_crystallised(int node_id) const {
    return get_visit_count(node_id) >= cfg_.baking_threshold;
}

bool GNG::boost_visits(int node_id, int amount) {
    if (!cfg_.learning_enabled) return false;   // inference-only: visits are learned state
    auto it = nodes_.find(node_id);
    if (it == nodes_.end()) return false;
    auto& node = it->second;
    // Only boost unbaked nodes — already-baked nodes don't need acceleration
    if (node.visits >= cfg_.baking_threshold) return false;
    node.visits = std::min(node.visits + amount, cfg_.baking_threshold);
    if (cfg_.bake_min_entries > 0 && node.entries < cfg_.bake_min_entries && node.visits >= cfg_.baking_threshold)
        node.visits = cfg_.baking_threshold - 1;     // a boost is visits, not entries
    return true;
}

int GNG::entry_count(int node_id) const {
    auto it = nodes_.find(node_id);
    return it != nodes_.end() ? it->second.entries : 0;
}

int GNG::prune_unbaked() {
    if (node_count() <= 2) return 0;
    std::vector<int> to_kill;
    for (const auto& [id, node] : nodes_)
        if (node.visits < cfg_.baking_threshold)
            to_kill.push_back(id);
    int pruned = 0;
    for (int id : to_kill) {
        if (node_count() <= 2) break;
        kill_node(id);
        ++pruned;
    }
    return pruned;
}

// ---------------------------------------------------------------------------
// Topology reset — for an owner that has rescaled the input space
// ---------------------------------------------------------------------------

void GNG::reset_topology() {
    nodes_.clear();
    edges_.clear();
    adj_.clear();
    step_             = 0;
    mitosis_count_    = 0;
    drift_count_      = 0;
    last_step_baked_  = false;
    last_pruned_ids_.clear();
    last_death_step_  = -1000000;
    bootstrapped_     = false;
    bootstrap_buf_.clear();
    last_x_.reset();
    running_mean_error_ = 1.0f;
    // next_id_ is NOT reset — see the header contract.
}

// ---------------------------------------------------------------------------
// Mitosis Gatekeeper — split a saturated baked node into two daughters
// ---------------------------------------------------------------------------

bool GNG::maybe_mitosis(int winner_id, const Eigen::VectorXf& x) {
    if (!cfg_.learning_enabled) return false;   // inference-only: no split, no drift, no window reset
    if (!cfg_.mitosis_enabled) return false;
    if (node_count() >= cfg_.max_nodes - 1) return false;

    auto it = nodes_.find(winner_id);
    if (it == nodes_.end()) return false;
    GNGNode& q = it->second;

    // Only consider baked nodes that have enough post-bake data
    if (q.visits <= cfg_.baking_threshold) return false;
    if (q.post_bake_visits < cfg_.mitosis_check_interval) return false;

    // Check post-bake mean error against threshold
    double mean_pb_error = q.post_bake_error / q.post_bake_visits;

    // Stage 4 — the innovation-mean test, before the split decision.  A biased
    // post-bake residual means the world moved: correct the prototype and keep
    // the node.  An unbiased but wide residual falls through to mitosis.
    if (cfg_.drift_ratio > 0.0f && q.post_bake_resid_sum.size() == q.prototype.size()) {
        Eigen::VectorXf mean_resid = q.post_bake_resid_sum / float(q.post_bake_visits);
        const float bias   = mean_resid.norm();
        const float spread = std::sqrt(float(std::max(mean_pb_error, 1e-12)));
        if (spread > 1e-9f && bias / spread > cfg_.drift_ratio) {
            q.prototype += cfg_.drift_gain * mean_resid;
            q.post_bake_visits = 0;
            q.post_bake_error  = 0.0;
            q.post_bake_resid_sum.setZero();
            ++drift_count_;
            return false;
        }
    }

    if (mean_pb_error < cfg_.mitosis_error_threshold) {
        // Not saturated — reset window and continue
        q.post_bake_visits = 0;
        q.post_bake_error  = 0.0;
        if (q.post_bake_resid_sum.size() > 0) q.post_bake_resid_sum.setZero();
        return false;
    }

    // --- Split ---
    // Direction: from prototype toward current input (temporal gradient)
    Eigen::VectorXf dir = x - q.prototype;
    float norm = dir.norm();
    if (norm < 1e-6f) {
        // Degenerate: use random perturbation
        dir = Eigen::VectorXf::Random(q.prototype.size());
        norm = dir.norm();
    }
    dir /= norm;

    // Scale offset as fraction of prototype norm (or fixed small value)
    float proto_norm = q.prototype.norm();
    float offset = cfg_.mitosis_split_distance * (proto_norm > 1e-6f ? proto_norm : 1.0f);

    Eigen::VectorXf proto_a = q.prototype + offset * dir;
    Eigen::VectorXf proto_b = q.prototype - offset * dir;

    // Collect parent's neighbours before killing it
    std::vector<int> neighbours;
    if (adj_.count(winner_id))
        neighbours.assign(adj_.at(winner_id).begin(), adj_.at(winner_id).end());

    kill_node(winner_id);

    int da = add_node(proto_a);
    int db = add_node(proto_b);

    // Connect daughters to each other and to all former neighbours
    add_edge(da, db);
    for (int nb : neighbours) {
        if (nodes_.count(nb)) {
            add_edge(da, nb);
            add_edge(db, nb);
        }
    }

    ++mitosis_count_;
    return true;
}

// ---------------------------------------------------------------------------
// Serialisation — schema 2 (mirrors Python to_dict / from_dict)
// ---------------------------------------------------------------------------

nlohmann::json GNG::to_json() const {
    nlohmann::json j;
    // Schema 3 (Phase 6.5.4): added per-node bake_checked + health, and
    // module-level running_mean_error_, last_step_baked_, last_death_step_,
    // history_ — required for OgmaInstance::clone() byte-equivalence.
    j["schema"]              = 3;
    j["dim"]                 = cfg_.dim;
    j["baking_threshold"]    = cfg_.baking_threshold;
    j["min_insertion_error"] = cfg_.min_insertion_error;
    j["lambda_new"]          = cfg_.lambda_new;
    j["max_age"]             = cfg_.max_age;
    j["stale_prune_enabled"] = cfg_.stale_prune_enabled;
    j["stale_window_factor"] = cfg_.stale_window_factor;
    j["step"]                = step_;
    j["next_id"]             = next_id_;
    j["mitosis_count"]       = mitosis_count_;
    // Stage 4 drift state — emitted ONLY when the test is on (byte-identical otherwise).
    if (cfg_.drift_ratio > 0.0f) {
        j["drift_ratio"] = cfg_.drift_ratio;
        j["drift_gain"]  = cfg_.drift_gain;
        j["drift_count"] = drift_count_;
    }
    j["running_mean_error"]  = running_mean_error_;
    // Insertion-gate self-tuning state.  Emitted ONLY when enabled, so a GNG
    // with autotune off serialises byte-identically to the pre-feature form.
    // The history MUST round-trip: a restored GNG that re-warms from an empty
    // history has no gate for its first kAutotuneWarmup steps and grows
    // unbounded in exactly that window -- same class of bug as EPM Invariant 11.
    // Entries to bake: emitted ONLY when on (byte-identical otherwise).
    if (cfg_.bake_min_entries > 0) {
        j["bake_min_entries"] = cfg_.bake_min_entries;
        j["prev_winner"]      = prev_winner_;
    }
    if (cfg_.insertion_autotune) {
        j["insertion_autotune"]          = cfg_.insertion_autotune;
        j["insertion_autotune_quantile"] = cfg_.insertion_autotune_quantile;
        j["autotune_value"]              = autotune_value_;
        j["autotune_hist"]               = autotune_hist_;
    }
    // Per-node Kalman gain: emitted ONLY in Kalman mode (same guard as above).
    if (cfg_.gain_kind == GainKind::Kalman) {
        j["gain_kind"]       = "kalman";
        j["kalman_p0"]       = cfg_.kalman_p0;
        j["kalman_q"]        = cfg_.kalman_q;
        j["kalman_gain_cap"] = cfg_.kalman_gain_cap;
    }
    // Retention settings: emitted only when any differs from the default, so a default GNG
    // serialises byte-identically to the pre-feature form.  Without them a restored GNG
    // silently ran with the default forgetting rules (from_json rebuilds the config).
    {
        const Config d{};
        const bool custom =
               cfg_.health_death_spares_baked != d.health_death_spares_baked
            || cfg_.health_boost           != d.health_boost
            || cfg_.health_base_decay      != d.health_base_decay
            || cfg_.health_resilience_k    != d.health_resilience_k
            || cfg_.health_death_threshold != d.health_death_threshold
            || cfg_.health_death_min_nodes != d.health_death_min_nodes
            || cfg_.death_cooldown_steps   != d.death_cooldown_steps
            || cfg_.max_deaths_per_tick    != d.max_deaths_per_tick
            || cfg_.near_baked_fraction    != d.near_baked_fraction;
        if (custom) {
            j["health"] = {
                {"spares_baked",    cfg_.health_death_spares_baked},
                {"boost",           cfg_.health_boost},
                {"base_decay",      cfg_.health_base_decay},
                {"resilience_k",    cfg_.health_resilience_k},
                {"death_threshold", cfg_.health_death_threshold},
                {"death_min_nodes", cfg_.health_death_min_nodes},
                {"death_cooldown",  cfg_.death_cooldown_steps},
                {"max_deaths",      cfg_.max_deaths_per_tick},
                {"near_baked",      cfg_.near_baked_fraction},
            };
        }
    }
    j["last_step_baked"]     = last_step_baked_;
    j["last_death_step"]     = last_death_step_;
    j["history"]             = history_;
    if (last_x_) {
        std::vector<float> lx(last_x_->data(), last_x_->data() + last_x_->size());
        j["last_x"] = lx;
    } else {
        j["last_x"] = nullptr;
    }

    nlohmann::json nodes_arr = nlohmann::json::array();
    for (const auto& [id, node] : nodes_) {
        nlohmann::json nj;
        nj["id"]               = id;
        nj["error"]            = node.error;
        nj["ema_error"]        = node.ema_error;
        nj["visits"]           = node.visits;
        nj["last_visited_step"]= node.last_visited_step;
        nj["bake_checked"]     = node.bake_checked;
        nj["post_bake_visits"] = node.post_bake_visits;
        nj["post_bake_error"]  = node.post_bake_error;
        if (cfg_.bake_min_entries > 0) nj["entries"] = node.entries;
        if (cfg_.drift_ratio > 0.0f && node.post_bake_resid_sum.size() > 0) {
            std::vector<float> rs(node.post_bake_resid_sum.data(),
                                  node.post_bake_resid_sum.data() + node.post_bake_resid_sum.size());
            nj["post_bake_resid_sum"] = rs;
        }
        nj["health"]           = node.health;
        if (cfg_.gain_kind == GainKind::Kalman) nj["p"] = node.p;
        std::vector<float> proto(node.prototype.data(),
                                  node.prototype.data() + node.prototype.size());
        nj["prototype"] = proto;
        nodes_arr.push_back(nj);
    }
    j["nodes"] = nodes_arr;

    nlohmann::json edges_arr = nlohmann::json::array();
    for (const auto& [ek, age] : edges_) {
        int lo = static_cast<int>(ek >> 32);
        int hi = static_cast<int>(ek & 0xFFFFFFFFu);
        nlohmann::json ej;
        ej["positions"] = {lo, hi};
        ej["age"]       = age;
        edges_arr.push_back(ej);
    }
    j["edges"] = edges_arr;

    // The rest of the state, and the hash containers' bucket counts and adjacency order, so load_state()
    // rebuilds an identical graph (2026-11-28, brain persistence; v3/ordered_replay.hpp).
    j["bkt_nodes"] = nodes_.bucket_count();
    j["bkt_edges"] = edges_.bucket_count();
    j["bkt_adj"]   = adj_.bucket_count();
    nlohmann::json adj_arr = nlohmann::json::array();
    for (const auto& [id, set] : adj_) adj_arr.push_back({id, set.bucket_count(), std::vector<int>(set.begin(), set.end())});
    j["adj"] = std::move(adj_arr);
    j["bootstrapped"] = bootstrapped_;
    if (!bootstrap_buf_.empty()) {
        nlohmann::json bb = nlohmann::json::array();
        for (auto const& v : bootstrap_buf_) bb.push_back(std::vector<float>(v.data(), v.data() + v.size()));
        j["bootstrap_buf"] = std::move(bb);
    }
    j["neuro_min_insertion_scale"] = neuro_min_insertion_scale_;
    j["last_pruned_ids"] = last_pruned_ids_;
    // drift_count and prev_winner stay where they were, emitted only while their features are on: neither is
    // read with the feature off.

    return j;
}

GNG GNG::from_json(const nlohmann::json& j) {
    // A GNG built from a file alone: the config fields the file carries, then the state.  A module that
    // owns a configured GNG restores into it with load_state() instead, keeping its own config (a
    // config rebuilt from the file falls back to defaults for every rate the file does not carry:
    // epsilon_b, epsilon_n, alpha, beta, max_nodes, bake_gate, mitosis -- found 2026-11-28).
    GNG::Config cfg;
    cfg.dim                 = j.value("dim",                 128);
    cfg.baking_threshold    = j.value("baking_threshold",    100);
    cfg.min_insertion_error = j.value("min_insertion_error", 0.02f);
    cfg.insertion_autotune          = j.value("insertion_autotune", false);
    cfg.insertion_autotune_quantile = j.value("insertion_autotune_quantile", 0.30f);
    cfg.gain_kind           = j.value("gain_kind", std::string("linear")) == "kalman"
                                  ? GainKind::Kalman : GainKind::Linear;
    cfg.kalman_p0           = j.value("kalman_p0",       1.0f);
    cfg.kalman_q            = j.value("kalman_q",        0.0f);
    cfg.kalman_gain_cap     = j.value("kalman_gain_cap", 1.0f);
    cfg.lambda_new          = j.value("lambda_new",          25);
    cfg.max_age             = j.value("max_age",             88);
    cfg.stale_prune_enabled = j.value("stale_prune_enabled", true);
    cfg.stale_window_factor = j.value("stale_window_factor", 3.0f);
    cfg.drift_ratio         = j.value("drift_ratio", 0.0f);
    cfg.drift_gain          = j.value("drift_gain",  1.0f);
    cfg.bake_min_entries    = j.value("bake_min_entries", 0);
    if (j.contains("health") && j["health"].is_object()) {
        auto const& h = j["health"];
        Config d{};
        cfg.health_death_spares_baked = h.value("spares_baked",    d.health_death_spares_baked);
        cfg.health_boost              = h.value("boost",           d.health_boost);
        cfg.health_base_decay         = h.value("base_decay",      d.health_base_decay);
        cfg.health_resilience_k       = h.value("resilience_k",    d.health_resilience_k);
        cfg.health_death_threshold    = h.value("death_threshold", d.health_death_threshold);
        cfg.health_death_min_nodes    = h.value("death_min_nodes", d.health_death_min_nodes);
        cfg.death_cooldown_steps      = h.value("death_cooldown",  d.death_cooldown_steps);
        cfg.max_deaths_per_tick       = h.value("max_deaths",      d.max_deaths_per_tick);
        cfg.near_baked_fraction       = h.value("near_baked",      d.near_baked_fraction);
    }
    GNG gng(cfg);
    gng.load_state(j);
    return gng;
}

void GNG::load_state(const nlohmann::json& j) {
    // The state of a to_json() payload into THIS GNG; cfg_ is left as configured.  Hash containers are
    // rebuilt in their saved iteration order at their saved bucket counts (v3/ordered_replay.hpp), so the
    // restored graph ticks on byte-identically.  A payload from before 2026-11-28 carries no bucket
    // counts or adjacency order: it loads with the content right and the order fresh, as before.
    step_          = j.value("step",          0);
    next_id_       = j.value("next_id",       0);
    mitosis_count_ = j.value("mitosis_count", 0);
    drift_count_   = j.value("drift_count",   0);
    // The retention settings are written into the file on purpose (to_json: a restored GNG must not fall back to
    // the default forgetting rules), so they are the one part of the config loaded here.  The saved values are the
    // source's own, so loading them cannot split a restored graph from the one it continues.
    if (j.contains("health") && j["health"].is_object()) {
        auto const& h = j["health"];
        cfg_.health_death_spares_baked = h.value("spares_baked",    cfg_.health_death_spares_baked);
        cfg_.health_boost              = h.value("boost",           cfg_.health_boost);
        cfg_.health_base_decay         = h.value("base_decay",      cfg_.health_base_decay);
        cfg_.health_resilience_k       = h.value("resilience_k",    cfg_.health_resilience_k);
        cfg_.health_death_threshold    = h.value("death_threshold", cfg_.health_death_threshold);
        cfg_.health_death_min_nodes    = h.value("death_min_nodes", cfg_.health_death_min_nodes);
        cfg_.death_cooldown_steps      = h.value("death_cooldown",  cfg_.death_cooldown_steps);
        cfg_.max_deaths_per_tick       = h.value("max_deaths",      cfg_.max_deaths_per_tick);
        cfg_.near_baked_fraction       = h.value("near_baked",      cfg_.near_baked_fraction);
    }
    autotune_value_ = j.value("autotune_value", -1.0f);
    prev_winner_    = j.value("prev_winner", -1);
    autotune_hist_.clear();
    if (j.contains("autotune_hist") && j["autotune_hist"].is_array()) {
        auto h = j["autotune_hist"].get<std::vector<double>>();
        autotune_hist_.assign(h.begin(), h.end());
    }
    bootstrapped_       = j.value("bootstrapped", true);
    bootstrap_buf_.clear();
    if (j.contains("bootstrap_buf") && j["bootstrap_buf"].is_array())
        for (auto const& v : j["bootstrap_buf"]) {
            auto f = v.get<std::vector<float>>();
            bootstrap_buf_.push_back(Eigen::Map<const Eigen::VectorXf>(f.data(), Eigen::Index(f.size())));
        }
    neuro_min_insertion_scale_ = j.value("neuro_min_insertion_scale", neuro_min_insertion_scale_);
    running_mean_error_ = j.value("running_mean_error", 1.0f);
    last_step_baked_    = j.value("last_step_baked",    false);
    last_death_step_    = j.value("last_death_step",    -1000000);
    history_.clear();
    if (j.contains("history") && j["history"].is_array()) history_ = j["history"].get<std::vector<int>>();
    last_pruned_ids_.clear();
    if (j.contains("last_pruned_ids") && j["last_pruned_ids"].is_array())
        last_pruned_ids_ = j["last_pruned_ids"].get<std::vector<int>>();
    last_x_.reset();
    if (j.contains("last_x") && !j["last_x"].is_null()) {
        auto lx_vec = j["last_x"].get<std::vector<float>>();
        last_x_ = Eigen::Map<const Eigen::VectorXf>(lx_vec.data(), Eigen::Index(lx_vec.size()));
    }

    const float p0 = cfg_.kalman_p0;
    detail::replay_ordered(nodes_, j.value("bkt_nodes", size_t(0)), j.at("nodes"),
        [p0](auto& m, nlohmann::json const& nj) {
            GNGNode& node = m[nj.at("id").get<int>()];
            auto proto_vec = nj.at("prototype").get<std::vector<float>>();
            node.prototype = Eigen::Map<const Eigen::VectorXf>(proto_vec.data(), Eigen::Index(proto_vec.size()));
            node.error             = nj.value("error",             0.0);
            node.ema_error         = nj.value("ema_error",         0.0);
            node.visits            = nj.value("visits",            0);
            node.last_visited_step = nj.value("last_visited_step", 0);
            node.bake_checked      = nj.value("bake_checked",      false);
            node.post_bake_visits  = nj.value("post_bake_visits",  0);
            node.post_bake_error   = nj.value("post_bake_error",   0.0);
            node.entries           = nj.value("entries",           0);
            if (nj.contains("post_bake_resid_sum") && nj["post_bake_resid_sum"].is_array()) {
                auto rs = nj["post_bake_resid_sum"].get<std::vector<float>>();
                node.post_bake_resid_sum = Eigen::Map<const Eigen::VectorXf>(rs.data(), Eigen::Index(rs.size()));
            }
            node.health            = nj.value("health",            1.0f);
            node.p                 = nj.value("p",                 p0);
        });
    detail::replay_ordered(edges_, j.value("bkt_edges", size_t(0)), j.at("edges"),
        [this](auto& m, nlohmann::json const& ej) {
            auto positions = ej.at("positions").get<std::vector<int>>();
            if (positions.size() == 2) m[edge_key(positions[0], positions[1])] = ej.value("age", 0);
        });
    if (j.contains("adj") && j["adj"].is_array()) {
        // [[id, bucket_count, [neighbours in order]], ...] in adj_'s own order
        detail::replay_ordered(adj_, j.value("bkt_adj", size_t(0)), j["adj"],
            [](auto& m, nlohmann::json const& aj) {
                auto& set = m[aj.at(0).get<int>()];
                detail::replay_ordered(set, aj.at(1).get<size_t>(), aj.at(2).get<std::vector<int>>(),
                    [](auto& st, int nb) { st.insert(nb); });
            });
    } else {   // an older payload: adjacency from the edges, every node with an entry
        adj_.clear();
        for (auto const& [id, _] : nodes_) adj_[id];
        for (auto const& [ek, _] : edges_) {
            int a = int(ek >> 32), b = int(ek & 0xFFFFFFFFu);
            adj_[a].insert(b); adj_[b].insert(a);
        }
    }
}

} // namespace v3
} // namespace ami_ogma
