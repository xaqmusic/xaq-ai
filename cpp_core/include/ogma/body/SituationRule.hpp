#pragma once
// =============================================================================
// SituationRule.hpp — a prediction rule nobody wrote (pendulum cart plan §13.7, E8a)
// =============================================================================
//
// Predicts a few numbers from a vector of readings, with nothing in it chosen for a particular body:
//
//   situations   a real EPM over the first `zdim` readings, each over its own spread (taken from the first `warm`
//                readings, then fixed: an adaptive normaliser is part of the encoder).  The vocabulary is the EPM's.
//   rules        one linear rule per situation over the whole input vector, learned by recursive least squares at the
//                situation the EPM names.  A state whose nearest situation has under `ready` readings uses one rule
//                learned over everything.
//
// The input is f = [1, z_1 .. z_zdim, the rest].  Header-only; depends on the EPM.  Not written for the pendulum: the
// widths are given at construction.
//
// predict() is const and reads only what learn() wrote, so several threads may predict between two learns.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/EPM.hpp"

namespace ogma::body {

class SituationRule {
public:
    static constexpr int MAXF = 16, MAXZ = 8, MAXO = 4;

    SituationRule(int zdim, int fdim, int outs, double min_insertion_error, int warm = 500, double ready = 30.0)
        : Z_(zdim), F_(fdim), O_(outs), warm_(warm), ready_(ready) {
        all_.init(F_);
        epm_.set_id("epm_rule_situation");
        epm_.on_setup(&bus_, ogma::ParamMap{
            {"modality_group", std::string("rule")}, {"modality_name", std::string("situation")},
            {"encoder_kind", std::string("identity")}, {"input_topic", std::string("obs.rule.situation")},
            {"projection_dim", int64_t{Z_}}, {"subtract_descending_prediction", false},
            {"baking_threshold", int64_t{50}}, {"min_insertion_error", min_insertion_error},
            {"health_death_spares_baked", true},
        });
    }

    void learn(const double* f, const double* y) {
        all_.learn(f, y, F_, O_);
        if (seen_ < warm_) { for (int i = 0; i < Z_; ++i) ss_[i] += f[i + 1] * f[i + 1]; if (++seen_ == warm_) for (int i = 0; i < Z_; ++i) scale_[i] = 1.0 / std::max(1e-9, std::sqrt(ss_[i] / warm_)); return; }
        Eigen::VectorXf v(Z_); for (int i = 0; i < Z_; ++i) v(i) = static_cast<float>(f[i + 1] * scale_[i]);
        ++tick_; bus_.begin_tick(tick_);
        auto c = std::make_shared<ogma::ConsensusToken>(); c->tick_id = tick_; c->producer_id = "rule"; c->fused_embedding = v;
        bus_.publish("obs.rule.situation", c); epm_.tick(tick_); bus_.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus_.last_value("reality.rule.situation"));
        if (!tok) return;
        bool rebuild = false;
        for (int id : tok->pruned_ids) rebuild |= nodes_.erase(id) > 0;
        nodes_n_ = tok->node_count;
        if (tok->winner_id >= 0 && tok->winner_prototype.size() == Z_) {
            auto it = nodes_.find(tok->winner_id);
            if (it == nodes_.end()) { it = nodes_.emplace(tok->winner_id, std::make_unique<Node>()).first; it->second->r.init(F_); rebuild = true; }
            Node& n = *it->second;
            for (int i = 0; i < Z_; ++i) n.proto[i] = tok->winner_prototype(i);
            n.r.learn(f, y, F_, O_); n.n += 1;
            if (!rebuild && n.flat >= 0) for (int i = 0; i < Z_; ++i) flat_[n.flat].p[i] = n.proto[i];
        }
        if (rebuild) {
            flat_.clear();
            for (auto& kv : nodes_) { Flat fl; fl.n = kv.second.get(); for (int i = 0; i < Z_; ++i) fl.p[i] = kv.second->proto[i]; kv.second->flat = static_cast<int>(flat_.size()); flat_.push_back(fl); }
        }
    }

    // `hint` (optional, in and out): the situation the caller's last state was nearest to; the search starts there.
    void predict(const double* f, double* y, int* hint = nullptr) const {
        const Rls* r = &all_;
        const int N = static_cast<int>(flat_.size());
        if (N > 0) {
            double zs[MAXZ]; for (int i = 0; i < Z_; ++i) zs[i] = f[i + 1] * scale_[i];
            int bi = -1; double bd = 1e300;
            if (hint && *hint >= 0 && *hint < N && flat_[*hint].n->n >= ready_) {
                double d = 0; for (int i = 0; i < Z_; ++i) { const double e = zs[i] - flat_[*hint].p[i]; d += e * e; }
                bd = d; bi = *hint;
            }
            for (int j = 0; j < N; ++j) {
                if (j == bi || flat_[j].n->n < ready_) continue;
                const float* p = flat_[j].p; double d = 0; int i = 0;
                for (; i < Z_; ++i) { const double e = zs[i] - p[i]; d += e * e; if (d >= bd) break; }
                if (i < Z_) continue;
                bd = d; bi = j;
            }
            if (bi >= 0) { r = &flat_[bi].n->r; if (hint) *hint = bi; }
        }
        for (int o = 0; o < O_; ++o) { double s = 0; for (int i = 0; i < F_; ++i) s += r->w[o][i] * f[i]; y[o] = s; }
    }

    int situations() const { return nodes_n_; }
    int ruled() const { int k = 0; for (auto const& kv : nodes_) k += kv.second->n >= ready_; return k; }

private:
    struct Rls {
        double w[MAXO][MAXF] = {}, P[MAXF][MAXF] = {};
        void init(int F) { for (int i = 0; i < F; ++i) P[i][i] = 1e4; }
        void learn(const double* f, const double* y, int F, int O) {
            double Pf[MAXF] = {}, fPf = 1.0;
            for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) Pf[i] += P[i][j] * f[j];
            for (int i = 0; i < F; ++i) fPf += f[i] * Pf[i];
            for (int o = 0; o < O; ++o) { double p = 0; for (int i = 0; i < F; ++i) p += w[o][i] * f[i]; const double e = y[o] - p; for (int i = 0; i < F; ++i) w[o][i] += Pf[i] / fPf * e; }
            for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) P[i][j] -= Pf[i] * Pf[j] / fPf;
        }
    };
    struct Node { float proto[MAXZ] = {}; Rls r; double n = 0; int flat = -1; };
    struct Flat { float p[MAXZ]; const Node* n; };

    int Z_, F_, O_, warm_; double ready_;
    ogma::InProcessBus bus_; ogma::EPM epm_; uint64_t tick_ = 0;
    Rls all_; double ss_[MAXZ] = {}, scale_[MAXZ] = {1, 1, 1, 1, 1, 1, 1, 1}; int seen_ = 0, nodes_n_ = 0;
    std::map<int, std::unique_ptr<Node>> nodes_;
    std::vector<Flat> flat_;
};

}  // namespace ogma::body
