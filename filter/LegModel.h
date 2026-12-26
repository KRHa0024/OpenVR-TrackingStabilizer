#pragma once
#include "WaistModel.h"

namespace ots::filter {
struct LegConfig {
    bool enabled = false; // only the devices mapped to a foot receive this flag
};

// Keeps a hidden foot planted where it was, and pulls it along only when the body moves further away than
// the leg is long. Replays (docs/body-model.md) showed adding the waist's movement to the foot doubles
// the error: people mostly shift their weight over feet that stay put.
// The leg's length is learned while the foot is visible, from the waist tracker when there is one and
// from the neck otherwise; nobody has to enter a height.
class LegModel {
public:
    void Configure(const LegConfig& cfg, const BodyConfig& neck);
    void Reset();
    // `waist`: the waist tracker's corrected pose (waistTime < 0: there is none).
    void Reference(const vr::DriverPose_t& head, double headTime, const vr::DriverPose_t& waist, double waistTime);
    void Observe(const vr::DriverPose_t& foot, double t);
    void BeginLoss();
    // Where the foot last put at `current` is now. False without a trustworthy waist or neck.
    bool Predict(double t, math::Vec current, math::Vec* out);
    bool Ready() const { return waist_.Ready() || neck_.Ready(); }
    double Length() const { return waist_.Ready() ? waist_.reach : neck_.Ready() ? neck_.reach : 0; }
    const ModelDebug& Debug() const { return debug_; }

private:
    // The furthest the foot has been from one pivot. Single outliers barely move it.
    struct Reach {
        double reach = 0, since = -1, last = -1;
        void Learn(double distance, double min, double max, double t);
        bool Ready() const { return reach > 0 && last - since >= .5; }
    };
    bool Waist(double t, math::Vec* out) const;
    bool Neck(double t, math::Vec* out) const;

    LegConfig cfg_;
    BodyConfig body_;
    vr::DriverPose_t head_{}, waistPose_{};
    double headTime_ = -1, waistTime_ = -1;
    Reach waist_, neck_;
    math::Vec previous_{};
    int previousPivot_ = 0;
    double episodeReach_ = 0; // leg length used in this loss: never shorter than the leg was when it began // 0 none, 1 waist, 2 neck
    ModelDebug debug_;
};
} // namespace ots::filter
