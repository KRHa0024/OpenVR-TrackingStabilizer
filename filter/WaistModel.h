#pragma once
#include "PoseMath.h"

namespace ots::filter {
// The joints a model last worked with (world space, metres), for visualising it.
struct ModelDebug {
    double t = -1;           // when (the filter's clock); -1 = never
    bool estimating = false; // from a loss estimate; false = from a healthy observation
    bool haveShoulder = false, haveElbow = false;
    math::Vec neck, shoulder, elbow, end; // end: the hand (hand model) or the waist (waist model)
};

struct BodyConfig {
    bool enabled = false; // only the explicitly mapped waist receives this flag
    double neckDown = .12; // HMD origin -> neck pivot, meters in HMD coordinates
    double neckBack = .08;
};

// A head/neck segment and one rigid torso segment. Learns the torso length and the
// tracker mounting direction from healthy observations; never integrates acceleration.
class WaistModel {
public:
    void Configure(const BodyConfig& cfg);
    void Reset();
    void Reference(const vr::DriverPose_t& pose, double t);
    void Observe(const vr::DriverPose_t& waist, double t);
    bool Predict(double t, math::Quat waistRotation, double rotationTime, math::Vec* out) const;
    // Without a usable rotation: `current`, moved only as far as needed to stay within a torso's length of
    // the neck. Bending over leaves the waist in place, walking takes it along.
    bool Follow(double t, math::Vec current, math::Vec* out) const;
    // At the start of a loss. Someone sitting or bending can already be further from the neck than the torso
    // was learned to be: that distance is then the limit, so nothing is pulled in.
    void BeginLoss(double t, math::Vec output);
    bool Ready() const { return ready_; }
    double TorsoLength() const { return math::Length(torso_); }
    const ModelDebug& Debug() const { return debug_; }
private:
    bool Neck(double t, math::Vec* out) const;
    BodyConfig cfg_;
    vr::DriverPose_t head_{};
    double headT_ = -1, sampleT_ = -1, stableSince_ = -1;
    unsigned samples_ = 0;
    math::Vec torso_{};
    double lossReach_ = 0;
    double length_ = 0; // the last fit's, kept while the direction is being learned again
    bool ready_ = false;
    mutable ModelDebug debug_;
};
} // namespace ots::filter
