#include "WaistModel.h"

namespace ots::filter {
using namespace math;
void WaistModel::Configure(const BodyConfig& c) {
    if (c.enabled != cfg_.enabled || c.neckDown != cfg_.neckDown || c.neckBack != cfg_.neckBack) Reset();
    cfg_ = c;
}
void WaistModel::Reset() {
    ready_ = false; samples_ = 0; stableSince_ = sampleT_ = headT_ = -1; torso_ = {}; length_ = 0;
}
void WaistModel::Reference(const vr::DriverPose_t& p, double t) {
    // Never reuse a calibration across an HMD disconnect / reconnect.
    if (!p.deviceIsConnected) Reset();
    head_ = p; headT_ = t;
}
bool WaistModel::Neck(double t, Vec* out) const {
    return cfg_.enabled && t >= headT_ && t-headT_ <= .1 && NeckPosition(head_,cfg_.neckDown,cfg_.neckBack,out);
}
void WaistModel::Observe(const vr::DriverPose_t& p, double t) {
    Vec neck;
    if (!Good(p) || !Neck(t,&neck)) { stableSince_ = -1; samples_ = 0; return; }
    debug_ = {t, false, false, false, neck, {}, {}, WorldPosition(p)};
    const Vec local = Rotate(Conjugate(WorldRotation(p)), neck-WorldPosition(p));
    const double len = Length(local);
    // Conservative anthropometric envelope; no assumed floor or tracker role.
    if (len < .25 || len > .85 || !Finite(local)) { ready_ = false; stableSince_ = -1; return; }
    const bool changed = Length(local-torso_) > .08;
    if (ready_ && !changed) return;
    ready_ = false;
    if (stableSince_ < 0 || changed || t-sampleT_ > .1 || t <= sampleT_) {
        torso_ = local; stableSince_ = t; samples_ = 1;
    } else {
        torso_ = torso_ + (local-torso_)*(1.0/double(++samples_));
    }
    sampleT_ = t;
    ready_ = samples_ >= 20 && t-stableSince_ >= .5;
    if (ready_) length_ = Length(torso_);
}
void WaistModel::BeginLoss(double t, Vec output) {
    Vec neck;
    lossReach_ = length_ > 0 && Neck(t,&neck) ? std::max(length_,Length(output-neck)) + .02 : 0;
}
bool WaistModel::Follow(double t, Vec current, Vec* out) const {
    Vec neck;
    if (lossReach_ <= 0 || lossReach_ > .90 || !Neck(t,&neck)) return false;
    const double reach = lossReach_;
    Vec v = current-neck;
    if (Length(v) > reach) {
        // Level, as people walk, while the torso can still be that high.
        const double flat = std::hypot(v.x,v.z), y = std::clamp(v.y,-reach,reach);
        const double k = flat > 0 ? std::min(1.0,std::sqrt(std::max(0.0,reach*reach-y*y))/flat) : 0;
        v = {v.x*k,y,v.z*k};
    }
    *out = neck+v;
    if (!Finite(*out)) return false;
    debug_ = {t, true, false, false, neck, {}, {}, *out};
    return true;
}
bool WaistModel::Predict(double t, Quat q, double rotationTime, Vec* out) const {
    Vec neck;
    if (!ready_ || !Unit(q) || t < rotationTime || t-rotationTime > .1 || !Neck(t,&neck)) return false;
    *out = neck-Rotate(q,torso_);
    if (!Finite(*out)) return false;
    debug_ = {t, true, false, false, neck, {}, {}, *out};
    return true;
}
} // namespace ots::filter
