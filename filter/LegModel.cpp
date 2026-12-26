#include "LegModel.h"

namespace ots::filter {
using namespace math;

void LegModel::Configure(const LegConfig& c, const BodyConfig& neck) {
    if (c.enabled != cfg_.enabled || neck.neckDown != body_.neckDown || neck.neckBack != body_.neckBack) Reset();
    cfg_ = c;
    body_ = neck;
}

void LegModel::Reset() {
    waist_ = neck_ = {};
    headTime_ = waistTime_ = -1;
    previousPivot_ = 0;
}

void LegModel::Reference(const vr::DriverPose_t& head, double headTime, const vr::DriverPose_t& waist, double waistTime) {
    head_ = head; headTime_ = headTime;
    waistPose_ = waist; waistTime_ = waistTime;
}

bool LegModel::Waist(double t, Vec* out) const {
    if (!Good(waistPose_) || waistTime_ < 0 || t < waistTime_ || t - waistTime_ > .1) return false;
    *out = WorldPosition(waistPose_);
    return true;
}

bool LegModel::Neck(double t, Vec* out) const {
    return headTime_ >= 0 && t >= headTime_ && t - headTime_ <= .1 && NeckPosition(head_, body_.neckDown, body_.neckBack, out);
}

void LegModel::Reach::Learn(double d, double min, double max, double t) {
    if (!std::isfinite(d) || d > max) return;
    if (since < 0 || t < last) since = t;
    last = t;
    if (reach == 0) reach = min;
    if (d > reach) reach += (d - reach) * .02;
}

void LegModel::Observe(const vr::DriverPose_t& foot, double t) {
    if (!cfg_.enabled || !Good(foot)) return;
    const Vec p = WorldPosition(foot);
    Vec pivot;
    if (Neck(t, &pivot)) {
        neck_.Learn(math::Length(p - pivot), .9, 1.9, t);
        debug_ = {t, false, false, false, pivot, {}, {}, p};
    }
    if (Waist(t, &pivot)) {
        waist_.Learn(math::Length(p - pivot), .5, 1.25, t);
        debug_ = {t, false, false, false, pivot, {}, {}, p};
    }
}

void LegModel::BeginLoss() { previousPivot_ = 0; }

bool LegModel::Predict(double t, Vec current, Vec* out) {
    Vec pivot;
    int which = 0;
    if (waist_.Ready() && Waist(t, &pivot)) which = 1;
    else if (neck_.Ready() && Neck(t, &pivot)) which = 2;
    // A reference that jumps is not a body that moved: skip this update and go on from the new place.
    if (which != 0 && which != previousPivot_)
        episodeReach_ = std::max(which == 1 ? waist_.reach : neck_.reach, math::Length(current - pivot) + .02);
    const bool jumped = which != 0 && which == previousPivot_ && math::Length(pivot - previous_) > .15;
    previousPivot_ = which;
    previous_ = pivot;
    if (!cfg_.enabled || which == 0 || jumped) return false;

    const double reach = episodeReach_;
    Vec v = current - pivot;
    if (math::Length(v) > reach) {
        // Slide along the floor (keep the height) while the leg can still reach that height.
        const double flat = std::hypot(v.x, v.z);
        const double y = std::clamp(v.y, -reach, reach);
        const double k = flat > 0 ? std::sqrt(std::max(0.0, reach * reach - y * y)) / flat : 0;
        v = {v.x * std::min(1.0, k), y, v.z * std::min(1.0, k)};
    }
    *out = pivot + v;
    if (!Finite(*out)) return false;
    debug_ = {t, true, false, false, pivot, {}, {}, *out};
    return true;
}
} // namespace ots::filter
