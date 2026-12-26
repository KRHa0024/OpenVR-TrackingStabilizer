#include "OutlierCheck.h"

namespace ots::filter {
using namespace math;

void OutlierCheck::Configure(const OutlierConfig& c, const BodyConfig& neck) {
    if (c.enabled != cfg_.enabled || c.part != cfg_.part) Reset();
    cfg_ = c;
    body_ = neck;
}

void OutlierCheck::Reset() {
    headTime_ = prevT_ = inReachSince_ = outsideSince_ = -1;
    prevGood_ = lost_ = attached_ = outside_ = flew_ = false;
    reach_ = 0;
    recent_.clear();
}

// Until something longer has been seen, a body most adults fit in; never more than anyone's.
double OutlierCheck::Limit() const {
    const double usual = cfg_.part == BodyPart::Hand ? .85 : cfg_.part == BodyPart::Waist ? .60 : 1.40;
    return std::max(usual, reach_) + cfg_.margin;
}

const OutlierCheck::Sample* OutlierCheck::Before(double t) const {
    for (auto it = recent_.rbegin(); it != recent_.rend(); ++it)
        if (it->t <= t) return &*it;
    return nullptr;
}

// Both the device itself and its distance from the neck change fast: a head tracking glitch moves the neck,
// not the device. Judged over up to a quarter of a second.
bool OutlierCheck::Leaving(const Vec& p, double distance, double t) const {
    const Sample* s = Before(t - .25);
    if (!s && !recent_.empty()) s = &recent_.front();
    if (!s || t - s->t < .05) return false;
    const double dt = t - s->t;
    return Length(p - s->p) / dt > cfg_.leaveSpeed && (distance - s->distance) / dt > cfg_.leaveSpeed;
}

// Back from now to where the device was not yet moving fast, seen from the neck. Not where it was not yet moving
// away: a hand in front of the body can fly past the head first.
void OutlierCheck::FindFlightStart() {
    double slow = 0;
    for (size_t i = recent_.size(); i-- > 0;) {
        size_t j = i;
        while (j > 0 && recent_[i].t - recent_[j].t < .05) --j;
        flightStart_ = recent_[i];
        if (i == j) break;
        const double speed = Length((recent_[i].p - recent_[i].neck) - (recent_[j].p - recent_[j].neck)) / (recent_[i].t - recent_[j].t);
        if (slow == 0) slow = std::max(1.0, speed / 2);
        if (speed < slow) break;
    }
    flew_ = true;
}

bool OutlierCheck::FlightStart(double t, Vec* out) const {
    if (!flew_) return false;
    Vec neck;
    const bool seen = headTime_ >= 0 && t >= headTime_ && t - headTime_ <= .1 && NeckPosition(head_, body_.neckDown, body_.neckBack, &neck);
    *out = seen ? flightStart_.p + (neck - flightStart_.neck) : flightStart_.p;
    return true;
}

const char* OutlierCheck::Check(const vr::DriverPose_t& in, double t) {
    if (!cfg_.enabled || cfg_.part == BodyPart::None) return nullptr;
    if (!in.deviceIsConnected) { Reset(); return nullptr; }

    const bool gap = prevT_ >= 0 && t - prevT_ > .1;
    if (!Good(in) || gap) {
        lost_ = true;
        recent_.clear();
    }
    bool jumped = false;
    const Vec p = WorldPosition(in);
    if (Good(in) && prevGood_ && t - prevT_ <= .05) {
        // As in the filter's step limiter: poses can arrive out of sample order, so no negative time.
        const double dt = std::max(0.0, (t + in.poseTimeOffset) - (prevT_ + prev_.poseTimeOffset));
        const Vec v = Rotate(prev_.qWorldFromDriverRotation, {prev_.vecVelocity[0], prev_.vecVelocity[1], prev_.vecVelocity[2]});
        jumped = Length(p - (WorldPosition(prev_) + v * dt)) > cfg_.jump;
    }
    prev_ = in;
    prevT_ = t;
    prevGood_ = Good(in);
    if (!prevGood_) return nullptr; // the filter holds this one anyway

    Vec neck;
    if (headTime_ < 0 || t < headTime_ || t - headTime_ > .1 || !NeckPosition(head_, body_.neckDown, body_.neckBack, &neck)) {
        // Nothing to judge the place by. A place already refused stays refused until the time runs out.
        if (outside_ && t - outsideSince_ <= cfg_.giveUp) return "outside the body's reach";
        outside_ = false;
        inReachSince_ = -1;
        recent_.clear();
        return attached_ && jumped ? "jumped away from the body" : nullptr;
    }

    const double distance = Length(p - neck);
    const bool leaving = Leaving(p, distance, t);
    if (distance <= Limit() - (leaving && attached_ && !outside_ ? cfg_.margin - cfg_.flyMargin : 0)) {
        outside_ = false;
        lost_ = false;
        flew_ = false;
        if (inReachSince_ < 0 || jumped) inReachSince_ = t;
        if (t - inReachSince_ >= .5) {
            attached_ = true;
            const double most = cfg_.part == BodyPart::Hand ? 1.10 : cfg_.part == BodyPart::Waist ? .85 : 1.80;
            if (distance > reach_ && !leaving) reach_ += (std::min(distance, most) - reach_) * .02;
        }
        while (!recent_.empty() && recent_.front().t < t - 1.5) recent_.pop_front();
        if (recent_.empty() || t - recent_.back().t >= .01) recent_.push_back({t, p, neck, distance});
        if (jumped) recent_.clear();
        return attached_ && jumped ? "jumped away from the body" : nullptr;
    }

    inReachSince_ = -1;
    if (!attached_) return nullptr;
    if (!outside_) {
        // How it got here.
        if (leaving && !jumped && !lost_) FindFlightStart();
        if (!jumped && !lost_ && !leaving) {
            attached_ = false; // carried out of reach: it is not on the body any more
            return nullptr;
        }
        outside_ = true;
        outsideSince_ = t;
    }
    if (t - outsideSince_ > cfg_.giveUp) {
        attached_ = outside_ = lost_ = false;
        return nullptr;
    }
    return "outside the body's reach";
}
} // namespace ots::filter
