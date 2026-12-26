#pragma once
#include "WaistModel.h"

#include <deque>

namespace ots::filter {
enum class BodyPart : int { None = 0, Hand, Waist, LeftFoot, RightFoot };
inline bool IsFoot(BodyPart p) { return p == BodyPart::LeftFoot || p == BodyPart::RightFoot; }

struct OutlierConfig {
    bool enabled = false;
    BodyPart part = BodyPart::None; // what the device is worn on / held in; None: never checked
    double jump = .15;       // metres a pose may be off what the reported velocity explains. Hard swings,
                             // controller knocks and stomps stayed under this in every recording.
    double margin = .25;     // metres beyond the furthest the body part has been from the neck
    double flyMargin = .15;  // the same for a device that is moving away fast (leaveSpeed) by then
    double leaveSpeed = 1.5; // m/s: moving out of reach faster than this is a fly-away, slower is a
                             // device that was put down (or a user who walked away from it)
    double giveUp = 5;       // seconds of steady out-of-reach tracking after which the device is believed
};

// Finds poses the tracking driver calls healthy but a device on the body cannot have: a jump, or a place
// out of the body's reach that it got to by a jump, by flying off, or during a loss.
class OutlierCheck {
public:
    void Configure(const OutlierConfig& cfg, const BodyConfig& neck);
    void Reset();
    void Reference(const vr::DriverPose_t& head, double headTime) { head_ = head; headTime_ = headTime; }
    // Call for every input pose. Null: plausible. Otherwise a static string saying why not.
    const char* Check(const vr::DriverPose_t& in, double t);
    bool Attached() const { return attached_; } // known to be on the body
    // After a pose was refused because the device flew off: where on the body the flight began, moved along
    // with the neck since. False after a jump or a loss (the filter's held position is still on the body).
    bool FlightStart(double t, math::Vec* out) const;

private:
    struct Sample { double t; math::Vec p, neck; double distance; };
    double Limit() const;
    const Sample* Before(double t) const; // the newest kept sample at least that old
    bool Leaving(const math::Vec& p, double distance, double t) const;
    void FindFlightStart();

    OutlierConfig cfg_;
    BodyConfig body_;
    vr::DriverPose_t head_{}, prev_{};
    double headTime_ = -1, prevT_ = -1;
    bool prevGood_ = false, lost_ = false;
    bool attached_ = false, outside_ = false;
    double inReachSince_ = -1, outsideSince_ = -1;
    double reach_ = 0; // learned: the furthest from the neck while on the body
    std::deque<Sample> recent_;
    bool flew_ = false;
    Sample flightStart_{};
};
} // namespace ots::filter
