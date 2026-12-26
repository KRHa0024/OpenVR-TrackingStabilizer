// The leg model (planted foot, learned leg length) and the refusal of poses a body part cannot have.
#include "TrackingFilter.h"
#include <cstdio>
#include <cstring>

using namespace ots::filter;
using namespace ots::filter::math;
namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { ++failures; std::printf("FAIL line %d: %s\n",__LINE__,#x); } } while (0)
constexpr double kDt = .004;
vr::DriverPose_t Pose(Vec v, Vec velocity = {}) {
    vr::DriverPose_t p{};
    p.deviceIsConnected = p.poseIsValid = true; p.result = vr::TrackingResult_Running_OK;
    p.qRotation = p.qWorldFromDriverRotation = p.qDriverFromHeadRotation = {1,0,0,0};
    p.vecPosition[0] = v.x; p.vecPosition[1] = v.y; p.vecPosition[2] = v.z;
    p.vecVelocity[0] = velocity.x; p.vecVelocity[1] = velocity.y; p.vecVelocity[2] = velocity.z;
    return p;
}
vr::DriverPose_t Lost(Vec v) { auto p = Pose(v); p.result = vr::TrackingResult_Calibrating_OutOfRange; return p; }
vr::DriverPose_t Head(double x = 1) { return Pose({x,1.62,-.08}); } // neck = (x,1.5,0)
vr::DriverPose_t Waist(double x = 1) { return Pose({x,1,0}); }
const Vec kFoot{1.1,.1,0}, kHand{1.4,1.2,-.3};

Config Settings(BodyPart part, bool model) {
    Config c;
    c.outlier.enabled = true; c.outlier.part = part;
    c.leg.enabled = model && IsFoot(part);
    c.hand.enabled = model && part == BodyPart::Hand; c.hand.side = 1;
    return c;
}
struct Rig {
    TrackingFilter f;
    double t = 0, x = 1;
    bool waist = true, head = true;
    explicit Rig(const Config& c) : f(c) {}
    vr::DriverPose_t Step(const vr::DriverPose_t& p) {
        t += kDt;
        if (head) {
            f.SetBodyReference(Head(x),t);
            f.SetOutlierReference(Head(x),t);
            f.SetHandReference(Head(x),t,{},-1);
            f.SetLegReference(Head(x),t,Waist(x),waist ? t : -1);
        }
        return f.Process(p,t);
    }
    void Train(Vec at, int n = 300) {
        for (int i = 0; i < n; ++i) {
            const auto p = Pose(at); const auto out = Step(p);
            CHECK(std::memcmp(&p,&out,sizeof(p)) == 0); // healthy: untouched
        }
    }
};

void PlantedFoot(bool waist) {
    Rig r(Settings(BodyPart::LeftFoot,true)); r.waist = waist; r.Train(kFoot);
    CHECK(r.f.LegReady());
    // The body sways 5 cm: the foot stays exactly where it stood.
    vr::DriverPose_t out{};
    for (int i = 0; i < 100; ++i) { r.x = 1+.05*i/100; out = r.Step(Lost({9,9,9})); }
    CHECK(r.f.LegActive());
    const double leg = r.f.LegLength();
    CHECK(Length(WorldPosition(out)-kFoot) < (waist ? .02 : .05));
    // It walks 1.5 m away at 1 m/s: the foot is dragged along, never further than the leg is long.
    for (int i = 0; i < 375; ++i) {
        r.x += kDt; const Vec before = WorldPosition(out); out = r.Step(Lost({9,9,9}));
        CHECK(Length(WorldPosition(out)-before) < .0101);
    }
    const Vec pivot{r.x, waist ? 1.0 : 1.5, 0};
    CHECK(Length(WorldPosition(out)-pivot) < leg+.04);
    CHECK(std::abs(WorldPosition(out).y-kFoot.y) < .02); // along the floor, not lifted towards the hip
    CHECK(WorldPosition(out).x > 1.7);
    // Without a reference it stays put.
    r.head = r.waist = false; const Vec held = WorldPosition(out);
    r.t += .2; r.f.SetLegReference({},-1,{},-1);
    out = r.Step(Lost({9,9,9}));
    CHECK(!r.f.LegActive()); CHECK(Length(WorldPosition(out)-held) < 1e-9);
}

void JumpIsHeldThenBelieved(BodyPart part, Vec at) {
    Rig r(Settings(part,false)); r.Train(at);
    const Vec wrong = at+Vec{0,.3,0};
    auto out = r.Step(Pose(wrong));
    CHECK(r.f.GetState() == State::Hold); CHECK(Length(WorldPosition(out)-at) < 1e-9);
    CHECK(r.f.Outliers() == 1);
    for (int i = 0; i < 90; ++i) { out = r.Step(Pose(wrong)); CHECK(Length(WorldPosition(out)-at) < 1e-9); }
    Vec before = WorldPosition(out); double most = 0;
    for (int i = 0; i < 120; ++i) { out = r.Step(Pose(wrong)); most = std::max(most,Length(WorldPosition(out)-before)); before = WorldPosition(out); }
    CHECK(Length(WorldPosition(out)-wrong) < 1e-9); // steady for the probation: it was a correction
    CHECK(most < .02);
}

void FarPlaceIsRefused() {
    Rig r(Settings(BodyPart::RightFoot,true)); r.Train(kFoot);
    vr::DriverPose_t out{};
    for (int i = 0; i < 1000; ++i) { out = r.Step(Pose({5,3,5})); CHECK(Length(WorldPosition(out)-kFoot) < .02); }
    CHECK(r.f.GetState() == State::Hold);
    for (int i = 0; i < 60; ++i) out = r.Step(Pose(kFoot)); // back on the body, but not for long enough yet
    CHECK(r.f.GetState() == State::Probation);
    for (int i = 0; i < 200; ++i) out = r.Step(Pose(kFoot));
    CHECK(r.f.GetState() == State::Tracking);
    // A place that stays healthy past the limit is the truth after all (the tracker was taken off).
    for (int i = 0; i < 1500; ++i) out = r.Step(Pose({5,3,5}));
    CHECK(Length(WorldPosition(out)-Vec{5,3,5}) < 1e-9);
}

void FlyAwayAndPutDown() {
    Rig fly(Settings(BodyPart::Hand,false)); fly.Train(kHand);
    double x = kHand.x; vr::DriverPose_t out{};
    for (int i = 0; i < 200; ++i) { x += 3*kDt; out = fly.Step(Pose({x,kHand.y,kHand.z},{3,0,0})); } // smooth, 3 m/s
    CHECK(fly.f.GetState() == State::Hold);
    // The output went back to where the flight began, without a jump, and moves on with the body.
    Vec before = WorldPosition(out); double most = 0;
    for (int i = 0; i < 150; ++i) {
        x += 3*kDt; fly.x += .5*kDt; out = fly.Step(Pose({x,kHand.y,kHand.z},{3,0,0}));
        most = std::max(most,Length(WorldPosition(out)-before)); before = WorldPosition(out);
    }
    CHECK(Length(WorldPosition(out)-(kHand+Vec{fly.x-1,0,0})) < .12); CHECK(most <= .0501);
    // Put down, the user walks off at 1 m/s: the controller must stay on the table.
    Rig table(Settings(BodyPart::Hand,true)); table.Train(kHand);
    for (int i = 0; i < 1000; ++i) { table.x += kDt; out = table.Step(Pose(kHand)); CHECK(Length(WorldPosition(out)-kHand) < 1e-9); }
    CHECK(table.f.Outliers() == 0);
    // Picked up again: checked again.
    table.x = 1; table.Train(kHand); table.Step(Pose(kHand+Vec{0,.4,0})); CHECK(table.f.Outliers() == 1);
}

void NothingWrongIsLeftAlone() {
    // A fast swing the reported velocity explains, and a head that glitches while the hand is still.
    Rig r(Settings(BodyPart::Hand,true)); r.Train(kHand);
    Vec p = kHand;
    for (int i = 0; i < 400; ++i) {
        const double w = 25, a = .3, s = i*kDt;
        const Vec next{kHand.x+a*std::sin(w*s),kHand.y,kHand.z}; // up to 7.5 m/s
        const auto in = Pose(next,{a*w*std::cos(w*s),0,0}); const auto out = r.Step(in);
        CHECK(std::memcmp(&in,&out,sizeof(in)) == 0); p = next;
    }
    Rig h(Settings(BodyPart::Hand,true)); h.Train(kHand);
    h.x = 4; for (int i = 0; i < 200; ++i) h.Step(Pose(kHand));
    CHECK(h.f.Outliers() == 0); CHECK(h.f.GetState() == State::Tracking);
    // Off, or not a body part: jumps go to the ordinary step limiter.
    Config off = Settings(BodyPart::Hand,false); off.outlier.enabled = false;
    Rig o(off); o.Train(kHand); o.Step(Pose(kHand+Vec{0,.4,0})); CHECK(o.f.GetState() == State::Tracking);
}

void LongArmsAreLearned() {
    Rig r(Settings(BodyPart::Hand,true)); // shoulder = (1.18,1.4,0)
    r.Train({1.18+.85,1.4,0},400);
    CHECK(r.f.HandReady());
    r.Step(Lost({9,9,9})); r.Step(Lost({9,9,9}));
    CHECK(r.f.HandActive());
}
}
int main() {
    PlantedFoot(true); PlantedFoot(false);
    JumpIsHeldThenBelieved(BodyPart::Hand,kHand); JumpIsHeldThenBelieved(BodyPart::Waist,{1,1,0}); JumpIsHeldThenBelieved(BodyPart::LeftFoot,kFoot);
    FarPlaceIsRefused(); FlyAwayAndPutDown(); NothingWrongIsLeftAlone(); LongArmsAreLearned();
    std::printf("leg / outlier tests: %s (%d failures)\n",failures ? "FAILED" : "passed",failures);
    return failures ? 1 : 0;
}
