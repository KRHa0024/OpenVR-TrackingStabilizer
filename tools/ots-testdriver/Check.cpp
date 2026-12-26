// ots-vrcheck: reads the devices of the debug SteamVR the way a game does, and compares them with where the
// scripted person really is (Scenario.h). Prints one line per fault; exit code 0 when all are within limits.
//
// A lost body part cannot be known exactly, so the limit for a fault is what holding the last good position
// would have been off by at worst, plus a little: the correction must never do worse than that. A drift
// looks like an ordinary movement until it leaves the body's reach, so it counts from a second after it began.
//
//   ots-vrcheck [--warmup 12] [--no-faults] [--csv FILE]
#include "Scenario.h"

#include <openvr.h>
#include <timeapi.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace ots::test;

namespace {

struct Stats {
    std::vector<double> error;
    double hold = 0; // the worst error of simply holding the position from when the fault began
    double caught = 0; // the worst error once a drift had its second
    double step = 0; // largest move between two samples 5 ms apart
    int invalid = 0;
    void Print(const char* name, bool fault, bool* ok) {
        const double limit = fault ? hold + 0.05 : 0.03;
        std::sort(error.begin(), error.end());
        const double worst = error.empty() ? 1e9 : error.back(), typical = error.empty() ? 1e9 : error[error.size() / 2];
        const bool good = (caught > 0 ? caught : worst) <= limit && step <= 0.06 && invalid == 0;
        std::printf("  %-22s worst %6.1f cm  median %5.1f cm  largest step %4.1f cm  invalid %d  plain hold %5.1f cm  %s%s\n", name, worst * 100, typical * 100,
                    step * 100, invalid, hold * 100, (caught > 0 ? "after 1 s " + std::to_string(int(caught * 100 + .5)) + " cm  " : std::string{}).c_str(), good ? "ok" : "FAILED");
        *ok = *ok && good;
    }
};

} // namespace

int main(int argc, char** argv) {
    double warmup = 12;
    bool faults = true;
    std::FILE* csv = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--warmup") && i + 1 < argc) warmup = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--no-faults")) faults = false;
        else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) csv = std::fopen(argv[++i], "w");
    }
    vr::EVRInitError err = vr::VRInitError_None;
    vr::IVRSystem* sys = vr::VR_Init(&err, vr::VRApplication_Background);
    if (err != vr::VRInitError_None) {
        std::fprintf(stderr, "VR_Init: %s\n", vr::VR_GetVRInitErrorAsEnglishDescription(err));
        return 2;
    }
    uint32_t index[kMoving];
    std::fill(std::begin(index), std::end(index), vr::k_unTrackedDeviceIndexInvalid);
    for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; ++i) {
        char serial[128] = {};
        if (sys->GetTrackedDeviceClass(i) == vr::TrackedDeviceClass_Invalid) continue;
        sys->GetStringTrackedDeviceProperty(i, vr::Prop_SerialNumber_String, serial, sizeof(serial));
        for (int d = 0; d < kMoving; ++d)
            if (!std::strcmp(serial, kDefs[d].serial)) index[d] = i;
    }
    for (int d = 0; d < kMoving; ++d)
        if (index[d] == vr::k_unTrackedDeviceIndexInvalid) {
            std::fprintf(stderr, "%s (%s) is missing\n", kDefs[d].serial, kDefs[d].model);
            vr::VR_Shutdown();
            return 2;
        }

    timeBeginPeriod(1);
    Stats perFault[std::size(kFaults)], healthy;
    P3 last[kMoving];
    bool haveLast[kMoving] = {};
    const double start = Now() + warmup, end = start + kCycle;
    for (double t = Now(); t < end; t = Now()) {
        vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
        sys->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0, poses, vr::k_unMaxTrackedDeviceCount);
        t = Now();
        for (int d = 0; t >= start && d < kMoving; ++d) {
            const auto& p = poses[index[d]];
            const auto& m = p.mDeviceToAbsoluteTracking.m;
            const P3 at{m[0][3], m[1][3], m[2][3]};
            // One fault counts for its device until a second after it ended.
            const P3 truth = TruthAt(d, t).position;
            Stats* s = &healthy;
            for (size_t f = 0; faults && f < std::size(kFaults); ++f) {
                const double dt = std::fmod(t, kCycle) - kFaults[f].start;
                if (kFaults[f].device == d && dt >= 0 && dt < kFaults[f].duration + 1) {
                    s = &perFault[f];
                    s->hold = std::max(s->hold, Length(truth - TruthAt(d, t - dt).position));
                }
            }
            if (csv)
                std::fprintf(csv, "%.4f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", std::fmod(t, kCycle), d, p.bPoseIsValid, at.x, at.y, at.z, truth.x, truth.y, truth.z);
            if (!p.bPoseIsValid) {
                ++s->invalid, haveLast[d] = false;
                continue;
            }
            s->error.push_back(Length(at - truth));
            for (size_t f = 0; f < std::size(kFaults); ++f)
                if (s == &perFault[f] && kFaults[f].kind == Fault::Drift && std::fmod(t, kCycle) - kFaults[f].start >= 1) s->caught = std::max(s->caught, s->error.back());
            if (haveLast[d]) s->step = std::max(s->step, Length(at - last[d]));
            last[d] = at, haveLast[d] = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    timeEndPeriod(1);
    if (csv) std::fclose(csv);
    vr::VR_Shutdown();

    bool ok = true;
    std::printf("output compared with the true position, %.0f s\n", kCycle);
    healthy.Print("healthy tracking", false, &ok);
    if (faults)
        for (size_t f = 0; f < std::size(kFaults); ++f) perFault[f].Print(kFaults[f].name, true, &ok);
    std::printf("%s\n", ok ? "all within limits" : "FAILED");
    return ok ? 0 : 1;
}
