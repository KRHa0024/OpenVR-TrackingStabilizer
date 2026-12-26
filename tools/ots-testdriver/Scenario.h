#pragma once
// The scripted person of the SteamVR debug environment: where every device really is at a given moment and
// which tracking faults hit it. A pure function of the system-wide clock, so the virtual devices
// (TestDriver.cpp) and the checker (Check.cpp) agree without talking to each other.
#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ots::test {

struct P3 {
    double x = 0, y = 0, z = 0;
};
inline P3 operator+(const P3& a, const P3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline P3 operator-(const P3& a, const P3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline P3 operator*(const P3& a, double k) { return {a.x * k, a.y * k, a.z * k}; }
inline double Length(const P3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

inline double Now() {
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return double(c.QuadPart) / double(f.QuadPart);
}

enum Device { kHmd, kRightHand, kLeftHand, kWaist, kLeftFoot, kRightFoot, kMoving, kBase1 = kMoving, kBase2, kDevices };

struct DeviceDef {
    const char* serial;
    const char* model;
    const char* controllerType;
};
inline constexpr DeviceDef kDefs[kDevices] = {
    {"LHR-7E570001", "OTS Test HMD", "ots_test_hmd"},
    {"LHR-7E570002", "OTS Test Right", "knuckles"},
    {"LHR-7E570003", "OTS Test Left", "knuckles"},
    {"LHR-7E570004", "OTS Test Tracker", "vive_tracker_waist"},
    {"LHR-7E570005", "OTS Test Tracker", "vive_tracker_left_foot"},
    {"LHR-7E570006", "OTS Test Tracker", "vive_tracker_right_foot"},
    {"LHB-7E57000A", "OTS Test Base", ""},
    {"LHB-7E57000B", "OTS Test Base", ""},
};

struct Truth {
    P3 position;
    double yaw = 0; // about +Y
};

// Walking on the spot while wandering around a 1 m circle and looking about.
inline Truth TruthAt(int device, double t) {
    if (device == kBase1) return {{2.0, 2.4, -2.0}, 2.356};
    if (device == kBase2) return {{-2.0, 2.4, 2.0}, -0.785};
    const double yaw = 0.6 * std::sin(0.31 * t), step = 2 * 3.14159265358979 * 0.8 * t; // 0.8 strides a second
    const P3 root{0.5 * std::sin(0.37 * t), 0.02 * std::sin(2 * step), 0.5 * std::cos(0.29 * t)};
    auto place = [&](double right, double up, double back) { // body axes: -Z is forward
        const double c = std::cos(yaw), s = std::sin(yaw);
        return root + P3{c * right + s * back, up, -s * right + c * back};
    };
    const double swing = std::sin(step);
    switch (device) {
    case kHmd: return {place(0, 1.62, -0.08), yaw + 0.4 * std::sin(0.9 * t)};
    case kRightHand: return {place(0.28, 1.02 + 0.05 * std::sin(1.3 * t), -0.25 + 0.14 * swing), yaw};
    case kLeftHand: return {place(-0.28, 1.02 + 0.05 * std::sin(1.1 * t), -0.25 - 0.14 * swing), yaw};
    case kWaist: return {place(0.02 * swing, 0.98, 0.06), yaw};
    case kLeftFoot: return {place(-0.12, 0.10 + 0.08 * std::max(0.0, std::cos(step)), 0.02 - 0.12 * swing), yaw};
    default: return {place(0.12, 0.10 + 0.08 * std::max(0.0, -std::cos(step)), 0.02 + 0.12 * swing), yaw};
    }
}

enum class Fault {
    None,
    Lost,    // pose marked invalid, the position frozen
    FlyAway, // out of range, the reported position accelerates away
    Silent,  // no pose updates at all
    Jump,    // reported as perfectly fine, a metre off
    Drift,   // reported as perfectly fine, moving away at 3 m/s
};
struct FaultDef {
    const char* name;
    int device;
    double start, duration; // seconds into the cycle
    Fault kind;
};
inline constexpr double kCycle = 26;
inline constexpr FaultDef kFaults[] = {
    {"right hand lost", kRightHand, 2, 1.5, Fault::Lost},   {"waist flies away", kWaist, 5, 1.2, Fault::FlyAway},
    {"left foot jumps", kLeftFoot, 8, 0.3, Fault::Jump},    {"right foot silent", kRightFoot, 11, 1.2, Fault::Silent},
    {"left hand drifts", kLeftHand, 14, 1.2, Fault::Drift}, {"waist lost for long", kWaist, 17, 3.0, Fault::Lost},
    {"left foot flies away", kLeftFoot, 22, 1.5, Fault::FlyAway},
};

struct Reported {
    P3 position;
    bool valid = true, inRange = true, sent = true;
};
// What the tracking system would report for the device at `t`.
inline Reported ReportAt(int device, double t, bool faults) {
    Reported r{TruthAt(device, t).position};
    const double phase = std::fmod(t, kCycle);
    for (const FaultDef& f : kFaults) {
        const double dt = phase - f.start;
        if (!faults || f.device != device || dt < 0 || dt >= f.duration) continue;
        const P3 away{0.6, 0.5, 0.62};
        switch (f.kind) {
        case Fault::Lost: r.position = TruthAt(device, t - dt).position, r.valid = r.inRange = false; break;
        case Fault::FlyAway: r.position = r.position + away * (2.0 * dt * dt), r.inRange = false; break;
        case Fault::Silent: r.sent = false; break;
        case Fault::Jump: r.position = r.position + away; break;
        case Fault::Drift: r.position = r.position + away * (3.0 * dt); break;
        default: break;
        }
    }
    return r;
}

} // namespace ots::test
