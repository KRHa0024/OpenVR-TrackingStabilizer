#include "VrSource.h"

#include <openvr.h>

#include <chrono>
#include <cstring>
#include <vector>

namespace ots {

namespace {

std::string StringProp(vr::IVRSystem* sys, uint32_t i, vr::ETrackedDeviceProperty p) {
    char buf[vr::k_unMaxPropertyStringSize];
    vr::ETrackedPropertyError err = vr::TrackedProp_Success;
    sys->GetStringTrackedDeviceProperty(i, p, buf, sizeof(buf), &err);
    return err == vr::TrackedProp_Success ? std::string(buf) : std::string();
}

DeviceInfo ReadProperties(vr::IVRSystem* sys, uint32_t i, vr::ETrackedDeviceClass cls) {
    DeviceInfo d;
    d.index = i;
    d.deviceClass = cls;
    d.serial = StringProp(sys, i, vr::Prop_SerialNumber_String);
    d.model = StringProp(sys, i, vr::Prop_ModelNumber_String);
    vr::ETrackedPropertyError err = vr::TrackedProp_Success;
    d.role = sys->GetInt32TrackedDeviceProperty(i, vr::Prop_ControllerRoleHint_Int32, &err);
    d.hasBattery = sys->GetBoolTrackedDeviceProperty(i, vr::Prop_DeviceProvidesBatteryStatus_Bool, &err) && err == vr::TrackedProp_Success;
    if (d.hasBattery) {
        d.battery = sys->GetFloatTrackedDeviceProperty(i, vr::Prop_DeviceBatteryPercentage_Float, &err);
        d.charging = sys->GetBoolTrackedDeviceProperty(i, vr::Prop_DeviceIsCharging_Bool, &err);
    }
    if (cls == vr::TrackedDeviceClass_TrackingReference) {
        d.modeLabel = StringProp(sys, i, vr::Prop_ModeLabel_String);
    }
    if (cls == vr::TrackedDeviceClass_GenericTracker) { // "vive_tracker_left_foot" once a role is set in Manage Trackers
        const std::string type = StringProp(sys, i, vr::Prop_ControllerType_String), prefix = "vive_tracker_";
        if (type.rfind(prefix, 0) == 0) d.steamVrRole = type.substr(prefix.size());
    }
    return d;
}

} // namespace

void PollVr(AppState& state) {
    vr::IVRSystem* sys = vr::VRSystem();
    if (!sys) return;
    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    sys->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount);

    // Names, roles and batteries change rarely and every property is a call into vrserver: about once a
    // second, or when a device appears. Only the poses are read every frame.
    static std::vector<DeviceInfo> devices; // render thread only
    static auto propertiesAt = std::chrono::steady_clock::time_point{};
    const auto now = std::chrono::steady_clock::now();
    bool refresh = now - propertiesAt > std::chrono::seconds(1);
    size_t known = 0;
    for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount && !refresh; ++i) {
        const int cls = sys->GetTrackedDeviceClass(i);
        if (cls == vr::TrackedDeviceClass_Invalid) continue;
        refresh = known >= devices.size() || devices[known].index != i || devices[known].deviceClass != cls;
        ++known;
    }
    if (refresh) {
        propertiesAt = now;
        std::vector<DeviceInfo> next;
        for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; ++i) {
            const vr::ETrackedDeviceClass cls = sys->GetTrackedDeviceClass(i);
            if (cls == vr::TrackedDeviceClass_Invalid) continue;
            DeviceInfo d = ReadProperties(sys, i, cls);
            // An invalid pose carries a zero matrix; keep showing such a device where it was last seen
            // instead of drawing it at the origin.
            for (const DeviceInfo& old : devices)
                if (old.index == i && old.serial == d.serial) d.position = old.position, d.forward = old.forward, d.right = old.right, d.up = old.up;
            next.push_back(std::move(d));
        }
        devices = std::move(next);
    }
    for (DeviceInfo& d : devices) {
        const vr::TrackedDevicePose_t& p = poses[d.index];
        d.connected = p.bDeviceIsConnected;
        d.poseValid = p.bPoseIsValid;
        d.trackingResult = p.eTrackingResult;
        if (!p.bPoseIsValid) continue;
        const auto& m = p.mDeviceToAbsoluteTracking.m;
        d.position = {m[0][3], m[1][3], m[2][3]};
        d.forward = {-m[0][2], -m[1][2], -m[2][2]};
        d.right = {m[0][0], m[1][0], m[2][0]};
        d.up = {m[0][1], m[1][1], m[2][1]};
    }

    std::vector<Vec3> area;
    if (vr::IVRChaperone* ch = vr::VRChaperone()) {
        vr::HmdQuad_t rect;
        if (ch->GetPlayAreaRect(&rect))
            for (const auto& c : rect.vCorners) area.push_back({c.v[0], c.v[1], c.v[2]});
    }

    // Maps the driver's world space (the lane graph's trace) into the standing universe (the map).
    const vr::HmdMatrix34_t rawToStanding = sys->GetRawZeroPoseToStandingAbsoluteTrackingPose();

    std::lock_guard lock(state.m);
    state.vrConnected = true;
    state.devices = devices;
    state.playArea = std::move(area);
    std::memcpy(state.rawToStanding, rawToStanding.m, sizeof(state.rawToStanding));
}

} // namespace ots
