// driver_ots_test: a virtual headset, two controllers, three trackers and two base stations that move by the
// script in Scenario.h. It claims to be "lighthouse", so the stabilizer treats its devices like real ones.
// Only for scripts/steamvr-debug.ps1; never registered with the everyday SteamVR.
#include "Scenario.h"

#include <openvr_driver.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

using namespace ots::test;

namespace {

// A plain desktop window, no distortion.
class Display : public vr::IVRDisplayComponent {
public:
    void GetWindowBounds(int32_t* x, int32_t* y, uint32_t* w, uint32_t* h) override { *x = 60, *y = 60, *w = kW, *h = kH; }
    bool IsDisplayOnDesktop() override { return true; }
    bool IsDisplayRealDisplay() override { return false; }
    void GetRecommendedRenderTargetSize(uint32_t* w, uint32_t* h) override { *w = kW / 2, *h = kH; }
    void GetEyeOutputViewport(vr::EVREye eye, uint32_t* x, uint32_t* y, uint32_t* w, uint32_t* h) override {
        *x = eye == vr::Eye_Left ? 0 : kW / 2, *y = 0, *w = kW / 2, *h = kH;
    }
    void GetProjectionRaw(vr::EVREye, float* l, float* r, float* t, float* b) override { *l = -1, *r = 1, *t = -1, *b = 1; }
    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye, float u, float v) override { return {{u, v}, {u, v}, {u, v}}; }
    bool ComputeInverseDistortion(vr::HmdVector2_t*, vr::EVREye, uint32_t, float, float) override { return false; }

private:
    static constexpr uint32_t kW = 960, kH = 480;
};

class TestDevice : public vr::ITrackedDeviceServerDriver {
public:
    explicit TestDevice(int device) : device_(device) {}

    vr::EVRInitError Activate(uint32_t id) override {
        const auto props = vr::VRProperties()->TrackedDeviceToPropertyContainer(id);
        auto str = [&](vr::ETrackedDeviceProperty p, const char* v) { vr::VRProperties()->SetStringProperty(props, p, v); };
        str(vr::Prop_TrackingSystemName_String, "lighthouse");
        str(vr::Prop_ModelNumber_String, kDefs[device_].model);
        str(vr::Prop_SerialNumber_String, kDefs[device_].serial);
        str(vr::Prop_ManufacturerName_String, "OTS");
        if (kDefs[device_].controllerType[0]) str(vr::Prop_ControllerType_String, kDefs[device_].controllerType);
        if (device_ == kHmd) {
            vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserIpdMeters_Float, 0.063f);
            vr::VRProperties()->SetFloatProperty(props, vr::Prop_DisplayFrequency_Float, 0.0f);
            vr::VRProperties()->SetFloatProperty(props, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.011f);
            vr::VRProperties()->SetBoolProperty(props, vr::Prop_IsOnDesktop_Bool, false);
            vr::VRProperties()->SetBoolProperty(props, vr::Prop_DisplayDebugMode_Bool, true);
        } else if (device_ == kRightHand || device_ == kLeftHand) {
            const bool right = device_ == kRightHand;
            vr::VRProperties()->SetInt32Property(props, vr::Prop_ControllerRoleHint_Int32,
                                                 right ? vr::TrackedControllerRole_RightHand : vr::TrackedControllerRole_LeftHand);
            str(vr::Prop_InputProfilePath_String, "{indexcontroller}/input/index_controller_profile.json");
            str(vr::Prop_RenderModelName_String, right ? "{indexcontroller}valve_controller_knu_1_0_right" : "{indexcontroller}valve_controller_knu_1_0_left");
        } else if (device_ < kMoving) {
            str(vr::Prop_RenderModelName_String, "{htc}vr_tracker_vive_1_0");
        }
        if (device_ != kHmd && device_ < kMoving) {
            vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
            vr::VRProperties()->SetFloatProperty(props, vr::Prop_DeviceBatteryPercentage_Float, 0.35f + 0.1f * device_);
        }
        if (device_ >= kMoving) str(vr::Prop_ModeLabel_String, device_ == kBase1 ? "1" : "4");
        id_ = id;
        return vr::VRInitError_None;
    }
    void Deactivate() override { id_ = vr::k_unTrackedDeviceIndexInvalid; }
    void EnterStandby() override {}
    void* GetComponent(const char* name) override {
        return device_ == kHmd && std::strcmp(name, vr::IVRDisplayComponent_Version) == 0 ? &display_ : nullptr;
    }
    void DebugRequest(const char*, char* out, uint32_t size) override {
        if (size) out[0] = 0;
    }
    vr::DriverPose_t GetPose() override { return PoseAt(Now()); }

    void Send(double t) {
        const uint32_t id = id_;
        if (id != vr::k_unTrackedDeviceIndexInvalid && ReportAt(device_, t, Faults()).sent)
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(id, PoseAt(t), sizeof(vr::DriverPose_t));
    }
    bool Moves() const { return device_ < kMoving; }

private:
    static bool Faults() {
        static const bool on = [] {
            const char* v = std::getenv("OTS_TEST_FAULTS");
            return !v || std::strcmp(v, "0") != 0;
        }();
        return on;
    }
    vr::DriverPose_t PoseAt(double t) const {
        const Reported r = ReportAt(device_, t, Faults());
        const Truth now = TruthAt(device_, t), next = TruthAt(device_, t + 1e-3);
        // As the real tracking does, a position that drifts off reports the velocity of its drift.
        const Reported later = ReportAt(device_, t + 1e-3, Faults());
        const P3 moved = (later.position - r.position) * 1e3;
        const bool jumps = Length(moved) > 20; // the edge of a fault
        vr::DriverPose_t p{};
        p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1;
        p.qRotation.w = std::cos(now.yaw / 2);
        p.qRotation.y = std::sin(now.yaw / 2);
        const P3 v = jumps ? (next.position - now.position) * 1e3 : moved;
        for (int i = 0; i < 3; ++i) {
            p.vecPosition[i] = i == 0 ? r.position.x : i == 1 ? r.position.y : r.position.z;
            p.vecVelocity[i] = i == 0 ? v.x : i == 1 ? v.y : v.z;
        }
        p.vecAngularVelocity[1] = (next.yaw - now.yaw) * 1e3;
        p.poseIsValid = r.valid;
        p.deviceIsConnected = true;
        p.result = r.inRange ? vr::TrackingResult_Running_OK : vr::TrackingResult_Running_OutOfRange;
        return p;
    }

    const int device_;
    std::atomic<uint32_t> id_{vr::k_unTrackedDeviceIndexInvalid};
    Display display_;
};

class Provider : public vr::IServerTrackedDeviceProvider {
public:
    vr::EVRInitError Init(vr::IVRDriverContext* context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        for (int i = 0; i < kDevices; ++i) {
            devices_.push_back(std::make_unique<TestDevice>(i));
            const auto cls = i == kHmd ? vr::TrackedDeviceClass_HMD : i <= kLeftHand ? vr::TrackedDeviceClass_Controller
                             : i < kMoving ? vr::TrackedDeviceClass_GenericTracker : vr::TrackedDeviceClass_TrackingReference;
            vr::VRServerDriverHost()->TrackedDeviceAdded(kDefs[i].serial, cls, devices_.back().get());
        }
        running_ = true;
        thread_ = std::thread([this] {
            for (uint64_t n = 0; running_; ++n) {
                const double t = Now();
                for (const auto& d : devices_)
                    if (d->Moves() || n % 100 == 0) d->Send(t); // base stations rarely
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
            }
        });
        return vr::VRInitError_None;
    }
    void Cleanup() override {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }
    const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }
    void RunFrame() override {
        vr::VREvent_t ev;
        while (vr::VRServerDriverHost()->PollNextEvent(&ev, sizeof(ev))) {}
    }
    bool ShouldBlockStandbyMode() override { return true; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    std::vector<std::unique_ptr<TestDevice>> devices_;
    std::thread thread_;
    std::atomic<bool> running_{false};
};

Provider g_provider;

} // namespace

extern "C" __declspec(dllexport) void* HmdDriverFactory(const char* name, int* error) {
    if (std::strcmp(vr::IServerTrackedDeviceProvider_Version, name) == 0) return &g_provider;
    if (error) *error = vr::VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
