#include "UiApp.h"

#include "Gfx.h"
#include "UiElements.h"
#include "UiText.h"

#include <RmlUi/Core.h>

#include <openvr.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>

#ifndef OTS_VERSION
#define OTS_VERSION "0.0.0"
#endif

namespace ots {
namespace {

using Clock = std::chrono::steady_clock;

constexpr const char* kGithubUrl = "https://github.com/KRHa0024";
constexpr int kLogLines = 100; // all of them are laid out again whenever a text on the page changes
constexpr size_t kTallRows = 6; // more devices than this get one-line rows

// Device-specific steamvr.vrsettings keys and their slider ranges, in display order.
struct ParamDef {
    const char* key;   // pipe / vrsettings key
    const char* text;  // UiText key prefix
    const char* group; // UiText key of the heading shown above the first slider of a group
    float min, max, step, def;
    const char* unit;  // "%", "ms" (shown in seconds), "cm"
};
const ParamDef kParams[] = {
    {"smoothing", "pSmoothing", "groupJitter", 0, 100, 5, 0, "%"},
    {"probationMs", "pProbation", "groupLoss", 0, 1000, 10, 400, "ms"},
    {"shortProbationMs", "pShortProbation", nullptr, 0, 500, 10, 100, "ms"},
    {"blendMs", "pBlend", nullptr, 0, 500, 10, 200, "ms"},
    {"stepLimitCm", "pStepLimit", "groupWarp", 1, 20, 0.5f, 4.5f, "cm"},
    {"stepBlendMs", "pStepBlend", nullptr, 0, 500, 10, 150, "ms"},
};

// Values the driver now learns or fixes by itself. No sliders, but "reset to defaults" clears old edits.
const std::pair<const char*, const char*> kHiddenDefaults[] = {{"handShoulderWidthCm", "36"}, {"handArmReachCm", "70"}, {"handMaxPredictionMs", "3000"}};

// Switches on the body model page.
struct ToggleDef {
    const char* key; // pipe / vrsettings key
    const char* text;
    bool FilterConfig::*value;
};
const ToggleDef kToggles[] = {
    {"handEnabled", "handToggle", &FilterConfig::handEnabled},
    {"bodyEnabled", "bodyToggle", &FilterConfig::bodyEnabled},
    {"outlierEnabled", "outlierToggle", &FilterConfig::outlierEnabled},
    {"imuEnabled", "imuToggle", &FilterConfig::imuEnabled},
};

// Where devices are worn. `part` is the driver's name for it (FilterDeviceInfo::part).
struct PartDef {
    const char* key; // pipe / vrsettings key holding the chosen serial, empty = automatic
    const char* part;
    const char* text;
    std::string FilterConfig::*serial;
};
const PartDef kParts[] = {
    {"bodyWaistSerial", "waist", "partWaist", &FilterConfig::bodyWaistSerial},
    {"bodyLeftFootSerial", "leftFoot", "partLeftFoot", &FilterConfig::bodyLeftFootSerial},
    {"bodyRightFootSerial", "rightFoot", "partRightFoot", &FilterConfig::bodyRightFootSerial},
    {"bodyHmdSerial", "", "partHmd", &FilterConfig::bodyHmdSerial},
};

float ConfigValue(const FilterConfig& f, const std::string& key) {
    if (key == "smoothing") return f.smoothing;
    if (key == "probationMs") return f.probationMs;
    if (key == "shortProbationMs") return f.shortProbationMs;
    if (key == "blendMs") return f.blendMs;
    if (key == "stepLimitCm") return f.stepLimitCm;
    if (key == "stepBlendMs") return f.stepBlendMs;
    return 0;
}

std::string Num(double v, int decimals) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    return buf;
}

std::string Upper(std::string s) {
    for (char& c : s) c = char(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string JoinCsv(const std::vector<std::string>& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : ",") + x;
    return s;
}

bool Contains(const std::vector<std::string>& v, const std::string& x) { return std::find(v.begin(), v.end(), x) != v.end(); }
void Remove(std::vector<std::string>& v, const std::string& x) { v.erase(std::remove(v.begin(), v.end(), x), v.end()); }
void Add(std::vector<std::string>& v, const std::string& x) {
    if (!Contains(v, x)) v.push_back(x);
}

std::string ReadFile(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

std::string ReplaceTokens(std::string s, const std::map<std::string, std::string>& tokens) {
    for (const auto& [k, v] : tokens) {
        const std::string t = "${" + k + "}";
        for (size_t p; (p = s.find(t)) != std::string::npos;) s.replace(p, t.size(), v);
    }
    return s;
}

bool IsTracked(int cls) {
    return cls == vr::TrackedDeviceClass_HMD || cls == vr::TrackedDeviceClass_Controller || cls == vr::TrackedDeviceClass_GenericTracker;
}

// The UiText key of where a device is worn: hands from SteamVR, trackers from the body model's
// assignment or SteamVR's Manage Trackers. Null when nobody has said.
const char* PartKey(const DeviceInfo& d, const FilterDeviceInfo* f) {
    if (d.deviceClass == vr::TrackedDeviceClass_HMD) return "partHmd";
    if (d.role == vr::TrackedControllerRole_LeftHand) return "partLeftHand";
    if (d.role == vr::TrackedControllerRole_RightHand) return "partRightHand";
    if (f)
        for (const PartDef& p : kParts)
            if (p.part[0] && f->part == p.part) return p.text;
    static const std::map<std::string, const char*> roles = {
        {"waist", "partWaist"}, {"left_foot", "partLeftFoot"}, {"right_foot", "partRightFoot"}, {"chest", "partChest"},
        {"left_knee", "partLeftKnee"}, {"right_knee", "partRightKnee"}, {"left_elbow", "partLeftElbow"}, {"right_elbow", "partRightElbow"},
        {"left_shoulder", "partLeftShoulder"}, {"right_shoulder", "partRightShoulder"}};
    const auto r = roles.find(d.steamVrRole);
    return r != roles.end() ? r->second : nullptr;
}

std::string Tail(const std::string& serial) {
    const size_t dash = serial.find('-');
    return dash == std::string::npos ? serial : serial.substr(dash + 1);
}

// HMD first, then controllers (left before right), then trackers, each by device index.
std::vector<const DeviceInfo*> TrackedDevices(const StateData& s) {
    std::vector<const DeviceInfo*> out;
    for (const DeviceInfo& d : s.devices)
        if (IsTracked(d.deviceClass) && d.connected) out.push_back(&d);
    auto rank = [](const DeviceInfo* d) {
        return d->deviceClass == vr::TrackedDeviceClass_HMD ? 0 : d->deviceClass == vr::TrackedDeviceClass_Controller ? 1 : 2;
    };
    std::stable_sort(out.begin(), out.end(), [&](auto* a, auto* b) {
        if (rank(a) != rank(b)) return rank(a) < rank(b);
        if (a->deviceClass == vr::TrackedDeviceClass_Controller && a->role != b->role) return a->role < b->role;
        return a->index < b->index;
    });
    return out;
}

char StateChar(const std::string& filterState) {
    if (filterState == "HOLD") return 'H';
    if (filterState == "PROBATION") return 'P';
    if (filterState == "BLEND") return 'B';
    return 'T';
}

const char* StateKey(char c) {
    switch (c) {
    case 'H': return "stHold";
    case 'P': return "stVerify";
    case 'B': return "stReturn";
    case 'L': return "stLost";
    default: return "stTracking";
    }
}

const char* StateClass(char c) { return c == 'T' ? "s-ok" : c == 'L' ? "s-lost" : "s-hold"; }

Vec3 Rotate(const float m[3][4], const Vec3& v) {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}
Vec3 Transform(const float m[3][4], const Vec3& p) {
    const Vec3 r = Rotate(m, p);
    return {r.x + m[0][3], r.y + m[1][3], r.z + m[2][3]};
}

std::string Css(const Rgb& c) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "#%02x%02x%02x", int(c.r * 255 + 0.5f), int(c.g * 255 + 0.5f), int(c.b * 255 + 0.5f));
    return buf;
}

} // namespace

UiApp::UiApp(Gfx& gfx, OverlaySettings& settings, UiActions actions, std::filesystem::path uiDir)
    : gfx_(gfx), settings_(settings), act_(std::move(actions)), uiDir_(std::move(uiDir)) {}

UiApp::~UiApp() { Shutdown(); }

void UiApp::Shutdown() {
    if (context_) Rml::RemoveContext(context_->GetName());
    context_ = nullptr;
}

const std::string& UiApp::T(const char* key) const { return Text(settings_.lang, key); }

bool UiApp::Init() {
    RegisterUiElements();
    context_ = Rml::CreateContext("main", Rml::Vector2i(gfx_.Width(), gfx_.Height()));
    if (!context_) return false;
    version_ = OTS_VERSION;
    const std::u8string path = OverlaySettingsPath().u8string();
    settingsPath_.assign(path.begin(), path.end());
    desktopWindow_ = settings_.desktopWindow;
    BindModel();
    return LoadDocument();
}

void UiApp::BindModel() {
    Rml::DataModelConstructor c = context_->CreateDataModel("app");
    if (auto s = c.RegisterStruct<Lane>()) {
        s.RegisterMember("index", &Lane::index);
        s.RegisterMember("name", &Lane::name);
        s.RegisterMember("detail", &Lane::detail);
        s.RegisterMember("state", &Lane::state);
        s.RegisterMember("stateClass", &Lane::stateClass);
        s.RegisterMember("drift", &Lane::drift);
        s.RegisterMember("tone", &Lane::tone);
        s.RegisterMember("on", &Lane::on);
        s.RegisterMember("locked", &Lane::locked);
    }
    if (auto s = c.RegisterStruct<LogLine>()) {
        s.RegisterMember("time", &LogLine::time);
        s.RegisterMember("text", &LogLine::text);
        s.RegisterMember("cls", &LogLine::cls);
    }
    if (auto s = c.RegisterStruct<LogKind>()) {
        s.RegisterMember("id", &LogKind::id);
        s.RegisterMember("label", &LogKind::label);
        s.RegisterMember("on", &LogKind::on);
    }
    if (auto s = c.RegisterStruct<Device>()) {
        s.RegisterMember("index", &Device::index);
        s.RegisterMember("name", &Device::name);
        s.RegisterMember("model", &Device::model);
        s.RegisterMember("serial", &Device::serial);
        s.RegisterMember("batt", &Device::batt);
        s.RegisterMember("battClass", &Device::battClass);
        s.RegisterMember("state", &Device::state);
        s.RegisterMember("stateClass", &Device::stateClass);
        s.RegisterMember("holds", &Device::holds);
        s.RegisterMember("charging", &Device::charging);
        s.RegisterMember("on", &Device::on);
        s.RegisterMember("locked", &Device::locked);
    }
    if (auto s = c.RegisterStruct<Base>()) {
        s.RegisterMember("serial", &Base::serial);
        s.RegisterMember("ch", &Base::ch);
        s.RegisterMember("height", &Base::height);
        s.RegisterMember("tilt", &Base::tilt);
        s.RegisterMember("state", &Base::state);
        s.RegisterMember("stateClass", &Base::stateClass);
    }
    if (auto s = c.RegisterStruct<Toggle>()) {
        s.RegisterMember("key", &Toggle::key);
        s.RegisterMember("label", &Toggle::label);
        s.RegisterMember("status", &Toggle::status);
        s.RegisterMember("on", &Toggle::on);
    }
    if (auto s = c.RegisterStruct<Option>()) {
        s.RegisterMember("serial", &Option::serial);
        s.RegisterMember("label", &Option::label);
        s.RegisterMember("on", &Option::on);
    }
    c.RegisterArray<std::vector<Option>>();
    if (auto s = c.RegisterStruct<Part>()) {
        s.RegisterMember("key", &Part::key);
        s.RegisterMember("label", &Part::label);
        s.RegisterMember("status", &Part::status);
        s.RegisterMember("value", &Part::value);
        s.RegisterMember("options", &Part::options);
    }
    if (auto s = c.RegisterStruct<Param>()) {
        s.RegisterMember("key", &Param::key);
        s.RegisterMember("label", &Param::label);
        s.RegisterMember("group", &Param::group);
        s.RegisterMember("display", &Param::display);
        s.RegisterMember("slider", &Param::slider);
    }
    if (auto s = c.RegisterStruct<ThemeItem>()) {
        s.RegisterMember("index", &ThemeItem::index);
        s.RegisterMember("name", &ThemeItem::name);
        s.RegisterMember("accent", &ThemeItem::accent);
        s.RegisterMember("active", &ThemeItem::active);
    }
    c.RegisterArray<std::vector<Lane>>();
    c.RegisterArray<std::vector<LogLine>>();
    c.RegisterArray<std::vector<LogKind>>();
    c.RegisterArray<std::vector<Device>>();
    c.RegisterArray<std::vector<Base>>();
    c.RegisterArray<std::vector<Toggle>>();
    c.RegisterArray<std::vector<Part>>();
    c.RegisterArray<std::vector<Param>>();
    c.RegisterArray<std::vector<ThemeItem>>();

    c.Bind("view", &view_);
    c.Bind("lang", &lang_);
    c.Bind("version", &version_);
    c.Bind("connection", &connection_);
    c.Bind("connected", &connected_);
    c.Bind("targetsText", &targetsText_);
    c.Bind("holdingText", &holdingText_);
    c.Bind("sessionText", &sessionText_);
    c.Bind("holdingCount", &holdingCount_);
    c.Bind("lanesEmpty", &lanesEmpty_);
    c.Bind("laneDense", &laneDense_);
    c.Bind("mapMode", &mapMode_);
    c.Bind("mapPan", &mapPan_);
    c.Bind("toast", &toast_);
    c.Bind("settingsPath", &settingsPath_);
    c.Bind("recording", &recording_);
    c.Bind("recordLabel", &recordLabel_);
    c.Bind("recordState", &recordState_);
    c.Bind("recordStateClass", &recordStateClass_);
    c.Bind("recordPath", &recordPath_);
    c.Bind("filterOn", &filterOn_);
    c.Bind("logMenu", &logMenu_);
    c.Bind("logFiltered", &logFiltered_);
    c.Bind("allowHmd", &allowHmd_);
    c.Bind("picker", &picker_);
    c.Bind("desktopWindow", &desktopWindow_);
    c.Bind("modelOnMap", &modelOnMap_);
    c.Bind("modelInVr", &modelInVr_);
    c.Bind("lanes", &lanes_);
    c.Bind("log", &log_);
    c.Bind("logKinds", &logKinds_);
    c.Bind("devices", &devices_);
    c.Bind("bases", &bases_);
    c.Bind("toggles", &toggles_);
    c.Bind("parts", &parts_);
    c.Bind("params", &params_);
    c.Bind("themes", &themes_);

    using Args = const Rml::VariantList&;
    auto arg = [](Args a, size_t i) { return i < a.size() ? a[i] : Rml::Variant(); };
    c.BindEventCallback("setView", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) { SetView(arg(a, 0).Get<Rml::String>()); });
    c.BindEventCallback("toggleFilter", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        const bool on = !filterOn_;
        Set(filterOn_, on, "filterOn");
        SetDriverBool("filterEnabled", on);
        Toast(T(on ? "toastFilterOn" : "toastFilterOff"));
    });
    c.BindEventCallback("toggleDevice", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) { OnToggleDevice(arg(a, 0).Get<int>()); });
    c.BindEventCallback("resetCamera", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        UiScene& sc = Scene();
        sc.camYaw = 0.7f, sc.camPitch = 0.4f, sc.camDistance = 4.5f;
        sc.camTarget = Vec3{0, 1, 0};
        sc.cameraChanged = true;
    });
    c.BindEventCallback("setMapTool", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        Scene().mapPan = arg(a, 0).Get<Rml::String>() == "pan";
        Set(mapPan_, Scene().mapPan, "mapPan");
    });
    c.BindEventCallback("setMapMode", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const std::string m = arg(a, 0).Get<Rml::String>();
        settings_.mapMode = m == "top" ? MapMode::Top : m == "side" ? MapMode::Side : MapMode::ThreeD;
        settingsDirty_ = true;
    });
    c.BindEventCallback("toggleLogMenu", [this](Rml::DataModelHandle, Rml::Event&, Args) { SetLogMenu(!logMenu_); });
    c.BindEventCallback("closeLogMenu", [this](Rml::DataModelHandle, Rml::Event&, Args) { SetLogMenu(false); });
    c.BindEventCallback("toggleLogKind", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const std::string id = arg(a, 0).Get<Rml::String>();
        bool* flag = id == "driver" ? &settings_.logDriver : id == "ots" ? &settings_.logOts : id == "filter" ? &settings_.logFilter : &settings_.logUi;
        *flag = !*flag;
        settingsDirty_ = true;
    });
    c.BindEventCallback("toggleAllowHmd", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        const bool on = !allowHmd_;
        Set(allowHmd_, on, "allowHmd");
        SetDriverBool("filterHmd", on);
        if (!on) { // the HMD switch goes back to off and stays locked
            for (const DeviceInfo& d : latestDevices_)
                if (d.deviceClass == vr::TrackedDeviceClass_HMD) Remove(include_, Upper(d.serial));
            SendDeviceLists();
        }
    });
    c.BindEventCallback("toggleDriver", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const std::string key = arg(a, 0).Get<Rml::String>();
        for (Toggle& t : toggles_) {
            if (t.key != key) continue;
            SetDriverBool(key, !t.on);
            Toast(Fmt(settings_.lang, t.on ? "toastOff" : "toastOn", t.label));
        }
    });
    c.BindEventCallback("openPicker", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const Rml::String key = arg(a, 0).Get<Rml::String>();
        Set(picker_, key == picker_ ? Rml::String() : key, "picker");
    });
    c.BindEventCallback("setBodyDevice", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        SetBodyDevice(arg(a, 0).Get<Rml::String>(), arg(a, 1).Get<Rml::String>());
        Set(picker_, Rml::String(), "picker");
    });
    // The sliders all run 0..1000 (fixed in app.rml): RmlUi fires "change" whenever the value attribute
    // is set, so per-parameter min/max attributes would clamp and re-send values while loading.
    c.BindEventCallback("setParam", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const std::string key = arg(a, 0).Get<Rml::String>();
        for (const Param& p : params_) {
            if (p.key != key) continue;
            // Moving the slider from here fires "change" too: that is not the user, and writing it back
            // would clamp or round a value set elsewhere (steamvr.vrsettings, ots-cli).
            const float at = arg(a, 1).Get<float>();
            if (std::fabs(at - std::clamp(p.slider, 0.0f, 1000.0f)) < 1) continue;
            OnSetParam(key, std::round((p.min + at / 1000 * (p.max - p.min)) / p.step) * p.step);
        }
    });
    c.BindEventCallback("resetParams", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        for (const ParamDef& p : kParams) OnSetParam(p.key, p.def);
        for (const auto& [key, value] : kHiddenDefaults) {
            act_.driver(std::string("set ") + key + " " + value);
            SaveDriverSetting(key, value);
        }
        Toast(T("toastDefaults"));
    });
    c.BindEventCallback("toggleRecording", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        act_.driver(recording_ ? "stop" : "start overlay");
        Toast(T(recording_ ? "toastRecStop" : "toastRecStart"));
    });
    c.BindEventCallback("addMarker", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        if (!recording_) return;
        act_.driver("mark marker from the overlay");
        Toast(T("toastMarker"));
    });
    c.BindEventCallback("setLang", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const std::string l = arg(a, 0).Get<Rml::String>();
        if (l == settings_.lang || (l != "en" && l != "ja")) return;
        settings_.lang = l;
        settingsDirty_ = reload_ = true;
    });
    c.BindEventCallback("setTheme", [this, arg](Rml::DataModelHandle, Rml::Event&, Args a) {
        const int t = arg(a, 0).Get<int>();
        if (t == settings_.theme || t < 0 || t >= ThemeCount()) return;
        settings_.theme = t;
        settingsDirty_ = reload_ = true;
    });
    c.BindEventCallback("toggleDesktop", [this](Rml::DataModelHandle, Rml::Event&, Args) { SetDesktopWindow(!settings_.desktopWindow); });
    c.BindEventCallback("toggleModelMap", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        settings_.modelOnMap = !settings_.modelOnMap;
        settingsDirty_ = true;
    });
    c.BindEventCallback("toggleModelVr", [this](Rml::DataModelHandle, Rml::Event&, Args) {
        settings_.modelInVr = !settings_.modelInVr;
        settingsDirty_ = true;
    });
    c.BindEventCallback("openGithub", [this](Rml::DataModelHandle, Rml::Event&, Args) { act_.openUrl(kGithubUrl); });
    model_ = c.GetModelHandle();
}

bool UiApp::LoadDocument() {
    if (document_) {
        document_->Close();
        document_ = nullptr;
        context_->Update(); // actually releases the old document
    }
    const auto tokens = ThemeTokens(GetTheme(settings_.theme));
    const std::string rcss = ReplaceTokens(ReadFile(uiDir_ / "app.rcss"), tokens);
    std::string rml = ReplaceTokens(TranslateRml(ReadFile(uiDir_ / "app.rml"), settings_.lang), tokens);
    // The stylesheet is inlined so it carries the theme colors.
    const std::string link = "<link type=\"text/rcss\" href=\"app.rcss\"/>";
    if (const size_t p = rml.find(link); p != std::string::npos) rml.replace(p, link.size(), "<style>" + rcss + "</style>");
    // Relative URL (resolved by Gfx's file interface) so images and icons load from the ui folder.
    document_ = context_->LoadDocumentFromMemory(rml, "ui/app.rml");
    if (!document_) return false;
    document_->Show();
    lang_ = settings_.lang;
    model_.DirtyAllVariables();
    return true;
}

void UiApp::Toast(const std::string& text, bool log) {
    Set(toast_, Rml::String(text), "toast");
    toastUntil_ = Clock::now() + std::chrono::milliseconds(2600);
    if (log && act_.log) act_.log(text);
}

void UiApp::SetView(const std::string& view) {
    Set(view_, Rml::String(view), "view");
    Set(picker_, Rml::String(), "picker");
    SetLogMenu(false);
}

void UiApp::SetLogMenu(bool open) { Set(logMenu_, open, "logMenu"); }

void UiApp::SetDesktopWindow(bool show) {
    settings_.desktopWindow = show;
    settingsDirty_ = true;
    Set(desktopWindow_, show, "desktopWindow");
}

void UiApp::SetScale(float scale) {
    scale_ = scale;
    context_->SetDimensions(Rml::Vector2i(gfx_.Width(), gfx_.Height()));
    context_->SetDensityIndependentPixelRatio(scale);
}

void UiApp::MouseMove(float x, float y) { context_->ProcessMouseMove(int(std::lround(x * scale_)), int(std::lround(y * scale_)), 0); }
void UiApp::MouseButton(int button, bool down) {
    if (down) context_->ProcessMouseButtonDown(button, 0);
    else context_->ProcessMouseButtonUp(button, 0);
}
void UiApp::MouseWheel(float linesDown) { context_->ProcessMouseWheel(Rml::Vector2f(0, linesDown), 0); }
void UiApp::MouseLeave() { context_->ProcessMouseLeave(); }

void UiApp::SaveDriverSetting(const std::string& key, const std::string& value) {
    pendingSave_[key] = {value, Clock::now() + std::chrono::milliseconds(800)};
}

void UiApp::SetDriverBool(const std::string& key, bool on) {
    wanted_[key] = {on, Clock::now() + std::chrono::seconds(2)};
    if (key == "filterEnabled") act_.driver(on ? "filter on" : "filter off");
    else act_.driver("set " + key + (on ? " true" : " false"));
    SaveDriverSetting(key, on ? "true" : "false");
}

// What the user just chose, until the driver has had time to report it; then the driver's value.
bool UiApp::DriverBool(const std::string& key, bool reported) const {
    const auto w = wanted_.find(key);
    return w != wanted_.end() ? w->second.first : reported;
}

void UiApp::SetBodyDevice(const std::string& key, const std::string& serial) {
    auto set = [&](const std::string& k, const std::string& v) {
        act_.driver("set " + k + " " + (v.empty() ? "-" : v));
        SaveDriverSetting(k, v);
    };
    for (const PartDef& p : kParts) // one tracker is worn in one place
        if (!serial.empty() && key != p.key && latestFilter_.*p.serial == serial) set(p.key, "");
    for (const PartDef& p : kParts)
        if (key == p.key) set(key, serial);
}

void UiApp::SendDeviceLists() {
    if (!listsLoaded_) return; // saving now would replace the user's lists with empty ones
    act_.driver("set filterIncludeSerials " + (include_.empty() ? std::string("-") : JoinCsv(include_)));
    act_.driver("set filterExcludeSerials " + (exclude_.empty() ? std::string("-") : JoinCsv(exclude_)));
    SaveDriverSetting("filterIncludeSerials", JoinCsv(include_));
    SaveDriverSetting("filterExcludeSerials", JoinCsv(exclude_));
}

void UiApp::OnToggleDevice(int index) {
    if (!listsLoaded_) return;
    const DeviceInfo* dev = nullptr;
    for (const DeviceInfo& d : latestDevices_)
        if (int(d.index) == index) dev = &d;
    if (!dev || dev->serial.empty()) return;
    const bool hmd = dev->deviceClass == vr::TrackedDeviceClass_HMD;
    bool current = false, locked = false;
    for (const Lane& l : lanes_)
        if (l.index == index) current = l.on, locked = l.locked;
    if (locked) return;
    const bool on = !current;
    const std::string serial = Upper(dev->serial);
    if (on) {
        Remove(exclude_, serial);
        // An HMD, or a kind of device switched off as a whole, is only corrected when it is listed.
        const bool byClass = dev->deviceClass == vr::TrackedDeviceClass_Controller ? latestFilter_.controllers : latestFilter_.trackers;
        if (hmd || !byClass) Add(include_, serial);
    } else {
        Remove(include_, serial);
        Add(exclude_, serial);
    }
    deviceOverride_[serial] = {on, Clock::now() + std::chrono::seconds(2)};
    SendDeviceLists();
    Toast(Fmt(settings_.lang, on ? "toastDeviceOn" : "toastDeviceOff", NameOf(*dev)));
}

void UiApp::OnSetParam(const std::string& key, float value) {
    const ParamDef* def = nullptr;
    for (const ParamDef& p : kParams)
        if (key == p.key) def = &p;
    if (!def) return;
    value = std::clamp(value, def->min, def->max);
    paramEdit_[key] = value;
    paramEditAt_ = Clock::now();
    const std::string v = Num(value, def->step < 1 ? 1 : 0);
    act_.driver("set " + key + " " + v);
    SaveDriverSetting(key, v);
}

// ---------------------------------------------------------------------------------------------

void UiApp::Update(const StateData& s) {
    latestDevices_ = s.devices;
    latestFilter_ = s.filter;
    names_.clear();
    for (const DeviceInfo& d : s.devices) {
        const auto f = s.filterDevices.find(d.index);
        const char* part = PartKey(d, f != s.filterDevices.end() ? &f->second : nullptr);
        if (part) names_[Upper(d.serial)] = T(part);
    }
    const auto now = Clock::now();
    if (reload_) {
        reload_ = false;
        LoadDocument();
    }
    if (!toast_.empty() && now > toastUntil_) Set(toast_, Rml::String(), "toast");
    for (auto it = wanted_.begin(); it != wanted_.end();) it = now > it->second.second ? wanted_.erase(it) : std::next(it);
    for (auto it = deviceOverride_.begin(); it != deviceOverride_.end();)
        it = now > it->second.second ? deviceOverride_.erase(it) : std::next(it);
    // Our include/exclude lists follow the driver unless we changed them a moment ago.
    if (s.filter.valid && deviceOverride_.empty()) {
        include_ = s.filter.includeSerials;
        exclude_ = s.filter.excludeSerials;
        listsLoaded_ = true;
    }

    Set(connected_, s.vrConnected && s.driverConnected, "connected");
    Set(connection_, Rml::String(T(!s.vrConnected ? "warnNoVr" : !s.driverConnected ? "warnNoDriver" : "driverOk")), "connection");
    Set(recording_, s.recording, "recording");
    Set(filterOn_, DriverBool("filterEnabled", s.filter.valid && s.filter.enabled), "filterOn");
    Set(allowHmd_, DriverBool("filterHmd", s.filter.hmd), "allowHmd");
    const char* mode = settings_.mapMode == MapMode::Top ? "top" : settings_.mapMode == MapMode::Side ? "side" : "3d";
    Set(mapMode_, Rml::String(mode), "mapMode");
    Set(desktopWindow_, settings_.desktopWindow, "desktopWindow");
    Set(modelOnMap_, settings_.modelOnMap, "modelOnMap");
    Set(modelInVr_, settings_.modelInVr, "modelInVr");

    BuildLanes(s);
    if (view_ == "main") BuildLog(s), BuildScene(s);
    else if (view_ == "devices") BuildDevices(s);
    else if (view_ == "body") BuildBody(s);
    else if (view_ == "recovery") BuildParams(s);
    else if (view_ == "display") BuildThemes();
    else if (view_ == "recording") BuildRecording(s);

    UiScene& sc = Scene();
    if (sc.cameraChanged) {
        sc.cameraChanged = false;
        settings_.camYaw = sc.camYaw, settings_.camPitch = sc.camPitch, settings_.camDistance = sc.camDistance;
        settings_.camTargetX = sc.camTarget.x, settings_.camTargetY = sc.camTarget.y, settings_.camTargetZ = sc.camTarget.z;
        cameraSaveAt_ = now + std::chrono::seconds(2);
    }
    context_->Update();
}

void UiApp::SaveDue(bool all) {
    const auto now = Clock::now();
    for (auto it = pendingSave_.begin(); it != pendingSave_.end();) {
        if (!all && now < it->second.second) {
            ++it;
            continue;
        }
        if (act_.saveSetting && !act_.saveSetting(it->first, it->second.first)) Toast(T("toastSaveFailed"));
        it = pendingSave_.erase(it);
    }
    if (cameraSaveAt_ != Clock::time_point{} && (all || now > cameraSaveAt_)) {
        cameraSaveAt_ = {};
        settingsDirty_ = true;
    }
    if (settingsDirty_) {
        settingsDirty_ = false;
        SaveOverlaySettings(settings_);
    }
}

// "Waist" when we know where it is worn, else the model name.
std::string UiApp::NameOf(const DeviceInfo& d) const {
    const auto n = names_.find(Upper(d.serial));
    return n != names_.end() ? n->second : d.model.empty() ? d.serial : d.model;
}

void UiApp::BuildLanes(const StateData& s) {
    const auto devs = TrackedDevices(s);
    const std::string& lang = settings_.lang;
    int targeted = 0, holding = 0, holds = 0;
    // Read by people: five changes a second are plenty, and each one lays the page out again.
    const auto now = Clock::now();
    const bool newDrift = now - driftAt_ >= std::chrono::milliseconds(200);
    if (newDrift) driftAt_ = now;
    std::vector<Lane> lanes;
    for (const DeviceInfo* dp : devs) {
        const DeviceInfo& d = *dp;
        const std::string serial = Upper(d.serial);
        auto fit = s.filterDevices.find(d.index);
        const FilterDeviceInfo* fd = fit != s.filterDevices.end() ? &fit->second : nullptr;
        const bool hmd = d.deviceClass == vr::TrackedDeviceClass_HMD;
        bool on = fd ? fd->mode == "filtered" : false;
        if (auto o = deviceOverride_.find(serial); o != deviceOverride_.end()) on = o->second.first;
        const bool corrected = on && filterOn_;
        char st = corrected && fd ? StateChar(fd->state) : 'T';
        if (!corrected && (!d.poseValid || d.trackingResult != vr::TrackingResult_Running_OK)) st = 'L';
        targeted += on;
        holding += corrected && st != 'T';
        if (fd) holds += fd->holds;

        Lane l;
        l.index = int(d.index);
        l.name = NameOf(d);
        l.detail = l.name == d.model || devs.size() > kTallRows ? d.serial : d.model + "  " + d.serial;
        l.on = on;
        l.locked = (hmd && !allowHmd_) || (!hmd && fd && !fd->lighthouse);
        l.state = on || st == 'L' ? T(StateKey(st)) : T("notTarget");
        l.stateClass = on || st == 'L' ? StateClass(st) : "s-dim";
        l.tone = st == 'T' ? "" : st == 'L' ? "lost" : "busy";
        l.drift = "-";
        if (const auto tr = s.trace->find(d.serial); corrected && tr != s.trace->end() && !tr->second.empty()) {
            const TraceSample& last = tr->second.back();
            const float dx = last.raw.x - last.out.x, dy = last.raw.y - last.out.y, dz = last.raw.z - last.out.z;
            if (last.rawValid) l.drift = Num(std::sqrt(dx * dx + dy * dy + dz * dz) * 100, 1);
            for (const Lane& old : lanes_)
                if (!newDrift && old.index == l.index && old.drift != "-") l.drift = old.drift;
        }
        lanes.push_back(std::move(l));
    }
    Set(laneDense_, lanes.size() > kTallRows, "laneDense");
    Set(lanes_, lanes, "lanes");
    Set(holdingCount_, holding, "holdingCount");
    Set(targetsText_, Rml::String(Fmt(lang, "statTargets", std::to_string(targeted), std::to_string(devs.size()))), "targetsText");
    Set(holdingText_, Rml::String(Fmt(lang, "statHolding", std::to_string(holding))), "holdingText");
    Set(sessionText_, Rml::String(Fmt(lang, "statSession", std::to_string(holds))), "sessionText");
    Set(lanesEmpty_, Rml::String(T(s.driverConnected && !s.traceSupported ? "lanesNoTrace" : "lanesEmpty")), "lanesEmpty");
}

// A log line for people: the device by the name used on screen, and correction changes in words.
std::string UiApp::LogText(const LogEntry& e) const {
    const size_t space = e.text.find(' ');
    const auto name = space == std::string::npos ? names_.end() : names_.find(Upper(e.text.substr(0, space)));
    std::string head, body = e.text;
    if (name != names_.end()) head = name->second + " " + Tail(e.text.substr(0, space)) + "  ", body = e.text.substr(space + 1);
    if (e.kind != "filter") return head + body;
    const size_t arrow = body.find(" -> ");
    const size_t end = arrow == std::string::npos ? arrow : body.find(' ', arrow + 4);
    if (arrow == std::string::npos) return head + body;
    static const std::map<std::string, const char*> to = {
        {"SUSPECT", "logSuspect"}, {"HOLD", "logHold"}, {"PROBATION", "logVerify"}, {"BLEND", "logReturn"}, {"TRACKING", "logTracking"}};
    static const std::map<std::string, const char*> why = {
        {"(result not OK)", "whyResult"}, {"(pose invalid)", "whyResult"}, {"(pose stream stopped)", "whyStopped"},
        {"(jumped away from the body)", "whyBody"}, {"(outside the body's reach)", "whyBody"}, {"(lost during probation)", "whyAgain"}, {"(lost during blend)", "whyAgain"},
        {"(tracking resumed)", ""}, {"(probation passed)", ""}, {"(short probation passed)", ""}, {"(blend done)", ""}};
    const auto t = to.find(body.substr(arrow + 4, end == std::string::npos ? end : end - arrow - 4));
    if (t == to.end()) return head + body;
    std::string reason = end == std::string::npos ? "" : body.substr(end + 1);
    if (const auto w = why.find(reason); w != why.end()) reason = w->second[0] ? T(w->second) : std::string();
    if (head.empty() && space != std::string::npos) head = e.text.substr(0, space) + "  ";
    return head + T(t->second) + (reason.empty() ? "" : " " + reason);
}

void UiApp::BuildLog(const StateData& s) {
    const std::map<std::string, bool> show = {{"driver", settings_.logDriver}, {"ots", settings_.logOts}, {"filter", settings_.logFilter},
                                              {"ui", settings_.logUi}};
    // Rebuilt only when there is something new: it is by far the largest part of the page.
    std::string key = settings_.lang;
    for (const auto& [id, on] : show) key += on ? '1' : '0';
    for (const auto& [serial, name] : names_) key += serial + name;
    if (s.log == logShown_ && key == logKey_) return;
    logShown_ = s.log;
    logKey_ = key;

    std::vector<LogLine> log; // newest first
    for (auto it = s.log->rbegin(); it != s.log->rend() && int(log.size()) < kLogLines; ++it) {
        auto sh = show.find(it->kind);
        if (sh == show.end() || !sh->second || it->text.rfind("{", 0) == 0) continue; // {: model details for recordings
        const time_t secs = time_t(it->unixMs / 1000);
        tm local{};
        localtime_s(&local, &secs);
        char hms[16];
        std::strftime(hms, sizeof(hms), "%H:%M:%S", &local);
        log.push_back({hms, LogText(*it), "k-" + it->kind});
    }
    Set(log_, log, "log");
    std::vector<LogKind> kinds;
    bool all = true;
    for (auto [id, text] : {std::pair{"driver", "logDriver"}, {"ots", "logOts"}, {"filter", "logFilter"}, {"ui", "logUi"}}) {
        all = all && show.at(id);
        kinds.push_back({id, T(text), show.at(id)});
    }
    Set(logKinds_, kinds, "logKinds");
    Set(logFiltered_, !all, "logFiltered");
}

void UiApp::BuildDevices(const StateData& s) {
    std::vector<Device> devices;
    for (const DeviceInfo* dp : TrackedDevices(s)) {
        const DeviceInfo& d = *dp;
        const auto fit = s.filterDevices.find(d.index);
        Device v;
        v.index = int(d.index);
        v.name = NameOf(d);
        v.model = v.name == d.model ? "" : d.model;
        v.serial = d.serial;
        v.charging = d.hasBattery && d.charging;
        v.batt = d.hasBattery ? std::to_string(int(std::lround(d.battery * 100))) + "%" : "-";
        v.battClass = !d.hasBattery ? "s-dim" : d.charging ? "s-ok" : d.battery < 0.2f ? "s-lost" : d.battery < 0.4f ? "s-hold" : "";
        for (const Lane& l : lanes_)
            if (l.index == int(d.index)) v.on = l.on, v.locked = l.locked, v.state = l.state, v.stateClass = l.stateClass;
        if (d.deviceClass != vr::TrackedDeviceClass_HMD && v.locked) v.state = T("notLighthouse");
        v.holds = fit != s.filterDevices.end() && fit->second.mode == "filtered" ? std::to_string(fit->second.holds) : "-";
        devices.push_back(std::move(v));
    }
    Set(devices_, devices, "devices");

    std::vector<Base> bases;
    for (const DeviceInfo& d : s.devices) {
        if (d.deviceClass != vr::TrackedDeviceClass_TrackingReference) continue;
        Base b;
        b.serial = d.serial;
        b.ch = d.modeLabel;
        b.height = Num(d.position.y, 2) + " m";
        b.tilt = std::to_string(int(std::lround(-std::asin(std::clamp(d.forward.y, -1.0f, 1.0f)) * 180 / 3.14159265))) + "°";
        b.state = T(d.poseValid ? "bsSeen" : "bsUnseen");
        b.stateClass = d.poseValid ? "s-ok" : "s-dim";
        bases.push_back(std::move(b));
    }
    Set(bases_, bases, "bases");
}

void UiApp::BuildBody(const StateData& s) {
    const std::string& lang = settings_.lang;
    // The reference HMD: the chosen one, or the driver's automatic pick when there is only one HMD.
    const bool haveHead = !s.filter.bodyHmdSerial.empty() || !s.filter.bodyHmdAuto.empty();
    const bool bodyOn = DriverBool("bodyEnabled", s.filter.bodyEnabled);
    int hands = 0, handsReady = 0, handsActive = 0, outliers = 0, imuReady = 0, imuLearning = 0, imuFailed = 0;
    std::map<std::string, const FilterDeviceInfo*> worn; // by part
    for (const auto& [index, f] : s.filterDevices) {
        if (f.mode != "filtered") continue;
        hands += f.handSide != 0, handsReady += f.handReady, handsActive += f.handActive;
        outliers += f.outliers;
        imuReady += f.imuAligned, imuLearning += f.imuOpen && !f.imuAligned, imuFailed += !f.imuOpen && f.imuError > 0;
        if (!f.part.empty()) worn[f.part] = &f;
    }
    std::vector<Toggle> toggles;
    for (const ToggleDef& def : kToggles) {
        Toggle t;
        t.key = def.key;
        t.label = T(def.text);
        t.on = DriverBool(def.key, s.filter.*def.value);
        if (t.on) {
            if (t.key == "imuEnabled")
                t.status = imuFailed ? Fmt(lang, "imuFailed", std::to_string(imuFailed)) : imuLearning ? Fmt(lang, "imuLearning", std::to_string(imuLearning))
                                                                                         : Fmt(lang, "readyCount", std::to_string(imuReady));
            else if (!haveHead) t.status = T("headNeeded");
            else if (t.key == "handEnabled")
                t.status = !hands ? T("handRolesNeeded") : handsActive ? T("estimating") : handsReady ? Fmt(lang, "readyCount", std::to_string(handsReady)) : T("learning");
            else if (t.key == "outlierEnabled") t.status = Fmt(lang, "outlierCount", std::to_string(outliers));
            else if (worn.empty() || (worn.size() == 1 && worn.count("hand"))) t.status = T("partsNeeded");
        }
        toggles.push_back(std::move(t));
    }
    Set(toggles_, toggles, "toggles");

    std::vector<Part> parts;
    for (const PartDef& def : kParts) {
        const bool head = def.part[0] == 0;
        const std::string& chosen = s.filter.*def.serial;
        Part p;
        p.key = def.key;
        p.label = T(head ? "refHmd" : def.text);
        std::string automatic = head ? s.filter.bodyHmdAuto : std::string();
        if (const auto w = worn.find(def.part); !head && w != worn.end()) {
            const FilterDeviceInfo& f = *w->second;
            const bool waist = p.key == "bodyWaistSerial", ready = waist ? f.bodyReady : f.legReady;
            if (chosen.empty()) automatic = Upper(f.serial);
            if (bodyOn && haveHead)
                p.status = (waist ? f.bodyActive : f.legActive) ? T("estimating") : ready ? Fmt(lang, "learned", Num(waist ? f.torsoLengthCm : f.legLengthCm, 0)) : T("learning");
        }
        p.options.push_back({"", T("automatic"), chosen.empty()});
        int candidates = 0;
        for (const DeviceInfo& d : s.devices) {
            if (d.deviceClass != (head ? vr::TrackedDeviceClass_HMD : vr::TrackedDeviceClass_GenericTracker) || d.serial.empty()) continue;
            ++candidates;
            p.options.push_back({Upper(d.serial), d.model + "  " + d.serial, Upper(d.serial) == chosen});
        }
        p.value = !chosen.empty() ? chosen : !automatic.empty() ? Fmt(lang, "automaticIs", Tail(automatic)) : T("unset");
        if (head && candidates < 2 && chosen.empty()) continue; // nothing to choose
        parts.push_back(std::move(p));
    }
    Set(parts_, parts, "parts");
}

void UiApp::BuildParams(const StateData& s) {
    if (Clock::now() - paramEditAt_ >= std::chrono::milliseconds(1500) && s.filter.valid) paramEdit_.clear();
    std::vector<Param> params;
    for (const ParamDef& d : kParams) {
        Param p;
        p.key = d.key;
        p.label = T(d.text);
        p.group = d.group ? T(d.group) : "";
        p.min = d.min, p.max = d.max, p.step = d.step;
        auto e = paramEdit_.find(d.key);
        const float value = e != paramEdit_.end() ? e->second : s.filter.valid ? ConfigValue(s.filter, d.key) : d.def;
        p.slider = std::round((value - d.min) / (d.max - d.min) * 1000);
        const std::string unit = d.unit;
        p.display = unit == "ms" ? Fmt(settings_.lang, "sec", Num(value / 1000, 2)) : unit == "%" ? Num(value, 0) + " %" : Num(value, 1) + " cm";
        params.push_back(std::move(p));
    }
    Set(params_, params, "params");
}

void UiApp::BuildRecording(const StateData& s) {
    Set(recordLabel_, Rml::String(T(recording_ ? "recordStop" : "recordStart")), "recordLabel");
    Set(recordState_, Rml::String(T(s.recordingFailed ? "recordFailed" : recording_ ? "recordOn" : "recordOff")), "recordState");
    Set(recordStateClass_, Rml::String(s.recordingFailed ? "s-lost" : recording_ ? "s-hold" : "s-dim"), "recordStateClass");
    Set(recordPath_, Rml::String(s.recordingPath), "recordPath");
}

void UiApp::BuildThemes() {
    std::vector<ThemeItem> themes;
    for (int i = 0; i < ThemeCount(); ++i) {
        const Theme& t = GetTheme(i);
        themes.push_back({i, settings_.lang == "ja" ? t.nameJa : t.nameEn, Css(t.accent), i == settings_.theme});
    }
    Set(themes_, themes, "themes");
}

// Data for <lanegraph> and <mapview>.
void UiApp::BuildScene(const StateData& s) {
    UiScene& sc = Scene();
    const Theme& th = GetTheme(settings_.theme);
    sc.colors = {th.text, Mix(th.text, th.background, 0.34f), Mix(th.panel, th.text, 0.14f), th.accent, AccentText(th),
                 th.ok, th.hold, th.lost, th.beacon, th.background};
    sc.mapMode = settings_.mapMode;
    if (!sc.cameraChanged) {
        sc.camYaw = settings_.camYaw, sc.camPitch = settings_.camPitch, sc.camDistance = settings_.camDistance;
        sc.camTarget = Vec3{settings_.camTargetX, settings_.camTargetY, settings_.camTargetZ};
    }
    const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
    sc.now = s.traceNow + std::clamp((nowMs - s.traceNowLocalMs) / 1000.0, 0.0, 0.3);
    sc.playArea = s.playArea;

    const auto devs = TrackedDevices(s);
    sc.trace = s.trace;
    sc.lanes.assign(devs.size(), {});
    sc.map.clear();
    for (size_t i = 0; i < devs.size(); ++i) {
        const DeviceInfo& d = *devs[i];
        const bool corrected = i < lanes_.size() && lanes_[i].on && filterOn_;
        LaneSeries& lane = sc.lanes[i];
        lane.corrected = corrected;
        auto tr = s.trace->find(d.serial);
        const TraceSample* last = nullptr;
        if (tr != s.trace->end() && !tr->second.empty()) lane.samples = &tr->second, last = &tr->second.back();
        MapItem m;
        m.kind = MapItem::Device;
        m.pos = m.raw = d.position;
        m.forward = d.forward;
        const char st = i < lanes_.size() ? (lanes_[i].tone == "lost" ? 'L' : lanes_[i].tone == "busy" ? 'H' : 'T') : 'T';
        m.state = st;
        if (last && last->rawValid && st == 'H') {
            const Vec3 off = Rotate(s.rawToStanding, {last->raw.x - last->out.x, last->raw.y - last->out.y, last->raw.z - last->out.z});
            m.raw = {d.position.x + off.x, d.position.y + off.y, d.position.z + off.z};
            m.showRaw = std::sqrt(off.x * off.x + off.y * off.y + off.z * off.z) > 0.03f;
        }
        if (const auto n = names_.find(Upper(d.serial)); n != names_.end()) m.label = n->second;
        sc.map.push_back(std::move(m));
    }
    sc.skeletons.clear();
    if (settings_.modelOnMap)
        for (const ModelPose& m : s.models) {
            Skeleton k;
            k.estimating = m.estimating;
            k.joints.push_back(Transform(s.rawToStanding, m.neck)); // driver world -> standing, like the devices
            if (m.haveShoulder) k.joints.push_back(Transform(s.rawToStanding, m.shoulder));
            if (m.haveElbow) k.joints.push_back(Transform(s.rawToStanding, m.elbow));
            Vec3 end = Transform(s.rawToStanding, m.end);
            for (const DeviceInfo& d : s.devices) // on the device's own dot, which moves every frame
                if (d.serial == m.serial && d.poseValid) end = d.position;
            k.joints.push_back(end);
            sc.skeletons.push_back(std::move(k));
        }
    for (const DeviceInfo& d : s.devices) {
        if (d.deviceClass != vr::TrackedDeviceClass_TrackingReference) continue;
        MapItem m;
        m.kind = MapItem::BaseStation;
        m.pos = m.raw = d.position;
        m.forward = d.forward;
        m.sleeping = !d.poseValid;
        m.label = d.serial.size() > 4 ? d.serial.substr(d.serial.size() - 4) : d.serial;
        sc.map.push_back(std::move(m));
    }
}

} // namespace ots
