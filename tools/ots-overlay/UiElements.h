#pragma once
// Custom RmlUi elements that draw straight into the UI's render target: <lanegraph> (raw vs corrected
// lines, one row per device, laid over the device table) and <mapview> (top / side / 3D view of base stations and devices). UiApp fills
// UiScene every update; the elements only read it.
#include "Settings.h"
#include "State.h"

#include <RmlUi/Core/Element.h>
#include <RmlUi/Core/EventListener.h>

#include <memory>
#include <string>
#include <vector>

namespace ots {

struct SceneColors {
    Rgb text, dim, line, accent, accentText, ok, hold, lost, beacon, background;
};

// One row of the lane graph: positions over time, in any rigid frame (only distances are used).
struct LaneSeries {
    const std::vector<TraceSample>* samples = nullptr; // in UiScene::trace, oldest first; null when there are none
    bool corrected = false;      // correction is on for this device
};

struct MapItem {
    enum Kind { Device, BaseStation } kind = Device;
    Vec3 pos, raw;       // raw: where the uncorrected pose is (devices); == pos when not correcting
    bool showRaw = false;
    Vec3 forward;
    char state = 'T';    // devices: as TraceSample::state
    bool sleeping = false; // base stations SteamVR does not see (asleep or off)
    std::string label;   // empty: none
};

// A body model's joints (standing universe), drawn as a stick figure: neck, shoulder, elbow, hand / waist, or
// pelvis, hip, knee, foot.
struct Skeleton {
    std::vector<Vec3> joints;
    bool estimating = false; // estimating a hidden device (drawn in the hold colour)
};

struct UiScene {
    SceneColors colors;
    std::vector<Skeleton> skeletons;
    double now = 0;
    double span = 20;                     // seconds shown by the lane graph
    std::shared_ptr<const TraceMap> trace; // what `lanes` points into
    std::vector<LaneSeries> lanes;
    std::vector<MapItem> map;
    std::vector<Vec3> playArea;           // 4 corners, standing universe
    MapMode mapMode = MapMode::ThreeD;
    float camYaw = 0.7f, camPitch = 0.4f, camDistance = 4.5f;
    Vec3 camTarget{0, 1, 0};              // the point the 3D camera orbits around
    bool mapPan = false;                  // left drag pans instead of orbiting (middle / right drag always pan)
    bool cameraChanged = false;           // set by the map when the user orbits / pans / zooms
};

UiScene& Scene();

// Registers <lanegraph> and <mapview> with RmlUi. Call once after Rml::Initialise().
void RegisterUiElements();

} // namespace ots
