#pragma once
#include <cstdlib>
#include <string>

namespace ots {

// SteamVR driver id: settings section is "driver_<kDriverName>", DLL is driver_<kDriverName>.dll.
inline constexpr const char* kDriverName = "trackingstabilizer";
inline constexpr const char* kSettingsSection = "driver_trackingstabilizer";

// Control channel between the driver (server) and tools / future overlay (clients).
inline constexpr const wchar_t* kPipeName = L"\\\\.\\pipe\\OpenVR-TrackingStabilizer";

// The name in use: OTS_PIPE replaces it, so a test can run next to a real SteamVR.
inline std::wstring PipeName() {
    wchar_t name[200];
    size_t n = 0;
    return _wgetenv_s(&n, name, L"OTS_PIPE") == 0 && n > 1 ? L"\\\\.\\pipe\\" + std::wstring(name) : std::wstring(kPipeName);
}

} // namespace ots
