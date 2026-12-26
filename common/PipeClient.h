#pragma once
// Client side of the driver's control pipe: one request line, one JSON response line.
#include "OtsConstants.h"

#include <windows.h>

#include <optional>
#include <string>

namespace ots {

// Returns nullopt when the driver is not reachable (SteamVR not running / driver not loaded) or does not
// answer within replyWaitMs.
inline std::optional<std::string> PipeRequest(const std::string& line, DWORD busyWaitMs = 2000, DWORD replyWaitMs = 3000) {
    const std::wstring name = PipeName();
    HANDLE pipe = INVALID_HANDLE_VALUE;
    for (int attempt = 0; attempt < 5; ++attempt) {
        pipe = CreateFileW(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (pipe != INVALID_HANDLE_VALUE) break;
        const DWORD err = GetLastError();
        if (err == ERROR_PIPE_BUSY) {
            if (!WaitNamedPipeW(name.c_str(), busyWaitMs)) break;
        } else if (err == ERROR_FILE_NOT_FOUND && attempt < 4) {
            Sleep(20); // server between instances, or driver not loaded (then all attempts fail)
        } else {
            break;
        }
    }
    if (pipe == INVALID_HANDLE_VALUE) return std::nullopt;

    const HANDLE event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    const ULONGLONG deadline = GetTickCount64() + replyWaitMs;
    // Overlapped only for the timeout: a driver that hangs must not hang the app with it.
    auto finish = [&](OVERLAPPED& o, BOOL started, DWORD* n) {
        if (!started && GetLastError() != ERROR_IO_PENDING) return false;
        const ULONGLONG now = GetTickCount64();
        if (WaitForSingleObject(event, now < deadline ? DWORD(deadline - now) : 0) != WAIT_OBJECT_0) CancelIoEx(pipe, &o);
        return GetOverlappedResult(pipe, &o, n, TRUE) != 0;
    };

    const std::string request = line + "\n";
    std::string response;
    DWORD n = 0;
    OVERLAPPED o{};
    o.hEvent = event;
    bool ok = event && finish(o, WriteFile(pipe, request.data(), DWORD(request.size()), nullptr, &o), &n);
    char buf[8192];
    while (ok && response.find('\n') == std::string::npos) {
        o = {};
        o.hEvent = event;
        ok = finish(o, ReadFile(pipe, buf, sizeof(buf), nullptr, &o), &n) && n > 0;
        if (ok) response.append(buf, n);
    }
    if (event) CloseHandle(event);
    CloseHandle(pipe);
    const size_t nl = response.find('\n');
    if (nl == std::string::npos) return std::nullopt; // cut off: no valid reply
    response.resize(nl);
    return response;
}

} // namespace ots
