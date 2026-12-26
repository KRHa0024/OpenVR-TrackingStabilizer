#pragma once
// Reads devices, poses, battery and the play area from the OpenVR client API.
#include "State.h"

namespace ots {

void PollVr(AppState& state);

} // namespace ots
