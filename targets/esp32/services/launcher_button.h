#pragma once

namespace gea::platform::esp32::apps {

// Starts the board's system-button task (BOOT on most boards): a short press
// and a long press go to the system shell (host/system.h); a short press no
// shell handles acts as the back button. Does nothing without a shell.
void startLauncherButtonTask();

}  // namespace gea::platform::esp32::apps
