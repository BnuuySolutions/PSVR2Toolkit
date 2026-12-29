#pragma once

namespace psvr2_toolkit {

class ShareManagerHooks {
public:
  static void InstallHooks();
  static void StartCameraMonitor();
  static void StopCameraMonitor();
};

} // namespace psvr2_toolkit
