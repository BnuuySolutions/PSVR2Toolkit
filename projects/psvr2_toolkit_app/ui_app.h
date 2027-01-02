#pragma once

#include "imgui.h"

namespace psvr2_toolkit {

class UIApp {
public:
  UIApp(float scale);

  void NewFrame();

private:
  ImGuiIO *m_io;
  ImGuiViewport *m_viewport;

  ImFont *m_largeFont;
};

} // namespace psvr2_toolkit
