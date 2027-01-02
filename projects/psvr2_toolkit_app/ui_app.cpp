#include "ui_app.h"

namespace psvr2_toolkit {

UIApp::UIApp(float scale) : m_io(&ImGui::GetIO()), m_viewport(ImGui::GetMainViewport()) {
  m_io->ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
  m_io->IniFilename = nullptr;
  m_io->LogFilename = nullptr;

  ImGui::StyleColorsDark(); // Set our default style to dark.

  ImGuiStyle &style = ImGui::GetStyle();
  style.ScaleAllSizes(scale);
  style.FontScaleDpi = scale;

  m_io->Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 18.0f);
  m_largeFont = m_io->Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 32.0f);
}

void CenterText(const char *text) {
  float textWidth = ImGui::CalcTextSize(text).x;
  ImGui::SetCursorPosX((ImGui::GetWindowWidth() - textWidth) * 0.5f);
  ImGui::Text("%s", text);
}

bool CenterButton(const char *label, ImVec2 size = ImVec2(0, 0)) {
  if (size.x == 0) {
    size.x = ImGui::CalcTextSize(label).x + ImGui::GetStyle().FramePadding.x * 2.0f;
  }
  if (size.y == 0) {
    size.y = ImGui::GetFrameHeight();
  }
  ImGui::SetCursorPosX((ImGui::GetWindowWidth() - size.x) * 0.5f);
  return ImGui::Button(label, size);
}

void UIApp::NewFrame() {
  ImGui::SetNextWindowPos(m_viewport->Pos);
  ImGui::SetNextWindowSize(m_viewport->Size);
  ImGui::Begin("PlayStation VR2 Toolkit", 0,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDecoration);
  {
    if (ImGui::BeginMenuBar()) {
      ImGui::Text("1.0.0-beta.1");
      ImGui::EndMenuBar();
    }
  }
  ImVec2 content_region = ImGui::GetContentRegionAvail();
  ImGui::BeginChild("MainWindow", ImVec2(content_region.x + 8.f, content_region.y), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
  {
    ImGui::PushFont(m_largeFont);
    CenterText("Welcome to PlayStation VR2 Toolkit!");
    ImGui::PopFont();
    CenterText("Before we can start, we have to setup a few things.");
    ImGui::PushFont(m_largeFont);
    CenterButton("Next");
    ImGui::PopFont();
  }
  ImGui::EndChild();
  ImGui::End();
}

} // namespace psvr2_toolkit
