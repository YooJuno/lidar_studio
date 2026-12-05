#pragma once

#include <algorithm>
#include <cmath>

namespace lidar_viewer
{

// Window/logical coordinates, not framebuffer pixels. ImGui's renderer owns
// the conversion to the framebuffer's content scale.
struct UiRect
{
  float x{0.0f};
  float y{0.0f};
  float w{0.0f};
  float h{0.0f};
};

enum class TransportContent {Hidden, OpenOnly, Full};

struct UiLayout
{
  UiRect header;
  UiRect workspace_bar;
  UiRect workspace;
  UiRect sidebar;
  UiRect viewport;
  UiRect transport;
  UiRect status;
  float scale{1.0f};
  bool compact{false};
  TransportContent transport_content{TransportContent::Hidden};
};

inline UiLayout ComputeUiLayout(
  float window_width, float window_height, float requested_scale = 1.0f, float requested_sidebar = 320.f,
  TransportContent transport_content = TransportContent::Full, bool show_workspace_bar = false)
{
  const float width = std::isfinite(window_width) ? std::max(0.0f, window_width) : 0.0f;
  const float height = std::isfinite(window_height) ? std::max(0.0f, window_height) : 0.0f;
  const float requested = std::isfinite(requested_scale) && requested_scale > 0.0f ?
    requested_scale : 1.0f;
  // Large DPI/user scales must not consume a small window's whole canvas.
  // Below the usable desktop minimum, keep controls readable and let the
  // sidebar scroll; geometry is still clipped to valid, nonnegative bounds.
  const float budget_scale = std::min(width / 1024.0f, height / 720.0f);
  const float scale = std::clamp(std::min(requested, budget_scale), 0.75f, 2.0f);
  UiLayout layout;
  layout.scale = scale;
  layout.compact = width < 1280.0f * scale || height < 800.0f * scale;
  if (width == 0.0f || height == 0.0f) {
    return layout;
  }

  const float gap = std::min({16.0f * scale, width * 0.05f, height * 0.05f});
  const float status_height = std::min(28.0f * scale, height);
  const float header_height = std::min(56.0f * scale, height - status_height);
  const float bar_height = show_workspace_bar ? std::min(44.0f * scale, height - status_height - header_height) : 0.f;
  layout.header = {0.0f, 0.0f, width, header_height};
  layout.workspace_bar = {0.f, header_height, width, bar_height};
  layout.status = {0.0f, height - status_height, width, status_height};

  const float body_y = std::min(header_height + bar_height + gap, layout.status.y);
  const float body_bottom = std::max(body_y, layout.status.y - gap);
  const float body_height = body_bottom - body_y;
  layout.workspace = {gap, body_y, std::max(0.f,width-2.f*gap), body_height};
  const float content_width = std::max(0.0f, width - 3.0f * gap);
  const float sidebar=std::isfinite(requested_sidebar) ? std::clamp(requested_sidebar,280.f,520.f) : 320.f;
  const float sidebar_width = std::min(sidebar * scale, content_width * 0.40f);
  layout.sidebar = {gap, body_y, sidebar_width, body_height};

  const float main_x = std::min(width, layout.sidebar.x + sidebar_width + gap);
  const float main_width = std::max(0.0f, width - gap - main_x);
  float transport_height = 0.f;
  switch (transport_content) {
    case TransportContent::Full: transport_height = 110.f * scale; break;
    case TransportContent::OpenOnly: transport_height = 46.f * scale; break;
    case TransportContent::Hidden: break;
  }
  transport_height = std::min(transport_height, body_height);
  layout.transport_content = transport_content;
  layout.transport = {main_x, body_bottom - transport_height, main_width, transport_height};
  const float viewport_height = std::max(0.0f, layout.transport.y - (transport_height > 0.f ? gap : 0.f) - body_y);
  layout.viewport = {main_x, body_y, main_width, viewport_height};
  return layout;
}

}  // namespace lidar_viewer
