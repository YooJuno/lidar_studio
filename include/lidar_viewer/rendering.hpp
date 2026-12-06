#pragma once

#include "lidar_viewer/data_io.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace lidar_viewer::rendering
{
// Scene data belongs to the application; GPU programs, buffers, cache and
// uploads belong to a backend. This header deliberately has no GL/ImGui types.
struct Color {float r{}, g{}, b{}, a{1};};
// Column-major matrix; the backend adapts it to its native shader convention.
using Matrix4 = std::array<float,16>;

struct LineGeometry
{
  std::vector<Vec3> vertices;
  bool dirty{true};
};

struct BoxGeometry
{
  struct Batch
  {
    Color fill_color{}, line_color{};
    std::vector<Vec3> fill_vertices, line_vertices;
    std::size_t fill_first{}, line_first{};
  };
  std::vector<Batch> batches;
  bool dirty{true};
};

struct ColoredRange
{
  std::size_t first{}, count{};
  Color color;
};

// Framebuffer pixels with a lower-left origin, independent of window DPI.
struct Viewport {int x{}, y{}, width{}, height{};};

struct PointDraw
{
  Viewport viewport;
  Matrix4 mvp{};
  std::size_t first{}, count{};
  std::uint64_t upload_revision{};
  int color_mode{};
  std::optional<std::size_t> first_ground;
  float point_size{2}, min_height{-1}, max_height{4};
  bool panorama{false}, four_views{false}, light_theme{false};
  float panorama_yaw_deg{}, range_max{};
  std::array<float,4> panorama_view{};
  std::array<float,9> sensor_rotation{};
  std::array<float,3> sensor_translation{};
  std::array<Color,8> label_colors{};
  Color unlabeled_color, background_point_color, plain_point_color, canvas_background;
};

class SceneRenderer
{
public:
  virtual ~SceneRenderer() = default;
  virtual void UploadPoints(const std::vector<KittiPoint> & points,
    const std::vector<std::int32_t> * labels) = 0;
  virtual void BeginFrame(int width, int height, Color background) = 0;
  // False means a cached panorama was presented. Overlays must not be drawn
  // into that cached point layer; EndScene finishes either path.
  virtual bool DrawPoints(const PointDraw & draw) = 0;
  virtual void DrawGrid(LineGeometry & geometry, const Matrix4 & mvp,
    Color color, float thickness) = 0;
  virtual void DrawBoxes(BoxGeometry & geometry, const Matrix4 & mvp) = 0;
  virtual void DrawLines(LineGeometry & geometry, const Matrix4 & mvp,
    const std::vector<ColoredRange> & ranges) = 0;
  virtual void DrawAxes(float length, const Matrix4 & mvp) = 0;
  virtual void EndScene() = 0;
};

// Creation and destruction require the application's current graphics context.
// A future backend is selected here, not by changing scene or UI code.
std::unique_ptr<SceneRenderer> CreateOpenGlRenderer();

class Texture2D
{
public:
  virtual ~Texture2D() = default;
  virtual void UploadGrayscale(int width, int height,
    const std::uint8_t * pixels, std::size_t byte_count) = 0;
  // Opaque bridge to the selected ImGui renderer; no graphics API handle type
  // escapes into the mapping workspace.
  virtual std::uintptr_t UiHandle() const = 0;
};
std::unique_ptr<Texture2D> CreateOpenGlTexture();
} // namespace lidar_viewer::rendering
