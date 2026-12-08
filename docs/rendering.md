# Rendering boundary

`lidar_viewer_rendering` is the native graphics component. The selected backend
is currently OpenGL; this change does not add another graphics API.

`include/lidar_viewer/rendering.hpp` defines application-owned point styles,
viewports, line/box geometry and the `SceneRenderer` interface without OpenGL or
Dear ImGui types. The viewer still builds geometry, chooses colors, computes its
camera matrix and draws text/interaction overlays. Algorithm and playback state
remain outside the renderer.

`src/viewer/render/scene_renderer.cpp` owns shader programs, vertex/label
uploads, point/grid/ROI/box/axis buffers, drawing, panorama pixel caching and
occupancy image texture uploads. GPU resources are released while the platform
context is current. Workspace destructors tolerate the context already having
been destroyed on shutdown.

Mapping uses `Texture2D` and an opaque UI texture handle. No OpenGL calls or
OpenGL handle types remain in `mapping_ui.cpp`. The main viewer retains the
GLFW/GLEW/ImGui backend initialization that creates the application window and
graphics context; scene rendering is dispatched through `SceneRenderer`.

The point-cloud dataset-review scene owns independent renderer resources.
Dirty scene geometry is uploaded only when it changes, and existing panorama
cache and batch drawing behavior are retained.

This boundary is suitable for a future shared sensor studio: camera images,
3D boxes, trajectories and point clouds can have a common scene contract while
their algorithms and data loaders remain separate. Backend selection, texture
sharing and platform/UI initialization still require an implementation for each
additional graphics API.

Run `ctest --test-dir build --output-on-failure`. The `rendering_smoke_test`
uses an invisible OpenGL window to check actual pixel output, independent scene
lifetimes and texture state preservation. It explicitly skips with return code
77 when the machine cannot create a graphics context.
