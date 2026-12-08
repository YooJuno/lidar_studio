#include "lidar_viewer/panorama.hpp"
#include <limits>
#include <stdexcept>
#include <iostream>

using namespace lidar_viewer;
void Check(bool ok, const char * message = "Panorama geometry regression")
{
  if (!ok) throw std::runtime_error(message);
}
bool Near(float a,float b) {return std::abs(a-b)<1e-3f;}

std::array<Vec3, 8> BoxCorners(Vec3 low, Vec3 high)
{
  std::array<Vec3, 8> corners;
  for (unsigned i = 0; i < corners.size(); ++i) {
    corners[i] = {i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z};
  }
  return corners;
}

void TestBoxProjection()
{
  PanoramaView view;
  view.elevation_deg = 0;
  const auto front = BoxCorners({9, -1, -1}, {11, 1, 1});
  const auto forward = ProjectPanoramaBox(view, front, {10, 0, 0});
  const auto & box = forward.rects[0];
  const float angle = std::atan(1.f/9) * 180 / kPi;
  Check(forward.count == 1 && Near(box.left, .5f-angle/360) && Near(box.right, .5f+angle/360),
    "Front box bearings do not agree with the point projection");
  Check(Near(box.top, .5f-angle/40) && Near(box.bottom, .5f+angle/40),
    "Projected box failed to include an elevation extremum along an edge");

  const auto rear = BoxCorners({-11, -1, -1}, {-9, 1, 1});
  const auto seam = ProjectPanoramaBox(view, rear, {-10, 0, 0});
  Check(seam.count == 2 && seam.rects[0].left < 0 && seam.rects[0].right < .03f &&
    seam.rects[1].left > .97f && seam.rects[1].right > 1,
    "A rear box crossed the interior of a full panorama instead of splitting at the edges");
  view.center_deg = 179;
  view.horizontal_fov = 60;
  const auto rear_view = ProjectPanoramaBox(view, rear, {-10, 0, 0});
  Check(rear_view.count == 1 && Near(rear_view.rects[0].left, .5f+(1-angle)/60) &&
    Near(rear_view.rects[0].right, .5f+(1+angle)/60), "A rear-facing view did not reunite the wrapped box");
  Check(ProjectPanoramaBox(view, front, {10, 0, 0}).count == 0,
    "An object outside the horizontal field of view was returned");

  view = PanoramaView{};
  view.elevation_deg = 0;
  view.four_views = true;
  const auto diagonal = MeasurePanoramaBox(BoxCorners({9.5, -10.5, -1}, {10.5, -9.5, 1}), {10, -10, 0});
  Check(diagonal.has_value(), "Could not measure a box spanning two sectors");
  const auto front_edge = ProjectPanoramaBox(view, *diagonal);
  const PanoramaBoxAngles outside_front{50.5f, -.25f, .25f, -1, 1};
  Check(ProjectPanoramaBox(view, outside_front).count == 0,
    "A detection beyond the front pane's 50-degree edge was projected into it");
  view.center_deg = kPanoramaSectors[1].bearing_deg;
  const auto right_edge = ProjectPanoramaBox(view, *diagonal);
  Check(front_edge.count == 1 && front_edge.rects[0].right < 1 &&
    right_edge.count == 1 && right_edge.rects[0].left > 0,
    "The front/right overlap failed to show the complete detection in both panes");
  Check(ProjectPanoramaBox(view, outside_front).count == 1,
    "A detection beyond the front pane's edge was also missing from the right pane");
  view.center_deg = kPanoramaSectors[3].bearing_deg;
  const auto aligned_left = ProjectPanoramaBox(PanoramaSensorView(view, 90), front, {10, 0, 0});
  Check(aligned_left.count == 1 && Near((aligned_left.rects[0].left+aligned_left.rects[0].right)*.5f,.5f),
    "Positive Align yaw did not move the sensor-forward box to the left pane");
  const PanoramaBoxAngles rear_left_diagonal{-135.f, -2, 2, -1, 1};
  Check(ProjectPanoramaBox(view, rear_left_diagonal).count == 1,
    "A detection near the rear/left boundary is missing from the left pane");
  view.center_deg = kPanoramaSectors[2].bearing_deg;
  Check(ProjectPanoramaBox(view, rear_left_diagonal).count == 1,
    "A negative bearing near the rear/left boundary is missing from the rear pane");
  const auto rear_pane = ProjectPanoramaBox(view, rear, {-10, 0, 0});
  Check(rear_pane.count == 1 && Near((rear_pane.rects[0].left+rear_pane.rects[0].right)*.5f,.5f),
    "The two edges of a rear box did not reunite in the rear pane");
  ZoomPanorama(view,.5f,0,0);
  const auto zoomed_box = ProjectPanoramaBox(view, rear, {-10, 0, 0});
  Check(zoomed_box.count == 1 && Near(zoomed_box.rects[0].left,.5f-angle/50) &&
    Near(zoomed_box.rects[0].top,.5f-angle/20), "Detection boxes did not zoom with their pane");

  view = PanoramaView{};
  view.elevation_deg = 0;
  view.horizontal_fov = 20;
  view.vertical_fov = 8;
  const auto cut = ProjectPanoramaBox(view, BoxCorners({9, 1.35f, -1}, {11, 2.45f, 1}), {10, 1.9f, 0});
  Check(cut.count == 1 && cut.rects[0].left < 0 && cut.rects[0].right > 0 &&
    cut.rects[0].top < 0 && cut.rects[0].bottom > 1,
    "An intersecting box lost its unclipped edges");
  view.elevation_deg = 30;
  Check(ProjectPanoramaBox(view, front, {10, 0, 0}).count == 0,
    "An object outside the vertical field of view was returned");

  view = PanoramaView{};
  Check(ProjectPanoramaBox(view, BoxCorners({-4, -1, -1}, {6, 1, 1}), {1, 0, 0}).count == 0,
    "A box around the sensor axis produced an overlay");
  Check(ProjectPanoramaBox(view, BoxCorners({.01f, -.01f, -.01f}, {.03f, .01f, .01f}), {.02f, 0, 0}).count == 0,
    "A box inside the panorama near range produced an overlay");
  auto invalid = front;
  invalid[0].x = std::numeric_limits<float>::quiet_NaN();
  Check(ProjectPanoramaBox(view, invalid, {10, 0, 0}).count == 0,
    "A nonfinite box corner produced an overlay");
}

void TestFourViewZoom()
{
  PanoramaView view;
  view.four_views = true;
  view.center_deg = 130;
  view.horizontal_fov = 210;
  const float y = .35f;
  const float anchor = view.elevation_deg+y*view.vertical_fov*.5f;
  const float ratio = view.HorizontalFov()/view.vertical_fov;
  ZoomPanorama(view,.8f,.4f,y);
  Check(Near(view.HorizontalFov(),80) && Near(view.vertical_fov,32) &&
    Near(view.elevation_deg+y*view.vertical_fov*.5f,anchor), "Four-view zoom did not scale both axes under the pointer");
  ZoomPanorama(view,1.25f,.4f,y);
  Check(Near(view.HorizontalFov(),100) && Near(view.vertical_fov,40),
    "Four-view zoom in and out did not restore both fields of view");

  ZoomPanorama(view,.01f,0,0);
  Check(Near(view.vertical_fov,2) && Near(view.HorizontalFov()/view.vertical_fov,ratio),
    "The four-view minimum zoom limit changed the aspect ratio");
  ZoomPanorama(view,100.f,0,0);
  Check(Near(view.HorizontalFov(),kMaxPanoramaSectorFovDeg) && Near(view.HorizontalFov()/view.vertical_fov,ratio),
    "The four-view maximum zoom limit changed the aspect ratio");

  view.sector_horizontal_fov = 20;
  view.vertical_fov = 80;
  ZoomPanorama(view,100.f,0,0);
  Check(Near(view.vertical_fov,180) && Near(view.HorizontalFov(),45),
    "A tall field of view did not stop both axes at the vertical limit");
  view.four_views = false;
  Check(Near(view.center_deg,130) && Near(view.HorizontalFov(),210),
    "Four-view zoom changed the continuous panorama's horizontal bookmark");
}

void TestDirectionalFit()
{
  std::vector<KittiPoint> scan;
  for (int bearing=-63; bearing<=65; ++bearing) {
    const float azimuth = -bearing*kPi/180;
    scan.push_back({20*std::cos(azimuth),20*std::sin(azimuth),0,.5f});
  }
  PanoramaView view;
  view.initialized = true;
  view.four_views = true;
  view.vertical_fov = 72;
  constexpr float alignment_yaw = 90.57f;
  UpdatePanoramaCoverage(view,scan,0,alignment_yaw,false);
  Check(view.coverage && view.coverage->IsDirectional() && view.coverage_aware && !view.four_views,
    "A legacy four-view profile kept its layout for a narrow scan");
  Check(std::abs(view.center_deg+90) < 2 && view.HorizontalFov() >= 128 && view.HorizontalFov() <= 136,
    "The partial panorama did not fit the measured arc at the aligned heading");
  Check(Near(view.vertical_fov,6),"The old vertical zoom kept a narrow scan in a thin strip");

  const auto & sectors = kPanoramaSectors;
  Check(PanoramaSectorOverlapsCoverage(view,sectors[0],alignment_yaw) &&
    PanoramaSectorOverlapsCoverage(view,sectors[2],alignment_yaw) &&
    PanoramaSectorOverlapsCoverage(view,sectors[3],alignment_yaw) &&
    !PanoramaSectorOverlapsCoverage(view,sectors[1],alignment_yaw),
    "The four-view coverage flags do not match the aligned scan");
  view.four_views = true;
  view.coverage.reset();
  UpdatePanoramaCoverage(view,scan,0,alignment_yaw,false);
  Check(view.four_views,"A saved explicit choice of four views was overwritten");

  // Center a directional scan behind the sensor, across -180/180.
  for (auto & point : scan) {point.x = -point.x;point.y = -point.y;}
  view.four_views = false;
  FitPanorama(view,scan);
  Check(std::abs(std::abs(view.center_deg)-180) < 2 && view.HorizontalFov() <= 136,
    "Fitting across the rear seam treated the scan as circular");
  for (const auto & point : scan) {
    Check(std::abs(WrapDegrees(SensorAngles({point.x,point.y,point.z})->bearing-view.center_deg)) <
      view.HorizontalFov()*.5f,"Fit clipped a point at the rear seam");
  }
}

int main()
{
  TestBoxProjection();
  TestFourViewZoom();
  TestDirectionalFit();
  Check(Near(SensorAngles({10,0,0})->bearing,0));
  Check(Near(SensorAngles({0,10,0})->bearing,-90));
  Check(Near(SensorAngles({0,-10,0})->bearing,90));
  Check(Near(std::abs(SensorAngles({-10,0,0})->bearing),180));
  Check(Near(SensorAngles({10,0,10})->elevation,45));
  Check(Near(SensorAngles({10,0,-10})->elevation,-45));
  Check(!SensorAngles({0,0,0}) && !SensorAngles({.001f,0,0}));
  Check(!SensorAngles({std::numeric_limits<float>::quiet_NaN(),0,1}));
  Check(!SensorAngles({0,std::numeric_limits<float>::infinity(),1}));
  // Nonuniform channel elevations and a dataset floor translation must be
  // handled without guessing a channel count, order, or uniform ring spacing.
  std::vector<KittiPoint> scan;
  for(float elevation:{-25.f,-11.7f,-4.5f,3.f}) {
    const float a=elevation*kPi/180;
    for (int bearing=0; bearing<360; bearing+=30) {
      const float azimuth = bearing*kPi/180;
      scan.push_back({20*std::cos(a)*std::cos(azimuth),20*std::cos(a)*std::sin(azimuth),
        20*std::sin(a)-2.3f,.5f});
    }
  }
  PanoramaView view;FitPanorama(view,scan,2.3f);
  Check(view.initialized && Near(view.horizontal_fov,360));
  Check(Near(view.elevation_deg,-11) && Near(view.vertical_fov,32));
  const float x=.4f,y=-.2f;
  const float bearing=view.center_deg+x*view.horizontal_fov*.5f;
  const float elevation=view.elevation_deg+y*view.vertical_fov*.5f;
  ZoomPanorama(view,.5f,x,y);
  Check(Near(WrapDegrees(bearing-view.center_deg),x*view.horizontal_fov*.5f));
  Check(Near(elevation-view.elevation_deg,y*view.vertical_fov*.5f));
  PanPanorama(view,3,0);Check(std::abs(view.center_deg)<=180);
  const float saved_center=view.center_deg,saved_width=view.horizontal_fov;
  view.four_views=true;
  PanPanorama(view,.1f,.1f);
  ZoomPanorama(view,.5f,.8f,.3f);
  FitPanorama(view,scan,2.3f);
  Check(Near(view.center_deg,saved_center) && Near(view.horizontal_fov,saved_width),
    "Four views changed the horizontal bookmark");
  Check(Near(view.HorizontalFov(),kDefaultPanoramaSectorFovDeg) && Near(view.vertical_fov,32),
    "Fitting four views did not restore the sector width and scan elevation span");
  view.four_views=false;
  Check(Near(WrapDegrees(-179-179),2)); // Zoom and pan across the rear seam.
  Check(Near(WrapDegrees(179-(-179)),-2));
  for(int i=0;i<100;++i) ZoomPanorama(view,.1f,0,0);
  Check(view.horizontal_fov==2 && view.vertical_fov==2);
  for(int i=0;i<100;++i) ZoomPanorama(view,10,0,0);
  Check(view.horizontal_fov==360 && view.vertical_fov==180 && view.elevation_deg==0);
  PanoramaView empty;FitPanorama(empty,{});Check(!empty.initialized);
  const float nan=std::numeric_limits<float>::quiet_NaN();
  const float huge=std::numeric_limits<float>::max();
  FitPanorama(empty,{{0,0,.05f,.5f},{0,0,nan,.5f},{huge,huge,huge,.5f}});
  Check(!empty.initialized);
  PanoramaView overhead;
  FitPanorama(overhead,{{0,0,5,.5f},{10,0,10,.5f}});
  Check(overhead.initialized && Near(overhead.vertical_fov,49) && Near(overhead.elevation_deg,65.5f));
  std::cout<<"Panorama bearings, elevation, invalid returns, fit, seam, anchored zoom and box projection passed\n";
}
