#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "lidar_viewer/rendering.hpp"
#include <array>
#include <iostream>
#include <stdexcept>

namespace r=lidar_viewer::rendering;
void Check(bool ok,const char * message) {if (!ok) throw std::runtime_error(message);}
std::array<unsigned char,4> Pixel(int x,int y)
{
  std::array<unsigned char,4> pixel{};glFinish();
  glReadPixels(x,y,1,1,GL_RGBA,GL_UNSIGNED_BYTE,pixel.data());return pixel;
}
bool ColoredNear(int x,int y,int channel)
{
  for (int dy=-2;dy<=2;++dy) for (int dx=-2;dx<=2;++dx) {
    if (Pixel(x+dx,y+dy)[channel]>200) return true;
  }
  return false;
}

void CheckError(const char * stage)
{
  const auto error=glGetError();
  if (error!=GL_NO_ERROR) throw std::runtime_error(std::string(stage)+": GL error "+std::to_string(error));
}

int main()
{
  // No display on a headless runner is an explicit skip, not a false pass.
  if (!glfwInit()) return 77;
  glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
  glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT,GLFW_TRUE);
#endif
  GLFWwindow * window=glfwCreateWindow(256,256,"Renderer smoke",nullptr,nullptr);
  if (!window) {glfwTerminate();return 77;}
  glfwMakeContextCurrent(window);glewExperimental=GL_TRUE;
  if (glewInit()!=GLEW_OK) {glfwDestroyWindow(window);glfwTerminate();return 77;}
  while (glGetError()!=GL_NO_ERROR) {}
  int result=0;
  try {
    auto renderer=r::CreateOpenGlRenderer();CheckError("create renderer");
    r::PointDraw draw;draw.viewport={0,0,256,256};
    draw.mvp={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    draw.count=1;draw.point_size=9;draw.color_mode=2;
    draw.plain_point_color={1,0,0,1};draw.canvas_background={0,0,0,1};
    renderer->UploadPoints({{0,0,0,.5f}},nullptr);
    renderer->BeginFrame(256,256,{0,0,0,1});
    Check(renderer->DrawPoints(draw),"Unexpected cached first draw");renderer->EndScene();
    Check(Pixel(128,128)[0]>240,"Point upload or point uniforms regressed");CheckError("point");
    const std::vector<std::int32_t> labels{1};
    renderer->UploadPoints({{0,0,0,.5f}},&labels);
    draw.color_mode=3;draw.label_colors[0]={0,1,0,1};++draw.upload_revision;
    renderer->BeginFrame(256,256,{0,0,0,1});renderer->DrawPoints(draw);renderer->EndScene();
    Check(Pixel(128,128)[1]>240,"Integer point-label upload regressed");CheckError("labels");
    draw.count=0;renderer->BeginFrame(256,256,{0,0,0,1});renderer->DrawPoints(draw);
    r::LineGeometry grid;grid.vertices={{-.8f,.5f,0},{.8f,.5f,0}};
    renderer->DrawGrid(grid,draw.mvp,{0,0,1,1},1);
    r::LineGeometry roi;roi.vertices={{-.8f,-.5f,0},{.8f,-.5f,0}};
    renderer->DrawLines(roi,draw.mvp,{{0,2,{1,0,0,1}}});renderer->EndScene();
    Check(!grid.dirty && !roi.dirty,"Geometry uploads did not consume dirty state");
    Check(ColoredNear(128,192,2),"Grid geometry draw regressed");
    Check(ColoredNear(128,64,0),"ROI range/color draw regressed");CheckError("grid/ROI");
    r::BoxGeometry boxes;
    boxes.batches.push_back({{0,1,0,1},{0,0,1,1},
      {{-.5f,-.5f,0},{.5f,-.5f,0},{0,.5f,0}},{{-.5f,-.5f,-.1f},{.5f,-.5f,-.1f}}});
    renderer->BeginFrame(256,256,{0,0,0,1});renderer->DrawPoints(draw);
    renderer->DrawBoxes(boxes,draw.mvp);renderer->EndScene();
    Check(!boxes.dirty && Pixel(128,128)[1]>240,"Filled box batches regressed");CheckError("boxes");
    // Dataset review needs independent cloud storage and lifetimes.
    auto review=r::CreateOpenGlRenderer();review->UploadPoints({{.5f,0,0,.5f}},nullptr);
    draw.count=1;draw.color_mode=2;draw.plain_point_color={0,0,1,1};
    review->BeginFrame(256,256,{0,0,0,1});review->DrawPoints(draw);review->EndScene();
    Check(Pixel(192,128)[2]>240,"Review scene point storage is not independent");
    review.reset();draw.color_mode=3;
    renderer->BeginFrame(256,256,{0,0,0,1});renderer->DrawPoints(draw);renderer->EndScene();
    Check(Pixel(128,128)[1]>240,"Review scene destruction damaged main scene");CheckError("review");
    renderer->UploadPoints({{10,0,0,.5f}},nullptr);
    draw.panorama=true;draw.color_mode=2;draw.panorama_view={0,0,360,40};
    draw.sensor_rotation={1,0,0,0,1,0,0,0,1};draw.plain_point_color={0,0,1,1};
    ++draw.upload_revision;
    renderer->BeginFrame(256,256,{0,0,0,1});renderer->DrawPoints(draw);renderer->EndScene();
    Check(Pixel(128,128)[2]>240,"Panorama point transform regressed");CheckError("panorama");
    auto texture=r::CreateOpenGlTexture();
    GLuint bound=0;glGenTextures(1,&bound);glBindTexture(GL_TEXTURE_2D,bound);
    glPixelStorei(GL_UNPACK_ALIGNMENT,8);
    const std::array<std::uint8_t,4> cells{0,205,254,128};
    texture->UploadGrayscale(2,2,cells.data(),cells.size());
    GLint binding{},alignment{};
    glGetIntegerv(GL_TEXTURE_BINDING_2D,&binding);glGetIntegerv(GL_UNPACK_ALIGNMENT,&alignment);
    Check(binding==static_cast<GLint>(bound) && alignment==8,"Texture upload leaked GL state");
    std::array<std::uint8_t,4> downloaded{};glPixelStorei(GL_PACK_ALIGNMENT,1);
    glBindTexture(GL_TEXTURE_2D,static_cast<GLuint>(texture->UiHandle()));
    glGetTexImage(GL_TEXTURE_2D,0,GL_RED,GL_UNSIGNED_BYTE,downloaded.data());
    Check(downloaded==cells,"Occupancy texture pixels changed");
    bool rejected=false;
    try {texture->UploadGrayscale(3,2,cells.data(),cells.size());}
    catch (const std::invalid_argument &) {rejected=true;}
    Check(rejected,"Invalid texture byte count was accepted");glDeleteTextures(1,&bound);
    Check(glGetError()==GL_NO_ERROR,"OpenGL error after renderer operations");
    texture.reset();renderer.reset();
    std::cout<<"Point/label uploads, grid/ROI/box draws, scene isolation, panorama and texture passed\n";
  } catch (const std::exception & error) {std::cerr<<error.what()<<'\n';result=1;}
  glfwDestroyWindow(window);glfwTerminate();return result;
}
