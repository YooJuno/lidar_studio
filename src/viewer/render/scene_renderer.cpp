#include "lidar_viewer/rendering.hpp"

#include "gl_programs.hpp"
#include "panorama_render_cache.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace lidar_viewer::rendering
{
namespace
{
static_assert(sizeof(Color)==4*sizeof(float),"Shader colors must be tightly packed");
static_assert(sizeof(Vec3)==3*sizeof(float),"Shader positions must be tightly packed");
struct VertexBuffer
{
  GLuint vao{}, buffer{};

  void Create()
  {
    glGenVertexArrays(1,&vao);
    glGenBuffers(1,&buffer);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER,buffer);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),nullptr);
  }
  void Upload(const std::vector<Vec3> & vertices, GLenum usage=GL_DYNAMIC_DRAW)
  {
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER,buffer);
    glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(vertices.size()*sizeof(Vec3)),vertices.data(),usage);
  }
  void Release()
  {
    if (buffer) glDeleteBuffers(1,&buffer);
    if (vao) glDeleteVertexArrays(1,&vao);
    buffer=vao=0;
  }
};

class OpenGlRenderer final : public SceneRenderer
{
public:
  OpenGlRenderer()
  {
    try {
      point_program_=CreatePointProgram();
      grid_program_=CreateGridProgram();
      glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE,line_width_range_.data());
      grid_mvp_=glGetUniformLocation(grid_program_,"u_mvp");
      grid_color_=glGetUniformLocation(grid_program_,"u_color");
      glGenVertexArrays(1,&point_vao_);
      glGenBuffers(1,&point_buffer_);
      glGenBuffers(1,&label_buffer_);
      glBindVertexArray(point_vao_);
      glBindBuffer(GL_ARRAY_BUFFER,point_buffer_);
      glEnableVertexAttribArray(0);
      glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(KittiPoint),nullptr);
      glEnableVertexAttribArray(1);
      glVertexAttribPointer(1,1,GL_FLOAT,GL_FALSE,sizeof(KittiPoint),reinterpret_cast<void *>(offsetof(KittiPoint,intensity)));
      grid_.Create();fills_.Create();lines_.Create();roi_.Create();axes_.Create();
      point_mvp_=PointLocation("u_mvp");
      point_size_=PointLocation("u_point_size");
      color_mode_=PointLocation("u_color_mode");
      first_ground_=PointLocation("u_first_ground");
      min_height_=PointLocation("u_min_height");max_height_=PointLocation("u_max_height");
      panorama_=PointLocation("u_panorama");
      panorama_view_=PointLocation("u_panorama_view");
      panorama_four_views_=PointLocation("u_panorama_four_views");
      panorama_yaw_=PointLocation("u_panorama_yaw");
      panorama_split_=PointLocation("u_panorama_split");
      sensor_rotation_=PointLocation("u_sensor_rotation");
      sensor_translation_=PointLocation("u_sensor_translation");
      range_max_=PointLocation("u_range_max");
      label_colors_=PointLocation("u_label_colors[0]");
      unlabeled_color_=PointLocation("u_unlabeled_color");
      background_color_=PointLocation("u_background_color");
      plain_color_=PointLocation("u_plain_color");
      glEnable(GL_PROGRAM_POINT_SIZE);
      glEnable(GL_DEPTH_TEST);
    } catch (...) {Release();throw;}
  }
  ~OpenGlRenderer() override
  {
    // Workspace shutdown can happen after platform teardown on an error path.
    // The process/context already owns those remaining driver resources then.
    if (glfwGetCurrentContext()) Release();
    else cache_.Abandon();
  }

  void UploadPoints(const std::vector<KittiPoint> & points,
    const std::vector<std::int32_t> * labels) override
  {
    glBindVertexArray(point_vao_);
    glBindBuffer(GL_ARRAY_BUFFER,point_buffer_);
    glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(points.size()*sizeof(KittiPoint)),points.data(),GL_STATIC_DRAW);
    if (labels && labels->size()==points.size() && !labels->empty()) {
      glBindBuffer(GL_ARRAY_BUFFER,label_buffer_);
      glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(labels->size()*sizeof(std::int32_t)),labels->data(),GL_STATIC_DRAW);
      glEnableVertexAttribArray(2);
      glVertexAttribIPointer(2,1,GL_INT,sizeof(std::int32_t),nullptr);
    } else {
      glDisableVertexAttribArray(2);
      glVertexAttribI1i(2,-1);
    }
  }

  void BeginFrame(int width,int height,Color color) override
  {
    framebuffer_width_=width;framebuffer_height_=height;
    glViewport(0,0,width,height);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(color.r,color.g,color.b,color.a);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
  }

  bool DrawPoints(const PointDraw & draw) override
  {
    const auto & rect=draw.viewport;
    viewport_={rect.x,rect.y,rect.width,rect.height};
    glViewport(rect.x,rect.y,rect.width,rect.height);
    glEnable(GL_SCISSOR_TEST);
    glScissor(rect.x,rect.y,rect.width,rect.height);
    paint_=PanoramaRenderCache::Paint::Draw;
    if (!draw.panorama) cache_.Release();
    else if (cache_.CanReuse(viewport_,framebuffer_width_,framebuffer_height_,draw.count)) {
      paint_=cache_.Prepare({viewport_,point_vao_,draw.upload_revision,draw.first,draw.count,
        draw.color_mode,draw.light_theme,draw.four_views,draw.panorama_yaw_deg,draw.panorama_view,
        {draw.point_size,draw.color_mode==4 ? draw.range_max : 0,
          draw.color_mode==1 ? draw.min_height : 0,draw.color_mode==1 ? draw.max_height : 0},
        draw.sensor_rotation,draw.sensor_translation});
    } else cache_.Invalidate();
    if (paint_==PanoramaRenderCache::Paint::Reuse) {
      cache_.Present(viewport_);
      return false;
    }
    const auto c=draw.canvas_background;
    glClearColor(c.r,c.g,c.b,c.a);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glUseProgram(point_program_);
    glUniform1f(point_size_,draw.point_size);
    glUniform1i(panorama_,draw.panorama);
    if (draw.panorama) {
      glUniform4fv(panorama_view_,1,draw.panorama_view.data());
      glUniform1i(panorama_four_views_,draw.four_views);
      glUniform1f(panorama_yaw_,draw.panorama_yaw_deg);
      if (draw.four_views) glUniform2f(panorama_split_,rect.x+rect.width*.5f,rect.y+rect.height*.5f);
      glUniformMatrix3fv(sensor_rotation_,1,GL_TRUE,draw.sensor_rotation.data());
      glUniform3fv(sensor_translation_,1,draw.sensor_translation.data());
      glUniform1f(range_max_,draw.range_max);
    } else glUniformMatrix4fv(point_mvp_,1,GL_FALSE,draw.mvp.data());
    glUniform4fv(label_colors_,8,&draw.label_colors[0].r);
    glUniform4fv(unlabeled_color_,1,&draw.unlabeled_color.r);
    glUniform4fv(background_color_,1,&draw.background_point_color.r);
    glUniform4fv(plain_color_,1,&draw.plain_point_color.r);
    glUniform1i(color_mode_,draw.color_mode);
    glUniform1i(first_ground_,draw.first_ground ? static_cast<GLint>(*draw.first_ground) : -1);
    glUniform1f(min_height_,draw.min_height);glUniform1f(max_height_,draw.max_height);
    glBindVertexArray(point_vao_);
    if (draw.four_views) glDrawArraysInstanced(GL_POINTS,static_cast<GLint>(draw.first),static_cast<GLsizei>(draw.count),2);
    else glDrawArrays(GL_POINTS,static_cast<GLint>(draw.first),static_cast<GLsizei>(draw.count));
    return true;
  }

  void DrawGrid(LineGeometry & geometry,const Matrix4 & mvp,Color color,float thickness) override
  {
    if (geometry.vertices.empty()) return;
    if (geometry.dirty) {grid_.Upload(geometry.vertices,GL_STATIC_DRAW);geometry.dirty=false;}
    UseGeometryProgram(mvp);
    glUniform4fv(grid_color_,1,&color.r);
    glBindVertexArray(grid_.vao);
    glEnable(GL_DEPTH_TEST);glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    SetLineWidth(thickness);
    glDrawArrays(GL_LINES,0,static_cast<GLsizei>(geometry.vertices.size()));
    glLineWidth(1);glDisable(GL_BLEND);glDepthMask(GL_TRUE);
  }

  void DrawBoxes(BoxGeometry & geometry,const Matrix4 & mvp) override
  {
    if (geometry.batches.empty()) return;
    if (geometry.dirty) {
      std::vector<Vec3> fill,line;
      for (auto & batch:geometry.batches) {
        batch.fill_first=fill.size();batch.line_first=line.size();
        fill.insert(fill.end(),batch.fill_vertices.begin(),batch.fill_vertices.end());
        line.insert(line.end(),batch.line_vertices.begin(),batch.line_vertices.end());
      }
      fills_.Upload(fill);lines_.Upload(line);geometry.dirty=false;
    }
    UseGeometryProgram(mvp);glEnable(GL_DEPTH_TEST);glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    for (const auto & batch:geometry.batches) {
      if (!batch.fill_vertices.empty()) {
        glDepthMask(GL_FALSE);glBindVertexArray(fills_.vao);
        glUniform4fv(grid_color_,1,&batch.fill_color.r);
        glDrawArrays(GL_TRIANGLES,static_cast<GLint>(batch.fill_first),static_cast<GLsizei>(batch.fill_vertices.size()));
      }
      if (!batch.line_vertices.empty()) {
        glBindVertexArray(lines_.vao);glUniform4fv(grid_color_,1,&batch.line_color.r);
        SetLineWidth(2);glDrawArrays(GL_LINES,static_cast<GLint>(batch.line_first),static_cast<GLsizei>(batch.line_vertices.size()));
      }
    }
    glDepthMask(GL_TRUE);glLineWidth(1);glDisable(GL_BLEND);
  }

  void DrawLines(LineGeometry & geometry,const Matrix4 & mvp,const std::vector<ColoredRange> & ranges) override
  {
    if (geometry.vertices.empty()) return;
    if (geometry.dirty) {roi_.Upload(geometry.vertices);geometry.dirty=false;}
    UseGeometryProgram(mvp);glBindVertexArray(roi_.vao);
    glDepthMask(GL_FALSE);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    SetLineWidth(2);
    for (const auto & range:ranges) {
      glUniform4fv(grid_color_,1,&range.color.r);
      glDrawArrays(GL_LINES,static_cast<GLint>(range.first),static_cast<GLsizei>(range.count));
    }
    glLineWidth(1);glDepthMask(GL_TRUE);glDisable(GL_BLEND);glBindVertexArray(0);
  }

  void DrawAxes(float length,const Matrix4 & mvp) override
  {
    if (length!=axes_length_) {
      axes_.Upload({{0,0,0},{length,0,0},{0,0,0},{0,length,0},{0,0,0},{0,0,length}},GL_STATIC_DRAW);
      axes_length_=length;
    }
    UseGeometryProgram(mvp);glBindVertexArray(axes_.vao);
    glEnable(GL_DEPTH_TEST);glDepthMask(GL_TRUE);glDisable(GL_BLEND);SetLineWidth(3);
    const std::array<Color,3> colors{{{.94f,.29f,.26f,1},{.21f,.82f,.46f,1},{.3f,.62f,.98f,1}}};
    for (std::size_t i=0;i<colors.size();++i) {
      glUniform4fv(grid_color_,1,&colors[i].r);
      glDrawArrays(GL_LINES,static_cast<GLint>(i*2),2);
    }
    glLineWidth(1);glBindVertexArray(0);
  }

  void EndScene() override
  {
    glDisable(GL_SCISSOR_TEST);
    if (paint_==PanoramaRenderCache::Paint::Capture) cache_.Capture(viewport_);
  }

private:
  void SetLineWidth(float requested) const
  {
    glLineWidth(std::clamp(requested,line_width_range_[0],line_width_range_[1]));
  }
  GLint PointLocation(const char * name) const {return glGetUniformLocation(point_program_,name);}
  void UseGeometryProgram(const Matrix4 & mvp)
  {
    glUseProgram(grid_program_);glUniformMatrix4fv(grid_mvp_,1,GL_FALSE,mvp.data());
  }
  void Release()
  {
    cache_.Release();
    grid_.Release();fills_.Release();lines_.Release();roi_.Release();axes_.Release();
    if (point_buffer_) glDeleteBuffers(1,&point_buffer_);
    if (label_buffer_) glDeleteBuffers(1,&label_buffer_);
    if (point_vao_) glDeleteVertexArrays(1,&point_vao_);
    if (point_program_) glDeleteProgram(point_program_);
    if (grid_program_) glDeleteProgram(grid_program_);
    point_buffer_=label_buffer_=point_vao_=point_program_=grid_program_=0;
  }
  GLuint point_vao_{},point_buffer_{},label_buffer_{},point_program_{},grid_program_{};
  GLint grid_mvp_{},grid_color_{},point_mvp_{},point_size_{},color_mode_{},first_ground_{},
    min_height_{},max_height_{},panorama_{},panorama_view_{},panorama_four_views_{},
    panorama_yaw_{},panorama_split_{},sensor_rotation_{},sensor_translation_{},range_max_{},
    label_colors_{},unlabeled_color_{},background_color_{},plain_color_{};
  VertexBuffer grid_,fills_,lines_,roi_,axes_;
  float axes_length_{-1};
  std::array<float,2> line_width_range_{1,1};
  int framebuffer_width_{},framebuffer_height_{};
  PanoramaCanvas viewport_{};
  PanoramaRenderCache cache_;
  PanoramaRenderCache::Paint paint_{PanoramaRenderCache::Paint::Draw};
};

class OpenGlTexture final : public Texture2D
{
public:
  ~OpenGlTexture() override {if (texture_ && glfwGetCurrentContext()) glDeleteTextures(1,&texture_);}
  std::uintptr_t UiHandle() const override {return texture_;}
  void UploadGrayscale(int width,int height,const std::uint8_t * pixels,std::size_t byte_count) override
  {
    if (width<=0 || height<=0 || !pixels ||
        static_cast<std::size_t>(width)*static_cast<std::size_t>(height)!=byte_count)
      throw std::invalid_argument("Grayscale texture dimensions do not match its pixels");
    if (!texture_) glGenTextures(1,&texture_);
    GLint previous_texture,previous_alignment;
    glGetIntegerv(GL_TEXTURE_BINDING_2D,&previous_texture);
    glGetIntegerv(GL_UNPACK_ALIGNMENT,&previous_alignment);
    glBindTexture(GL_TEXTURE_2D,texture_);glPixelStorei(GL_UNPACK_ALIGNMENT,1);
    glTexImage2D(GL_TEXTURE_2D,0,GL_R8,width,height,0,GL_RED,GL_UNSIGNED_BYTE,pixels);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    const GLint grayscale[]={GL_RED,GL_RED,GL_RED,GL_ONE};
    glTexParameteriv(GL_TEXTURE_2D,GL_TEXTURE_SWIZZLE_RGBA,grayscale);
    glPixelStorei(GL_UNPACK_ALIGNMENT,previous_alignment);
    glBindTexture(GL_TEXTURE_2D,static_cast<GLuint>(previous_texture));
  }
private:
  GLuint texture_{};
};
} // namespace

std::unique_ptr<SceneRenderer> CreateOpenGlRenderer() {return std::make_unique<OpenGlRenderer>();}
std::unique_ptr<Texture2D> CreateOpenGlTexture() {return std::make_unique<OpenGlTexture>();}
} // namespace lidar_viewer::rendering
