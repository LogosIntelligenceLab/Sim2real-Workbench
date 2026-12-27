#include "simulator/render.hpp"
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <algorithm>
#include <stdexcept>

namespace simulator {
Renderer::Renderer(const mjModel* model):model_(model) {
  auto platform=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
  EGLDisplay display=EGL_NO_DISPLAY;
#ifdef EGL_PLATFORM_SURFACELESS_MESA
  if(platform)display=platform(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr);
#endif
  if(display==EGL_NO_DISPLAY)display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if(display==EGL_NO_DISPLAY||!eglInitialize(display,nullptr,nullptr))throw std::runtime_error("EGL display unavailable");
  display_=display;
  if(!eglBindAPI(EGL_OPENGL_API))throw std::runtime_error("EGL OpenGL API unavailable");
  EGLConfig config;EGLint count=0;
  const EGLint attributes[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
    EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_NONE};
  if(!eglChooseConfig(display,attributes,&config,1,&count)||count<1)throw std::runtime_error("EGL config unavailable");
  const EGLint size[]={EGL_WIDTH,1,EGL_HEIGHT,1,EGL_NONE};
  EGLSurface surface=eglCreatePbufferSurface(display,config,size);
  if(surface==EGL_NO_SURFACE)throw std::runtime_error("EGL surface unavailable");
  surface_=surface;
  EGLContext context=eglCreateContext(display,config,EGL_NO_CONTEXT,nullptr);
  if(context==EGL_NO_CONTEXT)throw std::runtime_error("EGL context unavailable");
  context_=context;
  if(!eglMakeCurrent(display,surface,surface,context))throw std::runtime_error("EGL make current failed");
  mjv_defaultScene(&scene_);mjr_defaultContext(&renderer_);
  mjv_makeScene(model_,&scene_,1000);mjr_makeContext(model_,&renderer_,mjFONTSCALE_100);
  mjr_setBuffer(mjFB_OFFSCREEN,&renderer_);
  if(renderer_.currentBuffer!=mjFB_OFFSCREEN)throw std::runtime_error("MuJoCo offscreen buffer unavailable");
}
Renderer::~Renderer() {
  if(context_) {
    mjr_freeContext(&renderer_);mjv_freeScene(&scene_);
    auto display=static_cast<EGLDisplay>(display_);
    eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
    eglDestroyContext(display,static_cast<EGLContext>(context_));
    eglDestroySurface(display,static_cast<EGLSurface>(surface_));
    eglTerminate(display);
  }
}
std::vector<uint8_t> Renderer::rgb(mjData* data,const std::string& camera_name) {
  const int camera_id=mj_name2id(model_,mjOBJ_CAMERA,camera_name.c_str());
  if(camera_id<0)throw std::runtime_error("missing MuJoCo camera: "+camera_name);
  mjvCamera camera{};mjv_defaultCamera(&camera);camera.type=mjCAMERA_FIXED;camera.fixedcamid=camera_id;
  return render(data,camera);
}
std::vector<uint8_t> Renderer::rgb_free(mjData* data,const std::array<double,6>& pose) {
  mjvCamera camera{};mjv_defaultCamera(&camera);camera.type=mjCAMERA_FREE;
  camera.azimuth=pose[0];camera.elevation=pose[1];camera.distance=pose[2];
  for(int i=0;i<3;++i)camera.lookat[i]=pose[i+3];
  return render(data,camera);
}
std::vector<uint8_t> Renderer::render(mjData* data,mjvCamera camera) {
  mjvOption option{};mjv_defaultOption(&option);
  mjv_updateScene(model_,data,&option,nullptr,&camera,mjCAT_ALL,&scene_);
  const mjrRect rectangle{0,0,width_,height_};
  mjr_render(rectangle,&scene_,&renderer_);
  std::vector<uint8_t> pixels(static_cast<size_t>(width_)*height_*3);
  mjr_readPixels(pixels.data(),nullptr,rectangle,&renderer_);
  const size_t row=static_cast<size_t>(width_)*3;
  for(int y=0;y<height_/2;++y)for(size_t x=0;x<row;++x)
    std::swap(pixels[static_cast<size_t>(y)*row+x],pixels[static_cast<size_t>(height_-1-y)*row+x]);
  return pixels;
}
}  // namespace simulator
