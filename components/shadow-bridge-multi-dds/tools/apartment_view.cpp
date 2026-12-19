// Render a plan view from the actual MJCF without opening another DDS publisher.
#include <EGL/egl.h>
#include <mujoco/mujoco.h>
#include <cstdio>
#include <vector>

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    char err[1024]{};
    auto m = mj_loadXML(argv[1], nullptr, err, sizeof(err));
    if (!m) { std::fprintf(stderr,"%s\n",err); return 1; }
    auto d = mj_makeData(m);
    mj_forward(m,d);
    auto display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (!eglInitialize(display,nullptr,nullptr) || !eglBindAPI(EGL_OPENGL_API)) return 1;
    EGLConfig cfg;
    EGLint n;
    EGLint attrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,EGL_NONE};
    if (!eglChooseConfig(display,attrs,&cfg,1,&n) || !n) return 1;
    auto ctx=eglCreateContext(display,cfg,EGL_NO_CONTEXT,nullptr);
    if (!ctx || !eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,ctx)) return 1;
    constexpr int w=1000,h=1250;
    m->vis.global.offwidth=w;
    m->vis.global.offheight=h;
    m->vis.global.fovy=11;
    m->vis.map.zfar=50;
    mjrContext render;
    mjr_defaultContext(&render);
    mjr_makeContext(m,&render,mjFONTSCALE_100);
    mjr_setBuffer(mjFB_OFFSCREEN,&render);
    mjvScene scene;
    mjv_defaultScene(&scene);
    mjv_makeScene(m,&scene,2*m->ngeom+100);
    mjvOption opt;
    mjv_defaultOption(&opt);
    opt.geomgroup[5]=1;
    opt.geomgroup[4]=0;
    mjvCamera cam;
    mjv_defaultFreeCamera(m,&cam);
    cam.distance=76;
    cam.azimuth=90;
    cam.elevation=-90;
    cam.lookat[0]=-3.4; cam.lookat[1]=6.8; cam.lookat[2]=0;
    mjv_updateScene(m,d,&opt,nullptr,&cam,mjCAT_ALL,&scene);
    mjrRect rect{0,0,w,h};
    mjr_render(rect,&scene,&render);
    std::vector<unsigned char> pixels(3*w*h);
    mjr_readPixels(pixels.data(),nullptr,rect,&render);
    auto file=std::fopen("apartment.ppm","wb");
    if (!file) return 1;
    std::fprintf(file,"P6\n%d %d\n255\n",w,h);
    for(int y=h-1;y>=0;--y) std::fwrite(pixels.data()+3*w*y,3,w,file);
    std::fclose(file);
    mjr_freeContext(&render);
    mjv_freeScene(&scene);
    mj_deleteData(d);
    mj_deleteModel(m);
    eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
    eglDestroyContext(display,ctx);
    eglTerminate(display);
}
