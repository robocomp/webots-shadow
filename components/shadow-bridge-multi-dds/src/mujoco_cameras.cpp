#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <EGL/egl.h>
#include "mujoco_cameras.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace shadow_dds {
namespace {
using Vec=Eigen::Vector3f;
using Mat=Eigen::Matrix3f;
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Calibration {
    int w,h;
    float fx,fy,sign,offset;
    Vec translation;
    Mat rotation;

    Calibration(const QJsonObject& symbols, QString name) {
        QJsonObject node, body;
        QString id;
        for (auto it=symbols.begin();it!=symbols.end();++it) {
            auto obj=it.value().toObject();
            if (obj["name"].toString()==name) { node=obj; id=it.key(); }
            if (obj["name"].toString()=="body") body=obj;
        }
        check(!id.isEmpty(),"missing camera in Shadow graph");
        auto attr=node["attribute"].toObject();
        auto value=[&](QString k){return attr[k].toObject()["value"].toDouble();};
        w=value("cam_rgb_width"); h=value("cam_rgb_height");
        check(w>0 && h>0 && w<=4096 && h<=4096,"invalid camera size");
        fx=value("cam_rgb_focalx"); fy=value("cam_rgb_focaly");
        sign=value("cam_equirect_azimuth_sign"); offset=value("cam_equirect_azimuth_offset");
        if (name=="zed") {
            check(fx>0 && fx==fy && w==value("cam_depth_width") && h==value("cam_depth_height")
                && fx==value("cam_depth_focalx") && fy==value("cam_depth_focaly")
                && value("cam_depthFactor")==1 && size_t(w)*h<=921600,
                "expected registered square-pixel ZED with metric depth within DDS capacity");
        } else {
            check(attr["cam_projection"].toObject()["value"].toString()=="equirectangular"
                && std::abs(sign)==1 && w==2*h && size_t(w)*h<=1843200,"unsupported Ricoh calibration");
        }
        for (auto link:body["links"].toArray()) {
            auto edge=link.toObject();
            if (edge["label"].toString()!="RT" || edge["dst"].toVariant().toString()!=id) continue;
            auto rt=edge["linkAttribute"].toObject();
            auto triple=[&](QString k){
                auto a=rt[k].toObject()["value"].toArray();
                check(a.size()==3,"invalid camera mount");
                return Vec(a[0].toDouble(),a[1].toDouble(),a[2].toDouble());
            };
            translation=triple("rt_translation");
            auto e=triple("rt_rotation_euler_xyz");
            rotation=(Eigen::AngleAxisf(e.x(),Vec::UnitX())*Eigen::AngleAxisf(e.y(),Vec::UnitY())*
                      Eigen::AngleAxisf(e.z(),Vec::UnitZ())).toRotationMatrix();
            return;
        }
        throw std::runtime_error("missing body-to-camera RT");
    }
};

struct Graphics {
    EGLDisplay display=EGL_NO_DISPLAY;
    EGLContext context=EGL_NO_CONTEXT;
    mjvScene scene{};
    mjrContext render{};
    GLuint cube=0,program=0;
    void init(mjModel* m,int side) {
        display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
        check(eglInitialize(display,nullptr,nullptr) && eglBindAPI(EGL_OPENGL_API),"EGL initialization failed");
        EGLint attrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
                        EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_NONE};
        EGLConfig config;
        EGLint count=0;
        check(eglChooseConfig(display,attrs,&config,1,&count) && count,"no EGL OpenGL config");
        context=eglCreateContext(display,config,EGL_NO_CONTEXT,nullptr);
        // A pbuffer exposes a window framebuffer without MuJoCo's back buffer.
        check(context && eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,context),"surfaceless EGL context failed");
        std::fprintf(stderr,"[camera] GPU %s\n",glGetString(GL_RENDERER));
        mjv_defaultScene(&scene);
        mjv_makeScene(m,&scene,2*m->ngeom+100);
        mjr_defaultContext(&render);
        mjr_makeContext(m,&render,mjFONTSCALE_100);
        mjr_setBuffer(mjFB_OFFSCREEN,&render);
        check(render.currentBuffer==mjFB_OFFSCREEN,"missing offscreen target");
        glGenTextures(1,&cube);
        glBindTexture(GL_TEXTURE_CUBE_MAP,cube);
        for (int i=0;i<6;++i)
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X+i,0,GL_RGB8,side,side,0,GL_RGB,GL_UNSIGNED_BYTE,nullptr);
        glTexParameteri(GL_TEXTURE_CUBE_MAP,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_CUBE_MAP,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
        program=glCreateProgram();
        auto shader=[&](GLenum type,const char* src) {
            GLuint s=glCreateShader(type);
            glShaderSource(s,1,&src,nullptr);
            glCompileShader(s);
            GLint ok=0;
            glGetShaderiv(s,GL_COMPILE_STATUS,&ok);
            check(ok,"camera shader compile failed");
            glAttachShader(program,s);
            glDeleteShader(s);
        };
        shader(GL_VERTEX_SHADER,R"(#version 330 compatibility
void main(){gl_Position=gl_Vertex;})");
        shader(GL_FRAGMENT_SHADER,R"(#version 330 compatibility
uniform samplerCube panorama;
uniform vec4 params;
void main(){
    // Bottom GL row is the first DDS row. +Y forward, +X right, +Z up.
    vec2 uv=gl_FragCoord.xy/params.xy;
    float a=((uv.x-0.5)*6.28318530718-params.w)/params.z;
    float b=(0.5-uv.y)*3.14159265359;
    gl_FragColor=texture(panorama,vec3(sin(a)*cos(b),sin(b),-cos(a)*cos(b)));
})");
        glLinkProgram(program);
        GLint linked=0;
        glGetProgramiv(program,GL_LINK_STATUS,&linked);
        check(linked,"camera shader link failed");
    }
    ~Graphics() {
        if (context && eglGetCurrentContext()==context) {
            glDeleteProgram(program);
            glDeleteTextures(1,&cube);
            mjr_freeContext(&render);
            mjv_freeScene(&scene);
            eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        }
        if (context) eglDestroyContext(display,context);
        if (display) eglTerminate(display);
    }
};

constexpr float nearZ=0.05f, farZ=100.f;
void view(Graphics& g,const Vec& p,const Vec& dir,const Vec& up,int w,int h,float span) {
    for (auto& c:g.scene.camera) {
        Eigen::Map<Vec>(c.pos)=p;
        Eigen::Map<Vec>(c.forward)=dir;
        Eigen::Map<Vec>(c.up)=up;
        c.frustum_center=0;
        c.frustum_top=nearZ*span;
        c.frustum_bottom=-c.frustum_top;
        c.frustum_near=nearZ;
        c.frustum_far=farZ;
    }
    mjr_render({0,0,w,h},&g.scene,&g.render);
}

void render_pair(Graphics& g,const Vec& base,const Mat& body,const Calibration& z,
                 const Calibration& r,int side,ImageFrame& rgbd, ImageFrame& pano) {
    Mat axes=body*z.rotation;
    view(g,base+body*z.translation,axes.col(1),axes.col(2),z.w,z.h,z.h/(2*z.fy));
    glPixelStorei(GL_PACK_ALIGNMENT,1);
    mjr_readPixels(rgbd.rgb.data(),rgbd.depth.data(),{0,0,z.w,z.h},&g.render);
    for (int row=0; row<z.h/2; ++row) {
        int a=row*z.w, b=(z.h-row-1)*z.w;
        std::swap_ranges(rgbd.rgb.begin()+3*a,rgbd.rgb.begin()+3*(a+z.w),rgbd.rgb.begin()+3*b);
        std::swap_ranges(rgbd.depth.begin()+a,rgbd.depth.begin()+a+z.w,rgbd.depth.begin()+b);
    }
    for (auto& d:rgbd.depth)
        d=d>=1 ? INFINITY : nearZ*farZ/(farZ-d*(farZ-nearZ));

    axes=body*r.rotation;
    const Vec x=axes.col(0), y=axes.col(1), up=axes.col(2);
    // GL cube axes are robot X, Z, -Y. Orient each face per OpenGL's cube lookup.
    const Vec forward[]={x,-x,up,-up,-y,y};
    const Vec vertical[]={-up,-up,-y,y,-up,-up};
    for (int i=0;i<6;++i) {
        view(g,base+body*r.translation,forward[i],vertical[i],side,side,1);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_CUBE_MAP,g.cube);
        glCopyTexSubImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X+i,0,0,0,0,0,side,side);
    }
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    glViewport(0,0,r.w,r.h);
    glUseProgram(g.program);
    glUniform4f(glGetUniformLocation(g.program,"params"),r.w,r.h,r.sign,r.offset);
    glBegin(GL_TRIANGLES);
    glVertex2f(-1,-1); glVertex2f(3,-1); glVertex2f(-1,3);
    glEnd();
    glUseProgram(0);
    glPixelStorei(GL_PACK_ALIGNMENT,1);
    glReadPixels(0,0,r.w,r.h,GL_RGB,GL_UNSIGNED_BYTE,pano.rgb.data());
    glPopAttrib();
    check(glGetError()==GL_NO_ERROR,"OpenGL rendering error");
}
} // namespace

MujocoCameras::MujocoCameras(mjModel* model,int robot,std::string path,SimulatorBackend::CameraSink sink)
{
    QFile file(QString::fromStdString(path));
    check(file.open(QIODevice::ReadOnly),"cannot read camera graph");
    auto symbols=QJsonDocument::fromJson(file.readAll()).object()["DSRModel"].toObject()["symbols"].toObject();
    Calibration z(symbols,"zed"),r(symbols,"ricoh");
    const int side=r.w/4;
    model->vis.global.offwidth=std::max(z.w,r.w);
    model->vis.global.offheight=std::max(z.h,r.h);
    model->vis.quality.offsamples=0;
    positions_.resize(model->nq);
    worker_=std::thread([this,model,robot,z,r,side,sink=std::move(sink)] {
        try {
            Graphics graphics;
            graphics.init(model,side);
            const int floorPlane=mj_name2id(model,mjOBJ_GEOM,"floor");
            const int floorMesh=mj_name2id(model,mjOBJ_GEOM,"floor_visual");
            std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model),mj_deleteData);
            check(bool(data),"camera snapshot allocation failed");
            mjvCamera camera;
            mjv_defaultFreeCamera(model,&camera);
            mjvOption opt;
            mjv_defaultOption(&opt);
            std::fill_n(opt.geomgroup,mjNGROUP,1);
            std::fill_n(opt.sitegroup,mjNGROUP,0);
            ImageFrame rgbd,pano;
            rgbd.width=z.w; rgbd.height=z.h; rgbd.channels=3;
            rgbd.focal_x=z.fx; rgbd.focal_y=z.fy;
            rgbd.rgb.resize(z.w*z.h*3);
            rgbd.depth.resize(z.w*z.h);
            pano.width=r.w; pano.height=r.h; pano.channels=3;
            pano.rgb.resize(r.w*r.h*3);
            std::fprintf(stderr,"[camera] ZED %dx%d f=%.1f Ricoh %dx%d\n",z.w,z.h,z.fx,r.w,r.h);
            for (;;) {
                std::int64_t stamp;
                {
                    std::unique_lock lock(mutex_);
                    cv_.wait(lock,[this]{return stopping_ || pending_;});
                    if (stopping_) break;
                    stamp=pending_;
                    pending_=0;
                    std::copy(positions_.begin(),positions_.end(),data->qpos);
                }
                mj_fwdPosition(model,data.get());
                mjv_updateScene(model,data.get(),&opt,nullptr,&camera,mjCAT_ALL,&graphics.scene);
                auto& sc=graphics.scene;
                sc.flags[mjRND_SHADOW]=0;
                sc.flags[mjRND_REFLECTION]=0;
                // Fixed-function OpenGL permits eight simultaneous lights. Pick
                // the same local set for all six faces to avoid panorama seams.
                if (sc.nlight>8) {
                    const double* p=data->xpos+3*robot;
                    auto score=[&](const mjvLight& l) {
                        if (l.headlight || l.directional) return 1e6;
                        double dx=p[0]-l.pos[0], dy=p[1]-l.pos[1], dz=p[2]+1-l.pos[2];
                        return l.diffuse[0]/(.01+dx*dx+dy*dy+dz*dz);
                    };
                    std::partial_sort(sc.lights,sc.lights+8,sc.lights+sc.nlight,
                                      [&](const auto& a,const auto& b){return score(a)>score(b);});
                    sc.nlight=8;
                }
                // Keep the cube faces under consistent world lighting. The
                // viewer headlight otherwise follows each face independently.
                for (int i=0;i<sc.nlight;++i) {
                    auto& light=sc.lights[i];
                    for (int c=0;c<3;++c) {
                        if (light.headlight) {
                            light.ambient[c]=0.48f;
                            light.diffuse[c]=light.specular[c]=0;
                        } else if (light.directional) {
                            light.diffuse[c]*=0.3f;
                            light.specular[c]*=0.15f;
                        }
                    }
                }
                // Hide the host robot (both optical centers are inside its mesh)
                // and nearly transparent collision proxies, keeping the visual wall meshes.
                int count=0;
                for (int i=0;i<sc.ngeom;++i) {
                    auto& geom=sc.geoms[i];
                    if (geom.objtype==mjOBJ_GEOM && geom.objid>=0) {
                        // Avoid coplanar depth fighting in the ThreeRooms export.
                        if (floorMesh>=0 && geom.objid==floorPlane && geom.type==mjGEOM_PLANE) continue;
                        int b=model->geom_bodyid[geom.objid];
                        while (b>0 && b!=robot) b=model->body_parentid[b];
                        if (b==robot || geom.rgba[3]<0.02f) continue;
                    }
                    if (count!=i) sc.geoms[count]=geom;
                    ++count;
                }
                sc.ngeom=count;
                Vec base=Eigen::Map<const Eigen::Vector3d>(data->xpos+3*robot).cast<float>();
                Mat body=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data->xmat+9*robot).cast<float>();
                render_pair(graphics,base,body,z,r,side,rgbd,pano);
                sink(rgbd,pano,stamp);
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr,"[camera] rendering stopped: %s\n",e.what());
        }
    });
}

void MujocoCameras::submit(const mjData* data,std::int64_t stamp) {
    {
        std::lock_guard lock(mutex_);
        std::copy_n(data->qpos,positions_.size(),positions_.begin());
        pending_=stamp; // latest pose wins if the GPU falls behind
    }
    cv_.notify_one();
}
MujocoCameras::~MujocoCameras() {
    {
        std::lock_guard lock(mutex_);
        stopping_=true;
    }
    cv_.notify_one();
    if (worker_.joinable()) worker_.join();
}
} // namespace shadow_dds
