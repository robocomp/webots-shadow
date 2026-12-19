#pragma once
#include <embree4/rtcore.h>
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
#include <mujoco/mujoco.h>
#endif
#include <array>
#include <vector>
#include <cmath>
#include <stdexcept>
#include <algorithm>

namespace shadow_dds {
// Immutable after commit. Positions in metres, row-major world rotations.
class StaticLidar {
    RTCDevice device = nullptr;
    RTCScene scene = nullptr;
    using Vertex = std::array<float,3>;
    using Triangle = std::array<unsigned,3>;
    std::vector<Vertex> vertices;
    std::vector<Triangle> triangles;
public:
    StaticLidar() = default;
    StaticLidar(const StaticLidar&) = delete;
    StaticLidar& operator=(const StaticLidar&) = delete;
    ~StaticLidar() {
        if (scene) rtcReleaseScene(scene);
        if (device) rtcReleaseDevice(device);
    }
    void box(const double* p, const double* r, const double* size) {
        unsigned base = vertices.size();
        for (int corner=0; corner<8; ++corner) {
            Vertex v{};
            for (int i=0; i<3; ++i) {
                double x=p[i];
                for (int j=0; j<3; ++j)
                    x += r[3*i+j]*size[j]*((corner & (1<<j)) ? 1 : -1);
                v[i]=static_cast<float>(x);
            }
            vertices.push_back(v);
        }
        for (unsigned axis=0; axis<3; ++axis) {
            unsigned u=1u<<((axis+1)%3), v=1u<<((axis+2)%3);
            for (unsigned side=0; side<2; ++side) {
                unsigned a=base+(side<<axis);
                triangles.push_back({a,a+u,a+u+v});
                triangles.push_back({a,a+v,a+u+v});
            }
        }
    }
    void triangle(const std::array<Vertex,3>& v) {
        unsigned i=vertices.size();
        vertices.insert(vertices.end(),v.begin(),v.end());
        triangles.push_back({i,i+1,i+2});
    }
    void commit() {
        device=rtcNewDevice(nullptr);
        if (!device) throw std::runtime_error("LiDAR Embree device failed");
        scene=rtcNewScene(device);
        if (!scene) throw std::runtime_error("LiDAR Embree scene failed");
        if (!vertices.empty()) {
            auto g=rtcNewGeometry(device,RTC_GEOMETRY_TYPE_TRIANGLE);
            if (!g) throw std::runtime_error("LiDAR Embree geometry failed");
            auto* v=static_cast<Vertex*>(rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_VERTEX,0,
                       RTC_FORMAT_FLOAT3,sizeof(Vertex),vertices.size()));
            auto* t=static_cast<Triangle*>(rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_INDEX,0,
                       RTC_FORMAT_UINT3,sizeof(Triangle),triangles.size()));
            if (!v || !t) {
                rtcReleaseGeometry(g);
                throw std::runtime_error("LiDAR Embree allocation failed");
            }
            std::copy(vertices.begin(),vertices.end(),v);
            std::copy(triangles.begin(),triangles.end(),t);
            rtcCommitGeometry(g);
            rtcAttachGeometry(scene,g);
            rtcReleaseGeometry(g);
        }
        rtcCommitScene(scene);
        if (rtcGetDeviceError(device)!=RTC_ERROR_NONE)
            throw std::runtime_error("LiDAR Embree scene build failed");
    }
    // ThreeRooms has one infinite ground plane at z=0.
    float range(const Vertex& p, const Vertex& d, float limit, bool floor=true) const {
        RTCRayHit hit{};
        auto& ray=hit.ray;
        ray.org_x=p[0]; ray.org_y=p[1]; ray.org_z=p[2];
        ray.dir_x=d[0]; ray.dir_y=d[1]; ray.dir_z=d[2];
        ray.mask=~0u;
        float ground=floor && d[2]<0 && p[2]>=0 ? -p[2]/d[2] : INFINITY;
        ray.tfar=std::min(limit,ground);
        hit.hit.geomID=RTC_INVALID_GEOMETRY_ID;
        rtcIntersect1(scene,&hit,nullptr);
        return hit.hit.geomID!=RTC_INVALID_GEOMETRY_ID || ground<=limit ? ray.tfar : INFINITY;
    }
};
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
// Copy at acquisition time. The DDS worker must never access live mjData.
struct ScanPrimitive {
    double pos[3], rotation[9], size[3];
    double radius_squared;
    int type;
};
inline std::vector<ScanPrimitive> snapshot_primitives(const mjModel* m, const mjData* d,
                                                     const std::vector<int>& ids) {
    std::vector<ScanPrimitive> result;
    result.reserve(ids.size());
    for (int id: ids) {
        auto& obj=result.emplace_back();
        obj.type=m->geom_type[id];
        std::copy_n(d->geom_xpos+3*id,3,obj.pos);
        std::copy_n(d->geom_xmat+9*id,9,obj.rotation);
        std::copy_n(m->geom_size+3*id,3,obj.size);
        obj.radius_squared=m->geom_rbound[id]*m->geom_rbound[id]+1e-5;
    }
    return result;
}
inline float scan_range(const StaticLidar& scene, const std::vector<ScanPrimitive>& objects,
                        const std::array<float,3>& p,const std::array<float,3>& d,float limit) {
    float best=scene.range(p,d,limit);
    const double origin[]={p[0],p[1],p[2]}, dir[]={d[0],d[1],d[2]};
    for (const auto& obj:objects) {
        // Beam directions are unit length. Reject misses of the bounding
        // sphere before invoking the exact primitive intersection.
        const double x=obj.pos[0]-p[0], y=obj.pos[1]-p[1], z=obj.pos[2]-p[2];
        const double t0=std::max(0.,x*d[0]+y*d[1]+z*d[2]);
        const double dx=x-t0*d[0], dy=y-t0*d[1], dz=z-t0*d[2];
        if (dx*dx+dy*dy+dz*dz>obj.radius_squared) continue;
        double t=mju_rayGeom(obj.pos,obj.rotation,obj.size,origin,dir,obj.type);
        if (t>=0 && t<=limit && t<best) best=t;
    }
    return best;
}
#endif
}
