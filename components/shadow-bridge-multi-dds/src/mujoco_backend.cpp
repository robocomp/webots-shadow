#include "mujoco_backend.h"
#include "static_lidar.h"
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
#include "mujoco_cameras.h"
#endif

#include <stdexcept>
#include <cstdio>
#include <ConfigLoader/ConfigLoader.h>

namespace shadow_dds
{

MujocoBackend::MujocoBackend() = default;

MujocoBackend::~MujocoBackend()
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    cameras_.reset();
    if (data_) mj_deleteData(data_);
    if (model_) mj_deleteModel(model_);
#endif
}

bool MujocoBackend::initialize(const ConfigLoader& config)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    std::fprintf(stderr, "[MuJoCo] init: loading model\n");
    model_path_ = config.get<std::string>("MuJoCo.Model");
    char error[1024]{};
    model_ = mj_loadXML(model_path_.c_str(), nullptr, error, sizeof(error));
    if (!model_)
        throw std::runtime_error(std::string("MuJoCo model load failed: ") + error);
    std::fprintf(stderr, "[MuJoCo] init: model loaded\n");
    // Reserve group 5 for visual meshes and the robot subtree. Scan collision primitives.
    data_ = mj_makeData(model_);
    if (!data_) throw std::runtime_error("MuJoCo data allocation failed");
    std::fprintf(stderr, "[MuJoCo] init: data allocated\n");
    // Populate site_xpos/site_xmat before the first compute cycle. LiDAR ray directions are
    // transformed through these arrays, and MuJoCo leaves them uninitialized until mj_forward.
    mj_forward(model_, data_);
    std::fprintf(stderr, "[MuJoCo] init: forward complete\n");

    const auto actuator = [this](const std::string& key) {
        return mj_name2id(model_, mjOBJ_ACTUATOR, key.c_str());
    };
    const auto body = [this](const std::string& key) {
        return mj_name2id(model_, mjOBJ_BODY, key.c_str());
    };
    const auto joint = [this](const std::string& key) {
        return mj_name2id(model_, mjOBJ_JOINT, key.c_str());
    };
    const auto sensor = [this](const std::string& key) {
        return mj_name2id(model_, mjOBJ_SENSOR, key.c_str());
    };
    left_actuator_ = actuator(config.get<std::string>("MuJoCo.LeftWheelActuator"));
    right_actuator_ = actuator(config.get<std::string>("MuJoCo.RightWheelActuator"));
    robot_body_ = body(config.get<std::string>("MuJoCo.RobotBody"));
    // Static visual geometry (world-body meshes and visual-only boxes: the furniture, the dock plate) is
    // hidden from mj_ray, but the Webots LiDAR renders visual geometry, so the static Embree scene gets it.
    std::vector<int> static_visual;
    for (int i = 0; i < model_->ngeom; ++i) {
        int b = model_->geom_bodyid[i];
        while (b > 0 && b != robot_body_) b = model_->body_parentid[b];
        const bool visual = model_->geom_type[i] == mjGEOM_MESH or
            (model_->geom_group[i]==2 && !model_->geom_contype[i] && !model_->geom_conaffinity[i]);
        if (b == robot_body_ || visual) {
            model_->geom_group[i] = 5;
            if (b != robot_body_ and model_->geom_bodyid[i] == 0)
                static_visual.push_back(i);
        }
    }
    bool accelerate = false;
    try { accelerate = config.get<bool>("MuJoCo.StaticLidar"); } catch (...) {}
    if (accelerate) {
        auto scene = std::make_shared<StaticLidar>();
        int floors = 0;
        for (int i=0; i<model_->ngeom; ++i) {
            if (model_->geom_group[i]==5) continue;
            const auto* p=data_->geom_xpos+3*i;
            const auto* r=data_->geom_xmat+9*i;
            if (model_->geom_type[i]==mjGEOM_CYLINDER || model_->geom_type[i]==mjGEOM_CAPSULE ||
                (model_->geom_bodyid[i]!=0 && model_->geom_type[i]==mjGEOM_BOX)) {
                scan_primitives_.push_back(i);
                continue;
            }
            if (model_->geom_bodyid[i]!=0) { accelerate=false; break; }
            if (model_->geom_type[i]==mjGEOM_BOX)
                scene->box(p,r,model_->geom_size+3*i);
            else if (model_->geom_type[i]==mjGEOM_PLANE && p[2]==0 && r[8]==1)
                ++floors;
            else { accelerate=false; break; }
        }
        if (accelerate && floors==1) {
            int meshes = 0, boxes = 0, faces = 0;
            for (const int i : static_visual) {
                const auto* p=data_->geom_xpos+3*i;
                const auto* r=data_->geom_xmat+9*i;
                if (model_->geom_type[i]==mjGEOM_BOX) {
                    scene->box(p,r,model_->geom_size+3*i);
                    ++boxes;
                } else if (model_->geom_type[i]==mjGEOM_MESH and model_->geom_dataid[i] >= 0) {
                    const int m = model_->geom_dataid[i];
                    const float* vert = model_->mesh_vert + 3*model_->mesh_vertadr[m];
                    const int* face = model_->mesh_face + 3*model_->mesh_faceadr[m];
                    for (int f=0; f<model_->mesh_facenum[m]; ++f) {
                        std::array<std::array<float,3>,3> tri{};
                        for (int k=0; k<3; ++k) {
                            const float* v = vert + 3*face[3*f+k];
                            for (int a=0; a<3; ++a)
                                tri[k][a] = static_cast<float>(p[a] + r[3*a]*v[0] + r[3*a+1]*v[1] + r[3*a+2]*v[2]);
                        }
                        scene->triangle(tri);
                    }
                    faces += model_->mesh_facenum[m];
                    ++meshes;
                } else if (model_->geom_type[i]==mjGEOM_CYLINDER || model_->geom_type[i]==mjGEOM_CAPSULE)
                    scan_primitives_.push_back(i);
            }
            std::fprintf(stderr,"[MuJoCo] LiDAR sees %d static visual meshes (%d triangles) + %d visual boxes\n",
                         meshes, faces, boxes);
            scene->commit();
            static_lidar_=std::move(scene);
            std::fprintf(stderr,"[MuJoCo] static Embree LiDAR active\n");
        } else std::fprintf(stderr,"[MuJoCo] unsupported static scene, using mj_ray\n");
    }
    left_joint_ = joint("wheel_left_joint");
    right_joint_ = joint("wheel_right_joint");
    accelerometer_sensor_ = sensor("accelerometer");
    gyro_sensor_ = sensor("gyro");
    helios_site_ = mj_name2id(model_, mjOBJ_SITE, "helios");
    bpearl_site_ = mj_name2id(model_, mjOBJ_SITE, "bpearl");
    try { lidar_columns_ = config.get<int>("MuJoCo.Lidar.HorizontalResolution"); } catch (...) {}
    try { helios_layers_ = config.get<int>("MuJoCo.Lidar.HeliosLayers"); } catch (...) {}
    try { bpearl_layers_ = config.get<int>("MuJoCo.Lidar.BpearlLayers"); } catch (...) {}
    std::fprintf(stderr, "[MuJoCo] init: ids resolved\n");
    return left_actuator_ >= 0 && right_actuator_ >= 0 && robot_body_ >= 0;
#else
    (void)config;
    throw std::runtime_error("MuJoCo backend requested but this build has SHADOW_BRIDGE_WITH_MUJOCO=OFF");
#endif
}

bool MujocoBackend::step(int period_ms)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (!model_ || !data_) return false;
    const double target = data_->time + period_ms * 1e-3;
    while (data_->time + 1e-12 < target) mj_step(model_, data_);
    return true;
#else
    (void)period_ms; return false;
#endif
}

void MujocoBackend::reset()
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (model_ && data_) mj_resetData(model_, data_);
#endif
}

double MujocoBackend::simulation_time() const
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    return data_ ? data_->time : 0.0;
#else
    return 0.0;
#endif
}

void MujocoBackend::set_wheel_velocity(double left, double right)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (data_ && left_actuator_ >= 0 && right_actuator_ >= 0) {
        data_->ctrl[left_actuator_] = left;
        data_->ctrl[right_actuator_] = right;
    }
#else
    (void)left; (void)right;
#endif
}

void MujocoBackend::stop() {
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    cameras_.reset();
#endif
    set_wheel_velocity(0.0, 0.0);
}

BaseState MujocoBackend::read_base_state() const
{
    BaseState result;
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (!model_ || !data_ || robot_body_ < 0) return result;
    const int q = model_->jnt_qposadr[model_->body_jntadr[robot_body_]];
    const int v = model_->body_dofadr[robot_body_];
    if (model_->body_jntnum[robot_body_] == 0) return result;
    result.pose.position = {data_->qpos[q], data_->qpos[q + 1], data_->qpos[q + 2]};
    // MuJoCo stores free-joint quaternions as w,x,y,z; the neutral API uses x,y,z,w.
    result.pose.quaternion = {data_->qpos[q + 4], data_->qpos[q + 5], data_->qpos[q + 6], data_->qpos[q + 3]};
    result.linear_velocity = {data_->qvel[v], data_->qvel[v + 1], data_->qvel[v + 2]};
    result.angular_velocity = {data_->qvel[v + 3], data_->qvel[v + 4], data_->qvel[v + 5]};
#endif
    return result;
}

WheelState MujocoBackend::read_wheels() const
{
    WheelState result;
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (!model_ || !data_) return result;
    for (const int joint : {left_joint_, right_joint_}) {
        if (joint < 0) continue;
        result.position.push_back(data_->qpos[model_->jnt_qposadr[joint]]);
        result.velocity.push_back(data_->qvel[model_->jnt_dofadr[joint]]);
    }
#endif
    return result;
}

ImuSample MujocoBackend::read_imu() const
{
    ImuSample result;
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (!model_ || !data_) return result;
    result.simulation_time = data_->time;
    if (accelerometer_sensor_ >= 0) {
        const int adr = model_->sensor_adr[accelerometer_sensor_];
        for (int i = 0; i < 3; ++i) result.acceleration[i] = data_->sensordata[adr + i];
    }
    if (gyro_sensor_ >= 0) {
        const int adr = model_->sensor_adr[gyro_sensor_];
        for (int i = 0; i < 3; ++i) result.angular_velocity[i] = data_->sensordata[adr + i];
    }
#endif
    return result;
}
void MujocoBackend::start_cameras(const ConfigLoader& config, CameraSink sink)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    cameras_=std::make_unique<MujocoCameras>(model_,robot_body_,
        config.get<std::string>("MediaPlane.MountFile"),std::move(sink));
#endif
}

void MujocoBackend::capture_cameras(std::int64_t stamp)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (cameras_) cameras_->submit(data_,stamp);
#endif
}
std::optional<BackendLidarScan> MujocoBackend::read_lidar(std::string_view name) const
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (!model_ || !data_) return std::nullopt;
    const bool helios = name == "helios";
    const int site = helios ? helios_site_ : bpearl_site_;
    if (site < 0) return std::nullopt;
    BackendLidarScan scan;
    scan.columns = lidar_columns_;
    scan.layers = helios ? helios_layers_ : bpearl_layers_;
    scan.horizontal_fov = 2.0 * M_PI;
    scan.vertical_fov = helios ? 110.0 * M_PI / 180.0 : M_PI;
    scan.min_range = helios ? 0.09 : 0.058;
    scan.max_range = 100.0;
    scan.rate_hz = 20.0;
    scan.simulation_time = data_->time;
    const mjtNum* origin = data_->site_xpos + 3 * site;
    const mjtNum* rotation = data_->site_xmat + 9 * site;
    if (static_lidar_) {
        std::array<float,3> p;
        std::array<float,9> r;
        std::copy_n(origin,3,p.begin());
        std::copy_n(rotation,9,r.begin());
        auto objects=snapshot_primitives(model_,data_,scan_primitives_);
        scan.trace=[scene=static_lidar_,objects=std::move(objects),p,r,lo=scan.min_range,hi=scan.max_range](float x,float y,float z) {
            float d=scan_range(*scene,objects,p,{r[0]*x+r[1]*y+r[2]*z,
                                    r[3]*x+r[4]*y+r[5]*z,
                                    r[6]*x+r[7]*y+r[8]*z},hi);
            return d>=lo ? d : INFINITY;
        };
        return scan;
    }
    scan.ranges.assign(static_cast<std::size_t>(scan.columns) * scan.layers, INFINITY);
    // Physics stays paused during this read. Each worker writes disjoint rows.
    #pragma omp parallel for schedule(static) num_threads(8)
    for (int layer = 0; layer < scan.layers; ++layer)
    {
        const double vertical = -scan.vertical_fov / 2.0
                              + (scan.layers > 1 ? layer * scan.vertical_fov / (scan.layers - 1) : 0.0);
        const double cv = std::cos(vertical), sv = std::sin(vertical);
        for (int column = 0; column < scan.columns; ++column)
        {
            const double horizontal = M_PI - column * scan.horizontal_fov / scan.columns
                                    - scan.horizontal_fov / 2.0;
            // Same device-frame unit vector as LidarStream::process after its axis swap.
            const mjtNum local[3] = {std::sin(horizontal) * cv, -std::cos(horizontal) * cv, -sv};
            mjtNum direction[3];
            mju_mulMatVec(direction, rotation, local, 3, 3);
            int geomid = -1;
            static constexpr mjtByte groups[mjNGROUP] = {1,1,1,1,1,0};
            const mjtNum distance = mj_ray(model_, data_, origin, direction, groups, 1, robot_body_, &geomid);
            if (distance >= scan.min_range && distance <= scan.max_range)
                scan.ranges[static_cast<std::size_t>(layer) * scan.columns + column] =
                    static_cast<float>(std::min<double>(distance, scan.max_range));
        }
    }
    return scan;
#else
    (void)name;
    return std::nullopt;
#endif
}
// A body's world pose by name (the Webots DEF maps to the MuJoCo body name, e.g. "shadow").
std::optional<ObjectState> MujocoBackend::object(std::string_view id) const
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (not model_ or not data_) return std::nullopt;
    const std::string name(id);
    const int b = mj_name2id(model_, mjOBJ_BODY, name.c_str());
    if (b < 0) return std::nullopt;
    ObjectState result;
    result.id = name;
    result.pose.position = {data_->xpos[3 * b], data_->xpos[3 * b + 1], data_->xpos[3 * b + 2]};
    // MuJoCo xquat is w,x,y,z; the neutral API uses x,y,z,w.
    result.pose.quaternion = {data_->xquat[4 * b + 1], data_->xquat[4 * b + 2], data_->xquat[4 * b + 3], data_->xquat[4 * b]};
    return result;
#else
    (void)id;
    return std::nullopt;
#endif
}

// Teleport a body that owns a free joint (the robot): write its qpos, zero its velocity, re-run kinematics.
bool MujocoBackend::set_object(std::string_view id, const Pose& pose)
{
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    if (not model_ or not data_) return false;
    const std::string name(id);
    const int b = mj_name2id(model_, mjOBJ_BODY, name.c_str());
    if (b < 0 or model_->body_jntnum[b] == 0) return false;
    const int j = model_->body_jntadr[b];
    if (model_->jnt_type[j] != mjJNT_FREE) return false;
    const int q = model_->jnt_qposadr[j];
    const int v = model_->jnt_dofadr[j];
    data_->qpos[q] = pose.position[0];
    data_->qpos[q + 1] = pose.position[1];
    data_->qpos[q + 2] = pose.position[2];
    data_->qpos[q + 3] = pose.quaternion[3];
    data_->qpos[q + 4] = pose.quaternion[0];
    data_->qpos[q + 5] = pose.quaternion[1];
    data_->qpos[q + 6] = pose.quaternion[2];
    for (int k = 0; k < 6; ++k) data_->qvel[v + k] = 0.0;
    mj_forward(model_, data_);
    return true;
#else
    (void)id; (void)pose;
    return false;
#endif
}
std::vector<DoorState> MujocoBackend::doors() const {
    std::vector<DoorState> result;
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    for (int j=0;j<model_->njnt;++j) {
        const char* joint=mj_id2name(model_,mjOBJ_JOINT,j);
        if (!joint || !std::string_view(joint).ends_with("_hinge")) continue;
        DoorState door;
        door.id=std::string(joint).substr(0,std::string_view(joint).size()-6);
        int site=mj_name2id(model_,mjOBJ_SITE,(door.id+"_frame").c_str());
        if (site<0) continue;
        std::copy_n(data_->site_xpos+3*site,3,door.pose.position.begin());
        double q[4];
        mju_mat2Quat(q,data_->site_xmat+9*site);
        door.pose.quaternion={q[1],q[2],q[3],q[0]};
        door.angle=data_->qpos[model_->jnt_qposadr[j]];
        result.push_back(door);
    }
#endif
    return result;
}

bool MujocoBackend::set_door_angle(std::string_view id, double angle) {
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    int j=mj_name2id(model_,mjOBJ_JOINT,(std::string(id)+"_hinge").c_str());
    if (j<0 || model_->jnt_type[j]!=mjJNT_HINGE || !std::isfinite(angle)) return false;
    data_->qpos[model_->jnt_qposadr[j]]=std::clamp(angle,model_->jnt_range[2*j],model_->jnt_range[2*j+1]);
    data_->qvel[model_->jnt_dofadr[j]]=0;
    mj_forward(model_,data_);
    return true;
#else
    return false;
#endif
}

} // namespace shadow_dds
