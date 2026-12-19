#pragma once

#include "simulator_backend.h"

#include <string>

#ifdef SHADOW_BRIDGE_WITH_MUJOCO
#include <mujoco/mujoco.h>
#endif

namespace shadow_dds
{

class MujocoBackend final : public SimulatorBackend
{
public:
    MujocoBackend();
    ~MujocoBackend() override;

    bool initialize(const ConfigLoader& config) override;
    bool step(int period_ms) override;
    void reset() override;
    double simulation_time() const override;
    BaseState read_base_state() const override;
    WheelState read_wheels() const override;
    ImuSample read_imu() const override;
    void start_cameras(const ConfigLoader&, CameraSink) override;
    void capture_cameras(std::int64_t) override;
    std::optional<BackendLidarScan> read_lidar(std::string_view name) const override;
    void set_wheel_velocity(double left_rad_s, double right_rad_s) override;
    void stop() override;
    std::optional<ObjectState> object(std::string_view id) const override;
    bool set_object(std::string_view id, const Pose& pose) override;
    std::vector<DoorState> doors() const override;
    bool set_door_angle(std::string_view id, double angle) override;

private:
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
    mjModel* model_ = nullptr;
    std::unique_ptr<class MujocoCameras> cameras_;
    std::shared_ptr<const class StaticLidar> static_lidar_;
    std::vector<int> scan_primitives_;
    mjData* data_ = nullptr;
    int left_actuator_ = -1;
    int right_actuator_ = -1;
    int robot_body_ = -1;
    int left_joint_ = -1;
    int right_joint_ = -1;
    int accelerometer_sensor_ = -1;
    int gyro_sensor_ = -1;
    int helios_site_ = -1;
    int bpearl_site_ = -1;
    int lidar_columns_ = 900;
    int helios_layers_ = 50;
    int bpearl_layers_ = 64;
    std::string model_path_;
#endif
};

} // namespace shadow_dds
