#pragma once

#include "simulator_types.h"

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class ConfigLoader;

namespace shadow_dds
{

class SimulatorBackend
{
public:
    virtual ~SimulatorBackend() = default;

    virtual bool initialize(const ConfigLoader& config) = 0;
    virtual bool step(int period_ms) = 0;
    virtual void reset() = 0;
    virtual double simulation_time() const = 0;

    virtual BaseState read_base_state() const = 0;
    virtual WheelState read_wheels() const = 0;
    virtual ImuSample read_imu() const = 0;
    using CameraSink = std::function<void(const ImageFrame&, const ImageFrame&, std::int64_t)>;
    virtual void start_cameras(const ConfigLoader&, CameraSink) {}
    virtual void capture_cameras(std::int64_t) {}
    virtual std::optional<BackendLidarScan> read_lidar(std::string_view name) const = 0;

    // The bridge applies its existing acceleration and velocity limits before this call.
    virtual void set_wheel_velocity(double left_rad_s, double right_rad_s) = 0;
    virtual void stop() = 0;

    virtual std::optional<ObjectState> object(std::string_view id) const = 0;
    virtual bool set_object(std::string_view id, const Pose& pose) = 0;
    virtual std::vector<DoorState> doors() const = 0;
    virtual bool set_door_angle(std::string_view id, double angle) = 0;
};

std::unique_ptr<SimulatorBackend> make_simulator_backend(const ConfigLoader& config);

} // namespace shadow_dds
