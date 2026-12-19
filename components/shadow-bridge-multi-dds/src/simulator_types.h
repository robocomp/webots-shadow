#pragma once
#include <functional>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace shadow_dds
{

// Simulator-neutral data.  The RoboComp boundary still performs its existing mm/m conversions;
// simulator backends use metres, radians and seconds here.
struct Pose
{
    std::array<double, 3> position{};
    std::array<double, 4> quaternion{0.0, 0.0, 0.0, 1.0}; // x,y,z,w
};

struct BaseState
{
    Pose pose;
    std::array<double, 3> linear_velocity{};
    std::array<double, 3> angular_velocity{};
};

struct WheelState
{
    std::vector<double> position;
    std::vector<double> velocity;
};

struct ImuSample
{
    std::array<double, 3> acceleration{};
    std::array<double, 3> angular_velocity{};
    std::array<double, 3> rpy{};
    double simulation_time = 0.0;
};

struct ImageFrame
{
    int width = 0, height = 0, channels = 0;
    std::vector<std::uint8_t> rgb;
    std::vector<float> depth;
    double focal_x = 0.0, focal_y = 0.0;
    double simulation_time = 0.0;
};

struct BackendLidarScan
{
    // Optional immutable acquisition snapshot, evaluated by the LiDAR worker.
    std::function<float(float,float,float)> trace;
    int columns = 0, layers = 0;
    double horizontal_fov = 0.0, vertical_fov = 0.0;
    double min_range = 0.0, max_range = 0.0, rate_hz = 0.0;
    std::vector<float> ranges;
    double simulation_time = 0.0;
};

struct ObjectState
{
    std::string id;
    Pose pose;
};

struct DoorState
{
    std::string id;
    Pose pose;
    double angle = 0.0;
};

} // namespace shadow_dds
