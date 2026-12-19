// No Ice or DDS endpoints. Run against a dedicated adapter socket.
#include "../src/remote_backend.h"
#include <ConfigLoader/ConfigLoader.h>
#include <cmath>
#include <iostream>

static void check(bool valid, const char *why) {
    if (!valid)
        throw std::runtime_error(why);
}
int main(int argc, char **argv) {
    if (argc != 4)
        return 2;
    ConfigLoader config;
    config.load("etc/config.toml");
    auto b = shadow_dds::remote_backend(argv[1], argv[2], argv[3]);
    check(b->initialize(config), "connect");
    auto doors = b->doors();
    check(doors.size() == 3, "door count");
    auto start = b->read_base_state().pose.position;
    std::vector<uint8_t> rgb;
    int count = 0;
    b->start_cameras(config, [&](const auto &z, const auto &r, int64_t stamp) {
        check(stamp == 100 + count && z.rgb.size() == 1280 * 720 * 3 && r.rgb.size() == 1920 * 960 * 3,
              "shape");
        float center = z.depth.at(1280 * 360 + 640), floor = z.depth.at(1280 * 719 + 640);
        std::cout << "ZED center " << center << " bottom " << floor << std::endl;
        check(std::abs(center - 2.556) < .09 && std::abs(floor - 1.219) < .06, "ZED calibration");
        check(*std::max_element(r.rgb.begin(), r.rgb.end()) > 30, "panorama");
        if (count++)
            check(rgb != z.rgb, "door did not change RGB");
        rgb = z.rgb;
    });
    b->capture_cameras(100);
    auto scan = b->read_lidar("helios").value();
    auto lower = b->read_lidar("bpearl").value();
    float d = scan.trace(0, 1, 0);
    std::cout << "Helios forward " << d << " Bpearl floor " << lower.trace(0, 0, 1) << std::endl;
    check(std::abs(d - 2.636) < .07 && std::abs(lower.trace(0, 0, 1) - .703) < .01, "LiDAR mount");
    for (auto &door : doors)
        check(b->set_door_angle(door.id, 0), "door close");
    b->capture_cameras(101);
    auto closed = b->read_lidar("helios").value();
    int changed = 0;
    for (int i = 0; i < 900; i++) {
        float a = i * 2 * M_PI / 900;
        changed += std::abs(scan.trace(sin(a), cos(a), 0) - closed.trace(sin(a), cos(a), 0)) > .01;
    }
    std::cout << changed << " changed rays" << std::endl;
    check(changed > 5, "door did not change scan");
    b->set_wheel_velocity(1, 1);
    for (int i = 0; i < 250; i++)
        check(b->step(8), "step");
    const auto dy = b->read_base_state().pose.position[1] - start[1];
    check(std::abs(dy - .2) < 1e-4 && std::abs(b->simulation_time() - 2) < 1e-6, "forward");
    b->set_wheel_velocity(-1, 1);
    for (int i = 0; i < 125; i++)
        b->step(8);
    check(std::abs(b->read_imu().rpy[2] - .2 / .518) < .001, "pivot");
    b->reset();
    check(b->simulation_time() == 0 && b->doors()[0].angle == doors[0].angle, "reset");
    b->stop();
    std::cout << "Remote check passed\n";
}
