#pragma once
#include "simulator_backend.h"
#include <mujoco/mujoco.h>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace shadow_dds {
class MujocoCameras {
public:
    MujocoCameras(mjModel*, int, std::string, SimulatorBackend::CameraSink);
    ~MujocoCameras();
    void submit(const mjData*, std::int64_t);
private:
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<mjtNum> positions_;
    std::int64_t pending_=0;
    bool stopping_=false;
    std::thread worker_;
};
}
