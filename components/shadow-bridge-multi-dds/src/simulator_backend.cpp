#include "simulator_backend.h"
#include "mujoco_backend.h"
#include "remote_backend.h"

#include <ConfigLoader/ConfigLoader.h>
#include <stdexcept>

namespace shadow_dds
{

std::unique_ptr<SimulatorBackend> make_simulator_backend(const ConfigLoader& config)
{
    std::string name = "webots";
    try { name = config.get<std::string>("Simulator.Backend"); } catch (...) {}
    if (name == "mujoco")
    {
#ifdef SHADOW_BRIDGE_WITH_MUJOCO
        return std::make_unique<MujocoBackend>();
#else
        throw std::runtime_error("Simulator.Backend=mujoco but the bridge was built without MuJoCo");
#endif
    }
    if (name=="habitat" || name=="isaac")
        return remote_backend(name,config.get<std::string>("Remote.Socket"),
                              config.get<std::string>("Remote.Scene"));
    if (name=="webots") return nullptr;
    throw std::invalid_argument("Unknown Simulator.Backend: "+name);
}

} // namespace shadow_dds
