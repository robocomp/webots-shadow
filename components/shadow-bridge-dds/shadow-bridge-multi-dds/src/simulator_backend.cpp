#include "simulator_backend.h"
#include "mujoco_backend.h"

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
    return nullptr; // Webots remains the legacy in-process path.
}

} // namespace shadow_dds
