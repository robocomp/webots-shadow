#pragma once
#include "simulator_backend.h"

namespace shadow_dds {
std::unique_ptr<SimulatorBackend> remote_backend(std::string engine, std::string endpoint, std::string root);
}
