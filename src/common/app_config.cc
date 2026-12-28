#include "common/app_config.h"
#include "common/utils_process.h"

#include <stdexcept>

std::string AppConfig::usage(const char *program_name) {
    return std::string("Usage: ") + (program_name ? program_name : "modeld") + " <supercombo.axmodel>";
}

AppConfig AppConfig::from_env_defaults() {
    AppConfig config;
    config.profile = env_flag("EDGEPILOT_PROFILE");
    config.flow_calibration = env_flag("EDGEPILOT_FLOW_CALIB", true);
    return config;
}

AppConfig AppConfig::from_env(int argc, char *argv[]) {
    if (argc != 2) throw std::invalid_argument(usage(argc > 0 ? argv[0] : "modeld"));

    AppConfig config = from_env_defaults();
    config.axmodel_path = argv[1];
    return config;
}
