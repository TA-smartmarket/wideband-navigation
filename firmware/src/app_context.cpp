#include "app_context.hpp"

// PlatformIO embeds the versioned JSON files, including a terminating NUL.
// Firmware, tests and the simulator therefore consume the same configuration.
extern const char graph_data[] asm("_binary_config_graph_json_start");
extern const char navigation_data[] asm("_binary_config_navigation_json_start");
extern const char scene_data[] asm("_binary_config_navigation_scene_json_start");

namespace firmware {
const char* builtinGraphJson() { return graph_data; }
const char* builtinNavigationJson() { return navigation_data; }
const char* builtinSceneJson() { return scene_data; }
FirmwareContext& context() {
    static FirmwareContext instance;
    return instance;
}
} // namespace firmware
