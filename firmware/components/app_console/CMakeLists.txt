idf_component_register(
    SRCS "src/app_console.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES console base_controller net ros_bridge robot_hal esp_system log
)
