idf_component_register(
    SRCS "src/ros_bridge.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES base_controller net micro-ros__micro_ros_espidf_component esp_system esp_timer log
)
