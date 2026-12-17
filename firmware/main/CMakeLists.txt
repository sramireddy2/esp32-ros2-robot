idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS ""
    PRIV_REQUIRES base_controller net ros_bridge app_console nvs_flash app_update esp_driver_gpio esp_app_format log
)
