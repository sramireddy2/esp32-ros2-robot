idf_component_register(
    SRCS "src/base_controller.c"
    INCLUDE_DIRS "include"
    REQUIRES control_core esp_timer
    PRIV_REQUIRES robot_hal esp_driver_gptimer esp_driver_gpio esp_system heap log
)
