idf_component_register(
    SRCS "src/robot_hal_sim.c" "src/robot_hal_hw.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_ledc esp_driver_pcnt esp_driver_gpio
    PRIV_REQUIRES control_core log
)
