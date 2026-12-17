# Platform-independent control code. No IDF dependencies on purpose: the same
# sources are built by tests/host/CMakeLists.txt for host unit tests.
idf_component_register(
    SRCS
        "src/pid.c"
        "src/velocity_estimator.c"
        "src/diff_drive.c"
        "src/dc_motor_model.c"
        "src/safety_fsm.c"
        "src/wheel_controller.c"
    INCLUDE_DIRS "include"
)
