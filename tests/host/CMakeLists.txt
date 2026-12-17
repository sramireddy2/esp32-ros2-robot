cmake_minimum_required(VERSION 3.16)
project(control_core_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CORE ${CMAKE_CURRENT_LIST_DIR}/../../firmware/components/control_core)

add_executable(host_tests
    test_main.c
    test_units.c
    test_closed_loop.c
    ${CORE}/src/pid.c
    ${CORE}/src/velocity_estimator.c
    ${CORE}/src/diff_drive.c
    ${CORE}/src/dc_motor_model.c
    ${CORE}/src/safety_fsm.c
    ${CORE}/src/wheel_controller.c
)
target_include_directories(host_tests PRIVATE ${CORE}/include)
target_compile_options(host_tests PRIVATE -Wall -Wextra -Werror -fsanitize=address,undefined)
target_link_options(host_tests PRIVATE -fsanitize=address,undefined)
target_link_libraries(host_tests PRIVATE m)

enable_testing()
add_test(NAME host_tests COMMAND host_tests)
