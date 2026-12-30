find_package(GTest)
if(NOT GTest_FOUND)
    message(STATUS "GoogleTest not found: C++ tests are not built")
    return()
endif()
include(GoogleTest)

add_executable(control_tests
    test_params.cpp
    test_leg.cpp
    test_state_machine.cpp
    test_raibert.cpp
    test_estimator.cpp
    test_reaction_wheel.cpp
    test_safety.cpp
    test_controller.cpp)
target_link_libraries(control_tests PRIVATE hopstan_control GTest::gtest_main)
target_compile_definitions(control_tests PRIVATE PARAMS_FILE="${CMAKE_SOURCE_DIR}/params/nominal.toml")
gtest_discover_tests(control_tests)

if(TARGET hopstan_hardware)
    add_executable(hardware_tests test_codec.cpp test_can_robot.cpp)
    target_link_libraries(hardware_tests PRIVATE hopstan_hardware actuator_protocol GTest::gtest_main)
    target_compile_definitions(hardware_tests PRIVATE PARAMS_FILE="${CMAKE_SOURCE_DIR}/params/nominal.toml")
    gtest_discover_tests(hardware_tests)
endif()
