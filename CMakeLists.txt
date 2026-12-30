cmake_minimum_required(VERSION 3.22)
project(hopstan LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wshadow)

set(ACTUATOR_DIR "${CMAKE_SOURCE_DIR}/../canfd-joint-actuator" CACHE PATH
    "Checkout of canfd-joint-actuator; the CAN back end is built from its protocol")

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

add_library(hopstan_control STATIC
    control/src/params.cpp
    control/src/leg.cpp
    control/src/state_machine.cpp
    control/src/raibert.cpp
    control/src/reaction_wheel.cpp
    control/src/estimator.cpp
    control/src/safety.cpp
    control/src/controller.cpp
    control/src/logger.cpp)
target_include_directories(hopstan_control PUBLIC control/include)
target_link_libraries(hopstan_control PUBLIC Eigen3::Eigen Threads::Threads)

# MuJoCo: taken from the Python package ("pip install mujoco") unless
# MUJOCO_DIR points to a release archive.
set(MUJOCO_DIR "" CACHE PATH "Directory with include/mujoco and libmujoco")
if(NOT MUJOCO_DIR)
    find_package(Python3 COMPONENTS Interpreter)
    execute_process(
        COMMAND ${Python3_EXECUTABLE} -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
        OUTPUT_VARIABLE MUJOCO_DIR OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
file(GLOB MUJOCO_LIB ${MUJOCO_DIR}/libmujoco.so* ${MUJOCO_DIR}/lib/libmujoco.so*)
if(MUJOCO_LIB)
    list(GET MUJOCO_LIB 0 MUJOCO_LIB)
    get_filename_component(MUJOCO_LIB_DIR ${MUJOCO_LIB} DIRECTORY)
    add_library(hopstan_mujoco STATIC sim/mujoco_robot.cpp)
    target_include_directories(hopstan_mujoco PUBLIC sim)
    target_include_directories(hopstan_mujoco SYSTEM PUBLIC ${MUJOCO_DIR}/include)
    target_link_libraries(hopstan_mujoco PUBLIC hopstan_control ${MUJOCO_LIB})
    target_link_options(hopstan_mujoco PUBLIC -Wl,-rpath,${MUJOCO_LIB_DIR})
    add_executable(hopstan_sim apps/hopstan_sim.cpp)
    target_link_libraries(hopstan_sim PRIVATE hopstan_mujoco)
else()
    message(WARNING "MuJoCo not found: hopstan_sim is not built")
endif()

# CAN-FD back end, built only when the actuator repository is available.
if(EXISTS ${ACTUATOR_DIR}/protocol/gen/actuator_dbc.c)
    add_library(actuator_protocol STATIC ${ACTUATOR_DIR}/protocol/gen/actuator_dbc.c)
    target_include_directories(actuator_protocol SYSTEM PUBLIC ${ACTUATOR_DIR}/protocol/gen ${ACTUATOR_DIR}/core)
    add_library(hopstan_hardware STATIC
        hw/src/can_port.cpp
        hw/src/codec.cpp
        hw/src/can_robot.cpp
        hw/src/realtime.cpp)
    target_include_directories(hopstan_hardware PUBLIC hw/include)
    target_link_libraries(hopstan_hardware PUBLIC hopstan_control PRIVATE actuator_protocol)
    add_executable(hopstan_hw apps/hopstan_hw.cpp)
    target_link_libraries(hopstan_hw PRIVATE hopstan_hardware)
    add_executable(hopstan_bench apps/hopstan_bench.cpp)
    target_link_libraries(hopstan_bench PRIVATE hopstan_hardware)
else()
    message(STATUS "No canfd-joint-actuator at ${ACTUATOR_DIR}: hopstan_hw and hopstan_bench are not built")
endif()

include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tests/cpp)
endif()
