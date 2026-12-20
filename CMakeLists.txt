
cmake_minimum_required(VERSION 3.20)

project(F1MuJoCo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Apple Silicon Homebrew location
list(APPEND CMAKE_PREFIX_PATH "/opt/homebrew")

# MuJoCo framework
set(MUJOCO_FRAMEWORK
    "$ENV{HOME}/Library/Frameworks/mujoco.framework"
    CACHE PATH "Path to MuJoCo framework"
)

if(NOT EXISTS "${MUJOCO_FRAMEWORK}/Headers/mujoco.h")
    message(FATAL_ERROR "MuJoCo header not found")
endif()

# Find GLFW
find_package(glfw3 CONFIG REQUIRED)

# Main executable
add_executable(f1_sim
    src/main.cpp
    src/simulation/MuJoCoSimulator.cpp
    src/rendering/MuJoCoViewer.cpp
    src/controllers/PurePursuit.cpp
)

# Header directories
target_include_directories(f1_sim PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

# Link MuJoCo and GLFW
target_link_libraries(f1_sim PRIVATE
    "${MUJOCO_FRAMEWORK}"
    glfw
)

# Runtime library location
set_target_properties(f1_sim PROPERTIES
    BUILD_RPATH "$ENV{HOME}/Library/Frameworks"
)

# Independent MuJoCo vs bicycle-model validation
add_executable(f1_model_validation
    tests/test_mujoco_bicycle.cpp
    src/simulation/MuJoCoSimulator.cpp
    src/models/KinematicBicycleModel.cpp
)

target_include_directories(f1_model_validation PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/include"
)

target_link_libraries(f1_model_validation PRIVATE
    "${MUJOCO_FRAMEWORK}"
)

set_target_properties(f1_model_validation PROPERTIES
    BUILD_RPATH "$ENV{HOME}/Library/Frameworks"
)

# --------------------------------------------------
# CasADi + IPOPT integration for MPC validation
# --------------------------------------------------

set(CASADI_ROOT
    "$ENV{HOME}/projects/casadi-install"
    CACHE PATH "Path to CasADi installation"
)

if(NOT EXISTS "${CASADI_ROOT}/include/casadi/casadi.hpp")
    message(FATAL_ERROR "CasADi C++ header not found")
endif()

find_library(CASADI_LIBRARY
    NAMES casadi
    PATHS "${CASADI_ROOT}/lib"
    NO_DEFAULT_PATH
    REQUIRED
)

add_executable(f1_mpc_validation
    tests/test_casadi_ipopt.cpp
    src/controllers/MPCOptimizer.cpp
    src/models/KinematicBicycleModel.cpp
)

target_include_directories(f1_mpc_validation PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_mpc_validation PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_mpc_validation PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# --------------------------------------------------
# Standalone Dynamic MPC validation
# --------------------------------------------------
add_executable(f1_dynamic_mpc_validation
    tests/test_dynamic_mpc.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_validation PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_validation PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_validation PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# --------------------------------------------------
# Dynamic MPC cornering and performance validation
# --------------------------------------------------
add_executable(f1_dynamic_mpc_cornering
    tests/test_dynamic_mpc_cornering.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_cornering PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_cornering PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_cornering PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# --------------------------------------------------
# Dynamic MPC 10-step horizon benchmark
# --------------------------------------------------
add_executable(f1_dynamic_mpc_h10
    tests/test_dynamic_mpc_cornering_h10.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_h10 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_h10 PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_h10 PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# Dynamic MPC 15 m/s cornering benchmark
add_executable(f1_dynamic_mpc_15ms
    tests/test_dynamic_mpc_15ms.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_15ms PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_15ms PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_15ms PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

add_executable(f1_dynamic_mpc_20ms
    tests/test_dynamic_mpc_20ms.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_20ms PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_20ms PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_20ms PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

add_executable(f1_dynamic_mpc_28ms
    tests/test_dynamic_mpc_28ms.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_28ms PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_28ms PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_28ms PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# Dynamic MPC 40 m/s standalone benchmark
add_executable(f1_dynamic_mpc_40ms
    tests/test_dynamic_mpc_40ms.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_40ms PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_40ms PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_40ms PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# Dynamic MPC 40 m/s actuator-consistent benchmark
add_executable(f1_dynamic_mpc_40ms_actuator
    tests/test_dynamic_mpc_40ms_actuator.cpp
    src/controllers/DynamicMPCOptimizer.cpp
    src/models/DynamicBicycleModel.cpp
)

target_include_directories(f1_dynamic_mpc_40ms_actuator PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CASADI_ROOT}/include"
)

target_link_libraries(f1_dynamic_mpc_40ms_actuator PRIVATE
    "${CASADI_LIBRARY}"
)

set_target_properties(f1_dynamic_mpc_40ms_actuator PROPERTIES
    BUILD_RPATH "${CASADI_ROOT}/lib"
)

# ==========================================
# F1_EKF_DEPENDENCIES
# ==========================================

find_package(Eigen3 CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)

# ==========================================
# ==========================================

# ==========================================
# ==========================================

# ==========================================
# F1_STATE_ESTIMATOR_LIBRARY
#
# Independent state estimation library.
# No MuJoCo or CasADi dependency.
# ==========================================

add_library(f1_state_estimator STATIC

    src/estimation/EKFConfig.cpp

    src/estimation/ExtendedKalmanFilter.cpp

    src/estimation/StateEstimator.cpp
)

target_include_directories(
    f1_state_estimator

    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src/estimation
        ${CMAKE_CURRENT_SOURCE_DIR}/src/sensors
)

target_link_libraries(
    f1_state_estimator

    PUBLIC
        Eigen3::Eigen
        yaml-cpp::yaml-cpp
)

target_compile_features(
    f1_state_estimator

    PUBLIC
        cxx_std_17
)

# ==========================================
# ==========================================

# ==========================================
# F1 GEOMETRY REGRESSION TESTS
# ==========================================

include(CTest)

if(BUILD_TESTING)
    add_subdirectory(tests/geometry)
endif()