cmake_minimum_required(VERSION 3.20)
project(teleop_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(TELEOP_USE_RUCKIG "Use Ruckig online jerk-limited trajectory generator" ON)
option(TELEOP_BUILD_TESTS "Build GoogleTest unit tests" ON)
option(TELEOP_WITH_PLAYGROUND "Build optional ROS 2 Playground UDP driver" ON)

include(FetchContent)
find_package(Threads REQUIRED)

# --- Eigen3 (header-only) ---
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(NOT Eigen3_FOUND)
  set(BUILD_TESTING_SAVED ${BUILD_TESTING})
  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  )
  FetchContent_MakeAvailable(eigen)
  set(BUILD_TESTING ${BUILD_TESTING_SAVED} CACHE BOOL "" FORCE)
  add_library(teleop_eigen INTERFACE)
  target_include_directories(teleop_eigen SYSTEM INTERFACE "${eigen_SOURCE_DIR}")
else()
  add_library(teleop_eigen INTERFACE)
  target_link_libraries(teleop_eigen INTERFACE Eigen3::Eigen)
endif()

# --- Ruckig (optional, falls back to CriticallyDampedSmoother when OFF) ---
add_library(teleop_ruckig INTERFACE)
if(TELEOP_USE_RUCKIG)
  find_package(ruckig QUIET)
  if(NOT ruckig_FOUND)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
    set(BUILD_CLOUD_CLIENT OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
      ruckig
      GIT_REPOSITORY https://github.com/pantor/ruckig.git
      GIT_TAG v0.14.0
    )
    FetchContent_MakeAvailable(ruckig)
    target_link_libraries(teleop_ruckig INTERFACE ruckig::ruckig)
    if(TARGET ruckig)
      get_target_property(RUCKIG_INC ruckig INTERFACE_INCLUDE_DIRECTORIES)
      if(RUCKIG_INC)
        target_include_directories(teleop_ruckig SYSTEM INTERFACE ${RUCKIG_INC})
      endif()
    endif()
  else()
    target_link_libraries(teleop_ruckig INTERFACE ruckig::ruckig)
  endif()
  target_compile_definitions(teleop_ruckig INTERFACE TELEOP_HAS_RUCKIG=1)
endif()

# --- Compiler warning flags for our own targets ---
add_library(teleop_warnings INTERFACE)
target_compile_options(teleop_warnings INTERFACE
  -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)

# --- Core Libraries (Pure C++20, Zero ROS 2, Zero Vendor Lock-in) ---
add_library(teleop_proto INTERFACE)
target_include_directories(teleop_proto INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/proto")

add_library(teleop_hal STATIC
  libs/hal/driver_registry.cpp
  libs/hal/robot_profile_loader.cpp
)
target_include_directories(teleop_hal PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/libs")
target_link_libraries(teleop_hal PUBLIC
  teleop_warnings
  Threads::Threads
)

add_library(teleop_transport INTERFACE)
target_include_directories(teleop_transport INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/libs")

add_library(teleop_mock_driver STATIC
  libs/drivers/mock_driver/mock_arm_driver.cpp
)
target_include_directories(teleop_mock_driver PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/libs")
target_link_libraries(teleop_mock_driver PUBLIC
  teleop_hal
  teleop_warnings
)

if(TELEOP_WITH_PLAYGROUND)
  add_library(teleop_playground_driver STATIC
    libs/drivers/playground_driver/playground_arm_driver.cpp
  )
  target_include_directories(teleop_playground_driver PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/libs")
  target_link_libraries(teleop_playground_driver PUBLIC
    teleop_hal
    teleop_proto
    teleop_transport
    teleop_warnings
  )
endif()

add_library(teleop_retargeting INTERFACE)
target_include_directories(teleop_retargeting INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/libs")
target_link_libraries(teleop_retargeting INTERFACE teleop_eigen)

add_library(teleop_control STATIC
  libs/control/qp_ik_solver.cpp
)
target_include_directories(teleop_control PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/libs")
target_link_libraries(teleop_control PUBLIC
  teleop_eigen
  teleop_hal
  teleop_ruckig
  teleop_warnings
)

add_library(teleop_safety INTERFACE)
target_include_directories(teleop_safety INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/libs")
target_link_libraries(teleop_safety INTERFACE teleop_eigen teleop_hal)

# --- Applications ---
add_executable(robot_daemon
  apps/robot_daemon/main.cpp
  apps/robot_daemon/rt_control_loop.cpp
)
target_link_libraries(robot_daemon PRIVATE
  teleop_mock_driver
  teleop_retargeting
  teleop_control
  teleop_safety
  teleop_transport
  teleop_proto
  teleop_warnings
  Threads::Threads
)
if(TELEOP_WITH_PLAYGROUND)
  target_link_libraries(robot_daemon PRIVATE teleop_playground_driver)
  target_compile_definitions(robot_daemon PRIVATE TELEOP_HAS_PLAYGROUND=1)
endif()

add_executable(operator_client
  apps/operator_client/main.cpp
)
target_link_libraries(operator_client PRIVATE
  teleop_eigen
  teleop_transport
  teleop_proto
  teleop_warnings
  Threads::Threads
)

# --- Unit Tests (GoogleTest / CTest) ---
if(TELEOP_BUILD_TESTS)
  enable_testing()
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
      googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
    )
    FetchContent_MakeAvailable(googletest)
  endif()

  function(add_teleop_test test_name src_file)
    add_executable(${test_name} ${src_file})
    target_link_libraries(${test_name} PRIVATE
      teleop_mock_driver
      teleop_retargeting
      teleop_control
      teleop_safety
      teleop_transport
      teleop_proto
      teleop_warnings
      GTest::gtest_main
      Threads::Threads
    )
    if(TELEOP_WITH_PLAYGROUND)
      target_link_libraries(${test_name} PRIVATE teleop_playground_driver)
      target_compile_definitions(${test_name} PRIVATE TELEOP_HAS_PLAYGROUND=1)
    endif()
    add_test(NAME ${test_name} COMMAND ${test_name})
  endfunction()

  add_teleop_test(test_spsc_ring_buffer tests/test_spsc_ring_buffer.cpp)
  add_teleop_test(test_watchdog tests/test_watchdog.cpp)
  add_teleop_test(test_workspace_guard tests/test_workspace_guard.cpp)
  add_teleop_test(test_qp_ik_solver tests/test_qp_ik_solver.cpp)
  target_compile_definitions(test_qp_ik_solver PRIVATE EIGEN_RUNTIME_NO_MALLOC)
  add_teleop_test(test_retargeting_and_smoother tests/test_retargeting_and_smoother.cpp)
  add_teleop_test(test_hal_conformance tests/test_hal_conformance.cpp)
  target_sources(test_hal_conformance PRIVATE apps/robot_daemon/rt_control_loop.cpp)
  target_include_directories(test_hal_conformance PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/apps/robot_daemon")
  target_compile_definitions(test_hal_conformance PRIVATE EIGEN_RUNTIME_NO_MALLOC)
endif()
