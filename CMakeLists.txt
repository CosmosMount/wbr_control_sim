cmake_minimum_required(VERSION 3.16)
project(wbr_control VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(CTest)
option(WBR_ALGORITHM_ONLY "Build controller algorithms and tests without SDK/eCAL" OFF)
add_library(wbr_algorithms
  src/controller/balance.cpp
  src/controller/chassis_fsm.cpp
  src/controller/imu_fusion.cpp
  src/controller/leg.cpp
  src/controller/support_control.cpp
)
target_include_directories(wbr_algorithms PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
set_target_properties(wbr_algorithms PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(BUILD_TESTING)
  add_executable(controller_tests tests/controller_tests.cpp)
  target_link_libraries(controller_tests PRIVATE wbr_algorithms)
  add_test(NAME controller_tests COMMAND controller_tests)
  add_executable(support_tests tests/support_tests.cpp)
  target_link_libraries(support_tests PRIVATE wbr_algorithms)
  add_test(NAME support_tests COMMAND support_tests)
  add_library(support_test_bridge SHARED tests/support_bridge.cpp)
  target_link_libraries(support_test_bridge PRIVATE wbr_algorithms)
  set_target_properties(support_test_bridge PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
if(WBR_ALGORITHM_ONLY)
  return()
endif()

find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

set(ROBOT_SDK_ECAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../mujoco_interface/third_party/ecal/usr" CACHE PATH
  "eCAL prefix used by the SDK desktop transport")

if(NOT TARGET robot_sdk::robot_sdk)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../robot_sdk ${CMAKE_BINARY_DIR}/robot_sdk)
endif()
if(NOT TARGET robot_sdk_ecal)
  message(FATAL_ERROR
    "robot_sdk eCAL transport is unavailable. Set -DROBOT_SDK_ECAL_ROOT=/path/to/ecal/usr")
endif()

add_library(wbr_controller_core
  src/config/config.cpp
  src/input/input_mapper.cpp
  src/control/control_loop.cpp
  src/visualizer/visualizer.cpp
)
target_include_directories(wbr_controller_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(wbr_controller_core PUBLIC wbr_algorithms robot_sdk::robot_sdk yaml-cpp Threads::Threads)

add_library(wbr_control::core ALIAS wbr_controller_core)

add_executable(wbr_control
  src/app/main.cpp
  src/transport/ecal_link.cpp
)
target_link_libraries(wbr_control PRIVATE wbr_controller_core robot_sdk_ecal)
set_target_properties(wbr_control PROPERTIES
  BUILD_RPATH "${ROBOT_SDK_ECAL_ROOT}/lib/x86_64-linux-gnu")
set_target_properties(wbr_control PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

include(GNUInstallDirs)
install(TARGETS wbr_algorithms wbr_controller_core wbr_control EXPORT wbr_controlTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
