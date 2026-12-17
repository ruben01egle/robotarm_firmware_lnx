cmake_minimum_required(VERSION 3.8)
project(moteus_interface)

# default to an optimized build, -DCMAKE_BUILD_TYPE=Debug etc. still overrides
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(urdfdom REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include(FetchContent)
FetchContent_Declare(
  moteus
  GIT_REPOSITORY https://github.com/mjbots/moteus.git
  GIT_TAG        d38a25326b47077e0e5645492e9b7cb1b84d5f8e  # cpp/v1.0.0
)

FetchContent_MakeAvailable(moteus)

add_library(${PROJECT_NAME} SHARED
  src/MoteusInterface.cpp
  src/TransportUSB.cpp
  src/IdentityTransmission.cpp
  src/DifferentialTransmission.cpp
  src/Friction.cpp
  src/Ripple.cpp
)

# verbose per-cycle transport diagnostics (raw fdcanusb lines on every failed cycle)
# colcon build --packages-select moteus_interface --cmake-args -DMOTEUS_TRANSPORT_DEBUG=ON
option(MOTEUS_TRANSPORT_DEBUG "Per-cycle transport diagnostics" OFF)
target_compile_definitions(${PROJECT_NAME} PRIVATE
  MOTEUS_TRANSPORT_DEBUG=$<BOOL:${MOTEUS_TRANSPORT_DEBUG}>
)
message(STATUS "moteus_interface: MOTEUS_TRANSPORT_DEBUG=${MOTEUS_TRANSPORT_DEBUG}")

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  urdfdom::urdfdom_model
  moteus::cpp
)

pluginlib_export_plugin_description_file(hardware_interface moteus_plugins.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES moteus_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_command_mode test/test_command_mode.cpp)
  target_link_libraries(test_command_mode ${PROJECT_NAME})

  ament_add_gtest(test_transmissions test/test_transmissions.cpp)
  target_link_libraries(test_transmissions ${PROJECT_NAME})

  ament_add_gtest(test_mode_switch test/test_mode_switch.cpp)
  target_link_libraries(test_mode_switch ${PROJECT_NAME})

  ament_add_gtest(test_transport_diagnostics test/test_transport_diagnostics.cpp)
  target_link_libraries(test_transport_diagnostics ${PROJECT_NAME})

  ament_add_gtest(test_friction test/test_friction.cpp)
  target_link_libraries(test_friction ${PROJECT_NAME})

  ament_add_gtest(test_ripple test/test_ripple.cpp)
  target_link_libraries(test_ripple ${PROJECT_NAME})
endif()

ament_package()
