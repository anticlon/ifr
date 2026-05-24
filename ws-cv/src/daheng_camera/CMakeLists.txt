cmake_minimum_required(VERSION 3.5)
project(daheng_camera)

get_filename_component(SRC_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR} ABSOLUTE)
add_definitions(-DSRC_ROOT_DIR="${SRC_ROOT_DIR}")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_definitions(-Wall -Werror)
endif()

# # Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Target
ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

if(CMAKE_HOST_SYSTEM_NAME MATCHES "Linux")
  target_link_libraries(${PROJECT_NAME} gxiapi.so)
else()
  target_link_libraries(${PROJECT_NAME}
    "$ENV{Daheng_Imaging_GalaxySDK}\\Samples\\VC SDK\\lib\\x64\\GxIAPI.lib"
    "$ENV{Daheng_Imaging_GalaxySDK}\\Samples\\VC SDK\\lib\\x64\\DxImageProc.lib"
  )
endif()

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::CameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::ListCamera
  EXECUTABLE ${PROJECT_NAME}_list
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::MultiCameraNode
  EXECUTABLE ${PROJECT_NAME}_multi
)

# Test
if(BUILD_TESTING)
  # find_package(ament_lint_auto REQUIRED)
  # list(APPEND AMENT_LINT_AUTO_EXCLUDE
  # ament_cmake_copyright
  # ament_cmake_uncrustify
  # ament_cmake_cpplint
  # )
  # ament_lint_auto_find_test_dependencies()

  # find_package(ament_cmake_gtest)
  # ament_add_gtest(test_node_startup test/test_node_startup.cpp)
  # target_link_libraries(test_node_startup ${PROJECT_NAME})

  # ament_add_gtest(test_number_cls test/test_number_cls.cpp)
  # target_link_libraries(test_number_cls ${PROJECT_NAME})
endif()

# Install
ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)