cmake_minimum_required(VERSION 3.5)
project(haikang_camera)


get_filename_component(SRC_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR} ABSOLUTE)
add_definitions(-DSRC_ROOT_DIR="${SRC_ROOT_DIR}")


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_definitions(-Wall -Werror)
endif()

# # Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Target
ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)
set(MVS_SDK_PATH /opt/MVS)
set(MVS_LIB_DIR ${MVS_SDK_PATH}/lib/64)
link_directories(${MVS_LIB_DIR})

target_link_libraries(${PROJECT_NAME}    
${MVS_LIB_DIR}/libMvCameraControl.so
)


rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::HikCameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)


# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE) 
  ament_lint_auto_find_test_dependencies()
endif()

# Install
ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
