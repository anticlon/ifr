cmake_minimum_required(VERSION 3.5)
project(camera_tools)

get_filename_component(SRC_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR} ABSOLUTE)
add_definitions(-DSRC_ROOT_DIR="${SRC_ROOT_DIR}")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_definitions(-Wall -Werror)
endif()

# Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Create an interface library
add_library(${PROJECT_NAME} INTERFACE)

# Include directories for the interface library
target_include_directories(${PROJECT_NAME} INTERFACE include)

# Install headers
# install(
# DIRECTORY include/
# DESTINATION include/${PROJECT_NAME}
# )

# ament_package()
ament_auto_package(
  INSTALL_TO_SHARE
)