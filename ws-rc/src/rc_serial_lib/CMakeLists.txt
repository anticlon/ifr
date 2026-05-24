cmake_minimum_required(VERSION 3.5)
project(rc_serial_lib LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON) # Export compile commands for clangd

add_compile_options(

  # "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Werror>"
  "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:Release>>:-O3;-flto;-march=native>"
  "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:RelWithDebInfo>>:-O3;-flto;-march=native;-g>"
  "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:MinSizeRel>>:-Os;-flto;-march=native>"
  "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:Debug>>:-O0;-g>"
)

# Sources
set(serial_SRCS
  src/serial.cc
  include/serial/serial.h
  include/serial/v8stdint.h
)

if(UNIX)
  # If unix
  list(APPEND serial_SRCS src/impl/unix.cc)
  list(APPEND serial_SRCS src/impl/list_ports/list_ports_linux.cc)
else()
  # If windows
  list(APPEND serial_SRCS src/impl/win.cc)
  list(APPEND serial_SRCS src/impl/list_ports/list_ports_win.cc)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# # Add serial library
ament_auto_add_library(${PROJECT_NAME} SHARED ${serial_SRCS})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

if(UNIX)
  target_link_libraries(${PROJECT_NAME} rt pthread)
else()
  target_link_libraries(${PROJECT_NAME} setupapi)
endif()

set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

# install
ament_auto_package(
  INSTALL_TO_SHARE
)