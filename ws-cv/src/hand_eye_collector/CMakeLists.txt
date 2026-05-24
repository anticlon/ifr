cmake_minimum_required(VERSION 3.8)
project(hand_eye_collector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_definitions(-Wall -Werror)
endif()

if(CMAKE_BUILD_TYPE STREQUAL Release)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -flto -march=native")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -flto -march=native")
  add_definitions(-DDEBUG=0)
elseif(CMAKE_BUILD_TYPE STREQUAL RelWithDebInfo)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -flto -march=native -g")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -flto -march=native -g")
  add_definitions(-DDEBUG=0)
elseif(CMAKE_BUILD_TYPE STREQUAL MinSizeRel)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Os -flto -march=native")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Os -flto -march=native")
  add_definitions(-DDEBUG=0)
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O0 -g")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O0 -g")
  add_definitions(-DDEBUG=1)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(OpenCV REQUIRED)

# Target
ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PUBLIC  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}  ${OpenCV_LIBS})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::HandEyeCollector
  EXECUTABLE ${PROJECT_NAME}_node
)

# Install
ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
