cmake_minimum_required(VERSION 3.5)
project(rm_buff LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # Export compile commands for clangd

# 可选编译优化选项（参考原风格，默认注释）
# add_compile_options(
#     "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Werror>"
#     "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:Release>>:-O3;-flto;-march=native>"
#     "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:RelWithDebInfo>>:-O3;-flto;-march=native;-g>"
#     "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:MinSizeRel>>:-Os;-flto;-march=native>"
#     "$<$<AND:$<CXX_COMPILER_ID:GNU,Clang>,$<CONFIG:Debug>>:-O0;-g>"
# )

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(OpenCV REQUIRED)

# 可选：如果需要其他库（例如 Eigen3，根据实际情况取消注释）
# find_package(Eigen3 REQUIRED)

# 收集所有源文件（包括 .cpp, .h, .hpp 等）
file(GLOB_RECURSE CPP_SOURCE_FILES src/*.*)
ament_auto_add_library(${PROJECT_NAME} SHARED ${CPP_SOURCE_FILES})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

# 调试/发布宏定义（参考原风格）
target_compile_definitions(${PROJECT_NAME} PUBLIC "$<$<CONFIG:Debug>:DEBUG=1>")
target_compile_definitions(${PROJECT_NAME} PUBLIC "$<$<NOT:$<CONFIG:Debug>>:DEBUG=0>")

# OpenCV 依赖
target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})

# 可选：其他第三方库链接示例
# target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)

# 注册组件节点（根据您的节点类名）
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ${PROJECT_NAME}::RuneBuffNode
  EXECUTABLE ${PROJECT_NAME}_node
)

# 如果还有其它节点，可以继续注册，例如：
# rclcpp_components_register_node(${PROJECT_NAME}
#   PLUGIN ${PROJECT_NAME}::AnotherNode
#   EXECUTABLE ${PROJECT_NAME}_another
# )

# 安装（自动处理库、头文件、启动文件等）
ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)