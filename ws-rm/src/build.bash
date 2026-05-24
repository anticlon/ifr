#!/bin/bash
# 构建脚本 - 代理到 tools/builder.py
# 使用方式:
#   ./build.bash              # 构建所有包
#   ./build.bash --aim        # 只构建视觉瞄准相关包 (到 rm_aim_launch)
#   ./build.bash --sentry     # 只构建哨兵系统相关包 (等价于构建所有)
#   ./build.bash --help       # 查看更多构建选项
#
# 详细文档请参考项目根目录 README.md

robot_args=""
declare -A robot_map

robot_map["--aim"]="--pEnd rm_aim_launch"
robot_map["--sentry"]=""

other_args=()
for arg in "$@"; do
    if [[ ${robot_map[$arg]+_} ]]; then
        robot_args="${robot_map[$arg]}"
    else
        other_args+=("$arg")
    fi
done
python3 $(dirname $0)/../../tools/builder.py $0 $robot_args "${other_args[@]}" 
