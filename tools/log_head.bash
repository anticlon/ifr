#!/bin/bash

# 检查是否提供了文件路径作为参数
if [ "$#" -ne 1 ]; then
    echo -e "\n\nStart New Log: $(date +'%Y-%m-%d %H:%M:%S')"
    exit 0
fi

# 获取文件路径
FILE_PATH=$1

# 追加日期和时间到指定的文件
echo -e "\n\nStart New Log: $(date +'%Y-%m-%d %H:%M:%S')" >> $FILE_PATH
