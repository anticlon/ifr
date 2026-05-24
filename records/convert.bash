#!/bin/bash

pushd `pwd` > /dev/null
cd `dirname $0`

for file in */*.db3; do
    filename=$(basename "$file" .db3)
    # 检查如果目标文件已存在，则跳过
    if [ ! -f "${filename}.mcap" ]; then
        mcap convert "$file" "${filename}.mcap"
    else
        echo "${filename}.mcap already exists, skipping..."
    fi
done

popd > /dev/null