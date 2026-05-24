#!/bin/bash

# 检查 /dev/ttyACM0 是否存在并可用
if [ -e /dev/ttyACM0 ]; then
  export SERIAL_PORT=/dev/ttyACM0
elif [ -e /dev/ttyACM1 ]; then
  export SERIAL_PORT=/dev/ttyACM1
else
  echo "No available serial port found. Exiting."
  export SERIAL_PORT=/dev/ttyACM0
fi

# 打印选择的串口
echo "$SERIAL_PORT"
