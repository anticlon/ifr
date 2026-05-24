#!/bin/bash

# 定义udev规则文件的路径
UDEV_RULES_PATH="/etc/udev/rules.d/99-custom-tty.rules"

# 创建或覆写udev规则文件
sudo echo "KERNEL==\"ttyUSB*\", MODE=\"0666\"" > "$UDEV_RULES_PATH"
sudo echo "KERNEL==\"ttyTHS*\", MODE=\"0666\"" >> "$UDEV_RULES_PATH"
sudo echo "KERNEL==\"ttyACM*\", MODE=\"0666\"" >> "$UDEV_RULES_PATH"

# 输出结果
echo "udev rules for ttyUSB* and ttyTHS* have been written to $UDEV_RULES_PATH"

# 重新加载udev规则
sudo udevadm control --reload-rules && udevadm trigger

# 输出重新加载规则的信息
echo "udev rules reloaded"
