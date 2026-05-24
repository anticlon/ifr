# 能量机关控制输出 (rm_buff → rm_serial_port)
std_msgs/Header header          # 原始图片时间戳，frame_id="camera_link"
bool has_target                 # 是否有有效目标
geometry_msgs/Pose pose         # 位姿：position + orientation（四元数）
float32 angle                   # 预测角度（弧度）
bool valid_pnp                  # PNP是否有效（串口收集40点的开关）