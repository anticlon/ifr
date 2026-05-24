# 能量机关诊断信息 (rm_buff → Foxglove/调试面板)
std_msgs/Header header

# === 检测状态（bool优先）===
bool has_detection              # 本帧检测到任何有效特征
bool has_rune_center            # 检测到 R 字符中心
bool has_rune_target            # 检测到靶心
bool has_rune_fan               # 检测到扇叶
bool has_active_target          # 检测到激活靶心
bool valid_pnp                  # PnP 求解成功
bool is_valid_group             # RuneGroup 组合验证通过
bool has_target                 # 是否有有效目标（ BuffData.has_target 的副本）

# === 检测计数（uint8）===
uint8 raw_centers               # 原始检测中心数
uint8 raw_targets               # 原始检测靶心数
uint8 raw_fans                  # 原始检测扇叶数
uint8 filtered_centers          # 滤波后中心数
uint8 filtered_targets          # 滤波后靶心数
uint8 filtered_fans             # 滤波后扇叶数
uint8 matched_combos            # 成功匹配的组合数
uint8 tracker_count             # 当前追踪器数量
uint8 active_target_count       # 已激活靶心数量
uint8 vanish_count              # 连续掉帧计数

# === 角度与运动（float32）===
float32 current_angle           # 当前观测角度 (rad)
float32 predicted_angle         # 滤波器预测角度 (rad)
float32 angle_speed             # 当前角速度 (rad/s)

# === 3D位姿（geometry_msgs）===
geometry_msgs/Pose cam_pose     # 相机坐标系位姿
geometry_msgs/Pose gyro_pose    # 陀螺仪坐标系下最后一次有效位姿
geometry_msgs/Point center_gyro # 陀螺仪系估计的 R 中心位置
bool center_estimation_valid    # 中心估计是否有效

# === 滤波与逻辑（bool + uint8）===
bool filter_converged           # 滤波器是否收敛
bool target_switched            # 本帧是否发生靶心跳变
uint8 center_calibration_count  # 串口已收集中心点数 (0-40)

# === 图像坐标（float32，辅助调试图形 overlay）===
float32 center_image_x          # R 中心图像 x
float32 center_image_y          # R 中心图像 y
float32 active_target_image_x   # 激活靶心图像 x
float32 active_target_image_y   # 激活靶心图像 y
float32 image_radius            # 图像平面旋转半径 (像素)

# === 异常标记（bool）===
bool extreme_pose_rejected      # 因极端位姿被拒绝
bool roll_correction_applied    # 应用了 roll 修正

# === 人可读诊断文本 ===
string[] rejection_reasons      # 调试：本帧被拒绝的原因列表
