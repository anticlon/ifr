std_msgs/Header header # 接收的时间戳
uint8 head      #帧头0x5C
float32 yaw       #Yaw轴角度数据（绕z轴转动）角度
float32 pitch     #Pitch轴角度数据（绕x轴转动）角度
float32 roll      #Roll轴角度数据（绕y轴转动）角度
bool is_red       #是否是红方
bool use_forecast #是否开启预测
uint8 imu_type  #/陀螺仪坐标系类型
uint8 aim_type  #/自瞄类型
uint8 need_flash#/是否需要刷新自瞄
uint8   crc       #校验
uint16 remain_time
