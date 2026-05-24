uint8 head         #固定包头
float32 move_fb    #前正后负
float32 move_lr    #右正左负
bool scan          #是否扫描模式
bool gyro          #是否陀螺模式
bool is_follow
bool has_target    #是否有目标
bool can_attack    #是否可以攻击
float32 delay      #延时(ms)
float32 gun_yaw    #枪管水平方向误差(角度)
float32 gun_pitch #枪管垂直方向误差(角度)
float32 distance
uint8 crc          #CRC8校验