# 子弹剩余发送数，空中机器人以及哨兵机器人发送，1Hz 周期发送
# 命令码: 0x0208
# 数据段长度: 6
uint16 bullet_remaining_num_17mm # 17mm 子弹剩余发射数目
uint16 bullet_remaining_num_42mm # 42mm 子弹剩余发射数目
uint16 coin_remaining_num # 剩余金币数量
uint16 projectile_allowance_fortress #堡垒增益点提供的储备17mm弹丸允许发弹量,该值与机器人是否实际占领堡垒无关

