# Bayer格式图像消息(必须要在一个进程才可以使用)
std_msgs/Header header # 接收的时间戳
uint64 ctime    # 相机时间戳
uint8 type      # 像素颜色格式 (0~2bit = 格式, RG,GB,GR,BG), (3~7bit = 位深-1)
uint32 height   # 图像高度
uint32 width    # 图像宽度
uint64 data     # 数据指针
