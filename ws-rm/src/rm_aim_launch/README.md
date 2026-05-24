# rm_aim_launch

RobotoMaster 视觉瞄准启动包（步兵/英雄用）。

## 快速开始

```bash
ros2 launch rm_aim_launch auto_aim.launch.py
ros2 launch rm_aim_launch auto_aim.launch.py no_get_no_send:=true
```

## Launch 文件

| 文件                     | 说明                            |
| ------------------------ | ------------------------------- |
| `auto_aim.launch.py`     | 主启动（串口+状态发布+CPU监控） |
| `buff_tracker.launch.py` | 能量机关瞄准                    |
| `save_armor.launch.py`   | 保存装甲板图像用于数据集        |

## 配置

- `config/default.yaml` - 默认参数（勿修改）
- `config/local.yaml` - 用户覆盖（手动创建）

参数优先级：`default.yaml` < `local.yaml` < launch 传入参数

## 节点流

```
相机 -> rm_armor_finder -> rm_armor_processor -> rm_serial_port -> MCU
```

## 依赖

- daheng_camera
- rm_armor_finder
- rm_armor_processor
- rm_serial_port
- rm_gimbal_description
- ifr_watcher

## local.yaml 参数详细解释

### 原始配置（供复制修改）

###下面关于距离、角度参数的单位都是m或者rad#####

```yaml
 rm_processor:
    ros__parameters:
      ekf:
      ####下面是EKF的qr噪声矩阵参数。q越大，结果越相信观测，速度越容易出来，结果越抖；r越大，结果越相信模型拟合出的结果，结果值趋于稳定。####
        r_xyz_factor: 0.01 ##线速度r矩阵
        r_yaw: 0.01 #角速度r矩阵
        sigma2_q_r: 800.0 #半径拟合q矩阵
        sigma2_q_xyz: 1000.0 #线速度q矩阵
        sigma2_q_yaw: 1000.0 #角速度q矩阵
      max_armor_distance: 10.0 #最大有效装甲板距离
      target_frame: odom #世界坐标系名字
      tracker:
        lost_time_thres: 0.3 #0.3 丢失目标时间阈值（秒）
       ###下面的参数是关于，当前几帧观测到的装甲板是否为同一个
        max_match_distance: 0.15 #最大匹配距离
        max_match_yaw_diff: 1.0 #最大匹配角度差
        tracking_thres: 1 #确认跟踪阈值，当前为观测到一帧就开始拟合
  ###下面是rm_serial_port文件夹中代码的参数，涉及到弹道解算，串口参数###
  rm_serial:
    ros__parameters:
      port_name: serial_port
      baudrate: 115200 ##串口波特率
      bytesize: 8  ##串口一帧的大小
      flowcontrol: 0
      tc.v0: 23.0 ##子弹初速度
      tc.min_gyro_thresold: 1.5  ##目标进入小陀螺模式的角速度阈值
      tc.time_delta: -0.1 ##目标为平移运动时，弹道补偿的硬补偿时间，应为最后调整，值越小，预测越超前
      tc.gyro_time_delta: -0.1 ##目标为小陀螺运动时，弹道补偿的硬补偿时间，应为最后调整，值越小，预测越超前
      tc.yaw_speed: 1.6 ##自身云台转动的速度
      parity: 0
      port:  /dev/ttyACM0  ##串口名称
      #port:  /dev/ttyTHS0
      stopbits: 1
      timeout: 500
      yaw_follow: 0.5
      cmd_vel_max: 1.0  ##导航中发送速度的大小，值越大，速度越小。如值为2时，发送速度为1/2。
  ######下面是识别器中的参数#####
  rm_finder:
    ros__parameters:
      val_model_path: /model/model-test/mlp.onnx  ###数字识别的模型文件
      val_label_path: /model/model-test/label.txt ###用于数字识别的标签文件
      val_classifier_threshold: 0.7 ####数字识别模型的置信度  # 代码默认 0.7, [0, 1]
      model_name: model-ifr
      val_debug_show_extra: true
      val_maxAngleDistance: 30.0      # 最大角度差, 超过此值则认为两个灯条轮廓不平行  (代码默认 15, [0, 360])
      val_maxAngleMiss: 10.0         # 灯条中心点连线角度与灯条自身角度的最大允许差值  (代码默认 10, [0, 360])
      val_maxAspectRatio: 50.0       # 灯条轮廓最大长宽比, 过滤过长灯条  (代码默认 50, [1, 100])
      val_maxSizeRatio: 60000.0      # 画面面积/轮廓框面积, 超过此值认为是噪声  (代码默认 60000, [1, 100000])
      val_minAreaSimilarity: 0.2     # 两个灯条轮廓面积相似度阈值, 低于此值不配对  (代码默认 0.8, [0, 1])
      val_minAspectRatio: 2.0        # 灯条轮廓最小长宽比, 过滤过方轮廓  (代码默认 2, [1, 100])
      val_minHeightSimilarity: 0.8   # 两灯条高度相似度阈值, 低于此值不配对  (代码默认 0.8, [0, 1])
      val_minSizeRatio: 4.0          # 画面面积/轮廓框面积, 低于此值认为是非法框  (代码默认 4, [1, 100000])
      val_minWidthSimilarity: 0.35   # 两灯条宽度相似度阈值, 低于此值不配对  (代码默认 0.8, [0, 1])
      val_model_threshold: 0.8       # 数字识别模型输出的置信度阈值  (代码默认 0.8, [0, 1])
      val_rrMaxAngle: 40.0           # 灯条轮廓最大倾斜角度（绝对值, 垂直为0度）  (代码默认 40, [0, 90])
      val_minContourAreaRatio: 0.4   # 轮廓面积占最小外接矩形面积的最小比例  (代码默认 0.6, [0, 1])
      val_submat_threshold_high: 35  # 子图二值化高阈值  (代码默认 35, [0, 255])
      val_submat_threshold_low: 3    # 子图二值化低阈值  (代码默认 3, [0, 255])
      ####下面是装甲板HSV滤色的参数。因为当红蓝方不同时程序已将原始图像进行红蓝对调，所以红蓝两边的值应保持一致。建议用官方装甲板调试，自制板颜色易有色差#####
      val_threshold_cuda_red_hlow: 60    # 红色装甲 H 通道下限  (代码默认 -255, [-255, 255])
      val_threshold_cuda_red_hhigh: 124  # 红色装甲 H 通道上限  (代码默认 255, [-255, 255])
      val_threshold_cuda_red_slow: 43    # 红色装甲 S 通道下限  (代码默认 150, [0, 255])
      val_threshold_cuda_red_shigh: 255  # 红色装甲 S 通道上限  (代码默认 255, [0, 255])
      val_threshold_cuda_red_vlow: 46    # 红色装甲 V 通道下限  (代码默认 50, [0, 255])
      val_threshold_cuda_red_vhigh: 255  # 红色装甲 V 通道上限  (代码默认 255, [0, 255])
      val_threshold_cuda_blue_hlow: 60   # 蓝色装甲 H 通道下限  (代码默认 -255, [-255, 255])
      val_threshold_cuda_blue_hhigh: 124 # 蓝色装甲 H 通道上限  (代码默认 255, [-255, 255])
      val_threshold_cuda_blue_slow: 43   # 蓝色装甲 S 通道下限  (代码默认 150, [0, 255])
      val_threshold_cuda_blue_shigh: 255 # 蓝色装甲 S 通道上限  (代码默认 255, [0, 255])
      val_threshold_cuda_blue_vlow: 46   # 蓝色装甲 V 通道下限  (代码默认 50, [0, 255])
      val_threshold_cuda_blue_vhigh: 255 # 蓝色装甲 V 通道上限  (代码默认 255, [0, 255])
      val_enable_distance_compensation: true  # 启用距离补偿, 远距离时降低阈值  (代码默认 false)
      val_mlp_end_to_end: false              # 是否使用端到端预测  (代码默认 false)
  camera:
  #####下面为相机参数设置######
    ros__parameters:
      camera_info_url: package://daheng_camera/config/MER-131-210U3C.yaml #####相加标定文件
      camera_name: dxi_camera ##相机标定问价中相机的名字
      cvtype: 0
      exposure_time: 4000.0 #曝光时间
      analog_gain: 10.0 #相机增益，可以理解为感光度
      flip: false
      fps: 100.0 #相机采集帧率
      ###下面为相机白平衡的三个参数
      rgb_balance.b: 1.1719
      rgb_balance.g: 1.0000
      rgb_balance.r: 1.4844
      autobalance : true ###海康相机是否开启自动白平衡
      use_sensor_data_qos: true
      use_trigger: -1
    ##此为用于自瞄的云台描述文件名称，不用写.xacro。
  rm_gimbal_description:
    ros__parameters:
      robot: 'rm_2025_SENTRY_7'
```
