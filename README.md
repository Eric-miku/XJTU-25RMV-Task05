# 装甲板检测与识别系统

## 项目结构
```
~/unit/src/
├── armor_process/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/
│   │   └── armor_process/
│   ├── src/
│   ├── number/
│       └── infer.py
├── hikvision_mvs_camera/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/
│   │   └── hikvision_mvs_camera/
│   │       └── hikvision_mvs_node.h
│   │       └── hikvision_wrapper.h
│   ├── src/
│       └── hikvision_mvs_node.cpp
│       └── hikvision_wrapper.h
│   └── videos/
│       └── blue_2.mp4
```

# 项目待优化
- 提神数据集的精度或换用更复杂的神经网络，提升数字识别的准确率
- 更改待识别区域在不同语言之间的传递方式，提升每一帧的处理速度
- 使用并行处理的方式，或更改话题协议，减少栈中积累的图片数量以减少延迟
- 采用新的方式处理图片，以减少灯条光晕的影响

# 项目展示
- 已经于10.13日线下验收

# 项目移植
```zsh
cd unit
source /opt/ros/humble/setup.zsh 
colcon build --packages-select armor_process
colcon build --packages-select hikvision_mvs_camera
source install/setup.zsh                      
ros2 launch hikvision_mvs_camera hikvision_camera_launch.py
```
```zsh
cd unit
source install/setup.zsh   
ros2 run armor_process armor_detector_node                 