# GKD 重装双臂视觉装配

固定在头部的相机观察移动端上的两张 ArUco 码。C++ 控制器根据图像和八个实测关节角，计算双臂对准两侧圆槽所需的八个目标角。移动端在平台上平移或转动时，双臂会跟随新的槽口位置。

**电控对接**看 [UDP 协议](heavy_arm/UDP.md) 和 [端口配置](heavy_arm/configs/udp.yaml)　·　**调试算法**看 [C++ 控制器](heavy_arm/README.md)　·　**运行仿真**看 [MuJoCo 操作说明](mujoco_scene/README.md)

![MuJoCo 中移动端在平台上平移和转动，双臂末端持续跟随左右圆槽](mujoco_scene/preview/assembly/follow.gif)

| 入口 | 输入 | 输出与用途 |
| --- | --- | --- |
| `heavy` | 相机原图或视频文件 | 输出部件位姿和悬停关节角 CSV，适合离线检查标定与逆解 |
| `heavy_udp` | OpenCV 相机或联调图片，以及电控发来的八个实测角 | 通过 UDP 返回双臂跟随目标角，最多 20 Hz |
| `heavy_sim` + MuJoCo | 仿真相机、关节和接触反馈 | 跟随、入槽、吸合、抬升、装到车端和撤臂 |

**完整装配目前在 MuJoCo 中验证。** UDP 只传关节角，视觉端负责跟随到两槽上方。电控负责电机闭环、限速、通信超时、云台锁定和电磁铁。机械臂程序独立构建，不需要安装 `GKD_Control`。

## 先在本机跑通一次

需要支持 C++17 的编译器、CMake 3.21 及以上、Ninja、OpenCV 4.7 及以上的 4.x C++ 开发库、Eigen3、yaml-cpp 和 fmt。UDP 接口使用 POSIX 套接字。Python 3.8 及以上可运行回环测试，只用标准库。下方命令均从仓库根目录开始。

```sh
cd heavy_arm
cmake --preset dev-release
cmake --build --preset dev-release -j 4
ctest --preset dev-release
```

配置时能找到 Python 和仓库中的测试图时，CTest 应运行 5 项测试，覆盖定位和逆解、装配状态机、图片回放、UDP 传输和跟随回环。无需连接电机或相机。

```sh
# 对同一张头部相机图分别做离线解算和 UDP 联调
cd heavy_arm
./build/heavy configs/heavy.yaml ../mujoco_scene/preview/assembly/head_camera_rgb.png
python3 tests/udp_loopback.py
```

离线输出的最后八列是左右臂悬停角。回环脚本会启动 C++ 视觉进程，使用本机临时端口模拟电控，比较回包中的八个角与离线结果，并测试反馈中断和恢复。

## 电控如何对接

使用 [configs/udp.yaml](heavy_arm/configs/udp.yaml) 的默认值时，两个进程运行在同一台机器上。电控绑定 `11551` 后周期发送实际角，建议联调时使用 100 Hz。视觉只在产生有效目标时发包，电控可独立接收，不用逐包等待。

| 数据方向 | 默认源地址 | 默认目的地址 |
| --- | --- | --- |
| 八个实际关节角 | 电控 `127.0.0.1:11551` | 视觉 `127.0.0.1:11553` |
| 八个目标关节角 | 视觉 `127.0.0.1:11553` | 电控 `127.0.0.1:11551` |

两个方向都是 **32 字节、小端 `float32[8]`、弧度**，顺序为 `L_J1 L_J2 L_J3 L_J4 R_J1 R_J2 R_J3 R_J4`。每侧依次为基座回转、肩、肘、腕。报文不含时间戳或序号，当前无法根据报文判断采样时刻和乱序。

首次跟随、反馈中断或丢码后，控制器需要连续两次有效观测才发目标。没有新反馈或无法定位时不发送目标包。跨机配置、收发端口分离、测试向量与启动参数见 [UDP 协议](heavy_arm/UDP.md)。

## 在 MuJoCo 里移动部件

在有图形环境的机器上，使用 Python 3.13 创建仿真环境。仓库已经包含运行双臂场景所需的网格和场地，首次使用无需重新解析 SolidWorks 文件。

```sh
python3.13 -m venv mujoco_scene/.venv
mujoco_scene/.venv/bin/python -m pip install -r mujoco_scene/requirements.txt
./heavy_arm/run_heavy.sh
```

1. 选择「双圆槽」，保持「视觉跟随」开启。左拖移动部件，右拖调整偏航，观察末端是否跟住两侧黑色槽口。
2. 点击「模拟遮挡」，移动部件后再解除遮挡，观察双臂重新对齐。
3. 松开鼠标，点击「只吸起」检查入槽和抬升，或点击「自动装配」完成车端交接。空格暂停或继续。

![左图为槽内磁铁，中图为两臂入槽，右图为车端固定后撤臂](mujoco_scene/preview/assembly/socket_sequence.png)

[完整装配录像](mujoco_scene/preview/assembly/assembly.mp4) · [跟随采样记录](mujoco_scene/preview/assembly/follow.csv) · [装配试验记录](mujoco_scene/preview/assembly/trials.csv)

## 标记和相机

![移动端双码位置、固定头部相机安装位和相机画面](mujoco_scene/preview/assembly/head_and_markers.png)

- [A4 打印版](output/pdf/Heavy_ArUco_17_27_A4.pdf) · [双码 PNG](output/aruco/ArUco_17_27_146x48mm.png) · [单张 17](output/aruco/ArUco_17_48mm.png) · [单张 27](output/aruco/ArUco_27_48mm.png)
- 装配场景使用 `DICT_4X4_50`。沿车体 X 正方向依次为 ID 17 和 27。按实际尺寸打印，关闭适应纸张，核对黑码外边长 **36 mm**、白底边长 **48 mm**、两码中心距 **98 mm**。标记贴在横板中部，外侧圆槽留给机械臂。
- 两张码须同时可见。当前算法假设移动端水平，估计 XYZ 和偏航。装配时头部应锁定在相对机械臂基座的标定位，视觉端使用固定外参，无需接收 IMU。
- [mujoco.yaml](heavy_arm/configs/mujoco.yaml) 保存仿真标定。实机需另测镜头内参与畸变、相机到基座外参、机械尺寸及各关节零位和正方向。`--camera` 支持 OpenCV 可直接打开的设备，海康 MVS SDK 尚未集成。仿真记录不能作为实车精度指标。

## 代码入口

| 要修改的功能 | 位置 |
| --- | --- |
| C++ 单帧输入、关节反馈和目标角 | [Controller](heavy_arm/tasks/controller.hpp) · [Feedback 与 Command](heavy_arm/tasks/assembly/assembly.hpp) |
| 双码检测、位姿解算和连续跟随 | [视觉模块](heavy_arm/tasks/vision/) |
| 双臂逆解和装配轨迹 | [运动学](heavy_arm/tasks/arm/kinematics.cpp) · [装配状态机](heavy_arm/tasks/assembly/assembly.cpp) |
| UDP 收发和视觉循环 | [ArmUdp](heavy_arm/io/arm_udp.hpp) · [主程序](heavy_arm/src/heavy_udp.cpp) |
| 仿真场景和控制器接入 | [场景与物理反馈](mujoco_scene/assembly_scene.py) · [仿真适配](mujoco_scene/heavy_backend.py) · [C++ 动态库接口](mujoco_scene/heavy_native.py) |

原始 CAD、实拍视频、开发机虚拟环境和私有底盘依赖不在仓库中。可选的整车驾驶和越障功能需要另行准备外部项目，详见 [驾驶环境说明](mujoco_scene/README.md)。
