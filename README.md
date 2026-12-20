# GKD 重装双臂视觉装配

`gkd_arm_vision_27` 是 GKD 重装机器人的双臂视觉控制与仿真项目。机器人用两只机械臂末端的电磁铁吸起平台上的可拆卸部件（移动端），再把它装到车身的固定座上。

取件前，即使移动端在平台上平移或转动，双臂也能跟随两侧圆槽。头部相机拍摄移动端上的两张 ArUco 码，C++ 控制器用 OpenCV 估计部件的位置和偏航角，再结合左右臂各 4 个关节的实测角度，计算 8 个目标关节角。

[使用指南](GUIDE.md) · [C++ 控制器](CONTROLLER.md) · [UDP 通信协议](UDP.md) · [MuJoCo 仿真说明](mujoco_scene/README.md)

## 自动装配演示

[![MuJoCo 仿真中，双臂吸合移动端，将其抬升并送入车身固定座，待固定后撤臂](mujoco_scene/preview/assembly/pickup-to-install.webp)](mujoco_scene/preview/assembly/pickup-to-install.mp4?raw=true)

点击画面可查看 MP4。片段从两侧电磁铁吸合开始，展示抬升、搬运、车端固定和双臂撤回的全过程。

**完整装配流程已在 MuJoCo 中验证。** 当前 UDP 接口只用于视觉跟随。视觉端发送目标关节角，让左右臂分别悬停在两个圆槽上方。电控负责电机闭环、限速、故障处理、头部锁定和电磁铁控制。实车自动装配尚未验证。

## 快速开始

### 编译与测试

准备支持 C++17 的编译器、CMake 3.21 及以上、Ninja、OpenCV 4.7 及以上的 4.x C++ 开发库、Eigen3、yaml-cpp 和 fmt。UDP 使用 POSIX 套接字。安装 Python 3.8 及以上即可运行回环测试。双臂工程可独立构建，无需底盘仓库。

```sh
git clone https://github.com/ShengwenFu/gkd_arm_vision_27.git
cd gkd_arm_vision_27
cmake --preset dev-release
cmake --build --preset dev-release -j 4
ctest --preset dev-release
```

正常情况下会运行 6 项测试，覆盖相机配置隔离、视觉定位与逆解、装配状态机、图片回放、UDP 传输和跟随回环。测试使用仓库内的相机图像和模拟电控，无需连接实车。

### 在 MuJoCo 中试一次装配

在有图形界面的机器上，从仓库根目录执行以下命令。前两行只需在首次配置仿真环境时运行。

```sh
python3.13 -m venv mujoco_scene/.venv
mujoco_scene/.venv/bin/python -m pip install -r mujoco_scene/requirements.txt
./run_heavy.sh
```

1. 选择「双圆槽」并打开「视觉跟随」。按住鼠标左键拖动移动端，右键拖动改变偏航，观察两臂末端跟随槽口。
2. 点击「模拟遮挡」，移动部件后点击「解除遮挡」，观察双臂重新定位并对齐。
3. 松开鼠标，点击「自动装配」。双臂对准后插入圆槽，吸起移动端并送到车身固定座。按空格可暂停或继续。

### 离线解算与 UDP 联调

编译完成后，可以用同一张头部相机图像检查两种输出。第一条命令打印 CSV，最后 8 列是双臂悬停目标角。第二条命令模拟电控发送关节反馈，核对 UDP 返回的角度，并检查断流和恢复。

```sh
./build/heavy configs/gkdheavy.yaml mujoco_scene/preview/assembly/head_camera_rgb.png
python3 tests/udp_loopback.py
```

`heavy_udp` 默认在本机 `11553` 端口接收电控发来的实际关节角，向电控的 `11551` 端口返回目标角，最高 20 Hz。两个方向每包均为 32 字节，按左臂 J1–J4、右臂 J1–J4 的顺序传输 8 个小端 `float32`，单位为弧度。端口可在 [configs/gkdheavy.yaml](configs/gkdheavy.yaml) 中修改，收发条件见 [UDP 协议](UDP.md)。

## 配置与相机标定

所有双臂运行参数集中在 [configs/gkdheavy.yaml](configs/gkdheavy.yaml)，包括视觉阈值、UDP 地址与端口、海康相机、标记布局、机械臂几何和关节限位。`heavy` 和 `heavy_udp` 都只需传入这一份配置。

| 使用场景 | 相机参数来源 |
| --- | --- |
| MuJoCo 交互窗口 | 从当前场景读取相机和机构参数 |
| `heavy` 默认回放、`heavy_udp --image` | 配置内的 `mujoco` 仿真相机快照 |
| `heavy --real` 回放实拍图、`heavy_udp --camera` | 配置顶层的实机内参、畸变和相机到机械臂基座的外参 |

`calibration_reference` 保存了 `gkd_vision_26` 的原始标定记录，尚未确认对应这台重装。实机入口要求填写本机的 `camera_matrix`、`distort_coeffs` 和 `T_base_camera`，缺项时会提示具体字段。海康采集设置和标定方法见 [控制器说明](CONTROLLER.md#标定与适用范围)。

当前算法假设头部保持在标定位，移动端保持水平，取件时两张标记都在相机视野内。使用 [ArUco 标记打印页](output/pdf/Heavy_ArUco_17_27_A4.pdf) 时请选择实际尺寸打印。字典为 `DICT_4X4_50`，沿车体 X 正方向依次放置 ID 17 和 27，黑码边长 36 mm，中心距 98 mm。

## 项目结构

| 目录 | 主要内容 |
| --- | --- |
| [src/](src/) | 离线解算程序 `heavy` 和视觉跟随程序 `heavy_udp` |
| [tasks/](tasks/) | [控制器入口](tasks/controller.hpp)，协调图像、关节反馈和控制指令 |
| [tasks/vision/](tasks/vision/) | ArUco 双码检测、位姿解算和连续视觉跟随 |
| [tasks/arm/](tasks/arm/) | 双臂逆运动学与八关节同步限速 |
| [tasks/assembly/](tasks/assembly/) | 装配轨迹规划、吸合判断和装配状态机 |
| [io/](io/) | 图像输入、UDP 收发和 MuJoCo 的 C++ 接口 |
| [configs/](configs/) · [tools/](tools/) | 算法、标定、通信配置及其读取工具 |
| [mujoco_scene/](mujoco_scene/) | 机器人模型、物理仿真、交互窗口和装配验证 |
| [tests/](tests/) | C++ 单元测试和 UDP 回环测试 |
| [output/](output/) | 可打印的 ArUco 标记文件 |
