# Heavy 双臂视觉装配

`gkd_arm_vision_27` 按战队 `gkd_vision_26` 的 C++17、CMake、YAML 和目录习惯组织，独立构建。`heavy_core` 包含视觉伺服和装配状态机，可脱离 Python 和 MuJoCo 运行。`heavy_sim` 把控制器接入 [MuJoCo 双臂窗口](mujoco_scene/assembly_app.py)。命令行程序 `heavy` 仅做图片和视频的离线定位、逆解与轨迹预检。两个入口都不会访问电控、相机设备或电机。

独立程序 `heavy_udp` 用 UDP 接收八个实测关节角，结合双码图像发送八个目标角。运行 `python3 tests/udp_loopback.py` 可以在构建后用模拟电控验证整个收发流程。电控对接请看 [双臂关节角 UDP 接口](UDP.md) 和 [地址配置](configs/gkdheavy.yaml)。原仿真窗口和离线程序不会启动 UDP 通信。

## 在仿真里使用

在项目根目录运行 `./run_heavy.sh`，脚本会增量编译 C++ 控制器，再使用 `mujoco_scene/.venv` 中的 Python 打开调试窗口。编译后也可以双击 [启动机械臂调试.command](mujoco_scene/启动机械臂调试.command)。窗口顶部显示 `Heavy / MuJoCo / C++` 时，C++ 负责双码定位、连续跟随、八关节逆解与限速、轨迹和完整装配流程。

1. 保持「视觉跟随」开启，选择「双圆槽」，左拖平移移动端，右拖调整偏航。
2. 观察右侧是否识别两张码，确认两臂都悬停在槽口上方。点「模拟遮挡」可检查丢码保持和恢复。
3. 点「只吸起」检查抓取，悬停后可点「继续装配」。点「自动装配」可一次完成入槽、吸合、抬升、搬运、安装和撤臂。空格键暂停或继续。

`HEAVY_ARM_BACKEND=auto` 是默认值。编译产物存在时加载 C++，未构建时使用原 Python 算法。设置 `cpp` 可以强制要求 C++，加载失败会报错。设置 `python` 可以运行原算法。`HEAVY_ARM_BUILD` 可以指定动态库所在目录，默认是 `build`。

## 构建与离线回放

需要 C++17、CMake 3.16 及以上、OpenCV 4.7 及以上的 4.x 版本、Eigen3、yaml-cpp 和 fmt。预设还需要 CMake 3.21 及以上和 Ninja。这里的 OpenCV 是 C++ 开发库，Python 的 `cv2` 包用于仿真侧。

```sh
cmake --preset dev-release
cmake --build --preset dev-release -j 4
ctest --preset dev-release
./build/heavy configs/gkdheavy.yaml mujoco_scene/preview/assembly/head_camera_rgb.png
```

用 `dev-debug` 预设构建调试版，产物位于 `build-debug/`。没有 Ninja 时可以在新的构建目录使用普通 CMake 命令。

```sh
cmake -S . -B build-local -DCMAKE_BUILD_TYPE=Release
cmake --build build-local --parallel 4
(cd build-local && ctest --output-on-failure)
```

将最后一个图片参数换成未经裁剪的视频即可逐帧回放。默认读取仿真相机参数，回放实拍图像时使用 `./build/heavy --real configs/gkdheavy.yaml frame.png`。`heavy` 向标准输出写 CSV，字段依次为帧号、视频时间、移动端原点 XYZ、偏航、左臂和右臂各四个悬停关节角。长度单位为米，时间单位为秒，角度单位为弧度。视频时间取自解码器。未通过双码几何检查或轨迹预检的帧会在标准错误中说明原因，无有效帧时退出码为 2，文件或配置错误时为 1。

## 代码入口

| 位置 | 职责 |
| --- | --- |
| [src/heavy.cpp](src/heavy.cpp) 和 [io/camera.cpp](io/camera.cpp) | 读取 OpenCV BGR 文件帧、调用各模块、输出结果 |
| [src/heavy_udp.cpp](src/heavy_udp.cpp) 和 [io/arm_udp.hpp](io/arm_udp.hpp) | 通过 UDP 收发关节角，调用 C++ 视觉跟随控制器 |
| [tasks/vision/marker_detector.cpp](tasks/vision/marker_detector.cpp) | 区分仿真 RGB 与离线 BGR，检测 ArUco 双码，使用 IPPE 和 LM 求单码位姿 |
| [tasks/vision/pose_solver.cpp](tasks/vision/pose_solver.cpp) | 使用相机到基座的变换，校验双码高度与间距，对去畸变后的八个角点联合优化 XYZ 与偏航 |
| [tasks/vision/visual_servo.cpp](tasks/vision/visual_servo.cpp) | 按仿真时钟以 20 Hz 跟踪两槽，确认稳定、判断帧时效，失去目标时保持并重新对齐 |
| [tasks/arm/kinematics.cpp](tasks/arm/kinematics.cpp) | 根据两侧槽心和各自的肩部、连杆、末端偏移求逆解，拒绝不可达和越限目标 |
| [tasks/arm/joint_reference.hpp](tasks/arm/joint_reference.hpp) | 每 2 ms 根据最大关节速度同步推进八个关节的参考角 |
| [tasks/assembly/trajectory.cpp](tasks/assembly/trajectory.cpp) | 对七段轨迹分别采样 21 次做可达性预检，入槽时接受更新的视觉位姿 |
| [tasks/assembly/assembly.cpp](tasks/assembly/assembly.cpp) | 管理装配阶段、暂停、只吸起、异常停止、双臂吸合与车端交接 |
| [io/simulation.h](io/simulation.h) 和 [heavy_native.py](mujoco_scene/heavy_native.py) | 通过 C 接口与 ctypes 在 C++ 和 Python 之间传递图像、观测、反馈和指令 |
| [heavy_backend.py](mujoco_scene/heavy_backend.py) 和 [assembly_scene.py](mujoco_scene/assembly_scene.py) | 从 MuJoCo 读取相机外参、关节和接触反馈，执行控制器指令，模拟磁力 |
| [assembly.py](mujoco_scene/assembly.py) 和 [arm_scene.py](mujoco_scene/arm_scene.py) | 提供 Python 对照控制器和双臂仿真环境 |

## 控制流程

[heavy::Controller](tasks/controller.hpp) 是视觉跟随和仿真共用的入口。保留同一个控制器实例，调用 `needs_frame(event, now)` 判断当前是否需要图像，再用 `update(event, feedback, frame)` 传入 RGB 图像或已检测的标记。内部的 `assembly::Assembly::step` 根据观测和反馈返回 `Command`。`target` 为空时没有新目标，不能将其当作八个零角。

仿真先 `Reset`，再通过 `Follow` 跟随、`Manual` 手动调节、`Start` 自动装配或 `LiftOnly` 只吸起。`TogglePause` 切换暂停。每次 `Tick` 更新关节和接触反馈。时间统一用同一单调时钟的秒数，长度用米，角度用弧度。未设置的执行器指令保持原状态。

- 从跟随到双臂吸合前，目标来自头部相机。连续两帧有效才开始跟随。两槽漂移不超过 0.8 mm、关节偏差不超过 0.10°，稳定至少 0.25 s 后才入槽。拖动期间禁止下插。
- 入槽时若丢码，先停止吸引并保持，重新确认两帧后沿原槽退出。任一槽相对入槽起点偏移超过 1.3 mm 也会退回重对。自动取件时若有效位姿的时间戳缺失、重复、乱序、超前或已满 50 ms，控制器停止并提示错误。检查图像来源后点「重新装配」。
- 只有新鲜观测、两侧深度、偏心、法向、间隙和吸力都满足条件，才锁定双臂。吸合后按规划轨迹搬运，依据关节和仿真物理反馈交接。车端尚未固定时保留双臂吸合，两臂均退出槽口至少 8 mm 才允许接收座回收。

## 标定与适用范围

[gkdheavy.yaml](configs/gkdheavy.yaml) 设置重投影误差、双码几何误差和悬停高度。`hover_m` 从吸合面起算，默认 48 mm，对应槽口上方约 33 mm。相机固定在头部，当前模型假设部件水平，使用 `DICT_4X4_50` 的 17、27 号标记。若有重复 ID 或丢失任一张码，当前观测就不能用于装配。车体坐标为 X 向右、Y 向前、Z 向上，矩阵按行存储，`T_base_camera` 将相机坐标转换到车体基座坐标。

### 海康相机

配置沿用 `gkd_vision_26` 每台机器人一份 YAML 的结构。重装使用海康 MV-CS016-10UC，标称分辨率 1440 × 1080，像元尺寸 3.45 μm，镜头焦距 6 mm。`camera_name`、`exposure_ms`、`gain`、`vid_pid` 取自战队 `main` 分支 `c47fd2a` 的步兵、英雄和哨兵共同配置。2 ms 曝光和 16.9 增益仅供采集端参考。当前 OpenCV 入口会请求指定的图像宽高，尚未集成海康 MVS SDK，不会向设备写入曝光和增益。

`calibration_reference` 保留 `gkd_vision_26` 的 `configs/calibration.yaml` 中的棋盘参数、旋转矩阵、内参和畸变。`main` 的 `c47fd2a` 和 `heavy` 的 `d1470d3` 中该文件内容一致，但无法据此确认相机和镜头与本机匹配。该记录仅供核对，控制器不会读取它来解算部件位姿。

实机入口 `heavy --real` 和 `heavy_udp --camera` 读取同一文件的以下顶层字段。实测前保留 `null`，程序会在处理实拍图像或打开设备之前提示缺失的字段。

| 字段 | 填写内容 |
| --- | --- |
| `width`、`height` | 标定时使用的原图宽高，单位为像素 |
| `camera_matrix` | 9 个数，按行填写 `[fx, 0, cx, 0, fy, cy, 0, 0, 1]` |
| `distort_coeffs` | OpenCV 畸变参数 `[k1, k2, p1, p2, k3]` |
| `T_base_camera` | 头部锁定在标定位时，相机到双臂基座的 4 × 4 变换矩阵，按行填写 16 个数，平移单位为米 |

### 仿真与机构参数

仿真窗口从当前场景读取固定标定、标记布局、关节限位和机械几何。离线回放和 `heavy_udp --image` 使用 `mujoco` 段的仿真相机快照。实机与仿真回放共用顶层标记和机构参数，实车使用前还需核对连杆尺寸、关节限位、零位及正方向。

修改 CAD、仿真机位或标记布局后，在项目根目录导出并比对快照。

```sh
mujoco_scene/.venv/bin/python mujoco_scene/heavy_backend.py > build/scene-snapshot.txt
sed -n '/^mujoco:$/,$p' configs/gkdheavy.yaml | diff -u - build/scene-snapshot.txt
```

核对差异后只更新 `mujoco:` 及其下方需要变更的字段。导出内容不包含海康实机、UDP 和视觉阈值，不能用它覆盖整个配置文件。离线轨迹检查验证采样点的逆解和关节限位，碰撞和吸合在仿真中另行验证。

## 回归测试

`ctest --preset dev-release` 中的 [heavy_assembly_test](tests/assembly_test.cpp) 直接向 C++ 控制器注入观测和反馈，检查跟随、失锁重对、时间戳、暂停、关节限速、吸合失败和车端交接等行为，不需要运行仿真窗口。

以下命令从项目根目录开始。输出保存在构建目录，原先的演示文件会保留。

```sh
cd mujoco_scene
.venv/bin/python verify_heavy_arm.py
HEAVY_ARM_BACKEND=cpp .venv/bin/python verify_assembly.py --out ../build/regression
QT_QPA_PLATFORM=offscreen HEAVY_ARM_BACKEND=cpp .venv/bin/python verify_assembly.py --follow --out ../build/regression
```

`verify_heavy_arm.py` 在相同图像上比较两种定位算法，随后给两种轨迹算法相同的目标位姿，比较 1,323 组八关节角。`verify_assembly.py` 覆盖 405 个摆位、19 组完整装配与异常中断，`--follow` 检查窗口拖动、偏航、连续跟随、停止和遮挡恢复。打开 `trials.csv` 查看各次装配，打开 `follow.csv` 查看动态跟随偏差。
