# GKD Heavy 场地驾驶与双臂仿真

## 对照整车、空车和移动端

双击 **[查看原车总装.command](查看原车总装.command)**，或在机械臂调试窗口点「原车总装」。打开时练习暂停，关闭后恢复原来的进度和暂停状态。

![整车、空车、移动端与橙色平台的四个视图](preview/reference_dec18/overview.png)

| 视图 | CAD 来源 | 可见实例 |
| --- | --- | ---: |
| [整车](preview/reference_dec18/full.png) | `27总装(4).SLDASM` | 455 |
| [空车](preview/reference_dec18/empty.png) | `27总装-没头(2).SLDASM` | 426 |
| [移动端](preview/reference_dec18/module.png) | `移动端.SLDASM` | 25 |

三份文件分别读取，使用 SolidWorks 保存的显示网格和仿真配色。整车和空车切换时保留观察角度与缩放。整车中移动端的 25 个实例与独立文件逐个对应，其中一处显示网格有差异，两个视图分别保留各自源文件的三角面。前一版 `assets/vehicle_27.zip` 仅在原开发机留存供回查。

- [橙色平台](preview/reference_dec18/platform.png)使用空车和独立移动端。车停在 `field.stl` 的橙色平台旁，移动端按显示网格最低点放在台面中央。此处仅展示摆放效果，未计算接触和稳定性。动态练习另用独立移动端网格、游戏磁铁组和简化碰撞体。
- 选「全景」「近景」「正面」「俯视」，或拖动旋转、滚轮缩放、双击复位。默认显示 CAD 自带双臂。点「仿真双臂」可切换为原台架的预备姿态。
- 「视频对照」可隐藏或显示实拍窗口。点「重播」可静音回放，拖动进度条或选中进度条后按左右方向键逐帧查看。点「完整画面」取消裁剪。缺少本机的 `private_reference/bench.mp4` 时可单独看三维模型。

[新版模型包](assets/vehicle_27_dec18.zip)可独立于原始 CAD 加载。三份原文件归档在本机 `private_reference/2026-12-18/`。重建时安装 `requirements-cad.txt` 的依赖后运行 `.venv/bin/python build_reference.py`，也可在命令末尾给出包含这三份文件的目录。脚本校验文件散列并检查新模型能否加载，然后替换新版模型包。

运行 `QT_QPA_PLATFORM=offscreen .venv/bin/python verify_reference.py --assembly --cad` 检查窗口切换、原始顶点和三角面索引。只验证显示和视频时可省略两个参数。

## 在橙色平台调机械臂

首次使用或更新 **C++ 控制器** 后，在本目录运行 `../heavy_arm/run_heavy.sh`。之后双击原启动脚本即可，窗口顶部标明 `C++` 或 `Python`。C++ 版负责双码定位、视觉伺服、双臂逆解、关节限速和装配状态机。Python 负责仿真图像、物理反馈、执行器读写和窗口显示。构建、参数和回归命令见 [heavy_arm 使用说明](../heavy_arm/README.md)。可用 `HEAVY_ARM_BACKEND=python .venv/bin/python assembly_app.py` 运行 Python 控制器作对照。

双击 **[启动机械臂调试.command](启动机械臂调试.command)**。窗口默认开启「视觉跟随」。车固定在 `field.stl` 东南角的橙色平台前，移动端位于高 403 mm 的台面边缘。独立入口直接运行 [assembly_app.py](assembly_app.py)，无需编译或加载 GKD_Control、越障库和私有底盘模型。从驾驶窗口点击「机械臂」也会打开同一个练习，关闭后返回先前的驾驶状态。

![移动端在台面上往复平移和转动，两只末端持续跟随外侧圆槽](preview/assembly/follow.gif)

| 想做什么 | 操作 |
| --- | --- |
| 移动部件 | 点「双圆槽」，在左侧三维画面按住鼠标左键拖动。按住 Shift 左拖或按住右键左右拖动可调整偏航。拖动范围为车体 X 方向 ±50 mm、Y 方向 −16 至 +14 mm、偏航 ±9°。这些是相对默认摆位的游戏输入范围。 |
| 看双臂跟随 | 点「往复演示」，移动端会在台面上来回运动。再次点击停止，或直接用鼠标接管。松手后双臂继续悬停在外侧两个黑色圆槽上方约 33 mm，中间两个银色孔上方的定位码随移动端一起运动。右下角显示两侧高度和偏心。 |
| 观察识别丢失 | 点「模拟遮挡」遮住相机，在遮挡期间移动部件。双臂保持关节位置，禁止吸合。点「解除遮挡」，等两帧有效图像确认后自动恢复。 |
| 吸取与安装 | 点「只吸起」或「自动装配」，双臂在接近时仍会跟随。按住拖动时不下降，松手并稳定对齐后才开始入槽。从入槽开始锁定鼠标对部件的拖动。选择「只吸起」会在离台后暂停，再点「继续装配」完成车端交接和撤臂。 |
| 看细节 | Alt（Mac 上为 Option）加左拖旋转视角，滚轮缩放，双击恢复全景。可切换到「左槽」「右槽」「安装座」。点「头部相机」查看固定支架，右侧同时显示相机采集的图像。空间方向按车体坐标系标注。 |
| 手动调节 | 关闭「视觉跟随」或点「保持当前位置」，用滑块或数字框调 8 个关节。「双臂预备」返回初始姿态。误差为目标角减实际角。TCP 是吸附面中心，车体系 X 向右、Y 向前、Z 向上。 |
| 暂停与重置 | 空格暂停或继续。取件前可单独点击每组电磁铁模拟断电。「换个摆位」轮换六组预设。「重置」恢复当前预设和两组电磁铁。 |

[29 秒演示录像](preview/assembly/assembly.mp4) · [跟随界面](preview/assembly/follow.png) · [遮挡](preview/assembly/lost.png) · [恢复](preview/assembly/recovered.png) · [抬升](preview/assembly/lift.png) · [交接](preview/assembly/handoff.png) · [完成](preview/assembly/installed.png)

### 模型和视觉的适用范围

![移动端双码、头部相机安装位和头部相机画面](preview/assembly/head_and_markers.png)

- [场景](carrier_scene.py)使用新版模型包的 69 个固定上装实例。原移动端 25 个实例中，20 个随件运动，相机与支架的 5 个实例移到固定头部。原相机下方的台面接触高度由仿真托脚保持。两外槽中心距 340 mm。接收座最终位姿由完整总装中的导向圆锥确定，俯角约 6.21°。每个槽壁用 16 段碰撞体围成，中间留空。外观网格与碰撞体分开，未验证所有 CAD 零件间的干涉。
- [头部相机](preview/assembly/camera_fixed_head.png)装在空车图传模块的 75 × 75 mm 黑色顶板上。支架底端在顶板中心上方 22 mm，镜头下俯 17.5°，这些尺寸和角度为仿真设定。相机外壳、光心和碰撞体固定在车体上。按 6 mm 镜头计算，垂直视场角约为 34.50°。每 50 ms 仿真时间采集一张 [1440 × 1080 RGB 图像](preview/assembly/head_camera_rgb.png)。原车对照、独立台架和单独驾驶场景保持原样。
- [两张 ArUco 码](preview/assembly/marker_locations.png)平贴在横板中央的两个银色孔上方，中心距 98 mm。沿车体 X 方向依次为 ID 17、27，黑码边长暂设 36 mm，每张用 48 × 48 × 0.5 mm 白色底片跨过孔口。两侧黑色圆槽留给机械臂。[C++ 视觉定位](../heavy_arm/tasks/vision/pose_solver.cpp)和 [Python 对照实现](arm_vision.py)使用 OpenCV 提取双码角点，先由 PnP 求初值，再用 8 个角点联合优化 XYZ 与偏航。假设移动端水平，按 CAD 偏移推算左右槽心。取件需要同时看到两张码，尚不支持无标记识槽和任意俯仰、翻滚。鼠标和演示只改变物体摆放。仿真真值用于显示、测试和物理吸合判定，跟随目标由图像确定。
- [视觉伺服](../heavy_arm/tasks/vision/visual_servo.cpp)持续更新两侧目标，[装配状态机](../heavy_arm/tasks/assembly/assembly.cpp)根据[双臂逆解](../heavy_arm/tasks/arm/kinematics.cpp)和物理反馈推进[装配轨迹](../heavy_arm/tasks/assembly/trajectory.cpp)。[关节限速](../heavy_arm/tasks/arm/joint_reference.hpp)每 2 ms 同步推进 8 个关节的参考角，单轴上限 45°/s，MuJoCo 位置执行器提供力矩。取件要求关节误差降至 0.10° 以内且两槽在 0.8 mm 范围内稳定至少 0.25 s。入槽中若丢失标记则停止吸引并保持，恢复后先退回原槽口上方再重新对齐。若任一槽相对入槽起点移动超过 1.3 mm，同样撤回重对。C++ 自动取件时收到过期或重复的位姿帧会停止并报错，检查后可点「重新装配」。
- 双臂吸合后由物理约束带动移动端。先上抬离台，再边抬边向车身收回 30 mm，给偏转后的抬升动作留出臂展。车端交接依靠预设安装位姿、关节反馈和仿真接触状态。相机默认保留吸取前最后一次复核画面，可切到「实时画面」。
- 磁铁数量、位置、吸力、插入深度和质量均为游戏假设。每侧暂设 6 个磁极，面对末端最后 6 mm 内按各自间隙产生一对反向力，单极上限 0.085 N。目标插入深度 14.73 mm，深度误差和偏心各不超过 1.5 mm、总间距不超过 2 mm、法向差不超过 3°，且两组完整时才锁定。每端用两个轴向 `connect` 约束保持，允许绕轴旋转。移动端暂设 160 g。没有模拟真实电磁场、饱和或脱开力。
- 为保持关节限位，练习在车端增加了 **24 mm 滑动接收座**，属于仿真假设。交接前接收座偏差需小于等于 4 mm 和 3°。车端 `weld` 生效且偏差收敛至 1 mm 和 1° 内后释放双臂。两末端均高出槽口至少 8 mm 后接收座才回收，最后相对总装目标复核位置与角度。

### 复测跟随与装配

在 `mujoco_scene` 目录执行以下命令。第一条只需独立机械臂环境，加 `--record` 可用 FFmpeg 重新录制窗口。第二条还会验证与驾驶窗口的切换，需要已构建的驾驶环境。

```sh
QT_QPA_PLATFORM=offscreen .venv/bin/python verify_assembly.py --follow
QT_QPA_PLATFORM=offscreen .venv/bin/python verify_assembly.py --ui
```

新机位在 405 组平移和偏航组合下均能识别两张码，移动端原点的最大定位误差为 0.418 mm，最大偏航误差约为 0.088°。[8 秒往复跟随](preview/assembly/follow.csv)记录了 160 次采样。左右末端与各自槽心的平均水平偏差为 1.48、1.54 mm，最大值为 2.96、3.40 mm。移动中只跟随，等待稳定后再入槽。[19 组静态摆位](preview/assembly/trials.csv)均完成装配，仿真耗时 12.29 至 12.98 秒，最小抬升 87.55 mm。相机、质量、接触和吸合参数均未做实机标定，这些结果仅用于游戏调试。


## 重装驾驶入口

双击 **[启动重装驾驶.command](启动重装驾驶.command)**，在出生区按 **T**。车辆会绕过高台，进入场地中央，转向右侧 200 mm 直边，自动登台、倒车下台，停稳后交回键盘。启动时也可直接执行 `./启动重装驾驶.command --stairs`。

[观看整车往返录像](preview/game/heavy_game.mp4) · [全场俯视](preview/game/field.png) · [机载视角](preview/game/onboard.png) · [下台阶](preview/game/down.png) · [逐帧数据](preview/game/trip.csv)

![整车挂阶，右侧显示 GKD 轮速反馈、IMU 和两条履带的速度](preview/game/climb.png)

## 驾驶和越障

| 操作 | 在游戏里的效果 |
| --- | --- |
| W / S、A / D | 按车头方向前后移动、左右平移，同时按键可斜行 |
| Q / E、R | 按住左转或右转，R 切换自旋 |
| T | 发起台阶往返。平地引导时再按可取消，六自由度越障时再按可暂停或继续 |
| 空格或窗口失焦 | 平地取消指令并刹停，越障过程中暂停求解，再按 T 继续 |
| C、V | C 切换跟车和俯视，V 查看海康相机画面。支持 `--overhead` 和 `--camera` 启动参数 |
| 回到起点 | 退出当前动作，复位车辆和两套控制器的历史数据 |

出生点为 `(4.75, -3.00) m`，车头朝世界 +Y。跟车时拖动旋转、滚轮缩放、双击恢复。自动引导支持出生区、中央通道和两侧外通道，使用固定途经点。平地按驾驶键可接管，遇障或超时会取消引导。越障时只允许暂停、继续、查看和复位。完成后可在落地点再次按 T。当前仅验证了右侧直边的正向登台和沿原边倒退下台。手动撞向任意边缘不会触发攀爬。

## 三部分如何衔接

- 外部仓库 **GKD_Control** 的 Heavy 车型（`sim/heavy.hpp`）处理键盘和引导速度。两个阶段都由同一个 `WheelControl`（`src/chassis/wheel_control.cc`） 实现四轮解算、限幅和公共 `PidPosition`，每 2 ms 根据轮速反馈更新一次。前进时左轮读数为负，右轮为正。界面最后一列是 PID 计算的轮缘力，MuJoCo 还会限制实际输出力矩。使用独立的游戏实例，不启动 Linux 整机线程或设备通信。
- **[平地驾驶](heavy_drive.py)** 保留原来的全向滑移模型，车体有 X、Y、偏航三个自由度。整合版按 13.903 kg 底盘和 5.86 kg 双臂计算，参考底盘的连杆和履带保持静止姿态。四个轮子的转角和八个臂关节随平地模型更新。此模式没有逐个模拟麦轮滚子。
- **[高精度越障](stairs.cc)** 由私有参考项目的 `RobotModel`、`Controller` 和 `kinematics` 提供六自由度车身、四连杆、每侧 48 节独立履带、IMU 和越障阶段。后腿与履带由参考控制器每 10 ms 更新，四轮的原速度伺服已关闭，改由 GKD 输出。物理步长 0.05 ms，每次现场积分。两臂承受重力，由原有八个位置执行器保持预备姿态。为适应新增载荷，游戏把接近和上台履带速度设为 0.60 m/s，GKD 默认增益保持 `125 / 0 / 0`。
- **[模式交接](heavy_game.py)** 在入口处停车，平面位置误差小于 0.1 mm、朝向误差小于 0.0001 rad 后，初始化六自由度求解器。进入时使用固定试验姿态和清空的 PID 历史。上台与下台共用连续物理状态。落地稳定后保留实际位置、姿态、轮相位和臂角，恢复平地控制。两阶段共享同一套整车显示模型和机载视角。视角变化不影响控制时钟。

[场地](assets/field.stl) 的 4,946 个三角面全部用于显示。内场 12 × 8 m，外沿 12.6 × 8.6 m，围墙、高台、挡板、横梁和角块使用分区碰撞体，薄垫和标线仅显示。右侧直边占 `x=1.5…3.5 m, y=0.1…1.0 m`，顶面为 0.20 m。以两套模型的前轮对齐，把原车 +Y 车头旋转到参考车 +X，安装偏移使用 `(0.0135, 0, -0.2158) m`。参考底盘替代原来的固定底盘网格。外壳和相机没有另加质量。质量、安装、摩擦和接触参数均是游戏假设。

## 本机验证

下表从进入六自由度模式开始计时，出生点到入口的引导另需约 13.35 秒仿真时间。录像将引导部分加速三倍，越障部分按仿真原速播放。

| 事件 | 仿真时间 | 判据 |
| --- | ---: | --- |
| 挂阶 | 0.76005 s | 履带接触高台 |
| 登台完成 | 2.48005 s | 前后轮轴高度均约 276.2 mm，进入反向阶段时位置与速度连续 |
| 后轮先落地 | 4.91005 s | 两个后轮已支撑地面，前轮仍在台面 |
| 地面停车完成 | 7.39005 s | 履带反转托住前端，四轮回到地面，护栏未接触 |

无窗口验证额外观察约 0.7 秒，共 4,056 次 GKD 轮速更新，最大闭环约束残差 0.0922 mm。两次本机测试约需 55 至 69 秒计算 8.11 秒仿真。带画面的耗时还受渲染负载影响。所有结果仅适用于此游戏模型。

## 构建、验证及录像

机械臂调试和独立双臂仿真台可以单独运行。只有整车驾驶和涉及驾驶窗口的测试需要外部底盘仓库。默认将 `GKD_Control/` 与 `robot_arm_vision/` 放在同一层，两者独立管理。也可将环境变量 `GKD_CONTROL_DIR` 设为底盘仓库的绝对路径。

首次使用请按[根目录说明](../README.md)准备 `.venv`，驾驶还需单独准备私有依赖。驾驶启动器会编译外部底盘的 `heavy` 目标，然后用 [fusion_build.py](fusion_build.py) 生成整车 XML 和本地适配库。需要 C++23 编译器、Make、CMake 3.21 以上版本以及 [requirements.txt](requirements.txt) 中的依赖。原始 `scene.xml` 和参考仓库均保持独立。

私有来源为 `Nyiuu/heavy-simulation`，锁定提交 `9b00d70c1f670be8cbba1b1a45e104658616ec1f`。本地 `private_heavy/` 和 `.cache/` 均已忽略。换机器时需保留获授权的同版 ZIP。导入器校验 SHA-256 与提交号，只提取模型和所需源码。首次启动默认查找 `~/Downloads/heavy-simulation-main.zip`，也可在下面的构建命令中给 `fusion_build.py` 加 `--archive /本地路径/文件.zip`。

```bash
make -C "${GKD_CONTROL_DIR:-../../GKD_Control}" test-heavy
.venv/bin/python fusion_build.py
QT_QPA_PLATFORM=offscreen .venv/bin/python verify_assembly.py --ui
.venv/bin/python verify_game.py
QT_QPA_PLATFORM=offscreen .venv/bin/python verify_game_ui.py --trip
QT_QPA_PLATFORM=offscreen .venv/bin/python verify_heavy.py --ui
.venv/bin/python verify.py
```

[整车测试](verify_game.py) 生成 `preview/game/trip.csv` 和本地 `.cache/fusion/trip.npy`。执行 `.venv/bin/python record_game.py` 可重新制作录像，需要 FFmpeg 和中文字体。窗口程序不读取这些记录。`verify_game_ui.py` 省略 `--trip` 可快速检查按键、相机、暂停、恢复和复位。`verify_heavy.py` 的速度曲线检查使用原始 30.86 kg 平面测试基线，区别于整合版 19.763 kg 的驾驶模型。

### 可选 Docker 运行

[Compose](compose.yaml) 以只读方式挂载两棵项目目录，编译产物写入容器临时目录。私有代码和模型不会进入构建镜像。需先完成本地私有依赖导入。执行 `docker compose up --build` 后，在本机浏览器打开 `http://127.0.0.1:8080/vnc.html?autoconnect=1&resize=scale`。只验证物理过程可用 `docker compose run --build --rm game verify`。本机未安装 Docker，已检查脚本语法与 YAML，尚未实测 Linux 镜像构建或图形窗口。

## 独立双臂仿真台

双击 **[启动仿真.command](启动仿真.command)** 打开原有工作台。关节单独调节、标记板、ArUco 检测和 PnP 精度评估留在这里。场地驾驶里两臂保持预备姿态，可通过 V 查看机载相机。

![仿真窗口](preview/workbench.png)

## 从这里开始

1. **看整车**。保持「整车外观」开启，点「正面」查看两臂之间的上方总成。拖动场景旋转观察，滚轮缩放，双击恢复视角。外观开关只影响左侧窗口，右侧机载相机始终渲染全部可见几何。
2. **观察遮挡**。默认预备姿态能识别两块板。点「自动演示」，双臂会靠近标记板、收回、回到压缩包保存的装配姿态，再返回预备。靠近时标记被挡住，表格显示 `—`。按空格暂停或继续，点「重置」恢复初始状态。
3. **调节双臂**。青色为左臂，橙色为右臂。拖动任一滑块或直接输入角度，会退出自动轨迹。每臂有四个关节，J4 控制腕部俯仰。点该臂的「末端近景」跟随电磁铁和腕部，再点一次回到整车。近景会在左侧视图中隐藏标记板，机载相机和碰撞计算保持不变。TCP 显示电磁铁吸附面中心的世界坐标，单位为毫米。
4. **调节标记板**。试着改变横向偏移、两板中心间距和前向坐标。可从相机、世界、左右臂基座四个坐标系查看 OpenCV 的估计位置。位置误差为估计中心和仿真真值的三维直线距离。「靠近标记板」使用预录姿态，移动板子后不会自动追随。点「恢复位置」可回到预设布局。
5. **保存数据**。点「保存这一帧」，在 `output/日期_时间_微秒/` 下得到无叠加的 `rgb.png` 和同一仿真时刻的 `frame.json`。其中有相机参数、关节状态、坐标变换、标记四角、位姿估计和误差。`ground_truth` 包含所有标记，`detections` 只包含实际检出的标记。

[双臂安装](preview/arms.png) · [末端近景](preview/magnet.png) · [整车正面](preview/front.png) · [相机原图](preview/camera.png) · [遮挡示例](preview/occluded.png) · [外部视角](preview/overview.png)

## 独立台架的机械臂和电磁铁

![左、右腕部的固定座和电磁铁](preview/wrists.png)

- **安装位置**。保留 `27总装.SLDASM` 的车体、相机和上部外观，按原有两块安装底板对齐 `重装机械臂 (6).zip` 里的 `机械臂.SLDASM`。压缩包只有一套单臂总装，左右使用同一套零件，沿用原车两块底板的方向、340 mm 中心距及左高右低 3 mm 的高度差。旧臂的显示网格与方管端面标记已替换。
- **装配清单**。每侧读取新版总装 92 个可见零件实例，保留 6 个隐藏件的隐藏状态。大臂方管为 50 × 50 × 150 mm，小臂方管为 40 × 40 × 185 mm。采用装配文件内保存的几何与变换，避免混用压缩包内不同版本的独立零件。底盘和相机 197 个实例，上部静态外观 99 个，双臂 184 个，加上两枚独立电磁铁，总计 482 个。为提高渲染速度，显示网格按刚体和材质合并并简化。
- **电磁铁安装假设**。总装里可见的是 `电磁铁固定-3`，没有电磁铁本体的装配配合。另取包中的 `电磁铁.SLDPRT`，直径 25 mm、厚 20 mm。按直径 26 mm、深 19 mm 的座孔同轴放置，背面螺孔朝内，推定吸附面高出座口 **1 mm**。金色用于区分吸附面。两侧均有可见网格、碰撞体和工具坐标系。独立台架只展示几何和接触，场地装配练习额外模拟吸合与释放。
- **关节和坐标**。每臂依次为 J1 回转、J2 肩部、J3 肘部、J4 腕部。默认预备姿态为 `ready`。`cad` 恢复单臂 CAD 保存姿态，左右 J1 均约 −19.34°，其余关节为 0°。J1 为 0° 时机械臂朝车体正前方。末端轴承组随腕部运动，绕吸附面法线的转角固定在保存值。`L_tcp` 和 `R_tcp` 的原点为吸附面中心，局部 +Z 沿吸附面向外，+X 沿腕部转轴。导出数据使用 `ground_truth.T_world_tcp.L` 和 `.R`，关节数组按 `L_J1` 至 `L_J4`、`R_J1` 至 `R_J4` 排列。
- **运动和碰撞**。仿真限位依次为 −65° 至 65°、−85° 至 85°、−100° 至 95°、−95° 至 145°。位置驱动、重力补偿、质量、惯量、摩擦、阻尼、限位和扭矩上限均为仿真假设，未做实机辨识。物理步长 2 ms。`cad` 和 `inspect` 相互切换时经过 `ready`，避免默认布置下的固定座擦碰。碰撞体经过简化，手动调节或移动标记板时仍可能发生干涉。
- **独立台架**。底盘和机载相机固定，上部总成作为静态外观参与渲染和遮挡，没有独立运动或碰撞计算。测试板使用 `DICT_4X4_50`，ID 17 和 27，黑码外边长 66 mm。`assets/geometry.json` 记录了来源文件的 SHA-256、零件分组、安装变换和尺寸。独立台架与独立视觉装配练习均不加载 `heavy` 库，场地驾驶仍使用它。

## 视觉接口

采用海康 MV-CS016-10UC 和用户确认的 6 mm 镜头。按海康机器人《MV-CS016-10UM/UC》规格表的 3.45 μm 像元和 1440 × 1080 分辨率估计，焦距约 1739.13 px，主点取 (719.5, 539.5)，垂直视场约 34.50°。这是无畸变针孔模型。光心沿 CAD 镜头前端的光轴近似偏移 2.5 mm。镜头畸变、曝光、噪声、延时、真实光心和手眼外参均待实测。

世界坐标轴为 X 向右、Y 向前、Z 向上。`optical_cv` 使用 OpenCV 坐标轴，X 向右、Y 向下、Z 向前。`T_A_B` 把 B 系齐次列向量变换到 A 系，平移单位为米，角度状态用弧度。标记坐标原点在黑码中心，X 向右、Y 向上、Z 朝板外。标记面比支架的 Y 坐标小 4.2 mm。预设 `inspect` 下，TCP 在初始标记面前约 46 mm。

从本目录执行下面的 Python 代码即可用自己的算法处理画面。位姿估计只读取渲染像素、内参和标记尺寸，仿真真值用于对照。

```python
from simulation import Bench, Vision

bench = Bench()
with Vision(bench) as vision:
    rgb = vision.render()
    estimates = vision.detect(rgb)
    frames = bench.frames()
    if 17 in estimates:
        T_left_tag = frames['T_base_camera']['L'] @ estimates[17]['T_camera_tag']
        print(T_left_tag[:3, 3] * 1000)  # 左臂基座系，毫米
    bench.move_to('inspect')
    bench.step(1500)  # 3 秒仿真时间
    print(vision.detect(vision.render()).keys())
```

## 检查和重建

```bash
.venv/bin/python verify.py
```

检查涵盖左右臂各 20 组网格在装配姿态下的外包框、两枚电磁铁与固定座的射线命中位置、独立腕部运动、预设姿态切换、外观可见性、遮挡与恢复、五组标记板布局、单板出画以及 PNG 和 JSON 同步。外包框差值只衡量几何转换一致性，实机定位精度需要单独标定。加 `--previews` 会更新双臂、腕部、相机与外部视角图片。`./启动仿真.command --preview preview/workbench.png` 可以重新生成窗口预览。

在新机器上可用 Python 3.13、uv 和支持 OpenGL 的桌面环境安装。已在 Apple Silicon 上测试。

```bash
uv venv --python 3.13 .venv
uv pip install --python .venv/bin/python -r requirements.txt
.venv/bin/python app.py
```

更新场景参数后运行 `.venv/bin/python build_scene.py`，再跑检查。仅当需要从原车总装和机械臂压缩包重新提取显示网格时，才需要以下命令。它们会重新生成 `assets/` 内对应文件和 `scene.xml`。不同版本的总装需先核对实例编号与刚体分组。

```bash
uv pip install --python .venv/bin/python -r requirements-cad.txt
.venv/bin/python cad_extract.py '/实际路径/27总装.SLDASM' '/实际路径/重装机械臂 (6).zip'
.venv/bin/python build_scene.py
.venv/bin/python verify.py
```
