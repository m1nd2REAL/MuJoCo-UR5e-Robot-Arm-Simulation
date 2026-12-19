# UR5e 六轴机械臂仿真

当前场景不含夹爪。控制程序只向仿真模型写入关节目标，不连接实体机器人。

工程内的 C++ 函数、变量和类型前缀见[新旧标识符对照表](CPP_RENAMES.md)。

## 实验 01 · 在 MuJoCo Studio 中控制底座

单关节测试写在 [apps/01_joint_control.cpp](apps/01_joint_control.cpp)。在工程根目录执行以下命令，已编译时可直接运行第二行。

```bash
./studio/build.sh
./build/studio/ur5e_studio
```

[Studio 入口](studio/main.cpp) 将控制函数 `vControlJoint` 注册到模型插件的 `pre_step`，Studio 自己调用 `mj_step` 和渲染画面。初始时从 `home` 关键帧恢复全部关节，随后只写入 `shoulder_pan` 的位置目标。单程转角 `dTravel` 默认为 1 rad，往返周期 `dPeriod` 默认为 4 秒。修改后重新编译并重启测试程序。

在右侧「检查器」中展开「控制」看 `shoulder_pan` 目标，展开「关节」看 `shoulder_pan_joint` 实际位置。空格暂停或继续。单独打开 XML 不会加载 C++ 控制器。

该目标使用本机 `~/.local/src/mujoco-studio-zh-4.2.0` 的双语 Studio 源码和 C++20 构建环境，以及 `~/.local/opt/mujoco-studio-zh-4.2.0/bin` 的资源。编译产物位于 `build/studio/`，不替换已安装的 Studio。

## 六轴往返演示（独立 SDL2 窗口）

在工程根目录执行。依赖 CMake、C++17 编译器、MuJoCo 4.2 和 SDL2 开发包。本机的 MuJoCo 安装路径已加入 CMake 搜索范围，其他位置可通过 `-Dmujoco_DIR=/安装目录/lib/cmake/mujoco` 指定。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/ur5e_sim
```

窗口左上角显示仿真时间、第一关节目标角度和实际角度，角度单位为弧度。空格暂停或继续，暂停后按右方向键前进一个物理步。R 重置到 home，C 恢复默认视角，Esc 退出。鼠标左键拖动旋转视角，右键平移，滚轮缩放。

## 验证运动

```bash
./build/ur5e_sim --headless
ctest --test-dir build --output-on-failure
```

无窗口模式从 home 运行一个 6 秒的完整往返周期。检查每个关节的峰值位移是否超过 0.1 rad、回位误差是否在 0.05 rad 以内，以及仿真时间、异常数值、接触、警告和重置结果。判据针对当前演示轨迹。若改为单关节实验，需同步修改检查条件。

## 代码与模型

- [程序入口](apps/ur5e_sim.cpp) 选择交互演示或无窗口测试。
- [仿真循环](src/simulation.cpp) 读取 home 关键帧，从仿真时间计算五次多项式插值，再写入 ctrl 并调用 mj_step。修改 `adOffsets` 数组可调各关节相对 home 的角度变化量。修改 [dPeriod](include/arm_sim/simulation.hpp) 可调往返总时长。改动 C++ 后需要重新编译。
- [窗口](src/viewer.cpp) 负责画面刷新、时间同步和键鼠操作。
- [场景](models/ur5e/scene.xml) 引用同目录下的 ur5e.xml，调整相机、地面和灯光，省略教程中额外的坐标轴和目标球。仅用 Studio 打开 XML 可以检查模型，运行上述程序才能看到 C++ 控制的自动往返。
- 机械臂本体、网格及 [许可证](models/ur5e/LICENSE) 来自本地 Docs/MuJoCo_Project/model/universal_robots_ur5e。模型使用内置位置伺服，ctrl 的输入为目标关节角。运行时不依赖 Docs 或 Python。
