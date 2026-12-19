# UR5e 工程 C++ 标识符对照

表格覆盖工程内的声明、定义和调用处。两个可执行程序的名称、运行参数和运动参数值保持不变。C++ 入口 `main`、构造和析构函数、第三方 API 与 XML 名称保留原名。

`i` 和 `c` 分别表示 `int` 和 `char`。其余前缀为本工程暂用约定。

| 前缀 | 含义 |
|---|---|
| `v` | 返回 `void` 的函数 |
| `d`、`b`、`z` | `double`、`bool`、`std::size_t` |
| `p`、`pc`、`ppc` | 指针或智能指针、字符指针、字符二级指针 |
| `a` | 数组，后接元素前缀，例如 `ad` 表示浮点数数组，`apc` 表示字符指针数组 |
| `s`、`e` | 结构体或类对象、枚举。引用沿用所引用类型的前缀 |

私有成员变量以 `_` 结尾。

## [apps/01_joint_control.cpp](apps/01_joint_control.cpp)

| 原名 | 新名 |
|---|---|
| `m` | `pModel` |
| `d` | `pData` |
| `controlJoint` | `vControlJoint` |
| `home` | `iHomeKey` |
| `j1` | `iJ1` |
| `travel` | `dTravel` |
| `period` | `dPeriod` |
| `start` | `dStart` |
| `phase` | `dPhase` |

## [studio/main.cpp](studio/main.cpp)

| 原名 | 新名 |
|---|---|
| `m` | `pModel` |
| `d` | `pData` |
| `argc` | `iArgc` |
| `argv` | `ppcArgv` |
| `controlJoint` | `vControlJoint` |
| `test` | `sTest` |
| `self` | `pSelf` |
| `path` | `pcPath` |
| `ec` | `sErrorCode` |
| `config` | `sConfig` |

## [include/arm_sim/simulation.hpp](include/arm_sim/simulation.hpp)

| 原名 | 新名 |
|---|---|
| `sim` | `sSimulation` |
| `model` | `pGetModel` |
| `data` | `pGetData` |
| `reset` | `vReset` |
| `step` | `vStep` |
| `runViewer` | `vRunViewer` |
| `home_` | `iHomeKey_` |
| `model_` | `pModel_` |
| `data_` | `pData_` |
| `actuators_` | `aiActuatorIds_` |
| `period` | `dPeriod` |
| `scene` | `pcScenePath` |

## [src/simulation.cpp](src/simulation.cpp)

| 原名 | 新名 |
|---|---|
| `home_` | `iHomeKey_` |
| `model_` | `pModel_` |
| `data_` | `pData_` |
| `actuators_` | `aiActuatorIds_` |
| `period` | `dPeriod` |
| `scene` | `pcScenePath` |
| `model` | `pGetModel` |
| `data` | `pGetData` |
| `reset` | `vReset` |
| `step` | `vStep` |
| `m` | `pModel` |
| `names` | `apcNames` |
| `offsets` | `adOffsets` |
| `requireId` | `iRequireId` |
| `type` | `eType` |
| `name` | `pcName` |
| `id` | `iId` |
| `error` | `acError` |
| `i` | `zIndex` |
| `phase` | `dPhase` |
| `u` | `dProgress` |
| `s` | `dBlend` |

## [apps/ur5e_sim.cpp](apps/ur5e_sim.cpp)

| 原名 | 新名 |
|---|---|
| `argc` | `iArgc` |
| `argv` | `ppcArgv` |
| `sim` | `sSimulation` |
| `model` | `pGetModel` |
| `data` | `pGetData` |
| `reset` | `vReset` |
| `step` | `vStep` |
| `runViewer` | `vRunViewer` |
| `m` | `pModel` |
| `d` | `pData` |
| `checkMotion` | `vCheckMotion` |
| `start` | `sMotion.adStart` |
| `travel` | `sMotion.adTravel` |
| `steps` | `iSteps` |
| `contacts` | `iContactSteps` |
| `n` | `iStep` |
| `i` | `iJoint` |
| `w` | `sWarning` |
| `error`（回位误差） | `dError` |
| `error`（异常） | `sError` |
| `period` | `dPeriod` |

## [src/viewer.cpp](src/viewer.cpp)

| 原名 | 新名 |
|---|---|
| `sim` | `sSimulation` |
| `model` | `pGetModel` |
| `data` | `pGetData` |
| `reset` | `vReset` |
| `step` | `vStep` |
| `runViewer` | `vRunViewer` |
| `m` | `pModel` |
| `d` | `pData` |
| `scene` | `sScene` |
| `context` | `sContext` |
| `updateCamera` | `vUpdateCamera` |
| `e` | `sEvent` |
| `camera` | `sCamera` |
| `height` | `iHeight` |
| `dx` | `dDx` |
| `dy` | `dDy` |
| `quit` | `sQuit` |
| `window` | `pWindow` |
| `gl` | `pGl` |
| `graphics` | `sGraphics` |
| `options` | `sOptions` |
| `last` | `sLast` |
| `remaining` | `dRemaining` |
| `paused` | `bPaused` |
| `now` | `sNow` |
| `elapsed` | `dElapsed` |
| `viewport` | `sViewport` |
| `event` | `sEvent` |
| `status` | `acStatus` |
