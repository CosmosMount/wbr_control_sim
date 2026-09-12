# wbr_control

WBR 的唯一控制器工程。控制器源码位于本项目的 `src/controller/`，
`wbr_control` executable 通过
`robot_sdk::low_state`、`robot_sdk::keyboard_state` 和
`robot_sdk::low_command` 与设备交互；MuJoCo/eCAL 只出现在 transport
adapter，不进入控制算法接口。

控制器只依赖 `robot_sdk`；MuJoCo 工程不参与控制器构建。桌面运行时使用
SDK 的 eCAL transport，嵌入式运行时替换为嵌入式 backend。

目录职责：

```text
include/wbr_control/         控制器全部公开头文件
include/wbr_control/controller/ WBR 控制算法接口
src/controller/              WBR 控制算法实现
src/app/                     进程入口和生命周期
src/config/                  控制参数解析
src/control/                 SDK 状态到 WBR 控制算法的执行桥接
src/input/                   原始键盘到 WBR 输入的映射
src/transport/               SDK 桌面通信 transport
config/robots/               控制器自己的配置
```

构建后直接运行：

```bash
./build/wbr_control -c config/robots/wbr.yaml
```

启动后会在本地 `2000` 到 `2010` 端口中选择一个端口启动实时观测页面，终端会打印实际地址：

```text
visualizer: http://localhost:2000
```

浏览器打开该地址即可查看姿态、命令/里程计、腿部几何、气弹簧/接触力、虚拟力矩和电机力矩曲线。

控制优化的方案依据、生效改动、实验开关和验证边界见
[控制方案优化实施说明](控制方案优化实施说明.md)。默认保留十状态 LQR 和并联 VMC，
加入连续驾驶参考、协调支撑目标、关节可行力分配以及估计/故障修复。

已根据新增 MJCF 接入高度／Roll **MPC + LESO**，并校准杆长、零位、气弹簧几何及电机限幅。
[LESO 与 MPC 接入说明](LESO与MPC接入说明.md) 包含模型、消融结果、复现命令与验证边界。
`config/robots/wbr_mjcf.yaml` 默认以 `shadow` 计算诊断；`advanced_support.mode: active`
启用支撑输出，`mpc_enabled` / `leso_enabled` 可独立开关。原 `wbr.yaml` 默认关闭新模块。
已完成算法回归及 MuJoCo 高度／Roll 测试台验证，完整自由机身平衡仍待验证。

不依赖 SDK/eCAL 的算法回归测试：

```sh
cmake -S . -B build/algorithm-tests -G Ninja -DWBR_ALGORITHM_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/algorithm-tests
ctest --test-dir build/algorithm-tests --output-on-failure
```
