# 基于 MJCF 的高度／Roll LESO 与 MPC 接入

2026-09-12。新增 MJCF 后，已经具备提取物理参数、核对闭链运动学及运行支撑动力学试验的条件。本次选择 **保留十状态 LQR 平衡环，由高度／Roll MPC 计算左右支撑力，LESO 补偿这两个通道的加速度残差**。这一组合在当前支撑试验中优于单独 MPC 和协调 PD；尚不能称为整车所有工况的最优方案。

原有方案比较与基础修复见 [控制方案优化实施说明](控制方案优化实施说明.md)。此前“缺少 MJCF，暂不接入 MPC/LESO”的条件已经变化，本文记录此次新增实现及验证边界。

## 1. 接入范围与选择依据

`src/controller/support_control.cpp` 实现两路三阶 LESO、四状态线性 MPC 及模式切换，已接入 `chassis_fsm::support()`，能够通过配置直接参与轴向力输出。

| 模块 | 本次处理的任务 | 保留的接口 |
|---|---|---|
| 十状态 LQR | 前后平衡、速度、Yaw、左右腿摆动 | 继续输出轮力矩和虚拟髋力矩 |
| 高度／Roll MPC | 共同高度与横滚跟踪，支撑力与变化率约束 | 输出左右总竖直支撑请求 |
| 两路 LESO | 高度及 Roll 通道的匹配加速度残差 | MPC 仿射预测项，或独立 PD 补偿 |
| VMC 分配 | 气弹簧补偿、轴向力到关节力矩映射 | 保留平衡髋力矩，限制最终关节输出 |
| FSM | 失能、起立、正常支撑、旋转、跳跃和离地 | 新模块只在正常双侧支撑的小角度范围接管 |

MJCF 的存在不等于已经得到可替换 LQR 的全身预测控制器。当前模型仍需要处理闭链约束、浮动机身、轮地接触及不同运动模式。先选择支撑子系统，可以独立核对输入符号、气弹簧作用和关节可行力范围，也能通过开关分别验证 MPC 与 LESO 的贡献。此次没有实现十状态纵向 LESO、全身非线性 MPC 或重新生成原 LQR 增益。

## 2. MJCF 参数与几何修正

源文件为同级工程 `rm26_pnx_wbr_mjcf/mjmodel.xml`，SHA-256：

```text
63b1f6b22ec356bcf28f0f631413874c16a75c6fc644606d3254dfe7838fc0a0
```

| 参数 | 采用值 | 说明 |
|---|---:|---|
| 总质量 | 16.015129 kg | 源模型所有刚体 |
| 支撑质量 M | 15.518916 kg | 排除左右轮刚体质量的近似 |
| 名义 Roll 惯量 Ixx | 0.508544 kg·m² | 高度 0.24 m、腿角 0 的锁定姿态，绕支撑组件质心 |
| 半轮距 b | 0.22455 m | 源模型左右轮轴位置 |
| 两段等效杆长 | 0.21499994 / 0.25400023 m | 从实际闭链几何提取 |
| 左侧电机零位 | −0.08443473 / −0.23404081 rad | 右侧取反；轮零位为 0 |
| 髋／轮电机限幅 | 20 / 5.2 N·m | 同时考虑 joint 和 actuator 的约束 |
| 气弹簧力范围 | 250–385 N | 源 actuator 当前启用值 |
| 气弹簧阻尼 | 4 N·s/m | 与当前模型一致 |
| 气弹簧横向安装间距 | 0.020 m | 纳入弹簧长度计算 |
| 每侧重力前馈 | 76.120284 N | M×9.81/2 |

旧配置的杆长、零位和弹簧安装点不能直接沿用。弹簧 site 的 XML 坐标需要转换到控制器虚拟杆局部坐标；新配置还包含转换后的 `spring_p1`、`spring_p2`。旧配置仍保留，使用新机器人模型应选择 `config/robots/wbr_mjcf.yaml`。

`scripts/extract_support_model.py` 输出的 `config/models/mjcf_support.json` 是源 home 姿态的原始审计记录，其中 Ixx≈0.484003 **不是新配置的运行惯量**。源 home 为折叠姿态，闭链点对残差范数最大约 12.93 mm，不能直接当作站立平衡点。新配置采用约束求解后的 0.24 m 站立姿态惯量。

在高度 0.18、0.24、0.30 m，以及高度 0.21 m／腿角 +0.12 rad、0.27 m／腿角 −0.12 rad 的五个姿态中：

- 闭链与目标位置残差小于 1e−7 m；实际数值约 1e−11 m 或更小。
- 修正后的左右腿长误差小于 2 μm，腿角误差小于 5 μrad。
- 左腿 VMC 雅可比通过被动关节重新闭合后的有限差分核对，最大分量误差小于 1e−4，实际约 1e−6。
- 左气弹簧轴向广义力通过 MuJoCo tendon 虚功核对，误差小于 0.02 N，实际小于 0.001 N。

原始与修正数值、全部关节姿态见 [support_verification.json](tests/artifacts/support_verification.json)。这些是离散姿态的核验，不代表全工作空间标定。

## 3. 模型、约束与运行方式

状态为 `x=[h, dh, roll, droll]`，其中 h 是左右轮轴到髋部竖直距离的平均值，不是整机质心绝对高度。输入 `u=[N_L,N_R]` 是包含气弹簧作用的等效总竖直支撑力：

```text
h_ddot    = (N_L + N_R)/M - g + d_h
roll_ddot = b*(N_L - N_R)/Ixx + d_roll
```

采用固定姿态、小角度、近似平地及缓慢变腿长假设；模型误差、摩擦和未建模运动可能进入 d，因此 LESO 输出不能直接解释为外部力传感器测量。

MPC 默认每 10 ms 求解一次，预测 15 步，共 150 ms；用双积分模型精确零阶保持离散化。代价包含高度、竖直速度、Roll、角速度、相对重力平衡的输入偏差以及输入增量。归一化输入采用 `Mg/2`，状态权重为 `[1600,16,400,4]`，末端权重乘 5，输入及增量权重分别为 0.05、0.10。求解器是固定数组的凝聚 QP／ADMM，配置时进行 Cholesky 分解，运行时平移上次输入序列作初值。

QP 包含左右非负支撑力、上限、变化率和预测共同高度／Roll 约束。每次求解按当前雅可比及 LQR 髋力矩推导轴向力区间，转换为总竖直力区间。预测域中暂时冻结这个区间；每个 1 ms 控制周期再按当前几何限幅，最后经 VMC 分配保证关节力矩限值。

这并不保证未来非线性接触约束、每条腿完整行程、摩擦锥或跳跃状态的可行性。求解残差有容差，接管渐变和最终限幅也会改变预测输入，不能把 QP 约束描述为整车状态的严格不变集证明。

LESO 以 1 kHz 更新，三个连续极点为 −18 rad/s，观测位置并在初始化时使用测得速度。高度与 Roll 扰动估计分别限于 ±3 m/s²、±8 rad/s²。已知输入来自上一拍最终 VMC 关节命令反算的支撑力，加回同一几何下的气弹簧项；缺少有效上一拍输入就复位，不使用未经限幅的请求力。该输入仍是命令估计，执行器跟踪误差交由观测残差体现。

接管要求 NORMAL、使能、非旋转、左右支撑估计均大于 10 N、|Roll|/|Pitch|<0.25 rad、两侧 |alpha|<0.5 rad、|dlen|<0.4 m/s 及当前力区间可行。接触仍使用原状态机的支撑估计，尚未用本次试验替代实机接触标定。失去条件立即复位并返回原支撑控制。健康运行 0.25 s 内渐进引入补偿和 MPC 输出。

求解达到迭代上限、超时、输入无效或约束不相容时，不采用未完成的解；使用原协调支撑请求，经当前力区间与变化率约束输出。若两种区间不相交，优先满足当前力上限，并置 `support_rate_override`。纯算法调用发现无效采样时直接退出新模块，整机的非有限量和通信故障继续由现有 FSM／桥接层处理。

## 4. 配置与诊断

```sh
./build/wbr_control -c config/robots/wbr_mjcf.yaml
```

新配置默认 `mode: shadow`，计算候选和观测量，电机仍由基线支撑控制。`wbr.yaml` 保持 `disabled`。在 MJCF 专用配置内可切换：

| mode | mpc_enabled | leso_enabled | 行为 |
|---|---|---|---|
| shadow | true | true | 同时计算，仅记录 |
| active | true | true | MPC+LESO 参与支撑输出 |
| active | true | false | MPC 消融对照 |
| active | false | true | 原支撑 PD 加 LESO 扰动补偿 |
| disabled | 任意 | 任意 | 关闭新模块 |

默认求解最多 120 次迭代，归一化原始／对偶残差容差 0.002。求解时间预算设为 0.75 ms，以给 1 ms 控制线程其余工作留出时间；时钟在迭代边界检查，**不是操作系统级硬实时抢占保证**。目标机器上仍需测量整条控制链耗时与 deadline 回退率。

观测页面新增 LESO、MPC 耗时、迭代次数、候选支撑力、残差、渐变系数和硬约束覆盖标志。状态码为：0 idle、1 solved、2 iteration_limit、3 deadline、4 invalid、5 infeasible_bounds。`support_active` 表示当前选择了新模块的输出路径，可能是其受限回退力；是否采用成功规划需同时检查 `mpc_status`。影子模式候选不能当作最终电机实际施加力。

## 5. 已完成的验证

### 算法与 FSM

Release 构建，CTest **2/2 通过**。原控制回归与新增 FSM 集成累计 70,805 项断言检查；数量包含参数扫描，不能当作独立物理实验数。另一个测试程序覆盖 LESO 估计、MPC 平衡与阶跃、无解、超时、迭代上限、输入缺失、硬力范围与变化率冲突、离地复位及 MPC／LESO 独立开关。

FSM 回归验证 shadow 与 disabled 的六路电机命令逐项完全一致；active 确实求解并替换轴向支撑请求，保持 LQR 的髋与轮力矩请求；故障时当拍清零。

四状态模型的 4 s 闭环试验施加 0.8 m/s² 与 1 rad/s² 持续加速度扰动，两种 MPC 配置均完成 400/400 次名义求解。最后 1 s 平均高度误差由 MPC 的约 1.77 mm 降至 MPC+LESO 的约 0.001 mm。该试验使用控制器自身简化动力学，仅用于算法自洽及消融验证。

独立 SciPy SLSQP 重新构造三组 QP，对照 C++ 首步输入，最大差异小于 **0.001 N**。此处采用 1000 次迭代、1e−5 容差并关闭时间限制，用来核对优化问题与求解器；不是运行配置的精度或耗时承诺。

### MuJoCo 支撑测试台

`scripts/test_support_rig.py` 在内存中由原 XML 生成测试台：保留闭链、惯量、气弹簧和关节执行器，锁定机身 x/y/Pitch/Yaw，只放开高度和 Roll；关闭原 mesh 碰撞，增加半径 0.06 m 的轮圆柱和地面。髋摆角用测试用 PD 控制，直接调用本工程 C++ MPC、LESO 与 VMC，**不经过完整 FSM 或纵向 LQR**。源 MJCF 文件没有被改写。

每组运行 4 s，1 ms 步长；0.5 s 时高度命令从 0.24 m 变为 0.26 m，1.5 s 后向机身持续施加 −10 N 竖直力和 +0.4 N·m Roll 力矩。最后 1 s 的结果：

| 控制配置 | 平均高度绝对误差 | 平均 Roll 绝对误差 | 最高电机力矩绝对值 |
|---|---:|---:|---:|
| 测试用协调 PD | 1.437 mm | 0.000416 rad | 3.091 N·m |
| MPC | 0.440 mm | 0.000238 rad | 5.079 N·m |
| MPC+LESO | **0.0166 mm** | **0.0000208 rad** | 4.935 N·m |

两组 MPC 均无双接触期间的未求解状态，输出不超过 20 N·m。该测试关闭求解墙钟时限以保持数值试验可复现。原始结果见 [support_rig.json](tests/artifacts/support_rig.json)。这里没有传感器噪声、通信延迟或轮滑试验；不能把微小仿真误差当作硬件可达到的精度。

### 编译边界

SDK 控制桥接与输入映射已通过 GCC C++17 语法检查。观测页面脚本通过 Node 语法检查；抽取出的真实 JSON 序列化函数通过格式参数编译检查，输出可被 JSON 解析器读取。完整应用仍依赖本机尚未具备的 yaml-cpp／eCAL／Linux socket 环境，未完成其整程序链接与运行，也未在 MCU 或实机验证。

## 6. 复现

```sh
cmake -S . -B build/algorithm-tests -G Ninja -DWBR_ALGORITHM_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/algorithm-tests
ctest --test-dir build/algorithm-tests --output-on-failure
```

Python 验证依赖 numpy、SciPy、MuJoCo、PyYAML；本次运行 MuJoCo 3.13.0、SciPy 1.18.1。可在隔离 Python 环境安装后执行：

```sh
python -m pip install -r scripts/requirements-validation.txt
python scripts/extract_support_model.py
python scripts/verify_support_model.py
python scripts/generate_mjcf_profile.py
python scripts/test_support_rig.py
```

Windows 默认加载 `build/algorithm-tests/libsupport_test_bridge.dll`，Linux 默认加载同目录 `.so`；可用 `--library` 显式指定。模型路径可用 `--mjcf` 改写。配置生成器校验源模型与验证结果的 SHA-256，模型变化时应重新提取、核验和生成。Python/MuJoCo 只用于离线验证，不是控制器运行依赖。

MuJoCo 的约束、雅可比及动力学调用依据其 [官方 API 文档](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html)，模型元素语义参照 [XML 文档](https://mujoco.readthedocs.io/en/stable/XMLreference.html)。

尚待完成的整车验证包括：新几何与原 LQR 增益配合时的起立、三档高度、速度起停和反向，左右不同地形、单侧离地、旋转、跳跃和通信中断；并测量饱和时长、Pitch/Roll 峰值、估计噪声及整链路时延。在这些结果出来前，新配置保持影子模式。
