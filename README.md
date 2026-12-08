# H723 LMPC 轮腿工程

## 4015 / 2808 六电机适配版

此版本连接现车的 4015 关节 ID 1、2、5、6 和 2808 车轮 ID 3、7，使用单路 1 Mbit/s CAN 合帧。车辆控制每 5 ms 计算一次，合帧按 2 ms 周期调度。预测模型、LMPC 表及起身增益采用 **32.5 mm 轮半径**、1.60 kg 估算质量。LMPC 保留 10 步预测、原扭矩和变化量约束，以及求解超时的 LQR 保底。已从 `MyLegwheel` 移植双轮独立动量扰动观测器（DOB，`BALANCE_WHEEL_DOB_ENABLE=1`，`g=12 rad/s, J=0.0008, limit=0.015 Nm, gain=0.85`）与左轮停车静摩擦辅助（`ParkingStiction`，关闭 DOB 时自动启用）以克服车轮静摩擦。

90° 起身后，双轮各自 ≤0.04 m/s 连续保持 200 ms 并通过遥控中位检查，才放行低速驾驶。CH5 关断、CAN 故障、电流、姿态和芯片温度保护仍生效。

~~~powershell
python -X utf8 scripts/build_keil.py --output-dir build/foc-group-lmpc
python -X utf8 scripts/build_keil.py --profile read-only --output-dir build/group-can-read-only-final
python -X utf8 scripts/build_keil.py --profile lmpc-shadow --output-dir build/group-can-lmpc-shadow-final
python -X utf8 scripts/capture_lmpc_startup.py --firmware-dir build/foc-group-lmpc
~~~

采集命令在停机后读取起身、首次放行时刻及轮速、电流和末段 51.2 秒的停车记录。以下段落含历史版本参数和部署记录。

## 起身与采集

A1 实动版起步采用 MyLegwheel 的轮腿耦合 LQR，增益按本工程的 32.5 mm 轮半径重算。第一次有效反馈捕获停车位置。若世界腿角已前偏，第一帧即以竖直为目标；后偏初值按原速率回零。双腿同步每 5 ms 按当前角差和角速度差计算，驱动器执行各电机的电流变化率限制。姿态（机身俯仰绝对值不超过 10°）、腿长、速度和支撑均就绪，且两轮前后位置差不超过 3 mm 并连续保持 250 ms 后，才用 0.5 秒混合到 MPC。起身轮矩限幅每轮 0.060 N·m，MPC 阶段每轮 0.030 N·m。接管条件尚未满足时继续由 LQR 控制，随后满足条件仍可接入 MPC。遥控关闭、反馈故障和姿态越界仍会停机。

试验后把 CH5 拨回关挡并保持供电，从工程根目录运行 `python scripts/capture_lmpc_startup.py`。结果位于 `build/keil/startup-capture-*`。`startup.csv` 每 40 ms 记录一帧，并额外保留启动阶段切换帧，`iq.csv` 保存六路请求和实测电流，`fault.csv` 为停止故障帧。启动阶段值 1、2、3 分别表示 LQR 起身、混合接管和 MPC 平衡。新一次接管会重置上一轮启动记录。

## A1 重心自适应

默认开启。冷启动采用 `BALANCE_COM_DEFAULT_OFFSET_M` 配置的 5.0 mm 机身等效前偏初值，第一帧对应约 7.16° 后配平。控制器用四个关节的 A1 实测 Iq 和腿部雅可比更新等效前后重心偏置。起身或定点平衡时，双腿承重、低速且姿态稳定满 750 ms 后才更新；滚动、丢失电流反馈或输出限幅时冻结。补偿通过机身俯仰参考及局部腿角参考生效。学习值最多偏离默认配平 2°，配平总量限为 ±7.5°，每秒最多变化 0.25°。前移估计为正时，控制器给出向后的机身配平。

Watch 中的 `g_balance_com` 提供 `estimated_offset_m`、`applied_phi_rad`、`quiet_ms` 和 `samples`。CH5 关再开会沿用 RAM 内已学习的补偿，断电后从配置的默认偏置重新学习。将 `g_balance_com.enable` 置零会把补偿缓慢退回零。若车一启动就持续滚动，估计器会等待合格样本，由 LQR 继续控制，直到满足 MPC 接管条件。

## 当前 400 MHz 配置

Keil 由 `Core/Src/main.c` 配置实际时钟。24 MHz 外部晶振经 PLL1 提供 400 MHz CPU、200 MHz AHB、100 MHz APB 和 50 MHz FDCAN 内核时钟。LMPC 仍按 5 ms 执行，预测时域为 50 ms。`H723_LMPC.ioc` 是旧版 CubeMX 配置，重新生成会覆盖手工时钟设置。

当前 Keil 目标使用 MyLegwheel 的 A1 电流协议、FAST 反馈、校准、限流确认、CAN 发送时限和 STOP 握手。控制器仍输出轮端及关节力矩，电机服务按轴端力矩转换到 Iq。运行 python tests/verify_integration.py --a1 可检查六路力矩接入和故障停机。电流模式下旧电压诊断字段读数为零。当前状态观测、LMPC 预测表和 LQR 保底增益均按实车 32.5 mm 轮半径配置。轮与腿的质量分配仍按原模型估算。


Current hardware (2026-10-08): 10803 logging update flashed and fully read back. Reserved Flash preserved; CH5=1000, controls OFF, all six motor voltages zero. Control behavior and parameters remain10802. RAM trace now retains51.2s at100ms, including lean and learning gates. Host60s wrap/freeze/rearm test and three ARM builds passed. Receipt: MyLegwheel/diagnostics/h723_lmpc_trace_10803_20261008_153428.flashed.json. Earlier hardware status paragraphs below are historical.


2026-10-08修正版10802：10801实机第3次启动里程增加约2.325m，求解零失败，倾角补偿几乎为零；局部模型结论未迁移到实机。此次对齐LQR0823同步/共同回正分配、轮EMF与关节电压换算，恢复相同学习资格并新增停机后保留的每5ms门控计数。QP与原LMPC硬限幅保留，测试和编译记录见docs/lmpc_actuation_10802_20261008.txt；实机效果待测。下文10801状态为历史。

当前实机（2026-10-08）：10801已烧录，完整HEX读回匹配；原LQR第22组896帧/CRC1880776527及整个日志分区保留，旧固件与RAM已备份。CH5中挡、所有控制关闭、六电机电压0；400MHz/5ms任务及停车学习/阻尼/输入界限已核对，尚未启动电机。真实停车效果待测；短测3..5秒后关闭CH5并保持供电读取RAM轨迹。部署记录位于相邻MyLegwheel/diagnostics/h723_lmpc_parking_10801_20261008_145503.flashed.json。下文“尚未烧录”为历史候选状态。

2026-10-08 候选10801：针对“CH5开启后前移一小段就停稳”，LMPC预测优化跟随当前LQR的轮0.5/角速度0.5/腿0.3反馈，迁入±0.10m停车纠偏、同目标倾角学习和受最终限幅的轮速阻尼。保留原LMPC轮/腿预算与保护，尚未烧录，真机效果待测。完整说明与限制见 docs/lmpc_parking_10801_20261008.txt；以下为10708历史说明，其原Q/R目标和保底增益不再描述本候选。

2026-10-06 从 MyLegwheel 独立复制，移植六状态前后平衡线性 MPC。目标 STM32H723，仍通过 CAN 控制原有六个 F103 驱动；无需为本次移植重刷 F103。完整控制版尚未进行动力验证；影子效率测试版单独用于不发力板上测量。

打开 `MDK-ARM/H723_LMPC.uvprojx`。完整控制固件为 `build/keil/H723_LMPC.hex`，调试符号为同目录 AXF。仅反馈固件为 `build/read-only/H723_READ_ONLY.hex`。

## 已移植

- 5 ms 采样，预测和控制时域均 10 步（50 ms），20 个决策变量、40 个约束行。
- 状态顺序 `[theta,dtheta,x,dx,phi,dphi]`，沿用已确认的 X 向前、Y 向上以及编码器、IMU、电机极性。与仿真负 B 的输入坐标相反，本工程采用原固件的解析 B，控制相当于 `u=-K*x`。
- 整机 1.450 kg、机身 1.100 kg、其他 0.350 kg。轮腿之间的质量分配仍为估算。机身 120×150×50 mm，轮直径 52 mm、宽 24 mm，腿板厚 7 mm。
- Q=`[400,15,20,10,200,10]`，R=`[1,.5]`，MATLAB MVRate 权重 `[.02,.02]`；末步 Q 加 nominal DARE 的 P。不使用之前的 1.15 倍 LQR 放大。
- 输入绝对值和相邻步变化量均为 QP 内约束。轮力矩上限 0.030 N·m，虚拟摆腿 Tp 上限 0.020 N·m。每步最大变化分别 0.003/0.002 N·m，较原仿真的 0.03 更平缓。
- 四个关节经过支撑力、角度 PD、同步和 Tp 的 Jᵀ 合成后，另设各自 ±0.680 N·m 请求上限；Tp 与电机关节力矩不同。
- 40–140 mm 腿长每 10 mm 一组模型，取最近一组，不外推。无动态分配、无在线求逆。ADMM 最多 160 次迭代，原始残差阈值 .001（归一化输入），对偶残差阈值 .04。
- CH5 上电关闭再开启、反馈/遥控丢失停机、固定停车目标、支撑、腿同步和串口沿用原工程。QP 迭代用尽或 DWT 达到4 ms 时拒绝该QP候选，切到受限LQR继续控制；无效输入和真实反馈/姿态/温度故障仍停机。CAN 部分发送失败会立即尝试补发零指令。

`g_balance.wheel_scale` 和 `leg_scale` 在此工程中用于缩小优化输入上限，不再是求解结果的乘法。默认为 1.0/1.0，正常时实际 QP 上限为轮 ±.030、Tp ±.020 N·m；Tp 随启动阶段渐入。停车目标不会因位置误差超过某个窗口而持续重置。

## 匿名上位机

PA10，115200，8N1，50 Hz，F1 四个 S32，只用前两个。两个通道显示比例都设为 **0.01**。

| `g_robot_telemetry.ano_pair` | 通道 1 | 通道 2 |
|---|---|---|
| 20 | 相对停车目标的位置误差，mm | 前进速度，mm/s |
| 21 | 前进速度，mm/s | 右轮电压指令，mV |
| 22（新增） | 固件编号 10708 | 上次 LMPC 求解耗时，µs |

20 组在停车目标无效或关闭控制时用零占位，零值不表示真实位移归零。组号修改只存 RAM，当前完整固件重启恢复默认28（控制模式/累计保底切换次数）。只反馈固件保留 CH5 选左右腿/IMU；查看 22 组时先设 `ch5_select=0`。

Watch：`g_lmpc.status`（0 重置，1 收敛，2 输入无效，3 迭代用尽，4 超时），`iterations`，`primal_residual`，`dual_residual`，`cycles/max_cycles`，`failures`。故障原因新增 `ROBOT_FAULT_LMPC`。MPC 没有六列 K 的加和分解，因此旧 `wheel_torque_component_nm` 留零；诊断 LQR 预览仍保留，但完整控制使用 LMPC。

## 编译与验证

在工程根目录执行：

```powershell
python scripts/generate_lmpc.py
python scripts/check_project.py
python tests/verify_lmpc.py
python tests/verify_integration.py
python tests/verify_telemetry.py
python scripts/build_keil.py
python scripts/build_keil.py --profile read-only
```

生成器和主机测试需要 NumPy/GCC，固件用 ARM Compiler 6，沿用本机 Keil CMSIS DSP/DFP 安装。编译器入口和链接文件独立，不引用原 MyLegwheel 的应用源码。离线验证结果保存为 `build/lmpc_host_validation.json`。

已通过 33 个独立双精度 active-set QP 对照，首步输出最大差约 0.000015 N·m；8 个小扰动线性闭环试验；实际控制任务/CAN 模拟的 CH5、启动、固定目标、反馈/遥控/CAN/QP 故障和只读停机；ANO 新旧组与二进制帧兼容测试。

## 当前验证范围

当前 10708 版尚待板上耗时与动力复测。此前 20 步旧版的 400 MHz 影子效率历史记录：暖启动平均 1.128 ms，冷启动 1.554 ms，压力输入 160 次约 4.678 ms（未收敛）；完整控制仍缺少真机稳定性验证。横滚 Roll 的专用 LMPC/力分配没有纳入此六状态前后平衡求解器；仍使用原固件的双腿支撑和同步。

现有 F103 是电压模式，Nm→V 系数未经过电流/测力标定。因此上述 Nm 为软件请求，不能证明实测电机力矩。9/12 V 驱动配置与此前提到的约 16 V 电池仍需核对。模型没有电池前置重心偏移、轮滑、驱动延迟、支撑 PD 的附加摆腿输入；线性仿真通过不能代替落地试验，也不能保证解决原来的漂移、抖动或摔倒。

首次验证先用只反馈 HEX 检查方向和反馈，再在支撑条件下测 `g_lmpc.max_cycles`、控制任务周期及栈余量，确认 5 ms 内完成后再落地。完整固件由物理 CH5 开关解锁，调试器不强制启动电机。

## 不发力的 LMPC 效率测试（新增）

MDK-ARM 仅保留完整控制工程 `H723_LMPC.uvprojx`。关闭电机的影子效率测试仍可执行 `python scripts/build_keil.py --profile lmpc-shadow`；旧 Shadow 工程入口已归档到 backups。
专用固件为 `build/lmpc-shadow/H723_LMPC_SHADOW.hex`，区别于完全不求解的 READ_ONLY。

本版本在编译期强制走影子路径，每 5 ms 调用同一个 LMPC 求解器；电机发送函数再次将所有电压指令改为零。CH5 和 Watch 的控制开关都不能开启驱动。LMPC 候选力矩仅保存在 `g_lmpc_shadow.candidate_nm`，优化器上一实际输入始终按零处理。仍保留暖启动工作区；没有模拟机器人真的执行了候选指令。

默认不依赖电机反馈，明确使用固定的小扰动测试输入。Watch 的 `g_lmpc_shadow.input_mode`：0=真实双腿反馈（无效时跳过，不自动伪造）；1=固定小扰动，70 mm 模型；2=大误差压力输入，修正版可能提前收敛，实际迭代/状态以读数为准。`cold_start=1` 每次清空暖启动，方便测初次求解开销。测试模式不是实测传感器数据，也不用于评判平衡性能。

匿名默认组 26：H723 温度 °C / 保护状态，两个 S32 通道比例仍均为 0.01。组 23 保留求解耗时 µs / 迭代次数。组 24 为求解状态/输入模式，组 25 为最大/平均求解耗时 µs；22 组显示影子固件编号 10706/求解耗时。CH5 数据选择默认关闭。

Watch 的 `solve_us/max_solve_us/mean_solve_us` 是优化器墙钟时间，包含中断抢占；`cycle_us/max_cycle_us` 是本次观测、优化、零 CAN 和采集入队的总耗时；`overruns` 统计总耗时超过 5000 µs 的次数，`period_ms` 为实际调用间隔。求解失败和超时也纳入平均/最大统计。测试版求解截止时间为 100 ms，以便完整测完 160 次；完整控制版仍是 4 ms，不能把影子版的 100 ms 截止时间当成控制许可。

切换测试输入后，各组最大/平均统计累积保留。需要分组统计时由调试脚本比较计数增量并采集当前耗时，不用重置或解锁控制器。

效率测试发现原工程为 HSI 64 MHz、指令缓存关闭。LMPC 工程现启用 I-cache，并使用 1.6 KB DTCM 热矩阵缓存（当前 10 步版）；D-cache 保持关闭。2026-10-07 进一步将 CPU 配为 VOS1/400 MHz、AHB 200 MHz、APB 100 MHz；PLL1Q 仍为 50 MHz，CAN 仍为 1 Mbps，SPI1/2 的 HSI 内核仍为 64 MHz。UART 波特率和 HAL/RTOS 毫秒时基由新总线频率重新计算。数学模型、权重、约束和迭代上限未改变。

## 2026-10-07 求解效率修改（历史 20 步版）

以板上 64 MHz 暖启动 10.50 ms、冷启动 15.15 ms、160 次迭代 50.05 ms 为基线，修改计算实现和时钟，不调整控制权重：

- 400 MHz/VOS1，HSE 24 MHz，PLL1 M=6/N=100/P=1/Q=8；AHB /2、APB /2。PLL1Q 仍提供 50 MHz CAN 内核；1 Mbps 位时序保持原值。总线频率符合 ST DS13313 的 VOS1 400/200/100 MHz 上限。
- 将 ADMM 的 `H+rho*C^T*C` 逆矩阵离线生成；每次迭代在 DTCM 内做矩阵向量乘，使用四路独立累加。初次无约束解仍由 Cholesky 得到。无在线求逆，未开启 fast-math。
- 20/20 时域、40 个变量、Q/R、幅值/变化率限制、停止残差和 160 次迭代上限全部保留。33 个独立 QP 对照的首步最大差约 0.000016 N·m，8 个线性闭环试验通过。
- 修正影子统计发布时覆盖 Watch 输入模式/冷启动选择的问题。效率固件仍有控制任务和 CAN 发送函数两层零输出限制，编号 10701。

400 MHz 复测结果以本次板上记录为准，不由 64 MHz 结果按比例推算；压力输入跑满 160 次依然可能未收敛，不能据耗时误判控制性能。完整控制固件的 4 ms 截止时间与影子测试的 100 ms 截止时间分开保留。

ST 时钟规格来源：https://www.st.com/resource/en/datasheet/dm00701028.pdf

## 2026-10-07 芯片温度保护

新增 ADC3 内部结温采集、70°C 报警、80°C 电机锁止，温度数据失效或超时同样锁止。≤65°C 连续 2 s 后允许人工解除；CPU 空闲时普通休眠。影子编号 10706，默认匿名组 26 显示温度/状态，电机保持编译期零输出。详见 [温度采集与保护](docs/cpu_temperature.md)。

### 温度标定尺度修正

H723 的 ADC3 温度/VREFINT 出厂标定值为 12 位精度，按 uint16_t 存储；旧通用 H7 LL 注释容易混淆。已修正多乘 16 造成的采样无效/上电红灯，用本机出厂值和实际 ADC 原始值补充回归测试。完整控制编号 20261007，影子编号 10703，保护仍启用。此次只准备固件，由用户自行烧录。

## 2026-10-07 上挡超时修正（10704）

上挡后故障已只读确认为 LMPC 3 ms 超时。新增三档数值罚参数、约束工作集修正和完整 KKT 检查，保持模型、权重、力矩/变化率限制及失败停机。完整求解截止改为 4 ms，5 ms 控制周期保留。48 组启动工况全部通过独立完整轨迹对照；捕获工况在主机 16 次迭代后收敛。旧版板上效率数据是历史记录，本修正版仍待实机复测。用户自行烧录 H723_LMPC_STARTUP_FIX.hex，完整/影子编号均为 10704。详见 [启动修正与验证](docs/lmpc_startup_fix.md)。

## 2026-10-07 10 步修正（10705）

再次只读确认 10704 求解超时：16 次 ADMM 后约 4.1269 ms，超过 4 ms 截止。当前缩短为 10/10 步，采样仍 5 ms、预测 50 ms；决策变量 40→20，约束行 80→40。保留物理模型、Q/R、DARE 终端权重、力矩与变化率限制、失败停机和过温保护。完整固件使用 `build/keil/H723_LMPC_N10.hex`，编号 10705，由用户自行烧录。已通过 48 组旧启动工况、24 组最新故障/邻近工况、64 次暖启动序列及 8 组线性闭环验证；未烧录，未测新版本板上耗时。详见 [10 步版本说明](docs/lmpc_n10.md)。

## 2026-10-07 轮子输出与求解缓存修正（10706）

轮子默认比例由 .7 恢复到 1.0，QP 可用软件力矩请求预算由 ±.021 恢复为用户指定的 ±.030 N·m。10/10 步、5 ms 周期、Tp ±.004 和各关节 ±.680 N·m 保留。约束修正使用 DTCM 中的 H 缓存，减少重复 Flash 读取；大误差突变时重置数值暖启动、保留已施加输入和变化率约束，并对大输入回零工况选用中档 rho。完整文件为 `build/keil/H723_LMPC_WHEEL_FULL.hex`，编号 10706，用户自行烧录。详见 [轮子修正版](docs/lmpc_wheel_output.md)。

## 2026-10-07 两腿后摆诊断与恢复（10707）

10706 实机捕获 1562 次求解、0 次失败、最大 2.28235 ms；但两腿平均角约 105→156°、轮请求始终 +.030、LMPC Tp 始终 -.004 N·m，说明求解成功不代表实机可控。10707 恢复完整 Tp ±.020 请求预算（0.5 s 渐入），加入每腿 theta ±15°、phi ±15°、相对腿角 90°±20° 的线性工作范围停机。增加最初 640 ms 的 5 ms 启动记录和独立故障帧，默认匿名 27 组显示平均局部 PD/公共 LMPC Tp（mN·m）。完整文件 `build/keil/H723_LMPC_LEG_RECOVERY.hex`，编号 10707，用户自行烧录；尚未实机确认后摆消失。详见 [后摆修正版](docs/lmpc_leg_recovery.md)。

## 2026-10-07 求解失败保底控制（10708）

仅QP状态3/4改为本周期切到受限1450g LQR，不清停车目标、不关整机使能。LQR持续用当前反馈计算，按原力矩与变化率限幅；每20ms冷探测一次LMPC，连续10次成功后用100ms平滑返回。遥控/反馈/CAN/姿态/温度异常、无效输入仍停机。默认匿名28组为模式0关闭/1LMPC/2LQR/3过渡，以及累计切换次数。完整固件 `build/keil/H723_LMPC_LQR_BACKUP.hex`，编号10708，已于2026-10-07烧录并通过Flash校验，关闭CH5时确认控制未使能；尚未实机验证保底切换与停车效果。见 [保底控制说明](docs/lmpc_backup.md)。
