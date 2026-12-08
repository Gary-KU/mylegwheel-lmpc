# H723 内部温度采集与电机保护

适用于 H723_LMPC 的完整控制、只读、腿测试和影子构建。温度是主控芯片的结温；BMI088 的加热温度、F103 驱动器和电机温度不在本保护范围内。

ADC3 内部通道 17 采温度，通道 18 采 VREFINT。CLKP=HSI64，异步 /8，ADC 为 8 MHz、12 位；640.5 周期采样时间约 80 µs。切换通道丢弃首个转换，之后平均 16 次。使用出厂 TS_CAL1（30°C）、TS_CAL2（130°C）和 VREFINT_CAL，标定值和 ADC3 都为 12 位精度，直接按同一尺度补偿供电。每 100 ms 在优先级 3 的独立任务更新，5 ms 控制任务不轮询 ADC。

| 条件 | 行为 |
|---|---|
| 有效温度低于 70°C | 正常；保留原来的遥控和故障检查 |
| 温度达到 70°C | LED/蜂鸣器报警，仍允许控制 |
| 温度达到 80°C | 锁止所有电机指令、显式发送零；影子求解也暂停 |
| ADC/标定/转换无效，或有效采样超过 500 ms 未更新 | 同样锁止；开机尚无温度时禁止电机输出 |
| 有效温度 ≤65°C 连续 2 s | 允许人工确认解除锁止；不会自行启动 |

遥控模式中，冷却完成后把 CH5 置中/下挡，下一控制周期记住关闭状态；再切上挡才启动。上挡保持时不会因冷却而恢复输出。Watch 的 `g_cpu_temperature.clear_request=1` 是一次性确认，仅冷却完成后有效，也不会开启电机。过热期间写入的确认不保留到冷却之后。

保护锁止、采样有效性和时间戳保存在私有变量；改 Watch 镜像的 status/valid/latched 无法解除。控制任务和 CAN 发送函数两处检查权限；所有输出所有者都受保护。保护保留 MCU、温度任务、CAN 收包和串口运行。主控空闲时执行普通 WFI 休眠，毫秒中断继续唤醒；没有进入 Stop 模式。

匿名上位机：PA10、115200、8N1、50 Hz，两个通道比例都为 **0.01**。影子固件默认 `ano_pair=26`、`ch5_select=0`。

| 26 组 | 显示内容 |
|---|---|
| USERDATA_1 | H723 温度，°C；无有效温度时 -999 |
| USERDATA_2 | 0 等待采样；1 正常；2 ≥70°C 报警；3 过温锁止；4 温度采样故障锁止 |

锁止后冷却，状态仍保持 3/4，直到确认解除。Watch 可看 `g_cpu_temperature` 的 temperature_c、max_temperature_c、vdda_mv、samples、failures、trips、cool_ready、adc_error、stack_free_min_bytes。`adc_error=0x80000000` 表示初始化失败。`g_robot_control.last_fault.reason` 新增 CPU_OVERTEMP/CPU_TEMP_SENSOR；只记录故障变化，不每周期累加。

当前求解失败保底版：完整控制/影子编号均为 **10708**。原效率组继续保留：23=求解 µs/迭代数，24=求解状态/测试模式，25=最大/平均 µs，22=编号/求解 µs。robot24 的原 128 字节 payload 和版本没有改动。

构建：`python scripts/build_keil.py --profile lmpc-shadow`，输出 `build/lmpc-shadow/H723_LMPC_SHADOW.hex`。离线 `python tests/verify_temperature.py` 检查标定/供电补偿、阈值、丢样、锁止、冷却连续时间、人工解锁、计时回绕及实际控制任务/CAN 字节。`verify_shadow.py` 额外证明过温暂停求解、候选力矩清零且 CH5/Watch 无法让影子构建发力。阈值测试采用模拟样本，不对实机加热。

ADC 初始化由 cpu_temperature_adc.c 手写实现，需保留 HAL_ADC_MODULE_ENABLED、ADC/ADCEx 源文件注册和 FreeRTOS idle hook 配置；不要用旧 IOC 重新生成覆盖这些配置。

ST 数据手册：https://www.st.com/resource/en/datasheet/dm00701028.pdf

## 2026-10-07 上电红灯修正

实机原来的 temperature status=4，valid=0，ADC error=0；控制 last_fault.reason=CPU_TEMP_SENSOR，IMU status=0。TS_CAL1=769、TS_CAL2=1015、VREFINT_CAL=1513；当时温度 raw=778、VREFINT raw=1481。H723 的这些标定数据为 12 位精度、以 uint16_t 保存，不是 16 位 ADC 数据。按正确尺度计算 VDDA≈3371.303 mV、结温≈40.492°C（由原始读数换算，未在芯片上运行修正版）。旧代码多乘的 16 使 VDDA 判定失败，并触发温度采样锁止。本次保留所有保护和阈值，只修正标定尺度；测试加入这些实机标定/原始值的回归用例，并拒绝错误的 16 位标定输入。

ST 已确认通用 H7 LL 宏存在此问题：https://community.st.com/stm32-mcus-embedded-software-32/is-there-a-typo-in-temperature-and-vref-analog-conversion-macros-defined-for-stm32h723-hal-158036

后续 LMPC 上挡超时修正保持本温度保护，详见 [启动修正](lmpc_startup_fix.md)。
