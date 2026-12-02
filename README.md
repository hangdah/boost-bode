# dah_boost_bode

基于 TI TMS320F28335 的 600 W 同步整流 Boost 扫频工程。MATLAB 逐点控制实验，DSP 负责正弦注入和同步采样，并用 SCI 发送原始样本。默认上电运行普通 Boost 控制。

## 先离线跑通 MATLAB

在 MATLAB 切到工程目录，执行：

```matlab
T = BoostBodeMonitor("demo");
```

示例从模拟的 **整数采样数据**开始，经过同一套标定、正弦拟合和绘图流程。默认功率级示例的 `Vout / D` 应接近 26 dB、−30°。`BoostBodeMonitor("demo", struct("Mode", 2))` 和 `Mode = 3` 可分别练习两种环路测量。示例文件保存到临时目录。

代码可按这四处阅读：

1. [BoostBodeMonitor.m](BoostBodeMonitor.m) 生成频率表。每点发送 `SET_FREQ`，等待暂态消退，再发送 `CAPTURE`。
2. [adc.c](APP/adc.c) 保留 PWM 同步采样和控制流程，把注入和采集挂在原有位置。
3. [bode_sweep.c](APP/bode_sweep.c) 只执行当前频点。`Bode_Collect()` 按间隔写入原始样本并每拍推进正弦相位。
4. [sci.c](APP/sci.c) 在后台分块发送。MATLAB 的 `analyzeCaptures()` 用同一时间轴拟合各通道的直流、余弦和正弦分量，再相除得到幅相。

| MATLAB `Mode` | 运行方式与采样列 | 频响计算 |
| --- | --- | --- |
| 1，功率级 | 开环固定占空比，记录上一拍 CMPA、当前 Vout 和 IL 原始码 | `Vout / D`、`IL / D` |
| 2，电流环 | 单电流 PI，记录同一拍的注入后 CMPA 和注入前的 PI 占空比 | `-D_PI / D_total` |
| 3，电压环 | 双 PI，记录同一拍的注入后、注入前电流参考 | `-Iref_PI / Iref_total` |

两个环路的负号来自负反馈的求和点，注入前的返回量等于注入后量乘以负的环路增益。反馈环测量包含现有 IIR 和数字延迟。功率级分析使用未经过数字 IIR 的标定样本。扫频模式使用 PI 并关闭两路前馈。

## 硬件基线

硬件参数以 [600w_boost_spec.md](600w_boost_spec.md) 为准；600 W 是额定功率，具体扫频实验应记录实际工作点。

| 项目 | 参数 |
| --- | --- |
| 功率级 | 600 W 同步整流 Boost |
| 输入 / 输出 | 30–60 V / 75 V |
| 开关频率 | 160 kHz |
| 电感 | 46 μH ±20% |
| 输入电容 | 220 μF ×2 + 33 μF ×2 + 2.2 μF ×2 |
| 输出电容 | 220 μF ×4 + 33 μF ×2 + 4.7 μF ×4 + 100 nF ×1 |

## 当前固件状态

以下为普通控制模式的源码配置。

| 项目 | 当前实现 |
| --- | --- |
| 控制配置入口 | `APP/control_config.c` 的 `Control_Init()` |
| 默认控制 | 双环 PI，软启动开启 |
| 电压参考 | `Rise` 中从 60 V 每 5 ms 增加 0.015 V，目标 75 V |
| 电流 PI | Kp = 0.015，Ki = 75 |
| 电压 PI | Kp = 0.01，Ki = 25；输出范围 0–14 A |
| 占空比范围 | 0.1–0.7 |
| 输入电压前馈 | 默认关闭，`VinFF_Gain = 1.0` 保留 |
| 输出电流前馈 | 默认开启，`IoutFF_Gain = 0.5`，有效后约 50 ms 渐入 |
| PWM / SEQ1 触发 | 160 kHz / 每 PWM 周期一次 SOCA |
| ADC ISR / 控制调用 | `INT_MOD_SEQ1 = 1`，静态估计约 80 kHz，需实测 |
| 控制计算周期 | `pwm.Ts = 2 / PWM_Freq = 12.5 μs` |
| SEQ2 | `EPWM_SOCB_SEQ2 = 0`，未由 PWM 触发 |
| Timer1 | 5 ms，调度状态机 |
| SCI / DAC | SCI 开启，115200 baud；DAC 默认关闭 |

启动时 PWM 由单次 Trip 保持关闭；状态机 `Init → Wait（约 1.5 s）→ Rise → Run` 会在进入软启动时自动使能 PWM。扫频模式在 `Wait` 保持 PWM 关断，`Bode_Arm` 和 MATLAB START 都有效后才进入 `Rise`。

现有输入前馈为 `Duty_FF = VinFF_Gain * (1 - Vin / V_Ref)`，使用 `VRef_Inv` 缓存；输出前馈完整目标为 `IoutFF_Gain * V_Ref * Iout / Vin`，实际 `IRef_FF` 乘以渐入系数。任一路失效即清零，输出前馈再次有效时从零渐入。

## CCS 与 MATLAB 单频实验

1. 用 CCS Debug 构建并加载程序。在功率级禁能时，在 `main.c` 的 `BoostScheduler_Start()` 调用前暂停，将 `Bode_EnableOnBoot` 设为 `1` 后继续运行。扫频服务此时保持 PWM 关断。
2. 核对采样、死区和 GPIO12/TZ1 的板级关断。用 GPIO64 测 SEQ1 ISR 周期和最大低脉宽，并核对 PWM 装载对应关系。SCI-A 使用 GPIO35 TX、GPIO36 RX，115200 baud、8N1。确认板上接线、共地与电平，在 MATLAB 使用实际 COM 号。
3. 使用限流供电和已核对的负载，确认实验参数后写 `Bode_Arm = 1`。再运行下面的 MATLAB 命令。它下发 `CONFIG`、`START`，等待软启动与工作点稳定，再测一个频点。

```matlab
cfg = struct("Mode", 1, "StartHz", 100, "StopHz", 100);
cfg.SampleRateHz = input('Measured SEQ1 ISR rate (Hz): ');
cfg.Duty = input('Verified open-loop operating duty (0 to 1): ');
cfg.Amplitude = input('Verified peak duty perturbation (0 to 1): ');
cfg.VoutLimit = input('Verified output voltage trip limit (V): ');
cfg.ILimit = input('Verified inductor current trip limit (A): ');
T = BoostBodeMonitor("COM10", cfg);   % 换成实际端口
```

- 多频点默认 10–2000 Hz、每十倍频程 10 点。每点默认等至少 0.2 s 且至少 8 个周期，再采约 8 个周期。可设置 `StartHz`、`StopHz`、`PointsPerDecade`、`MinSettleSeconds`、`SettleCycles`、`CaptureCycles`。最低 2 Hz，最高为实测中断率的 1/20，采样率参数接受 70–90 kHz。
- 模式 1 需要 `Duty`，且 `Duty ± Amplitude` 位于 0.1–0.7 内。模式 2 需要 `CurrentRef`，至少 1 A，低于 `ILimit`。占空比扰动峰值上限 0.02，电压环使用 A，峰值上限 0.5 A。模式 3 保留 75 V 参考，`VoutLimit` 须高于 75 V。启动时 DSP 检查实际 Vin 在 30–60 V 内。
- MATLAB 完成时会发 `STOP`。收到 `STOP` 或连续 2 s 未收到保活，DSP 撤掉扰动，已启动的控制器回到基础控制量。**清零 CCS 的 `Bode_Arm` 才会主动关断 PWM**。过压、过流或 TZ1 也会关断并锁定。更换模式或工作点前先关断并复位。
- 默认写出 `boost_bode.csv` 和 `boost_bode.mat`，可用 `OutputBase` 改文件名前缀。CSV 的 `Valid1/2`、`Flags`、`Quality1/2` 用于检查无效点。MAT 保存原始整数采样、实际频率、取样间隔、校准系数和实验参数。

## 原始采样如何传输

- `SET_FREQ` 回复本点的实际周期和频率。SEQ1 每拍照常执行控制及推进正弦相位，`CAPTURE` 才开始把等间隔样本写入 512 槽静态环形缓冲区，最多采 511 个样本。
- 每批采完后，后台每帧最多发送 16 个样本，并在发送过程中继续接收 `STOP`。帧含版本、模式、频点、序号、样本数、采样率、频率、长度、标志和 CRC-16。功率级三路每样本 6 字节，两个环路两路每样本 4 字节。格式及单位见 [bode_sweep.h](APP/APP_Libraries/bode_sweep.h)。
- 当前 115200 baud 在 8N1 下线速约 11.5 kB/s，因此采用**采完再传**。以约 80 kHz 的 ISR 为例，2 kHz 采 8 周期约 320 个样本，功率级三路约 1.92 kB 负载，另加帧开销。低频按缓冲容量选固定取样间隔，每个正弦周期至少保留 20 个样本。持续吞吐量和实际波形需在板上验证。
- 注入模式下，功率级 ADC 响应与上一拍写入、应已装载的 CMPA 配对。运行时检查影子寄存器仍满和 CMPB 是否变化；准确装载边界及采样对齐仍需用示波器确认。标志位为 1 限幅、2 ADC 触轨、4 CMPB 变化、8 缓冲溢出、16 PWM 装载异常。MATLAB 用 CRC、连续块序号、样本数及相量强度检查结果。
- 普通模式保留原 SCI 四列波形及 `BoostSerialMonitor.m`。旧版 `SlowP()` / `ShortOff()` 保持原来的调度状态，扫频继续使用独立的原始码限值检查和 GPIO12/TZ1。

## 构建与验证

- CCS：`File > Import > CCS Projects` 导入本目录，使用 TI C2000 Compiler `22.6.1.LTS`，优先构建 `Debug`。
- `Debug/` 中已有 makefile 含旧工程绝对路径，迁移后先由 CCS 重新生成，再在 CCS 命令环境执行 `gmake -C Debug all`。
- `Release` 的包含路径和库选项与 `Debug` 不一致，使用前需单独核对，不能视为已验证配置。
- 无自动化测试框架。修改后至少检查 diff 并编译；扫频、控制或中断变更还需记录上板验证结果。

硬件检查从 PWM 禁用和限流供电开始，核对 ADC、160 kHz PWM、死区、Trip 关断、ISR 周期及运行余量，再验证工作点和小信号注入。实验记录应包含板卡版本、输入电压、负载、输出电压、控制模式、前馈状态及扫频配置。

## 文档分工

- `README.md`：项目状态、扫频原理与 CCS/MATLAB 使用入口。
- `CLAUDE.md` / `AGENTS.md`：面向代码助手的修改约束和当前实现摘要。
- `600w_boost_spec.md`：硬件基线，不随软件测量模式变化。
