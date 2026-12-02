# dah_boost_bode

基于 TI TMS320F28335 的同步整流 Boost Bode 扫频工程，使用 Code Composer Studio（CCS）开发。本仓库正在从原 600 W Boost 控制工程整理为频率响应测量平台。

DSP 通过 PWM 同步的 ADC 中断进行正弦注入与采集。CCS 负责选择模式和启停，MATLAB 通过 SCI 接收复数分量并绘制 Bode 图。默认上电配置 `BODE_OFF` 运行普通 Boost 控制。

## 先从一个频点读代码

第一次只看 **功率级模式（Mode = 1）**。想象占空比先固定在某个稳定值，再在它上面叠加一条很小的 100 Hz 正弦。测出 `Vout` 和 `IL` 里跟着变化的 100 Hz 分量，再分别除以占空比的 100 Hz 分量，就得到这个频点的两条响应。

| 阅读顺序 | 搜索函数名 | 先看什么 |
| --- | --- | --- |
| 1 | [`Bode_Service()`](APP/bode_sweep.c) | 主循环处理 `Arm` 和 `Start`。收到 `Start` 后准备第一个频点，测完就发送结果并切到下一点。 |
| 2 | [`adc_isr()`](APP/adc.c) | 每次 SEQ1 中断读采样。功率级模式在写 PWM 前把正弦加到 `u` 上，写完就把 `u` 恢复成工作点占空比。 |
| 3 | [`Bode_Collect()` / `Bode_Accumulate()`](APP/bode_sweep.c) | 先等暂态过去，再累加 8 个整周期。第一次只看 `BODE_PLANT` 分支。它把占空比存入 `input`，把 `Vout`、`IL` 分别存入 `output1`、`output2` 的 I/Q 累加器。 |
| 4 | [`bodeRatio()`](BoostBodeMonitor.m) | 脚本先把每对 I/Q 组成复数，`bodeRatio()` 再用输出除以输入。复数的模换算为 dB，相角换算为度。 |

读到 `I/Q` 时，可以先把它想成“一个数记录同相分量，另一个数记录正交分量”。代码用相同的正弦相位同时处理占空比和响应，所以两者相除后就能得到相对幅值和相位差。以 80 kHz 采样率为例，100 Hz 一个周期有 800 个样本，代码先等 20 个周期（200 ms），再采 8 个周期。等待结束才开始累加，采满 8 个周期后后台通过串口发送结果。

`main.c` 的循环驱动后台服务。真正按采样节拍运行的是 `adc_isr()`。理解上表以后，再回头看软启动、保护和另外两种环路模式。

## 不接板，先用 MATLAB 跑一遍

在 MATLAB 中把当前目录切到工程根目录，复制执行下面这段代码。它把两组**模拟的串口帧**写到临时文件，再调用正式的监视脚本回放，不需要串口。示例中的工作点字段仅用于演示帧格式。

```matlab
logFile = string(tempname) + ".txt";
csvFile = string(tempname) + ".csv";
frames = [
    "BODE_BEGIN,1,80000,0.005,0.2,0,0,48,60,2,1,2"
    "BODE,1,100,0,0,-0.005,-0.05,-0.08660254,0.015,-0.02598076"
    "BODE,2,200,0,0,-0.005,-0.04330127,-0.025,0.01060660,-0.01060660"
    "BODE_END,6,2"
];
writelines(frames, logFile);
T = BoostBodeMonitor(logFile, csvFile);
disp(T(:, ["FrequencyHz", "Valid1", "Magnitude1dB", "Phase1deg"]))
disp(csvFile)
```

`Magnitude1dB` 和 `Phase1deg` 是功率级的 `Vout / D`。100 Hz 应约为 **26.02 dB、−30°**，200 Hz 应约为 **20.00 dB、−60°**，两个点的 `Valid1` 都应为真。可以对着第一条 `BODE` 帧读代码：`0,-0.005` 是占空比 I/Q，下一对是 `Vout` I/Q，最后一对是 `IL` I/Q。把这一帧的第四列标志从 `0` 改成 `4` 再运行，100 Hz 数据仍留在 CSV 中，但曲线会跳过该点。

## 测量模式

| `Bode_Config.Mode` | 运行与注入位置 | MATLAB 结果 |
| --- | --- | --- |
| 1 / `BODE_PLANT` | 开环固定占空比，在 PWM 更新前注入 | `Vout / D`、`IL / D` |
| 2 / `BODE_CURRENT_LOOP` | 单电流 PI，在电流 PI 输出与 PWM 之间注入 | `-D_before / D_after` |
| 3 / `BODE_VOLTAGE_LOOP` | 双 PI，在电压 PI 与电流内环间的电流参考处注入 | `-Iref_before / Iref_after` |

占空比 `D` 和 `D_after` 使用写入 CMPA 的整数比较值除以整数 TBPRD。功率级使用未经过数字 IIR 的标定响应，包含数字命令到 PWM 生效的延迟。两个环路结果包含原反馈 IIR 和 PWM 更新延迟。扫频模式使用 PI 并关闭两路前馈。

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

启动时 PWM 由单次 Trip 保持关闭；状态机 `Init → Wait（约 1.5 s）→ Rise → Run` 会在进入软启动时自动使能 PWM。扫频模式在 `Wait` 保持 PWM 关断，接受显式许可后才进入 `Rise`。

现有输入前馈为 `Duty_FF = VinFF_Gain * (1 - Vin / V_Ref)`，使用 `VRef_Inv` 缓存；输出前馈完整目标为 `IoutFF_Gain * V_Ref * Iout / Vin`，实际 `IRef_FF` 乘以渐入系数。任一路失效即清零，输出前馈再次有效时从零渐入。

## 代码结构与阅读顺序

```text
main.c                          初始化、启动、后台循环
APP/
  boost_app.c                   控制对象、初始化顺序、时基启动、后台服务
  control_config.c              模式、PI/SMC、标定与前馈参数
  control_algorithm.c           PI/SMC、前馈与控制计算
  bode_sweep.c                  扫频许可、同步注入、I/Q 累加和逐点输出
  control_sampling.c            ADC 换算与滤波
  control_pwm.c                 PWM 参数、占空比更新、Trip 启停
  control_state.c               状态机、软启动、软件保护函数
  adc.c / epwm.c                ADC / PWM 寄存器和快速中断
  timer1.c                      慢速状态调度
  sci.c / dac.c / led.c          通信与调试
  timer0.c / mppt.c / exit.c     当前启动流程未启用的保留模块
  APP_Libraries/                应用头文件
DSP2833x_Librsries/              TI 设备源文件、汇编、链接文件、IQmath
Libraries/                      TI 公共头文件、设备寄存器头文件、浮点库
BoostSerialMonitor.m            普通串口波形监视器
BoostBodeMonitor.m              扫频结果接收、CSV、幅相和绘图
Debug/                          CCS 生成输出，不手工编辑
```

## 理解流程后，用 CCS 和 MATLAB 做单频实验

1. **先选模式。** 在功率级禁能的情况下用 CCS Debug 构建并加载程序，在 [`main.c`](main.c) 的 `BoostScheduler_Start()` 调用前暂停。在 Expressions 写入 `Bode_Config.Mode = 1`，再继续运行。模式在这次启动时锁定，`Bode_Arm` 清零时保持 PWM 关断。
2. **先测时序，再填参数。** 核对 ADC 通道和标定、PWM、死区及 GPIO12/TZ1 的板级接线和关断动作。用示波器测 ADC ISR 的 GPIO64（LED5）周期，将实际中断率填入 `SampleRateHz`。把 `StartHz` 和 `StopHz` 设为同一个目标频率，例如 100 Hz。占空比工作点、扰动幅值、过压和电流限值按实际板卡、供电与负载填写。
3. **许可软启动。** 使用限流供电和已核对的负载。确认 ADC 读数、配置及保护后，写 `Bode_Arm = 1`。配置在此时校验并锁定。等待 `Bode_Status = 4`（READY）。如果显示 `2`，检查下表中的参数和 ADC 测得的输入电压是否在 30–60 V 内。
4. **先监听串口，再启动扫频。** 用实际 COM 号运行 `T = BoostBodeMonitor("COM10", "boost_bode.csv")`，然后以 CCS 实时调试写 `Bode_Start = 1`。结束状态为 `6` 时，先检查 CSV 的 `FrequencyHz`、`Flags`、`Valid1` 和 `Valid2`，再看幅相列。单频结果只有一个点。确认可重复后再测多个频点。
5. **区分停扫和关断。** `Bode_Stop = 1` 撤掉正弦，控制器维持工作点。清零 `Bode_Arm` 才会关断 PWM。换模式时，关断功率级后复位并重新选择。

| 配置字段 | 缺省 / 有效范围 |
| --- | --- |
| `SampleRateHz` | 缺省 0，填写实测值，接受 70–90 kHz |
| `StartHz` / `StopHz` | 缺省 10 / 2000 Hz，最小 2 Hz，最高为采样率的 1/20；起止相同可测单点 |
| `PointsPerDecade` | 缺省 10，接受 1–20，整周期折算后最多 64 个频点 |
| `Amplitude` | 缺省 0，必填；占空比模式最大 0.02，电压外环模式最大 0.5 A |
| `Duty` | 功率级模式必填，`Duty ± Amplitude` 需留在 0.1–0.7 内 |
| `CurrentRef` | 单电流环必填，至少 1 A 且低于 `ILimit` |
| `VoutLimit` / `ILimit` | 缺省 0，按实际板卡、供电和负载填写；电压环的过压限值需高于 75 V |

`Bode_Status` 数值为 0 禁用、1 等待许可、2 配置拒绝、3 等待工作点、4 可启动、5 扫频中、6 完成、7 停止扰动、8 取消许可并关断、9 TZ 关断、10 实验越限关断。配置拒绝会清零 `Bode_Arm`，可修改配置后重新许可。8–10 需复位后才能再次许可。完成或停止扰动后，稳定的工作点可再次启动扫频。普通模式仍使用 `BoostSerialMonitor.m` 和 `Vin,Vout,IL,u` 波形帧，其中 `u` 是占空比命令。

## 同步采集和结果

- Timer1 检查 `Run` 工作点。进入启动就绪前，电压和电流需在各自 0.5 V / 0.2 A 的波动带内持续约 200 ms。两个闭环还检查对应反馈是否接近参考值。
- ADC ISR 根据实测采样率使用整数样本数生成正弦，一点等待至少 8 周期且不少于 200 ms，再累加 8 个整周期。PWM 写入完成后读取 CMPA、CMPB 的影子值。限幅、ADC 满码/零码或 CMPB 变化时保留该点数据并标记无效。
- 扫频模式启用 GPIO12 的低有效 TZ1 复用，ADC 中断监测 TZ 锁存及未滤波 IL/Vout 实验限值。旧版的 `SlowP()` / `ShortOff()` 仍未接入普通模式的周期调度。
- SCI-A 为 115200 baud、8N1。扫频模式使用 `BODE_BEGIN,mode,fs,amplitude,duty,iref,vref,vin,vout,il,iout,count`，每点发送 `BODE,index,freq,flags,inputI,inputQ,output1I,output1Q,output2I,output2Q`，最后发送 `BODE_END,status,count`。频点标志是位掩码，1 为限幅、2 为 ADC 码触轨、4 为采样触发位置变化。I/Q 按 `2/N * sum(x * exp(-j*theta))` 缩放。
- MATLAB 导出包括原始 I/Q、幅相、有效性和工作点的 CSV。低于输入幅值门限的点留空，缺省门限为 0.001 占空比或 0.01 A，可用脚本第三个参数调整。可用 `BoostBodeMonitor("captured_sci.txt", "boost_bode.csv", [], false)` 离线处理保存的串口原文。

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
