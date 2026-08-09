# IOUT 负载电流前馈与双环 PI 调试说明

## 1. 文档目的

本文按当前工作区源码总结 Boost 控制器中的输出电流前馈（IOUT Feedforward）实现，供后续 AI 分析实验问题。
当前源码与部分旧说明文档中的默认模式、PI 参数和 ADC 固定测试值描述并不完全一致，分析时应以本文列出的当前源码为准。

本文涉及的主要代码：

- `APP/control_sampling.c`：ADC数据处理。
- `APP/control_algorithm.c`：前馈计算、双环PI和限幅。
- `APP/control_state.c`：状态切换时的前馈复位。
- `APP/adc.c`：ADC初始化、SEQ1中断和实时调用顺序。
- `APP/APP_Libraries/control_types.h`：前馈标志、ADC变量和控制变量定义。

## 2. 当前实验配置

`Control_Init()` 当前选择负载电流前馈加双环 PI：

```c
p->flag.InnerLoopMode = INNER_LOOP_PI;
p->flag.OuterLoopMode = OUTER_LOOP_PI;
p->flag.CtrlMode      = CTRL_MODE_DUAL_LOOP;
p->flag.SoftStartEn   = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 1U;
```

因此当前只启用输出电流前馈，不启用输入电压占空比前馈。

### 2.1 输出电流前馈参数

| 参数 | 当前值 | 含义 |
| --- | ---: | --- |
| `IoutFF_Gain` | 0.5 | 输出电流前馈增益 |
| `VinFF_Min` | 20 V | 允许前馈除以Vin的最低输入电压 |
| `VRefFF_Min` | 30 V | 允许前馈计算的最低电压参考值 |
| `IoutFF_Min` | 0.1 A | 允许前馈计算的最低输出电流 |
| `IoutFF_RampStep` | 0.00025 | 每次有效控制调用的渐入步长 |
| `V_Loop.OutMin` | 0 A | 最终电感电流参考下限 |
| `V_Loop.OutMax` | 14 A | 最终电感电流参考上限 |

### 2.2 当前 PI 参数

控制计算周期按源码设置为：

```text
pwm.Ts = 2 / 160 kHz = 12.5 us
```

| 控制环 | Kp | Ki | Ki_Ts | 其他限制 |
| --- | ---: | ---: | ---: | --- |
| 电压外环PI | 0.01 | 25.0 | 0.0003125 | 误差限制为 -5～5 V，输出限制为0～14 A |
| 电流内环PI | 0.015 | 75.0 | 0.0009375 | 误差不钳位，输出占空比限制为0.1～0.7 |

`Ki_Ts` 为初始化时计算的 `Ki * pwm.Ts`。

## 3. IOUT ADC 数据链

### 3.1 ADC触发和控制频率

- ePWM1工作在160 kHz增减计数模式。
- SOCA在ePWM1向下计数到CMPB时提前触发，使ADC实际保持时刻接近 `TBCTR=0`。
- SOCA每个PWM周期触发一次SEQ1，约160 kHz。
- `INT_MOD_SEQ1=1`，每完成两次SEQ1序列才请求一次ADC中断。
- `Process_Valley_Samples()`、前馈计算、双环PI和PWM更新的静态调用频率约为80 kHz。
- 实际中断频率仍应使用GPIO或示波器确认。

ADC中断中的实际顺序为：

```text
ePWM1 SOCA
  -> ADC SEQ1
  -> adc_isr()
  -> Process_Valley_Samples()
  -> Control_Loop_Compute()
  -> PWM_Update()
```

### 3.2 IOUT采样和标定

ADC配置为同步采样模式：

```c
AdcRegs.ADCTRL1.bit.ACQ_PS    = 5;
AdcRegs.ADCTRL3.bit.SMODE_SEL = 1;
AdcRegs.ADCMAXCONV.bit.MAX_CONV1 = 0x1;
AdcRegs.ADCCHSELSEQ1.bit.CONV00  = 0x0;
AdcRegs.ADCCHSELSEQ1.bit.CONV01  = 0x1;
```

软件当前按下列关系读取四个结果：

| ADC结果 | 软件变量 | 预期ADC引脚 |
| --- | --- | --- |
| `ADCRESULT0` | `IL` | ADCINA0 |
| `ADCRESULT1` | `Vout` | ADCINB0 |
| `ADCRESULT2` | `Vin` | ADCINA1 |
| `ADCRESULT3` | `Iout` | ADCINB1 |

IOUT处理公式为：

```text
Raw_Result_3 = ADCRESULT3 >> 4
ADC_Voltage  = Raw_Result_3 * 3.0 / 4095
TempIo       = ADC_Voltage * 0.001 + TempIo_old * 0.999
Iout         = 4.9667 * TempIo - 0.0147
```

当前真实标定赋值已经恢复，以下固定测试值只保留为注释，不再执行：

```c
// p->adc.Iout = 1.5f;
```

### 3.3 IIR滤波造成的延迟

四路ADC信号共用：

```c
#define IIR_ALPHA 0.001f
```

按约80 kHz更新频率估算，IOUT一阶IIR的时间常数约为：

```text
tau ≈ Ts / alpha = 12.5 us / 0.001 = 12.5 ms
```

约37.5 ms后才能达到阶跃终值的95%左右，对快速负载阶跃而言，这会直接延迟 `IRef_FF` 的变化。该滤波延迟是分析“前馈响应不明显或响应较慢”时的重要检查点，但不能在未评估采样噪声前直接修改。

## 4. 输出电流前馈实现

前馈函数为`Iout_Feedforward_Compute()`。完整目标值和实际加入值分别为：

```text
IRef_FF_Target = clamp(IoutFF_Gain * V_Ref * Iout / Vin, 0, 14)
IoutFF_Ramp = clamp(IoutFF_Ramp + 0.00025, 0, 1)
IRef_FF = IRef_FF_Target * IoutFF_Ramp
```

按约80 kHz控制频率估算，渐入系数约4000次调用后达到1，对应约50 ms。渐入过程只增加一次加法和一次乘法，没有增加除法；原前馈公式中的一次`/Vin`保持不变。

当前增益为0.5，因此在 `V_Ref=75 V` 时，每1 A输出电流对应的理论前馈值为：

| Vin | 每1 A Iout产生的 IRef_FF |
| ---: | ---: |
| 30 V | 1.25 A |
| 45 V | 0.833 A |
| 60 V | 0.625 A |

计算结果最终限制在 `V_Loop.OutMin` 到 `V_Loop.OutMax`，即0～14 A。

### 4.1 生效条件

以下条件必须同时满足，前馈才会参与控制：

1. `IoutFeedforwardEnable != 0U`。
2. 状态机处于 `Run`。
3. `CtrlMode == CTRL_MODE_DUAL_LOOP`。
4. `OuterLoopMode == OUTER_LOOP_PI`。
5. `Vin > VinFF_Min`，当前要求Vin大于20 V。
6. `V_Ref > VRefFF_Min`，当前要求V_Ref大于30 V。
7. `Iout > IoutFF_Min`，当前要求Iout大于0.1 A。

任一条件不满足时，代码立即执行：

```c
p->ctr.IRef_FF = 0.0f;
p->ctr.IoutFF_Ramp = 0.0f;
p->flag.IoutFeedforwardActive = 0U;
```

有效计算后，只有 `IRef_FF > 0` 时 `IoutFeedforwardActive` 才置1。

### 4.2 状态机影响

双环软启动过程为：

```text
Init -> Wait -> Rise(V_Ref从60 V升至75 V) -> Run
```

`Iout_Feedforward_Compute()`明确要求 `StateM == Run`，所以：

- `Rise`阶段即使Enable为1，`IRef_FF`仍会被清零。
- 只有V_Ref到达75 V、状态机切换到Run后，输出电流前馈才开始从0渐入。
- 进入Rise或Err时，`Feedforward_Reset()`会清除前馈及对应反馈分量。

输出电流前馈失效时立即清零；运行中重新使能或有效条件恢复时，`IoutFF_Ramp`从0重新执行约50 ms渐入。输入电压前馈仍无Blend。

## 5. 与双环 PI 的叠加关系

### 5.1 电压外环

双环PI路径首先计算输出电流前馈，然后计算电压PI反馈：

```text
IRef_FF_Target = clamp(0.5 * V_Ref * Iout / Vin, 0, 14)
IRef_FF = IRef_FF_Target * IoutFF_Ramp

电压PI临时输出范围：
[0 - IRef_FF, 14 - IRef_FF]

IRef_Feedback = Voltage_PI(V_Ref, Vout)
I_Ref = clamp(IRef_Feedback + IRef_FF, 0, 14)
```

临时移动PI输出范围的目的是为前馈分量预留空间，使合成后的 `I_Ref` 不超过0～14 A，并减小积分饱和。前馈加入后，电压PI允许产生负的 `IRef_Feedback` 来抵消过大的前馈量。

### 5.2 电流内环

当前 `VinFeedforwardEnable=0U`，因此 `Duty_FF`被清零，电流内环关系简化为：

```text
Duty_Feedback = Current_PI(I_Ref, IL)
u = clamp(Duty_Feedback, 0.1, 0.7)
CMPA = TBPRD * u
```

完整数据流如下：

```text
ADCRESULT3
  -> IOUT滤波与标定
  -> Iout
  -> 0.5 * V_Ref * Iout / Vin
  -> 完整前馈目标 * IoutFF_Ramp
  -> IRef_FF
                         +------------------------+
V_Ref - Vout -> 电压PI -> IRef_Feedback          |
                         +-> I_Ref(0～14 A)       |
                                  |              |
                                  v              |
                         I_Ref - IL -> 电流PI     |
                                  |              |
                                  v              |
                           u(0.1～0.7) -> PWM     |
```

## 6. 前馈复位位置

以下路径会清除输出电流前馈：

- 控制模式为开环或单电流环。
- 双环外环选择SMC而不是PI。
- 前馈生效条件中的任一项不满足。
- 进入Rise状态时统一复位PI、SMC和前馈状态。
- 进入Err状态时执行 `Feedforward_Reset()` 并关闭PWM。

前馈没有独立分频器，每次约80 kHz有效控制调用都会重新计算，并执行一次浮点 `/ Vin`。

## 7. 当前调试可观测性

建议在CCS Expressions、Watch或调试通信中同时观察：

| 变量 | 用途 |
| --- | --- |
| `p->flag.StateM` | 确认是否已进入Run |
| `p->flag.IoutFeedforwardEnable` | 配置是否启用 |
| `p->flag.IoutFeedforwardActive` | 当前是否实际参与 |
| `p->adc.Iout` | 前馈输入是否正确、稳定 |
| `p->adc.Vin`、`p->ctr.V_Ref` | 公式分子、分母及阈值条件 |
| `p->adc.Vout` | 电压外环反馈 |
| `p->adc.IL` | 电流内环反馈 |
| `p->ctr.IRef_FF` | 输出电流前馈分量 |
| `p->ctr.IoutFF_Ramp` | 0～1渐入进度 |
| `p->ctr.IRef_Feedback` | 电压PI反馈分量 |
| `p->ctr.I_Ref` | 合成后的电流参考 |
| `p->ctr.V_Loop.Out` | 电压PI内部累加状态 |
| `p->ctr.Duty_Feedback`、`p->ctr.u` | 电流PI输出和最终占空比 |

### 7.1 当前 SCI 输出限制

`adc_isr()` 当前实际传给SCI的四个量是：

```text
Vin, Vout, IL, u
```

`SCIA_DEBUG_UPDATE_DIV=400`，按80 kHz ADC ISR估算快照请求频率约200 Hz，但后台发送不及时会增加 `DroppedFrames`。

当前SCI没有输出 `Iout`、`IRef_FF`、`IRef_Feedback` 或 `I_Ref`，因此仅凭现有四列串口数据无法完整判断负载电流前馈是否正确生效。`adc.c`中的SCI映射注释也与实际传参不一致，分析时应以函数实参为准。

## 8. 需要优先核实的风险点

1. **IOUT标定**：用已知电流同时记录原始ADC码、ADC引脚电压、软件Iout和外部电流表结果，确认增益、偏置和极性。
2. **同步采样映射**：当前使用 `SMODE_SEL=1`、`MAX_CONV1=1` 和 `CONV00/CONV01`。必须结合F28335 ADC手册及实际引脚确认 `ADCRESULT3`确实对应ADCINB1。
3. **IIR延迟**：`IIR_ALPHA=0.001`可能使负载阶跃前馈延迟数十毫秒。
4. **状态条件**：Rise阶段前馈必定无效，必须确认观察时已经进入Run。
5. **阈值跳变**：Iout在0.1 A附近或Vin在20 V附近抖动时，前馈可能反复启停。
6. **电压PI抵消**：稳态时 `IRef_Feedback`可能自动抵消部分 `IRef_FF`，不能只看最终 `I_Ref`判断前馈是否计算正确。
7. **外环饱和**：若 `IRef_FF`接近14 A，电压PI可用正向调节空间会明显减小。
8. **渐入时间基准**：50 ms基于约80 kHz静态推算；必须结合实测控制频率确认。输入电压前馈仍无Blend。
9. **保护状态**：当前软件OCP、OVP、UVP和输出短路检测没有在主调度路径中周期执行，真实功率实验不能依赖这些软件函数代替硬件保护。

## 9. 建议提供给 AI 的调试数据

请在问题描述中补充以下信息，避免AI只能根据代码猜测：

| 项目 | 实测值/现象 |
| --- | --- |
| 具体问题 | 例如开启前馈后振荡、超调、无明显改善或I_Ref异常 |
| Vin、Vout、负载功率 | 待填写 |
| 负载阶跃前后Iout | 待填写 |
| `StateM` | 待填写 |
| `IoutFeedforwardEnable/Active` | 待填写 |
| `Iout` | 待填写 |
| `IRef_FF` | 待填写 |
| `IRef_Feedback` | 待填写 |
| `I_Ref` | 待填写 |
| `IL` | 待填写 |
| `u`及是否碰到0.1/0.7限幅 | 待填写 |
| 前馈关闭时的对照波形 | 待填写 |
| 前馈开启时的对照波形 | 待填写 |
| 原始ADCRESULT3及外部电流表 | 待填写 |
| 示波器时基、探头位置和触发条件 | 待填写 |

建议至少提供同一输入电压、同一负载阶跃下的两组对照数据：

```text
Case A: IoutFeedforwardEnable = 0U
Case B: IoutFeedforwardEnable = 1U
```

除Enable外保持PI参数、负载、输入电压、软启动和采样配置一致，并同时比较 `Iout`、`IRef_FF`、`IRef_Feedback`、`I_Ref`、`Vout`、`IL`和`u`。

## 10. 当前结论边界

- 源码可以确认输出电流前馈已接入双环电压PI输出端，并带有运行条件、复位和限幅。
- 源码可以确认输出电流前馈再次有效后按0.00025步长从0渐入，渐入不增加除法。
- 源码可以确认当前真实IOUT标定路径已经启用，输入电压前馈关闭。
- 约80 kHz控制频率和IIR延迟为静态推算，需要硬件测量确认。
- ADC同步采样通道、IOUT标定准确性、72 ticks采样提前量和实际前馈效果仍需实验验证。
- 本文只总结当前实现，不代表当前参数已经完成600 W工况验证。
