# Boost 环路控制与前馈实现说明

## 1. 文档目的

本文依据当前工作区中的实际代码，说明输入电压前馈、输出电流前馈、PI 反馈分量及控制模式之间的关系。
实现来源主要为：

- `APP/control_algorithm.c`：前馈计算、PI 动态限幅和环路调度。
- `APP/control_state.c`：状态切换时的前馈复位。
- `APP/APP_Libraries/control_types.h`：前馈标志和 `ControlValues` 成员。
- `APP/adc.c`：前馈所处的 ADC ISR 调用链。

当前输出电流前馈没有分频机制，但增加了约50 ms线性渐入；输入电压前馈仍无Blend。

## 2. 当前默认配置

`Control_Init()` 当前配置为双环 PI，并默认使能两路前馈：

```c
p->flag.CtrlMode      = CTRL_MODE_DUAL_LOOP;
p->flag.OuterLoopMode = OUTER_LOOP_PI;
p->flag.InnerLoopMode = INNER_LOOP_PI;
p->flag.SoftStartEn   = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 1U;
p->flag.VinFeedforwardActive  = 0U;
p->flag.IoutFeedforwardActive = 0U;
```

前馈参数为：

```c
p->ctr.VinFF_Gain    = 1.0f;
p->ctr.IoutFF_Gain   = 0.5f;
p->ctr.VinFF_Min     = 20.0f;
p->ctr.VRefFF_Min    = 30.0f;
p->ctr.VRef_Inv      = 0.0f;
p->ctr.IoutFF_Min    = 0.1f;
p->ctr.Duty_FF       = 0.0f;
p->ctr.IRef_FF       = 0.0f;
p->ctr.IoutFF_Ramp   = 0.0f;
p->ctr.IoutFF_RampStep = 0.00025f;
p->ctr.Duty_Feedback = 0.0f;
p->ctr.IRef_Feedback = 0.0f;
```

## 3. 前馈变量含义

| 变量 | 含义 |
| --- | --- |
| `VinFF_Gain` | 输入电压前馈增益 |
| `IoutFF_Gain` | 输出电流前馈增益 |
| `VinFF_Min` | 允许前馈计算的最小输入电压 |
| `VRefFF_Min` | 允许前馈计算的最小电压参考值 |
| `VRef_Inv` | `1 / V_Ref` 缓存，用于消除输入前馈实时除法 |
| `IoutFF_Min` | 输出电流前馈的最小有效电流 |
| `Duty_FF` | 输入电压前馈产生的占空比分量 |
| `IRef_FF` | 输出电流前馈产生的电流参考分量 |
| `IoutFF_Ramp` | 输出电流前馈渐入系数，范围0～1 |
| `IoutFF_RampStep` | 每次控制调用的渐入步长，当前为0.00025 |
| `Duty_Feedback` | 电流 PI 产生的占空比反馈分量 |
| `IRef_Feedback` | 电压 PI 产生的电流参考反馈分量 |

运行时标志：

| 标志 | 含义 |
| --- | --- |
| `VinFeedforwardEnable` | 请求启用输入电压前馈 |
| `IoutFeedforwardEnable` | 请求启用输出电流前馈 |
| `VinFeedforwardActive` | 当前 `Duty_FF > 0` |
| `IoutFeedforwardActive` | 当前 `IRef_FF > 0` |

`Enable` 是配置命令，`Active` 是计算结果状态。即使 Enable 为 1，模式、状态或采样条件无效时 Active 仍为 0。

## 4. 输入电压前馈

### 4.1 公式和叠加位置

控制框图公式为：

```text
Duty_FF = VinFF_Gain × (1 - Vin / V_Ref)
u = clamp(Duty_Feedback + Duty_FF, MIN_Duty, MAX_Duty)
```

输入电压前馈叠加在电流 PI 输出上，而不是替代电流 PI。

### 4.2 倒数缓存

为了避免在 ADC ISR 中反复执行 `Vin / V_Ref`，代码缓存：

```text
VRef_Inv = 1 / V_Ref
Duty_FF = VinFF_Gain × (1 - Vin × VRef_Inv)
```

`Feedforward_UpdateVRefCache()` 在以下路径刷新缓存：

- `Control_Init()` 完成前馈阈值和初始 `V_Ref` 设置后。
- `StateMRiseEnter()` 将 `V_Ref` 设置为 60 V 后。
- 双环软启动每次修改 `V_Ref` 后，包括直接跳到 75 V 的路径。

当 `V_Ref <= VRefFF_Min` 时，`VRef_Inv` 被置为 0。

### 4.3 生效条件

输入电压前馈同时满足以下条件才参与控制：

1. `VinFeedforwardEnable != 0`。
2. 状态机处于 `Run`。
3. 控制模式为电流单环或双环。
4. 电流内环为 PI。
5. `Vin > VinFF_Min`。
6. `V_Ref > VRefFF_Min`。
7. `Vin < V_Ref`。

条件无效时 `Duty_FF` 和 Active 标志立即清零。有效结果限制在 `[0, MAX_Duty]`。

## 5. 输出电流前馈

### 5.1 公式和叠加位置

控制框图公式为：

```text
IRef_FF_Target = clamp(IoutFF_Gain × V_Ref × Iout / Vin,
                       V_Loop.OutMin,
                       V_Loop.OutMax)
IoutFF_Ramp = clamp(IoutFF_Ramp + IoutFF_RampStep, 0, 1)
IRef_FF = IRef_FF_Target × IoutFF_Ramp
I_Ref = clamp(IRef_Feedback + IRef_FF,
              V_Loop.OutMin,
              V_Loop.OutMax)
```

输出电流前馈叠加在电压 PI 输出上，用于提前提供负载所需的电感电流参考。

### 5.2 生效条件

输出电流前馈同时满足以下条件才参与控制：

1. `IoutFeedforwardEnable != 0`。
2. 状态机处于 `Run`。
3. 控制模式为双环。
4. 电压外环为 PI。
5. `Vin > VinFF_Min`。
6. `V_Ref > VRefFF_Min`。
7. `Iout > IoutFF_Min`。

条件无效时`IRef_FF`、`IoutFF_Ramp`和Active标志立即清零。再次有效后，渐入系数从0开始，按当前约80 kHz控制频率静态估算约50 ms达到1。

输出电流前馈没有 Counter/Divider；每次有效控制调用都重新计算，并保留一次`/ Vin`浮点除法。渐入过程只增加一次加法和一次乘法，不增加除法。

## 6. 控制模式矩阵

| 控制路径 | 输出电流前馈 `IRef_FF` | 输入电压前馈 `Duty_FF` |
| --- | --- | --- |
| 开环 | 禁用并复位 | 禁用并复位 |
| 单环 + 电流 PI | 禁用并复位 | 可用 |
| 单环 + 电流 SMC | 禁用并复位 | 禁用并复位 |
| 双环 + 电压 PI + 电流 PI | 可用 | 可用 |
| 双环 + 电压 SMC + 电流 PI | 禁用并复位 | 可用 |
| 双环 + 电压 PI + 电流 SMC | 可用 | 禁用并复位 |
| 双环 + 电压 SMC + 电流 SMC | 禁用并复位 | 禁用并复位 |

电流 SMC 已包含电压相关的等效控制项，因此不再叠加输入电压前馈。电压 SMC 已直接使用负载电流，
因此不再叠加输出电流前馈。

## 7. PI 动态限幅与抗饱和

前馈与 PI 反馈相加前，代码临时移动 PI 输出范围，为前馈分量保留空间：

```text
电压PI临时范围:
[V_Loop.OutMin - IRef_FF, V_Loop.OutMax - IRef_FF]

电流PI临时范围:
[MIN_Duty - Duty_FF, MAX_Duty - Duty_FF]
```

PI 计算结束后恢复原始限幅；反馈与前馈合成后再执行最终限幅。不得删除其中任意一层限幅。

## 8. 前馈复位与开关行为

前馈在以下路径复位：

- 开环控制。
- 单环模式复位输出电流前馈。
- 电流内环为 SMC 时复位输入电压前馈。
- 电压外环为 SMC 时复位输出电流前馈。
- 进入 Rise 时复位 PI、SMC、两路前馈、IOUT渐入系数和对应反馈分量。
- 进入 Err 时复位前馈并关闭 PWM。
- 前馈函数检测到使能、状态、模式或采样条件无效。

输出电流前馈关闭或条件无效时立即清零；重新有效后从0线性渐入，不再直接加入完整目标值。
输入电压前馈仍无Blend，在线切换可能造成占空比跳变，应在低功率安全工况下验证。

## 9. 除法与执行频率

当前前馈实时路径的变量除法为：

| 来源 | 每次有效控制调用 |
| --- | ---: |
| 输入电压前馈 | 0 次，使用 `VRef_Inv` 乘法 |
| 输出电流前馈 | 1 次，`... / Vin` |
| IOUT前馈渐入 | 0次除法；每次有效调用增加一次加法和一次乘法 |
| 输出前馈分频 | 已删除 |

当前 PWM 为 160 kHz，SEQ1 每个 PWM 周期触发一次，但 `INT_MOD_SEQ1 = 1` 使 ADC 每完成两次序列才请求中断，
因此控制调用频率静态推算约为 80 kHz。剩余 `FS$$DIV` 由快速浮点补充库
`rts2800_fpu32_fast_supplement_coff.lib` 的 `div_f32.obj` 提供。

## 10. 当前调试状态与风险

当前有效的`Process_Valley_Samples()`已经使用真实ADC标定赋值，以下固定测试值只保留为注释：

```c
IL = 2.0f;
Vout = 40.0f;
Vin = 30.0f;
Iout = 1.5f;
```

当前双环及前馈使用实际SEQ1换算值。闭环功率测试前仍必须在PWM禁止、低能量条件下验证通道映射、原始码和Gain/Offset。

## 11. 验证清单

- 确认输出电流前馈渐入不包含除法、Counter或Divider，并在约4000次有效调用后到达1。
- 确认 `VRef_Inv` 在所有代码内 `V_Ref` 更新路径后刷新。
- 30/45/60 V 输入、75 V 参考时，`Duty_FF` 理论值分别约为 0.6/0.4/0.2。
- 验证 `I_Ref = IRef_Feedback + IRef_FF` 和 `u = Duty_Feedback + Duty_FF`，且最终结果不越限。
- 测量前馈关闭、单开和同时开启时的 ADC ISR 执行时间。
- 在低压限流条件下验证输入电压阶跃、负载阶跃和前馈在线切换。
