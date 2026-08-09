# Boost 控制实验步骤

本文档用于指导本工程依次开展开环控制、单电流环 PI 控制和电压外环/电流内环双环 PI 控制实验。硬件基线为 30～60 V 输入、75 V 输出、160 kHz 开关频率和 600 W 额定功率。

> 安全原则：首次上电必须关闭 PWM，使用限流直流电源并从低电压、低功率开始。确认采样、互补 PWM、死区和硬件保护正确后，才能逐级增加功率。开环与单电流环仅用于低功率验证，不应直接进行 600 W 实验。

## 1. 推荐实验顺序

1. 不带功率或断开主功率回路，验证 ADC、PWM、死区、Trip Zone 和调试波形。
2. 开环、关闭全部前馈，低压低占空比验证功率级方向和基本增益。
3. 单电流环 PI、关闭全部前馈，验证电感电流跟踪和限幅。
4. 双环 PI、关闭全部前馈，验证 75 V 稳压和负载阶跃响应。
5. 在闭环已经稳定的基础上，依次验证输入电压前馈、输出电流前馈以及两者同时开启。
6. 仅在全部检查项通过后，以 60 V 输入逐级提升到 600 W。

## 2. 当前工程状态：上电前必须了解

### 2.1 当前默认控制模式

`APP/control_config.c` 的 `Control_Init()` 当前配置为：

```c
p->flag.InnerLoopMode = INNER_LOOP_PI;
p->flag.OuterLoopMode = OUTER_LOOP_PI;
p->flag.CtrlMode      = CTRL_MODE_DUAL_LOOP;
p->flag.SoftStartEn   = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 1U;
p->flag.IoutFeedforwardEnable = 1U;
```

即：双环 PI、软启动开启、输入电压前馈和输出电流前馈同时开启。进行基础 PI 实验时，应先把两个前馈使能均设置为 `0U`。

### 2.2 ADC 当前使用固定测试值

`APP/control_sampling.c` 的 `Process_Valley_Samples()` 当前没有把 ADC 换算结果写入控制变量，而是使用固定值：

```c
p->adc.IL   = 2.0f;
p->adc.Vout = 40.0f;
p->adc.Vin  = 30.0f;
p->adc.Iout = 1.5f;
```

对应的真实采样换算语句目前被注释。未恢复并校准真实采样前，禁止进行实际闭环功率实验，否则 PI 控制器看到的反馈不会随硬件变化。

当前换算系数为：

| 采样量 | `Gain` | `Offset` |
| --- | ---: | ---: |
| 电感电流 `IL` | 7.5602 | -0.0194 |
| 输出电压 `Vout` | 39.749 | -0.1848 |
| 输入电压 `Vin` | 25.151 | -0.3459 |
| 输出电流 `Iout` | 4.9667 | -0.0147 |

这些数值属于板级标定参数。恢复采样时只取消所需赋值语句的注释，不要在没有实测依据时修改 `Gain` 或 `Offset`。

### 2.3 软件保护当前未投入运行

`APP/timer.c` 的 Timer1 中断中，`SlowP(p)` 当前被注释；`ShortOff(p)` 也没有在当前控制路径中调用。因此代码中虽然定义了软件过流、过压、欠压和短路判据，但它们目前不是有效的实时保护。

现有软件判据包括：

| 保护 | 当前阈值/计数 |
| --- | --- |
| 电感过流 | `IL > 15 A`，累计超过 100 次慢速保护调用 |
| 输出过压 | `Vout > 150 V`，累计超过 20 次慢速保护调用 |
| 输出欠压 | 运行时 `Vout < 25 V`，累计超过 100 次慢速保护调用 |
| 短路判据 | `Iout > 15 A` 且 `Vout < 7.5 V` |

当前硬件 Trip Zone 只配置了 `TZ1`。不能把尚未调用的软件保护当作实验安全保障；功率实验必须先确认板上硬件比较器、门极驱动封锁和 `TZ1` 的实际动作。

### 2.4 控制与采样时序

- CPU 时钟：150 MHz。
- PWM 频率：160 kHz。
- `pwm.Ts = 2 / PWM_Freq = 12.5 us`，用于 PI 积分系数。
- ePWM SOCA 每个 PWM 周期触发 ADC SEQ1。
- `INT_MOD_SEQ1 = 1`，ADC 中断按静态配置约为 80 kHz；必须通过 GPIO 翻转或示波器实测确认。
- PWM 死区设置约为 0.1 us，`DBRED` 和 `DBFED` 均为 15 个计数。
- Timer1 的状态机调用周期为 5 ms。默认等待约 1.5 s 后进入 `Rise`，随后由状态机调用 `PWM_Enable()`；上电时不能假定 PWM 会一直保持关闭。
- 按当前 5 ms 状态机周期估算，默认电压、电流和占空比软启动斜坡分别约为 0.5 s、0.5 s 和 0.25 s。

改变 PWM 频率或 ADC 中断节拍会改变离散控制器的实际积分作用，不能只修改频率而不重新核对 `pwm.Ts` 和 PI 参数。

## 3. 三种模式的快速配置

以下变量均在 `APP/control_config.c` 的 `Control_Init()` 中设置：

| 实验模式 | `CtrlMode` | `InnerLoopMode` | `OuterLoopMode` | `SoftStartEn` | 初始前馈 |
| --- | --- | --- | --- | --- | --- |
| 开环 | `CTRL_MODE_OPEN_LOOP` | 保持 `INNER_LOOP_PI` | 保持 `OUTER_LOOP_PI` | `SOFTSTART_ENABLE` | 两项均为 `0U` |
| 单电流环 PI | `CTRL_MODE_SINGLE_LOOP` | `INNER_LOOP_PI` | 保持 `OUTER_LOOP_PI` | `SOFTSTART_ENABLE` | 两项均为 `0U` |
| 双环 PI | `CTRL_MODE_DUAL_LOOP` | `INNER_LOOP_PI` | `OUTER_LOOP_PI` | `SOFTSTART_ENABLE` | 两项均为 `0U` |

`InnerLoopMode` 和 `OuterLoopMode` 应明确保持为 PI，避免误选 `INNER_LOOP_SMC` 或 `OUTER_LOOP_SMC`。前馈应在对应的无前馈闭环已经稳定后再开启。

## 4. 所有实验共用的上电检查

### 4.1 硬件和供电

- 核对功率板版本、46 uH 电感、母线电容、MOSFET、驱动器和电流传感器量程。
- 核对直流电源的输出范围和限流值；首次闭环验证使用明显低于额定功率的限流。
- 接入独立的输入电压、输出电压和电流测量设备，不能只依赖控制器 ADC。
- 使用电子负载或已确认安全的负载，避免空载时因能量无处释放导致输出过冲。
- 确认急停、输入保险和硬件过流封锁可用。

### 4.2 PWM、死区和保护

- 在主功率回路不带电时，检查两个互补 PWM 的频率均为 160 kHz。
- 检查极性、死区和同步整流管时序，确认没有上下管直通。
- 人为触发 `TZ1`，确认 PWM 立即进入预期安全状态，并确认故障清除流程。
- 确认上电、复位和调试器暂停时 PWM 不会意外输出。
- 不要为了实验方便提高占空比上限、过流阈值或屏蔽硬件保护。

### 4.3 ADC 与极性

- 恢复 `Process_Valley_Samples()` 中真实采样赋值，移除或注释四个固定测试值。
- 在 PWM 禁止时分别核对 `Vin`、`Vout`、`IL`、`Iout` 的零点和直流标定。
- 确认电流正方向与控制误差定义一致；增加占空比后，`IL` 应向正方向增加。
- 使用示波器检查 ADC 采样点是否避开开关尖峰。
- 确认采样值没有超量程、负饱和、明显跳变或通道错位。
- 核对 `APP/APP_Libraries/control_types.h` 中的 `IIR_ALPHA = 0.001f`。按约 80 kHz 更新率估算，其等效低通截止频率只有约 12.7 Hz，可能给电流反馈带来明显延迟；闭环上电前必须用实测波形评估，不能在未验证滤波延迟时直接沿用现有 PI 增益。

### 4.4 调试和记录

- SCI 当前为 115200 bit/s，数据顺序为 `Vin`、`Vout`、`IL`、`Iout`。
- SCI 更新分频为 400，仅适合观测慢变量；环路瞬态应使用 CCS Graph、GPIO 或示波器。
- DAC 输出当前未启用。如需使用 DAC，先核对其量程和更新时序。
- 每次修改只改变一组参数，并记录源码版本、输入电压、负载、限流、参考值、占空比和波形。

### 4.5 编译检查

修改后通过 CCS 执行 `Project > Build Project`。也可在已配置 TI 工具链的命令行中执行：

```text
gmake -C Debug all
```

不要手工修改 `Debug/` 下的生成文件。编译必须没有新增警告或链接错误。

## 5. 开环控制实验

### 5.1 需要修改的变量

在 `Control_Init()` 中设置：

```c
p->flag.CtrlMode       = CTRL_MODE_OPEN_LOOP;
p->flag.InnerLoopMode  = INNER_LOOP_PI;
p->flag.OuterLoopMode  = OUTER_LOOP_PI;
p->flag.SoftStartEn    = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 0U;
```

开环占空比软启动参数位于 `APP/control_state.c` 文件开头：

```c
#define RISE_D_TARGET  0.2f
#define RISE_D_STEP    0.002f
```

公共占空比边界在 `Control_Init()` 中设置：

```c
p->ctr.MIN_Duty = 0.1f;
p->ctr.MAX_Duty = 0.7f;
```

`RISE_D_TARGET` 是本模式最主要的实验变量；`RISE_D_STEP` 决定占空比爬升速度。不要把 `MAX_Duty` 当作正常实验目标，也不要在未核对硬件安全裕量时修改它。

低功率首次实验还应根据实际输入电压降低 `RISE_D_TARGET`。默认 `0.2f` 是 60 V 到 75 V 理想工作点的估算值，不是所有输入条件下的安全起点。

### 5.2 目标值估算

理想连续导通 Boost 的关系为：

```text
Vout ≈ Vin / (1 - Duty)
Duty ≈ 1 - Vin / Vout
```

在 60 V 输入、75 V 输出时，理想占空比约为 0.20。实际结果会受死区、压降、负载、效率和电感纹波影响，因此该公式只用于初始估算，不能代替实测。

在 30 V 输入时，理想 75 V 输出需要约 0.60 占空比，能量和电流应力显著更高。首次开环实验不应直接按该点设置。

### 5.3 实验步骤

1. PWM 保持禁止，确认 ADC、PWM、死区和 `TZ1` 检查均通过。
2. 将输入电源设置为低风险工作点，并设置较低限流。
3. 设定较小的 `RISE_D_TARGET`，编译下载后再允许 PWM。
4. 同时观察 `Vin`、`Vout`、`IL`、`Iout` 和实际占空比。
5. 小步增加 `RISE_D_TARGET`，每一步都等待稳态并记录波形。
6. 验证输出随占空比增加而上升，且没有异常尖峰、磁饱和或直通。
7. 完成低功率验证后关闭 PWM，再修改下一组参数。

### 5.4 通过条件与停止条件

通过条件：

- 实测 PWM 频率、极性和死区正确。
- 实际占空比与命令一致，软启动单调且无突跳。
- 输出变化方向符合 Boost 关系。
- 电感电流波形连续、纹波合理，没有饱和迹象。
- `TZ1` 能可靠封锁 PWM。

立即停止的情况：

- 电流达到电源限流或硬件安全边界。
- 输出电压出现不可控上升。
- 电感电流斜率、纹波或声音异常。
- 上下管波形存在直通风险。
- ADC 值与外部仪表明显不一致。

## 6. 单电流环 PI 实验

### 6.1 需要修改的变量

在 `Control_Init()` 中设置：

```c
p->flag.CtrlMode       = CTRL_MODE_SINGLE_LOOP;
p->flag.InnerLoopMode  = INNER_LOOP_PI;
p->flag.OuterLoopMode  = OUTER_LOOP_PI;
p->flag.SoftStartEn    = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 0U;
```

电流参考软启动参数位于 `APP/control_state.c` 文件开头：

```c
#define RISE_I_REF_START  2.0f
#define RISE_I_TARGET     6.0f
#define RISE_I_REF_STEP   0.04f
```

电流 PI 和输出限幅在 `Control_Init()` 中：

```c
p->ctr.I_Loop.Ki     = 1143478.4318f / p->pwm.TBPRD;
p->ctr.I_Loop.Ki_Ts  = p->ctr.I_Loop.Ki * p->pwm.Ts;
p->ctr.I_Loop.Kp     = 487.0020f / p->pwm.TBPRD;
p->ctr.I_Loop.OutMax = 0.7f;
p->ctr.I_Loop.OutMin = 0.1f;
```

优先只修改 `RISE_I_TARGET` 进行电流给定实验。`RISE_I_REF_START` 和 `RISE_I_REF_STEP` 影响起始电流与爬升速度；`Kp`、`Ki` 只能在确认采样频率、功率级参数和电流极性后逐步整定。

### 6.2 特别注意

- 单电流环不调节输出电压，`Vout` 会随输入电压、负载和电流参考变化。
- 轻载或空载时，即使电流参考不高，输出电压也可能持续上升。
- `IL` 必须恢复为真实采样；固定的 `2.0f` 会让电流环失去真实反馈。
- `RISE_I_TARGET = 6.0f` 不是 600 W 的充分条件。在 60 V 输入时，600 W 的理想平均输入电流已约为 10 A，实际还会更高。
- 电流目标必须小于电流传感器线性范围、硬件过流阈值、磁件饱和边界和功率器件安全范围。

### 6.3 实验步骤

1. 先完成开环低功率验证，并记录同一工作点的大致稳态占空比。
2. 恢复并校准真实 `IL` 采样，确认电流极性正确。
3. 关闭两项前馈，设置较低的 `RISE_I_REF_START` 和 `RISE_I_TARGET`。
4. 使用足够的负载吸收输出能量，设置电源限流后允许 PWM。
5. 观察电流参考、`IL`、PI 输出占空比和 `Vout`。
6. 以小步幅提高 `RISE_I_TARGET`，检查跟踪速度、超调和稳态误差。
7. 做小幅电流参考阶跃，确认没有持续振荡，并检查占空比是否频繁触碰 `p->ctr.MIN_Duty` 或 `p->ctr.MAX_Duty`。
8. 断电后再修改 PI 参数；每次只修改 `Kp` 或 `Ki` 中的一项。

### 6.4 无前馈通过条件

- 电流参考爬升过程中 `IL` 平稳跟随。
- 没有明显持续振荡或高频次谐波异常。
- 稳态 PI 输出不长期卡在占空比上下限。
- 在允许的输入电压变化范围内，环路不会失稳。
- 输出电压始终受外部负载和硬件保护约束在安全范围内。

### 6.5 输入电压前馈对比

无前馈单电流环通过后，可只开启输入电压前馈：

```c
p->flag.VinFeedforwardEnable  = 1U;
p->flag.IoutFeedforwardEnable = 0U;
```

相关参数为 `VinFF_Gain`、`VinFF_Min`、`VRefFF_Min` 和 `Duty_FF`。前馈没有混合过渡逻辑，运行中切换使能可能造成占空比跳变，因此应在 PWM 禁止或重新上电后改变配置。

使用相同的输入电压、负载和电流参考，对比无前馈与有输入电压前馈时的电流偏差、恢复时间、占空比峰值和输出过冲。单电流环中输出电流前馈不作为基础验证项目。

## 7. 双环 PI 实验

### 7.1 需要修改的变量

在 `Control_Init()` 中设置：

```c
p->flag.CtrlMode       = CTRL_MODE_DUAL_LOOP;
p->flag.InnerLoopMode  = INNER_LOOP_PI;
p->flag.OuterLoopMode  = OUTER_LOOP_PI;
p->flag.SoftStartEn    = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 0U;
```

电压参考软启动参数位于 `APP/control_state.c` 文件开头：

```c
#define RISE_V_REF_START  60.0f
#define RISE_V_TARGET     75.0f
#define RISE_V_REF_STEP   0.15f
```

电压外环 PI 参数和电流参考限幅在 `Control_Init()` 中：

```c
p->ctr.V_Loop.Ki     = 80.5714f;
p->ctr.V_Loop.Ki_Ts  = p->ctr.V_Loop.Ki * p->pwm.Ts;
p->ctr.V_Loop.Kp     = 0.3583f;
p->ctr.V_Loop.OutMax = 3.0f;
p->ctr.V_Loop.OutMin = 0.0f;
p->ctr.V_Loop.ErrMax = 5.0f;
p->ctr.V_Loop.ErrMin = -5.0f;
```

`RISE_V_TARGET` 是输出电压目标，当前为硬件额定值 75 V。`V_Loop.OutMax` 是外环允许生成的最大电流参考；当前代码实际设置为 3.0 A。源码附近“最大 9A”的注释与赋值不一致，实验与功率估算必须以实际赋值 3.0 A 为准。

### 7.2 双环前置条件

- 单电流环已在目标电流范围内稳定，电流 PI 参数和限幅已经验证。
- `Vin`、`Vout`、`IL` 均恢复为真实采样；需要验证输出电流前馈时，`Iout` 也必须恢复。
- 输出端有可控负载，且负载能吸收软启动和过冲期间的能量。
- 电压外环带宽应明显低于电流内环，不能在内环尚未稳定时整定外环。
- 75 V 目标、输出电容耐压、负载额定值和测量探头量程均已核对。

### 7.3 无前馈实验步骤

1. 保持两个前馈使能均为 `0U`。
2. 首次验证可临时使用低于 75 V 的安全目标，验证完成后再恢复 `RISE_V_TARGET = 75.0f`。
3. 设置较低的电源限流和轻载，允许 PWM，观察 `VRef`、`Vout`、电流参考、`IL` 和占空比。
4. 确认电压参考从 `RISE_V_REF_START` 平滑爬升到 `RISE_V_TARGET`。
5. 检查电压外环输出是否长期达到 `V_Loop.OutMax`，并确认内环能跟随外环给出的电流参考。
6. 在低功率下做小幅负载阶跃，记录 `Vout` 的跌落、过冲和恢复时间。
7. 在允许范围内做小幅输入电压变化，确认双环保持稳定。
8. 无前馈双环通过后，才进入前馈对比实验。

### 7.4 无前馈通过条件

- `Vout` 能平滑到达参考值，没有不可接受的过冲。
- 电感电流没有超过已确认的安全边界。
- 电压环输出和电流环占空比不长期饱和。
- 负载阶跃后能恢复稳态，没有持续低频或高频振荡。
- 输入电压变化时，输出仍处于允许范围。
- 关闭 PWM 或触发 `TZ1` 后，功率级进入预期安全状态。

### 7.5 前馈分阶段验证

不要从两项前馈同时开启开始调试。每一阶段都使用相同的输入电压、负载和参考值，并记录对比波形。

阶段 A，只有输入电压前馈：

```c
p->flag.VinFeedforwardEnable  = 1U;
p->flag.IoutFeedforwardEnable = 0U;
```

主要验证输入电压变化时的电流内环扰动、占空比变化和输出电压恢复。

阶段 B，只有输出电流前馈：

```c
p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 1U;
```

主要验证负载阶跃时的输出电压跌落、外环积分累积和电流参考变化。必须先确认 `Iout` 真实采样和极性。

阶段 C，两项前馈同时开启：

```c
p->flag.VinFeedforwardEnable  = 1U;
p->flag.IoutFeedforwardEnable = 1U;
```

相关前馈参数包括：

| 参数 | 含义 |
| --- | --- |
| `VinFF_Gain` | 输入电压前馈增益 |
| `IoutFF_Gain` | 输出电流前馈增益 |
| `VinFF_Min` | 输入电压前馈计算的最小输入电压 |
| `VRefFF_Min` | 前馈计算允许的最小电压参考 |
| `IoutFF_Min` | 输出电流前馈使用的最小输出电流 |
| `VRef_Inv` | 电压参考倒数缓存，用乘法替代重复除法 |
| `Duty_FF` | 输入电压前馈得到的占空比分量 |
| `IRef_FF` | 输出电流前馈得到的电流参考分量 |
| `Duty_Feedback` | 电流环反馈占空比分量 |
| `IRef_Feedback` | 电压环反馈电流参考分量 |

当前前馈没有运行时平滑混合，也没有输出电流前馈分频。改变使能状态或参数应在 PWM 禁止时进行，重新启动后重点观察占空比和电流参考是否发生突跳。

## 8. 60 V 输入下分阶段提升到 600 W

### 8.1 当前代码不能直接达到 600 W

60 V 输入、600 W 输出时：

- 理想平均输入电流约为 `600 W / 60 V = 10 A`。
- 考虑效率损耗和电感纹波后，实际平均值与峰值都会高于理想估算。
- 75 V 输出时，600 W 对应输出电流为 8 A。
- 理想占空比约为 0.20。

当前双环的 `V_Loop.OutMax = 3.0f`，意味着外环最多给出约 3 A 的电流参考。按 60 V 输入做理想估算，只对应约 180 W 输入功率，明显不足以达到 600 W。当前单电流环的 `RISE_I_TARGET = 6.0f` 同样不足以代表 600 W 工作点。

因此，不能为了达到额定功率而直接把 `V_Loop.OutMax` 或 `RISE_I_TARGET` 改为 10 A 以上。必须先验证传感器、磁件、开关器件、PCB、保护、散热和环路参数的实际能力。

### 8.2 进入高功率前的硬性条件

以下条件全部满足后，才能提高电流参考上限：

- 电流传感器在目标平均电流和峰值电流下仍处于线性范围。
- 46 uH 电感在最差 ±20% 电感量、最高温度和最大纹波下不会饱和。
- MOSFET、二极管或同步整流管、驱动器、连接器和铜箔电流能力已核对。
- 输入和输出电容的纹波电流及温升满足要求。
- 散热器、风冷条件和温度监测已准备。
- 硬件过流比较器及 `TZ1` 已实测，动作阈值低于器件危险边界。
- 软件保护已按需要接入真实执行路径并实测；在此之前不能依赖软件保护。
- 电流内环在计划的整个电流范围内稳定，电压外环不会造成电流参考突增。
- 电源和电子负载均具备目标功率能力，并设置了独立的过压、过流保护。

### 8.3 建议功率台阶

在 60 V 输入、75 V 输出目标下，可使用以下台阶。表中输入电流为理想估算，不包含效率损耗和纹波裕量。

| 输出功率 | 输出电流 | 理想输入电流 | 主要目的 |
| ---: | ---: | ---: | --- |
| 60 W | 0.8 A | 1.0 A | 验证双环方向、软启动和保护 |
| 150 W | 2.0 A | 2.5 A | 验证低功率稳态和负载阶跃 |
| 300 W | 4.0 A | 5.0 A | 检查环路裕量和初步温升 |
| 450 W | 6.0 A | 7.5 A | 检查磁件、开关器件和热稳定性 |
| 600 W | 8.0 A | 10.0 A | 仅在全部前置条件通过后进行额定验证 |

每个台阶均按“无前馈 → 输入电压前馈 → 输出电流前馈 → 两项前馈”的顺序比较。若某一前馈阶段性能变差，应退回最后一个稳定配置，不要继续升功率。

### 8.4 每个功率台阶需要记录

- 输入电压、输入电流、输出电压、输出电流和效率。
- 平均电感电流、峰值、谷值和纹波。
- PWM 频率、占空比、死区和开关节点波形。
- MOSFET、同步整流器、电感、电容、连接器和散热器温度。
- 稳态输出纹波、输入纹波和异常尖峰。
- 启动过冲、负载阶跃跌落、恢复时间和是否触发限幅。
- 电压 PI 输出、电流 PI 输出以及各前馈/反馈分量。
- 保护触发结果和故障后的 PWM 状态。

### 8.5 升级和停止规则

只有当前台阶在稳态、启动、输入扰动和负载阶跃测试中全部通过，且温度趋于稳定，才能进入下一台阶。

出现以下任一情况立即关闭 PWM 并降低输入能量：

- 电流接近传感器、磁件、器件或硬件保护边界。
- `Vout` 超出实验允许值或出现持续上升。
- 电感电流出现斜率突变、削顶或疑似饱和。
- 环路持续振荡，PI 输出长期饱和。
- 开关节点出现异常尖峰、振铃恶化或直通迹象。
- 任一器件温升超过其验证边界。
- ADC 与外部仪表偏差扩大或采样出现异常。

## 9. 参数修改索引

| 实验目的 | 优先修改变量 | 所在位置 | 修改注意事项 |
| --- | --- | --- | --- |
| 选择控制模式 | `CtrlMode` | `Control_Init()` | 三选一，不要同时改控制流程 |
| 选择内环 PI | `InnerLoopMode` | `Control_Init()` | 设置为 `INNER_LOOP_PI` |
| 选择外环 PI | `OuterLoopMode` | `Control_Init()` | 双环设置为 `OUTER_LOOP_PI` |
| 开环目标占空比 | `RISE_D_TARGET` | `APP/control_state.c` 文件开头 | 从小值逐步增加 |
| 开环爬升速度 | `RISE_D_STEP` | `APP/control_state.c` 文件开头 | 过大可能造成电流突升 |
| 单环电流目标 | `RISE_I_TARGET` | `APP/control_state.c` 文件开头 | 必须小于已验证安全电流 |
| 电流起始值/步长 | `RISE_I_REF_START`、`RISE_I_REF_STEP` | `APP/control_state.c` 文件开头 | 影响软启动冲击 |
| 双环电压目标 | `RISE_V_TARGET` | `APP/control_state.c` 文件开头 | 最终额定目标为 75 V |
| 电压起始值/步长 | `RISE_V_REF_START`、`RISE_V_REF_STEP` | `APP/control_state.c` 文件开头 | 影响输出过冲和启动时间 |
| 电流 PI | `I_Loop.Kp`、`I_Loop.Ki` | `PI_Init()` | 先固定采样频率，再逐项整定 |
| 电压 PI | `V_Loop.Kp`、`V_Loop.Ki` | `PI_Init()` | 必须在稳定内环基础上整定 |
| 电流参考上限 | `V_Loop.OutMax` | `PI_Init()` | 当前为 3.0 A，不能盲目提高 |
| 占空比边界 | `ctr.MIN_Duty`、`ctr.MAX_Duty` | `Control_Init()` | 属于安全相关边界 |
| 输入电压前馈 | `flag.VinFeedforwardEnable` | `Control_Init()` | 基础 PI 通过后再开启 |
| 输出电流前馈 | `flag.IoutFeedforwardEnable` | `Control_Init()` | 仅双环且 `Iout` 有效时验证 |
| ADC 标定 | 各通道 `Gain`、`Offset` | `ADC_Init()` | 只按实测标定结果修改 |

## 10. 单次实验记录模板

```text
日期：
硬件版本：
固件版本/修改摘要：

控制模式：开环 / 单电流环 PI / 双环 PI
软启动：开 / 关
输入电压前馈：开 / 关
输出电流前馈：开 / 关

Vin：
电源限流：
Vout 参考：
负载/输出功率：
电流参考或占空比目标：

Kp_I：
Ki_I：
Kp_V：
Ki_V：
V_Loop.OutMax：
ctr.MIN_Duty / ctr.MAX_Duty：

实测 PWM 频率：
实测死区：
实测占空比：
IL 平均值/峰值/谷值：
Vout 稳态值/纹波：
启动过冲：
负载阶跃跌落和恢复时间：
最高器件温度：
保护测试结果：

结论：通过 / 不通过
停止原因或下一步修改：
```

## 11. 最简执行清单

1. 恢复并校准真实 ADC 采样，确认保护和 PWM 时序。
2. 开环、双前馈关闭，从小占空比完成低功率验证。
3. 单电流环 PI、双前馈关闭，从小电流参考验证内环。
4. 双环 PI、双前馈关闭，从低功率验证 75 V 稳压。
5. 依次开启输入电压前馈、输出电流前馈和两项前馈，做同工况对比。
6. 在 60 V 输入下按 60 W、150 W、300 W、450 W、600 W 分阶段提高功率。
7. 每一级只有在波形、温升、保护和环路稳定性全部通过后，才能进入下一级。
