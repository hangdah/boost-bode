# Boost 环路控制与前馈代码总结

## 1. 文档目的

本文档依据当前工作区中的实际代码，整理 Boost 变换器的环路控制、输入电压前馈和输出电流前馈实现，便于交给其他 AI 或工程人员继续分析。

主要源码位置：

- `APP/function.c`：PI、SMC、前馈计算、状态复位及环路调度。
- `APP/APP_Libraries/function.h`：控制模式、标志位和控制参数结构体。
- `APP/adc.c`：ADC 中断中的采样、控制计算和 PWM 更新顺序。

本文只描述当前实现，不代表参数已经完成硬件验证，也不等同于 `Boost_Feedforward_Integration_Plan.md` 中的设计建议。

---

## 2. 当前控制执行链路

ADC 中断中的执行顺序为：

```text
ADC采样
  -> Process_Valley_Samples() 或 Process_Peak_Samples()
  -> Control_Loop_Compute()
  -> PWM_Update()
```

相关中断代码：

```c
if (AdcRegs.ADCST.bit.INT_SEQ1 == 1)
{
    Process_Valley_Samples(p);
    Control_Loop_Compute(p);
    PWM_Update(p);
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
}
else if (AdcRegs.ADCST.bit.INT_SEQ2 == 1)
{
    Process_Peak_Samples(p);
    Control_Loop_Compute(p);
    PWM_Update(p);
    AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;
}
```

虽然 ISR 同时保留了 SEQ1 和 SEQ2 两条处理路径，但当前 `ADC_Init()` 中的硬件触发配置为：

```c
AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 0;
```

因此，按当前配置，ePWM 自动触发的是 SEQ1；SEQ2 分支不会由 ePWM SOCB 自动触发。分析实际控制频率时应以这一配置为准，而不能仅根据 ISR 中存在两个分支就认定每个 PWM 周期执行两次控制。

---

## 3. 控制模式与前馈适用关系

### 3.1 控制模式

```c
typedef enum
{
    INNER_LOOP_PI  = 0,
    INNER_LOOP_SMC = 1
}INNER_LOOP_MODE;

typedef enum
{
    OUTER_LOOP_PI  = 0,
    OUTER_LOOP_SMC = 1
}OUTER_LOOP_MODE;

typedef enum
{
    CTRL_MODE_DUAL_LOOP   = 0,
    CTRL_MODE_SINGLE_LOOP = 1,
    CTRL_MODE_OPEN_LOOP   = 2
}CTRL_MODE;
```

### 3.2 模式矩阵

| 控制路径 | 输出电流前馈 `IRefFF` | 输入电压前馈 `DutyFF` | 说明 |
| --- | --- | --- | --- |
| 开环 | 不使用并复位 | 不使用并复位 | 占空比由状态机直接给定 |
| 单环 + 电流 PI | 不使用并复位 | 可使用 | `I_Ref` 由状态机给定 |
| 单环 + 电流 SMC | 不使用并复位 | 不使用并复位 | 电流 SMC 内部已有 `1 - Vin/Vout` 等效控制项 |
| 双环 + 外环 PI + 内环 PI | 可使用 | 可使用 | 两路前馈均与对应 PI 反馈量叠加 |
| 双环 + 外环 SMC + 内环 PI | 不使用并复位 | 可使用 | 电压 SMC 已直接使用 `Iout` |
| 双环 + 内环 SMC | 取决于外环；外环 PI 时仍可生成 `I_Ref` | 不使用并复位 | 电流 SMC 自行计算电压相关等效占空比 |

### 3.3 当前默认模式

`Control_Init()` 当前默认设置为：

```c
p->flag.InnerLoopMode = INNER_LOOP_PI;
p->flag.OuterLoopMode = OUTER_LOOP_PI;
p->flag.CtrlMode      = CTRL_MODE_OPEN_LOOP;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 0U;
p->flag.VinFeedforwardActive  = 0U;
p->flag.IoutFeedforwardActive = 0U;
```

即控制器算法支持前馈，但当前固件默认选择开环模式，并且两路前馈运行时开关均为关闭状态。

---

## 4. 前馈变量与参数

### 4.1 运行时标志

| 变量 | 含义 |
| --- | --- |
| `VinFeedforwardEnable` | 用户要求启用输入电压前馈 |
| `IoutFeedforwardEnable` | 用户要求启用输出电流前馈 |
| `VinFeedforwardActive` | 当前实际输入电压前馈量大于 0 |
| `IoutFeedforwardActive` | 当前实际输出电流前馈量大于 0 |

`Enable` 表示运行时命令，`Active` 表示当前前馈确实产生了正的控制分量。两者不等价：模式或采样条件无效时，即使 `Enable` 为 1，`Active` 仍为 0。

### 4.2 控制结构体中的相关量

```c
float VinFFGain;
float IoutFFGain;
float DutyFF;
float IRefFF;
float DutyFeedback;
float IRefFeedback;
float VinFFMin;
float VoutFFMin;
float IoutFFMin;
float VinFFBlend;
float IoutFFBlend;
float VinFFBlendTime;
float IoutFFBlendTime;
```

### 4.3 当前初始化值

```c
p->ctr.MAX_Duty = 0.7f;
p->ctr.MIN_Duty = 0.1f;

p->ctr.VinFFGain       = 1.0f;
p->ctr.IoutFFGain      = 1.0f;
p->ctr.VinFFMin        = 20.0f;
p->ctr.VoutFFMin       = 30.0f;
p->ctr.IoutFFMin       = 0.1f;
p->ctr.VinFFBlendTime  = 0.020f;
p->ctr.IoutFFBlendTime = 0.020f;
p->ctr.DutyFF          = 0.0f;
p->ctr.IRefFF          = 0.0f;
p->ctr.DutyFeedback    = 0.0f;
p->ctr.IRefFeedback    = 0.0f;
p->ctr.VinFFBlend      = 0.0f;
p->ctr.IoutFFBlend     = 0.0f;
```

电压外环输出范围当前代码值为 `0.0f` 到 `3.0f`：

```c
p->ctr.V_Loop.OutMax = 3.0f;
p->ctr.V_Loop.OutMin = 0.0f;
```

源码中 `OutMax = 3.0f` 后的行内注释写有“`I_Ref 最大 9A`”，数值和注释不一致。本文后续分析均按实际代码值 `3.0f` 处理。

---

## 5. 输入电压前馈

### 5.1 公式

输入电压前馈根据理想 Boost 稳态关系计算：

```text
DutyFF_calculated = VinFFGain * (1 - Vin / Vout)
DutyFF = VinFFBlend * clamp(DutyFF_calculated, 0, MAX_Duty)
```

其作用是根据输入、输出电压直接提供基础占空比，PI 电流环只需补偿模型误差、损耗和动态偏差。

### 5.2 生效条件

必须同时满足：

1. 状态机处于 `Run`。
2. 控制模式为单电流环或电压电流双环。
3. 电流内环选择 PI。
4. `Vin > VinFFMin`，当前阈值为 20 V。
5. `Vout > VoutFFMin`，当前阈值为 30 V。
6. `Vin < Vout`。

任一条件不满足时，函数立即调用 `Vin_Feedforward_Reset()`，将 `DutyFF`、`VinFFBlend` 和 `VinFeedforwardActive` 清零。

当上述基础条件有效、但 `VinFeedforwardEnable == 0` 时，前馈不是立即清零，而是通过 `VinFFBlend` 平滑减小到 0。

---

## 6. 输出电流前馈

### 6.1 公式

输出电流前馈根据输入输出功率平衡近似计算：

```text
IRefFF_calculated = IoutFFGain * Vout * Iout / Vin
IRefFF = IoutFFBlend * clamp(IRefFF_calculated,
                             V_Loop.OutMin,
                             V_Loop.OutMax)
```

它把输出负载电流折算为输入侧电感电流参考，并与电压 PI 的输出相加。

### 6.2 生效条件

必须同时满足：

1. 状态机处于 `Run`。
2. 控制模式为双环。
3. 电压外环选择 PI。
4. `Vin > VinFFMin`。
5. `Vout > VoutFFMin`。
6. `Iout > IoutFFMin`，当前阈值为 0.1 A。

任一条件不满足时，函数立即调用 `Iout_Feedforward_Reset()`。当基础条件有效但运行时使能关闭时，通过 `IoutFFBlend` 平滑退出。

---

## 7. 平滑接入与退出

平滑系数的每次更新步长为：

```text
step = clamp(Ts / BlendTime, 0, 1)
```

使能时 Blend 增加，关闭时 Blend 减小，最终限制在 `[0, 1]`。当前 `Ts = 1 / 160 kHz = 6.25 us`、`BlendTime = 20 ms`，因此每次调用的理论步长为 `0.0003125`，需要 3200 次调用完成 0 到 1 的过渡。

实际过渡时间取决于前馈函数的真实调用频率。当前 ePWM 自动触发配置只启用 SEQ1，通常对应每个 PWM 周期调用一次，此时过渡时间约为 20 ms。如果未来启用 SEQ2 并在每个周期调用两次，而函数仍传入完整 `p->pwm.Ts`，实际过渡时间将约为 10 ms。

---

## 8. 前馈与 PI 限幅、抗饱和的配合

最终控制量由反馈量和前馈量相加：

```text
I_Ref = IRefFeedback + IRefFF
Duty  = DutyFeedback + DutyFF
```

代码没有只在相加后限幅，而是先动态平移 PI 的输出范围：

```text
电压PI临时范围：
[V_Loop.OutMin - IRefFF, V_Loop.OutMax - IRefFF]

电流PI临时范围：
[MIN_Duty - DutyFF, MAX_Duty - DutyFF]
```

这样 PI 反馈分量会为前馈分量预留输出空间。之后，合成的 `I_Ref` 或占空比还会再次执行最终限幅。

`PI_ComputeIncremental_AntiWindupLimited()` 会临时替换 PI 控制器的 `OutMin/OutMax`，调用原增量式 PI 后再恢复配置值。原 PI 的内部状态 `Out` 会被限制到当前输出范围内。

---

## 9. 前馈状态复位时机

前馈会在以下路径中复位：

- 开环控制路径：调用 `Feedforward_Reset()`。
- 单环模式：输出电流前馈始终复位。
- 电流内环为 SMC：输入电压前馈复位。
- 电压外环为 SMC：输出电流前馈复位。
- 进入软启动 Rise 状态：复位 PI、SMC 和全部前馈历史状态。
- 进入错误状态：调用 `Feedforward_Reset()` 后关闭 PWM。
- 前馈函数检测到状态、模式或采样条件无效。

`Feedforward_Reset()` 除清除两路前馈外，还会清零 `DutyFeedback` 和 `IRefFeedback`。

---

## 10. 必要函数代码

以下代码直接摘自当前 `APP/function.c`，用于独立分析算法实现。

### 10.1 通用限幅与前馈平滑、复位

```c
static inline float Control_Clamp(float value, float minValue, float maxValue)
{
    if (value > maxValue)       return maxValue;
    else if (value < minValue)  return minValue;
    else                        return value;
}

static float Feedforward_UpdateBlend(float blend, float blendTime, float Ts, Uint16 enable)
{
    float step;

    if ((blendTime <= 0.0f) || (Ts <= 0.0f))
    {
        return (enable != 0U) ? 1.0f : 0.0f;
    }

    step = Control_Clamp(Ts / blendTime, 0.0f, 1.0f);
    if (enable != 0U)
    {
        blend += step;
    }
    else
    {
        blend -= step;
    }

    return Control_Clamp(blend, 0.0f, 1.0f);
}

static void Vin_Feedforward_Reset(BoostController *p)
{
    p->ctr.DutyFF = 0.0f;
    p->ctr.VinFFBlend = 0.0f;
    p->flag.VinFeedforwardActive = 0U;
}

static void Iout_Feedforward_Reset(BoostController *p)
{
    p->ctr.IRefFF = 0.0f;
    p->ctr.IoutFFBlend = 0.0f;
    p->flag.IoutFeedforwardActive = 0U;
}

static void Feedforward_Reset(BoostController *p)
{
    Vin_Feedforward_Reset(p);
    Iout_Feedforward_Reset(p);
    p->ctr.DutyFeedback = 0.0f;
    p->ctr.IRefFeedback = 0.0f;
}
```

### 10.2 增量式 PI 与前馈动态限幅包装

```c
float PI_ComputeIncremental_AntiWindup(PIController *pi, float ref, float fbk)
{
    float pi_out_temp;

    pi->Error1 = ref - fbk;

    if (pi->ErrMax != 0.0f || pi->ErrMin != 0.0f)
    {
        if (pi->Error1 > pi->ErrMax)       pi->Error1 = pi->ErrMax;
        else if (pi->Error1 < pi->ErrMin)  pi->Error1 = pi->ErrMin;
    }

    pi->DeltaOut = pi->Kp * (pi->Error1 - pi->Error2) + pi->Ki_Ts * pi->Error1;
    pi_out_temp = pi->Out + pi->DeltaOut;

    float result;
    if (pi_out_temp > pi->OutMax)       result = pi->OutMax;
    else if (pi_out_temp < pi->OutMin)  result = pi->OutMin;
    else                                result = pi_out_temp;

    if (pi_out_temp > pi->OutMax || pi_out_temp < pi->OutMin)
        pi->Out = result;
    else
        pi->Out = pi_out_temp;

    pi->Error2 = pi->Error1;
    return result;
}

static float PI_ComputeIncremental_AntiWindupLimited(PIController *pi,
                                                      float ref,
                                                      float fbk,
                                                      float outMin,
                                                      float outMax)
{
    float configuredOutMin = pi->OutMin;
    float configuredOutMax = pi->OutMax;
    float result;

    if (outMin > outMax)
    {
        outMin = outMax;
    }

    pi->OutMin = outMin;
    pi->OutMax = outMax;
    result = PI_ComputeIncremental_AntiWindup(pi, ref, fbk);
    pi->OutMin = configuredOutMin;
    pi->OutMax = configuredOutMax;

    return result;
}
```

### 10.3 输入电压前馈完整函数

```c
static float Vin_Feedforward_Compute(BoostController *p)
{
    float dutyCalculated;
    Uint16 enable;
    Uint16 modeAllowed;

    modeAllowed = (Uint16)((p->flag.CtrlMode == CTRL_MODE_SINGLE_LOOP) ||
                           (p->flag.CtrlMode == CTRL_MODE_DUAL_LOOP));

    if ((p->flag.StateM != Run) ||
        (modeAllowed == 0U) ||
        (p->flag.InnerLoopMode != INNER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFFMin) ||
        (p->adc.Vout <= p->ctr.VoutFFMin) ||
        (p->adc.Vin >= p->adc.Vout))
    {
        Vin_Feedforward_Reset(p);
        return 0.0f;
    }

    dutyCalculated = p->ctr.VinFFGain * (1.0f - p->adc.Vin / p->adc.Vout);
    dutyCalculated = Control_Clamp(dutyCalculated, 0.0f, p->ctr.MAX_Duty);
    enable = (p->flag.VinFeedforwardEnable != 0U) ? 1U : 0U;
    p->ctr.VinFFBlend = Feedforward_UpdateBlend(p->ctr.VinFFBlend,
                                                p->ctr.VinFFBlendTime,
                                                p->pwm.Ts,
                                                enable);
    p->ctr.DutyFF = p->ctr.VinFFBlend * dutyCalculated;
    p->flag.VinFeedforwardActive = (p->ctr.DutyFF > 0.0f) ? 1U : 0U;

    return p->ctr.DutyFF;
}
```

### 10.4 输出电流前馈完整函数

```c
static float Iout_Feedforward_Compute(BoostController *p)
{
    float currentCalculated;
    Uint16 enable;

    if ((p->flag.StateM != Run) ||
        (p->flag.CtrlMode != CTRL_MODE_DUAL_LOOP) ||
        (p->flag.OuterLoopMode != OUTER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFFMin) ||
        (p->adc.Vout <= p->ctr.VoutFFMin) ||
        (p->adc.Iout <= p->ctr.IoutFFMin))
    {
        Iout_Feedforward_Reset(p);
        return 0.0f;
    }

    currentCalculated = p->ctr.IoutFFGain * p->adc.Vout * p->adc.Iout / p->adc.Vin;
    currentCalculated = Control_Clamp(currentCalculated,
                                  p->ctr.V_Loop.OutMin,
                                  p->ctr.V_Loop.OutMax);
    enable = (p->flag.IoutFeedforwardEnable != 0U) ? 1U : 0U;
    p->ctr.IoutFFBlend = Feedforward_UpdateBlend(p->ctr.IoutFFBlend,
                                                 p->ctr.IoutFFBlendTime,
                                                 p->pwm.Ts,
                                                 enable);
    p->ctr.IRefFF = p->ctr.IoutFFBlend * currentCalculated;
    p->flag.IoutFeedforwardActive = (p->ctr.IRefFF > 0.0f) ? 1U : 0U;

    return p->ctr.IRefFF;
}
```

### 10.5 电流内环 SMC

电流 SMC 自身使用 `Vin` 和 `Vout` 计算等效占空比，因此在此路径中会复位输入电压前馈，避免重复叠加相同物理作用。

```c
float SMC_Compute(SMController *smc, float IL_ref, float IL, float Vin, float Vout)
{
    float phi;
    float result;

    smc->S = IL_ref - IL;

    if ((Vout > 0.5f) && (Vin > 0.0f) && (Vin < Vout))
    {
        smc->D_eq = 1.0f - Vin / Vout;
    }
    else
    {
        smc->D_eq = 0.0f;
    }

    phi = (smc->Phi > 1.0e-6f) ? smc->Phi : 1.0e-6f;
    smc->U_sw = smc->K * SMC_sat(smc->S / phi);
    smc->RawOut = smc->D_eq + smc->U_sw;

    result = Control_Clamp(smc->RawOut, smc->OutMin, smc->OutMax);

    smc->Out = result;
    return result;
}
```

### 10.6 电压外环 SMC

电压 SMC 直接使用 `Iout` 计算等效电感电流参考，因此此路径会复位额外的输出电流前馈。

```c
static float VoltageSMC_Compute(SMController *smc,
                                float Vref,
                                float Vout,
                                float Iout,
                                float Duty,
                                float Cout,
                                float Ts)
{
    float error;
    float oldIntegral;
    float oneMinusDuty;
    float phi;
    float controlGain;

    if ((Cout <= 0.0f) || (Ts <= 0.0f))
    {
        return smc->Out;
    }

    error = Vref - Vout;
    oldIntegral = smc->Integral;
    smc->Integral += error * Ts;
    smc->Integral = Control_Clamp(smc->Integral,
                              smc->IntegralMin,
                              smc->IntegralMax);

    smc->S = error + smc->Lambda * smc->Integral;

    oneMinusDuty = 1.0f - Duty;
    oneMinusDuty = Control_Clamp(oneMinusDuty, 0.05f, 1.0f);

    smc->D_eq = (Iout + Cout * smc->Lambda * error) / oneMinusDuty;
    controlGain = Cout / oneMinusDuty;
    phi = (smc->Phi > 1.0e-6f) ? smc->Phi : 1.0e-6f;
    smc->U_sw = controlGain * smc->K * SMC_sat(smc->S / phi);
    smc->RawOut = smc->D_eq + smc->U_sw;
    smc->Out = Control_Clamp(smc->RawOut, smc->OutMin, smc->OutMax);

    if (((smc->RawOut > smc->OutMax) && (error > 0.0f)) ||
        ((smc->RawOut < smc->OutMin) && (error < 0.0f)))
    {
        smc->Integral = oldIntegral;
        smc->S = error + smc->Lambda * smc->Integral;
        smc->U_sw = controlGain * smc->K * SMC_sat(smc->S / phi);
        smc->RawOut = smc->D_eq + smc->U_sw;
        smc->Out = Control_Clamp(smc->RawOut, smc->OutMin, smc->OutMax);
    }

    return smc->Out;
}
```

### 10.7 环路调度核心函数

```c
void Control_Loop_Compute(BoostController *p)
{
    // 根据状态机设置选择开环、单环或双环控制路径。
    switch (p->flag.CtrlMode)
    {
        case CTRL_MODE_OPEN_LOOP:
            // 开环占空比由状态机设置，此处仅清除可能残留的闭环状态。
            p->ctr.VoltageLoopCounter = 0U;
            Feedforward_Reset(p);
            break;

        case CTRL_MODE_SINGLE_LOOP:
            // 单环模式的I_Ref由状态机给定，不执行电压外环计算。
            p->ctr.VoltageLoopCounter = 0U;
            Iout_Feedforward_Reset(p);
            p->ctr.IRefFeedback = 0.0f;
            if (p->flag.InnerLoopMode == INNER_LOOP_PI)
            {
                // 将输入电压前馈与电流PI输出叠加。PI限幅减去DutyFF，
                // 可保证合成占空比不越界，同时抑制积分饱和。
                p->ctr.DutyFF = Vin_Feedforward_Compute(p);
                p->ctr.DutyFeedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.I_Loop,
                    p->ctr.I_Ref,
                    p->adc.IL,
                    p->ctr.MIN_Duty - p->ctr.DutyFF,
                    p->ctr.MAX_Duty - p->ctr.DutyFF);
                p->ctr.u = Control_Clamp(p->ctr.DutyFeedback + p->ctr.DutyFF,
                                     p->ctr.MIN_Duty,
                                     p->ctr.MAX_Duty);
            }
            else
            {
                // 电流SMC内部已使用Vin和Vout计算等效占空比，不再叠加输入电压前馈。
                Vin_Feedforward_Reset(p);
                p->ctr.DutyFeedback = 0.0f;
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop, p->ctr.I_Ref, p->adc.IL, p->adc.Vin, p->adc.Vout);
            }
            break;

        case CTRL_MODE_DUAL_LOOP:
        default:
            // 双环模式先由电压外环生成电流内环所需的I_Ref。
            if (p->flag.OuterLoopMode == OUTER_LOOP_PI)
            {
                p->ctr.VoltageLoopCounter = 0U;
                // 将输出电流前馈与电压PI输出叠加。PI限幅减去IRefFF，
                // 使最终I_Ref保持在电压外环允许范围内。
                p->ctr.IRefFF = Iout_Feedforward_Compute(p);
                p->ctr.IRefFeedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.V_Loop,
                    p->ctr.V_Ref,
                    p->adc.Vout,
                    p->ctr.V_Loop.OutMin - p->ctr.IRefFF,
                    p->ctr.V_Loop.OutMax - p->ctr.IRefFF);
                p->ctr.I_Ref = Control_Clamp(p->ctr.IRefFeedback + p->ctr.IRefFF,
                                         p->ctr.V_Loop.OutMin,
                                         p->ctr.V_Loop.OutMax);
            }
            else
            {
                // 电压SMC已包含负载电流项，并按照设定的分频系数运行。
                Iout_Feedforward_Reset(p);
                p->ctr.IRefFeedback = 0.0f;
                // 防止分频系数为0导致外环无法按预期执行。
                if (p->ctr.VoltageLoopDivider == 0U)
                {
                    p->ctr.VoltageLoopDivider = 1U;
                }

                p->ctr.VoltageLoopCounter++;
                if (p->ctr.VoltageLoopCounter >= p->ctr.VoltageLoopDivider)
                {
                    p->ctr.VoltageLoopCounter = 0U;
                    // 每个PWM周期在两个ADC采样点调用本函数，因此单次调用间隔为Ts/2。
                    p->ctr.VoltageLoopTs = p->pwm.Ts * 0.5f * (float)p->ctr.VoltageLoopDivider;
                    p->ctr.I_Ref = VoltageSMC_Compute(&p->ctr.V_SMC_Loop,
                                                      p->ctr.V_Ref,
                                                      p->adc.Vout,
                                                      p->adc.Iout,
                                                      p->pwm.Duty,
                                                      p->ctr.Cout,
                                                      p->ctr.VoltageLoopTs);
                }
            }

            // 电流内环在每次控制计算中运行，以保持快速电流响应。
            if (p->flag.InnerLoopMode == INNER_LOOP_PI)
            {
                // 叠加输入电压前馈，并对最终占空比指令再次限幅。
                p->ctr.DutyFF = Vin_Feedforward_Compute(p);
                p->ctr.DutyFeedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.I_Loop,
                    p->ctr.I_Ref,
                    p->adc.IL,
                    p->ctr.MIN_Duty - p->ctr.DutyFF,
                    p->ctr.MAX_Duty - p->ctr.DutyFF);
                p->ctr.u = Control_Clamp(p->ctr.DutyFeedback + p->ctr.DutyFF,
                                     p->ctr.MIN_Duty,
                                     p->ctr.MAX_Duty);
            }
            else
            {
                // 电流SMC内部已包含电压相关的等效控制项，避免重复加入同类前馈。
                Vin_Feedforward_Reset(p);
                p->ctr.DutyFeedback = 0.0f;
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop, p->ctr.I_Ref, p->adc.IL, p->adc.Vin, p->adc.Vout);
            }
            break;
    }
}
```

上述函数中的 `VoltageLoopTs = p->pwm.Ts * 0.5f * Divider` 明确按“每个 PWM 周期调用两次”计算电压 SMC 周期，但当前 ADC 初始化只自动触发 SEQ1。该时间基准是否与实际中断频率一致，是后续分析需要优先确认的问题。

### 10.8 软启动入口和故障状态复位片段

```c
static Uint16 StateMRiseEnter(BoostController *p)
{
    PI_Reset(&p->ctr.V_Loop);
    PI_Reset(&p->ctr.I_Loop);
    SMC_Reset(&p->ctr.I_SMC_Loop);
    SMC_Reset(&p->ctr.V_SMC_Loop);
    Feedforward_Reset(p);
    p->ctr.VoltageLoopCounter = 0U;

    /* 后续为各控制模式的软启动初值和PWM使能逻辑 */
}

static void StateMErr(BoostController *p)
{
    Feedforward_Reset(p);
    PWM_Disable();
}
```

以上是与前馈复位直接相关的摘录，不是两个状态函数的完整实现。

---

## 11. 建议其他 AI 优先检查的实现细节

以下内容是依据当前代码得到的观察项，不在本文档创建过程中修改：

1. **控制调用周期与时间参数是否一致**
   ISR 具有 SEQ1/SEQ2 两个分支，电压 SMC 的 `VoltageLoopTs` 按每周期两次调用计算，但当前 `EPWM_SOCB_SEQ2 = 0`。需要结合实际触发波形确认控制器真实执行频率。

2. **Blend 时间是否与实际调用频率一致**
   `Feedforward_UpdateBlend()` 每次使用完整 `p->pwm.Ts`。当前仅 SEQ1 自动触发时约为设定的 20 ms；若以后启用两个采样点，将缩短为约 10 ms。

3. **峰值采样路径的 Iout 标定字段**
   `Process_Valley_Samples()` 使用：

   ```c
   p->adc.Iout = p->adc.Iout_Gain * TempIo_ + p->adc.Iout_Offset;
   ```

   但 `Process_Peak_Samples()` 当前使用：

   ```c
   p->adc.Iout = p->adc.Vout_Gain * TempIo_ + p->adc.Vout_Offset;
   ```

   如果将来启用 SEQ2，该差异会直接影响输出电流前馈计算。

4. **电压外环电流参考上限的代码与注释不一致**
   实际代码为 `V_Loop.OutMax = 3.0f`，行内注释写“最大 9A”。需要按硬件安全范围确认真实目标，不能只根据注释判断。

5. **运行时开关关闭时的退出行为**
   当模式和采样条件仍有效，仅关闭 `Enable` 会平滑退出；当条件无效时会立即复位。这两种退出路径的动态表现不同。

6. **前馈与 SMC 的互斥是否符合预期**
   电流 SMC 已包含 `1 - Vin/Vout`，电压 SMC 已包含 `Iout`，当前代码主动禁止重复叠加对应前馈。这是有意设计，不应在未审查 SMC 方程前直接删除复位逻辑。

7. **PI 抗饱和实现形式**
   当前为增量式 PI 加输出钳位，动态前馈限幅包装会临时改变 `OutMin/OutMax`。应分析模式切换、前馈渐入渐出和限幅边界变化时，内部 `Out` 状态是否产生不希望的跳变。

---

## 12. 当前实现结论

当前工程已经实现两种可独立运行时使能的前馈：

- 输出电流前馈负责提前生成双环电压 PI 路径中的负载电流需求，并进入 `I_Ref`。
- 输入电压前馈负责生成 Boost 基础占空比，并进入最终 PWM 占空比指令。

两路前馈都具有采样有效性检查、模式互斥、幅值限制、平滑接入/退出、Active 状态以及软启动和故障复位。PI 输出范围会根据前馈量动态平移，以避免反馈量和前馈量相加后越界。

不过，当前默认模式仍是开环且前馈开关默认关闭；实际启用前应优先核对 ADC 触发频率、前馈过渡时间、Iout 峰值采样标定以及电流参考上限。
