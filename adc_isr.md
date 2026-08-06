# ADC 中断相关代码

## 相关宏与接口

```c
#define ADC_MODCLK 3
#define IIR_ALPHA 0.001f

void ADC_Init(void);
interrupt void adc_isr(void);
void Process_Valley_Samples(BoostController *p);
void Process_Peak_Samples(BoostController *p);
void Control_Loop_Compute(BoostController *p);
void PWM_Update(BoostController *p);

extern BoostController* GetBoostHandle(void);
```

## 控制器句柄获取函数

来源：`APP/boost_app.c`

```c
static BoostController boost_converter;

BoostController *GetBoostHandle(void)
{
    return &boost_converter;
}
```

## ePWM ADC 触发配置

来源：`APP/epwm.c`

```c
// ePWM产生SOCA信号 (用于波谷采样)
EPwm1Regs.ETSEL.bit.SOCAEN = 1;
EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
EPwm1Regs.ETPS.bit.SOCAPRD = ET_1ST;

// ePWM产生SOCB信号 (用于波峰采样)
EPwm1Regs.ETSEL.bit.SOCBEN = 1;
EPwm1Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
EPwm1Regs.ETPS.bit.SOCBPRD = ET_1ST;
```

## ADC 初始化代码

来源：`APP/adc.c`

```c
void ADC_Init(void)
{
    // 1. 核心ADC寄存器配置
    InitAdc();

    EALLOW;

    // 2. 配置ADC时钟
    AdcRegs.ADCTRL3.bit.ADCCLKPS = ADC_MODCLK;

    // 3. 配置中断向量表
    PieVectTable.ADCINT = &adc_isr;
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1;
    IER |= M_INT1;

    // 4. 设置转换模式
    AdcRegs.ADCTRL1.bit.SEQ_CASC    = 0;    // 0: 双排序器模式，SEQ1和SEQ2独立运行; 1：级联模式，SEQ1和SEQ2组成一个16状态排序器
    AdcRegs.ADCTRL1.bit.CONT_RUN    = 0;    // 0: 单次运行模式; 1: 连续运行模式
    AdcRegs.ADCTRL1.bit.ACQ_PS      = 7;    // 采样时间 = (ACQ_PS + 1) * ADCCLK周期
    AdcRegs.ADCTRL3.bit.SMODE_SEL   = 1;    // 0: 顺序采样模式; 1: 同步采样模式

    // 5. 配置 SEQ1 (由 ePWM_SOCA 触发)
    AdcRegs.ADCMAXCONV.bit.MAX_CONV1 = 0x3;
    AdcRegs.ADCCHSELSEQ1.bit.CONV00  = 0x0;
    AdcRegs.ADCCHSELSEQ1.bit.CONV01  = 0x1;
    AdcRegs.ADCCHSELSEQ1.bit.CONV02  = 0x8;
    AdcRegs.ADCCHSELSEQ1.bit.CONV03  = 0x9;

    // 6. 配置 SEQ2 (由 ePWM_SOCB 触发)
    AdcRegs.ADCMAXCONV.bit.MAX_CONV2 = 0x3;
    AdcRegs.ADCCHSELSEQ2.bit.CONV04  = 0x0;
    AdcRegs.ADCCHSELSEQ2.bit.CONV05  = 0x1;
    AdcRegs.ADCCHSELSEQ2.bit.CONV06  = 0x8;
    AdcRegs.ADCCHSELSEQ2.bit.CONV07  = 0x9;

    // 7. 设置触发源和中断使能
    AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ1   = 1;
    AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 0;
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ2   = 1;

    EDIS;
}
```

## ADC 中断服务函数

来源：`APP/adc.c`

```c
#pragma CODE_SECTION(adc_isr, ".TI.ramfunc")
interrupt void adc_isr(void)
{
    BoostController *p = GetBoostHandle();

    if (AdcRegs.ADCST.bit.INT_SEQ1 == 1)
    {
        // 1. ADC采样
        Process_Valley_Samples(p);
        // 2. 环路计算
        LED5_ON;
        Control_Loop_Compute(p);
        LED5_OFF;
        // 3. PWM更新
        PWM_Update(p);
        // 4. DAC数据Get
#if DAC_DEBUG_ENABLE
        DacDebug_DataGet(&DAC_Debug_1, p->pwm.Duty);
#endif

        AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    }
    else if (AdcRegs.ADCST.bit.INT_SEQ2 == 1)
    {
        // 1. ADC采样
        Process_Peak_Samples(p);
        // 2. 环路计算
        Control_Loop_Compute(p);
        // 3. PWM更新
        PWM_Update(p);
        // 4. DAC数据Get
#if DAC_DEBUG_ENABLE
        DacDebug_DataGet(&DAC_Debug_1, p->pwm.Duty);
#endif

        AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;
    }

#if SCI_COMM_ENABLE
    // data_1~data_4当前依次映射Vin、Vout、IL和Iout
    SCIA_Debug_Capture(&SCIA_Debug_1,
                       p->adc.Vin,
                       p->adc.Vout,
                       p->adc.IL,
                       p->adc.Iout);
#endif

    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
```

## 波谷采样处理函数

来源：`APP/function.c`

```c
#pragma CODE_SECTION(Process_Valley_Samples, ".TI.ramfunc")
void Process_Valley_Samples(BoostController *p)
{
    static float TempIL_ = 0.0f;
    static float TempVo_  = 0.0f;
    static float TempVi_  = 0.0f;
    static float TempIo_  = 0.0f;
    const float ADC_Transform = 3.0f/4095.0f;

    // IL   -> ADCINA0
    // Vo   -> ADCINB0
    // Vin  -> ADCINA1
    // Iout -> ADCINB1

    float Raw_Result_0 = (float)(AdcRegs.ADCRESULT0 >> 4);
    float Raw_Result_1 = (float)(AdcRegs.ADCRESULT1 >> 4);
    float Raw_Result_2 = (float)(AdcRegs.ADCRESULT2 >> 4);
    float Raw_Result_3 = (float)(AdcRegs.ADCRESULT3 >> 4);

    TempIL_ = (Raw_Result_0 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIL_;
    p->adc.IL = p->adc.IL_Gain * TempIL_ + p->adc.IL_Offset;

    TempVo_ = (Raw_Result_1 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVo_;
    p->adc.Vout = p->adc.Vout_Gain * TempVo_ + p->adc.Vout_Offset;

    TempVi_ = (Raw_Result_2 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVi_;
    p->adc.Vin = p->adc.Vin_Gain * TempVi_ + p->adc.Vin_Offset;

    TempIo_ = (Raw_Result_3 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIo_;
    p->adc.Iout = p->adc.Iout_Gain * TempIo_ + p->adc.Iout_Offset;
}
```

## 波峰采样处理函数

来源：`APP/function.c`

```c
#pragma CODE_SECTION(Process_Peak_Samples, ".TI.ramfunc")
void Process_Peak_Samples(BoostController *p)
{
    static float TempIL_ = 0.0f;
    static float TempVo_  = 0.0f;
    static float TempVi_  = 0.0f;
    static float TempIo_  = 0.0f;
    const float ADC_Transform = 3.0f/4095.0f;

    // IL   -> ADCINA0
    // Vo   -> ADCINB0
    // Vin  -> ADCINA1
    // Iout -> ADCINB1

    float Raw_Result_4 = (float)(AdcRegs.ADCRESULT4 >> 4);
    float Raw_Result_5 = (float)(AdcRegs.ADCRESULT5 >> 4);
    float Raw_Result_6 = (float)(AdcRegs.ADCRESULT6 >> 4);
    float Raw_Result_7 = (float)(AdcRegs.ADCRESULT7 >> 4);

    TempIL_ = (Raw_Result_4 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIL_;
    p->adc.IL = p->adc.IL_Gain * TempIL_ + p->adc.IL_Offset;

    TempVo_ = (Raw_Result_5 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVo_;
    p->adc.Vout = p->adc.Vout_Gain * TempVo_ + p->adc.Vout_Offset;

    TempVi_ = (Raw_Result_6 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVi_;
    p->adc.Vin = p->adc.Vin_Gain * TempVi_ + p->adc.Vin_Offset;

    TempIo_ = (Raw_Result_7 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIo_;
    p->adc.Iout = p->adc.Iout_Gain * TempIo_ + p->adc.Iout_Offset;
}
```

## PWM 更新函数

来源：`APP/function.c`

```c
#pragma CODE_SECTION(PWM_Update, ".TI.ramfunc")
void PWM_Update(BoostController *p)
{
    Uint16 CompareValue = 0;
    p->pwm.Duty = p->ctr.u;

    CompareValue = (Uint16)(p->pwm.TBPRD * p->pwm.Duty);

    EALLOW;
    EPwm1Regs.CMPA.half.CMPA = CompareValue;
    EDIS;
}
```

## 环路控制使用的通用辅助函数

来源：`APP/function.c`

```c
static inline float SMC_sat(float x)
{
    if (x > 1.0f)       return 1.0f;
    else if (x < -1.0f) return -1.0f;
    else                return x;
}

static inline float Control_Clamp(float value, float minValue, float maxValue)
{
    if (value > maxValue)       return maxValue;
    else if (value < minValue)  return minValue;
    else                        return value;
}
```

## 增量式 PI 及动态限幅函数

来源：`APP/function.c`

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

## 前馈平滑及复位函数

来源：`APP/function.c`

```c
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

## 输入电压前馈函数

来源：`APP/function.c`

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

## 输出电流前馈函数

来源：`APP/function.c`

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

## 电流内环 SMC 函数

来源：`APP/function.c`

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

## 电压外环 SMC 函数

来源：`APP/function.c`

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

## 环路控制计算函数

来源：`APP/function.c`

```c
#pragma CODE_SECTION(Control_Loop_Compute, ".TI.ramfunc")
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
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop,
                                       p->ctr.I_Ref,
                                       p->adc.IL,
                                       p->adc.Vin,
                                       p->adc.Vout);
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
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop,
                                       p->ctr.I_Ref,
                                       p->adc.IL,
                                       p->adc.Vin,
                                       p->adc.Vout);
            }
            break;
    }
}
```
