/*
 * Boost 逐点扫频。后台准备频点和发送 SCI 数据，Timer1 判断工作点是否稳定，
 * SEQ1 ADC 中断用同一相位生成扰动并同步累加。MATLAB 用累加结果计算幅相。
 * 阅读入口：先看 Bode_Service 如何开始一个频点，再到 adc_isr 看怎么注入，
 * 最后回到 Bode_Collect 的 BODE_PLANT 分支看采集。
 */

#include "bode_sweep.h"
#include "control_pwm.h"
#include "sci.h"
#include <math.h>
#include <stdio.h>

#define BODE_MAX_POINTS       64U
#define BODE_MEASURE_CYCLES   8U
#define BODE_MIN_SETTLE       0.2f
#define BODE_STABLE_TICKS     40U       /* Timer1, 5 ms per tick */
#define BODE_V_STABLE_BAND    0.5f
#define BODE_I_STABLE_BAND    0.2f
#define BODE_ADC_SCALE        (3.0f / 4095.0f)
#define BODE_TWO_PI           6.28318530718f

/* 一个频点可同时命中多个无效原因，按位合并后随数据发送。 */
#define BODE_POINT_CLIPPED    0x01U
#define BODE_POINT_ADC_RAIL   0x02U
#define BODE_POINT_SOC_MOVED  0x04U

typedef enum
{
    POINT_IDLE,      /* 没有正在处理的频点。 */
    POINT_ACTIVE,    /* 正在注入，先等暂态衰减，再做 I/Q 累加。 */
    POINT_COMPLETE   /* 当前点已测完，等待后台读取和发送。 */
} BodePointState;

typedef struct
{
    float Dc;  /* 以测量窗口的首样本为偏置，减小累加中的直流分量。 */
    float I;   /* 与 cos 同相的累加值，即复数实部。 */
    float Q;   /* 与 -sin 正交的累加值，即复数虚部。 */
} BodePhasor;

volatile BodeConfig Bode_Config = {BODE_OFF, 0.0f, 10.0f, 2000.0f, 10U,
                                  0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
volatile Uint16 Bode_Arm;
volatile Uint16 Bode_Start;
volatile Uint16 Bode_Stop;
volatile Uint16 Bode_Status;
Uint16 Bode_Enabled;
Uint16 Bode_Injecting;

/* 上电锁定测量模式；收到 Arm 并校验通过后才发布其余配置。 */
static Uint16 bodeMode;
static volatile BodeConfig config;
static volatile Uint16 armed;
static volatile Uint16 abortStatus;
static volatile Uint16 sweepRunning;
static volatile Uint16 stableTicks;
static float stableVout;
static float stableIL;
static float dutyPerTick;

/* 频率表保存的是每周期的样本数，实际频率由 Fs 除以该样本数得到。 */
static Uint16 pointPeriods[BODE_MAX_POINTS];
static Uint16 pointCount;
static Uint16 pointIndex;
/* 后台填好参数后置 ACTIVE，ADC 累加完成后置 COMPLETE，后台才读取结果。 */
static volatile Uint16 pointState;
static volatile Uint16 periodSamples;  /* 一个正弦周期包含多少次 ADC 中断。 */
static volatile Uint16 phaseIndex;     /* 当前是这个周期里的第几个样本，从 0 开始。 */
static volatile Uint16 settleCycles;   /* 还要等待的整周期数，减到 0 后才累加。 */
static volatile Uint16 measureCycles;  /* 已经累加完的整周期数。 */
static volatile Uint16 pointFlags;
static Uint16 firstSocCompare;
static float pointHz;
static volatile float rotateCosMinusOne;
static volatile float rotateSin;
static volatile float phaseCos;
static volatile float phaseSin;
static float rawVout;
static float rawIL;
static float injectedIRef;
/* input 是比值的分母，output1/2 是分子，具体信号由测量模式决定。 */
static volatile BodePhasor input;
static volatile BodePhasor output1;
static volatile BodePhasor output2;

/* 在 PWM 时基和中断启动前调用。测量模式决定建立工作点所用的控制模式。 */
void Bode_Init(BoostController *p)
{
    bodeMode = Bode_Config.Mode;
    Bode_Enabled = (bodeMode != BODE_OFF);
    if (Bode_Enabled == 0U)
    {
        return;
    }

    Bode_Status = BODE_WAIT_ARM;
    dutyPerTick = 1.0f / (float)(Uint16)p->pwm.TBPRD;
    /* 只将 GPIO12 配置为低有效 TZ1，供扫频时的硬件关断使用。 */
    EALLOW;
    GpioCtrlRegs.GPAPUD.bit.GPIO12 = 0U;
    GpioCtrlRegs.GPAQSEL1.bit.GPIO12 = 3U;
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 1U;
    EDIS;
    p->flag.SoftStartEn = SOFTSTART_ENABLE;
    p->flag.InnerLoopMode = INNER_LOOP_PI;
    p->flag.OuterLoopMode = OUTER_LOOP_PI;
    p->flag.VinFeedforwardEnable = 0U;
    p->flag.IoutFeedforwardEnable = 0U;
    if (bodeMode == BODE_PLANT)
    {
        p->flag.CtrlMode = CTRL_MODE_OPEN_LOOP;
    }
    else if (bodeMode == BODE_CURRENT_LOOP)
    {
        p->flag.CtrlMode = CTRL_MODE_SINGLE_LOOP;
    }
    else
    {
        p->flag.CtrlMode = CTRL_MODE_DUAL_LOOP;
    }
}

/* 软启动的许可条件。通过这里仍需等原状态机进入 Rise 才会使能 PWM。 */
#pragma CODE_SECTION(Bode_PowerAllowed, ".TI.ramfunc")
Uint16 Bode_PowerAllowed(void)
{
    return (armed != 0U) && (Bode_Arm != 0U) && (abortStatus == 0U) &&
           (GpioDataRegs.GPADAT.bit.GPIO12 != 0U);
}

/* 复用原软启动斜坡：功率级改用设定占空比，电流环改用设定电流。 */
#pragma CODE_SECTION(Bode_RiseTarget, ".TI.ramfunc")
float Bode_RiseTarget(float normalTarget)
{
    if (bodeMode == BODE_PLANT)
    {
        return config.Duty;
    }
    if (bodeMode == BODE_CURRENT_LOOP)
    {
        return config.CurrentRef;
    }
    return normalTarget;
}

/* Timer1 每 5 ms 检查一次。以窗口首值为基准，持续约 200 ms 才判稳。 */
#pragma CODE_SECTION(Bode_CheckOperatingPoint, ".TI.ramfunc")
void Bode_CheckOperatingPoint(const BoostController *p)
{
    float vout = p->adc.Vout;
    float il = p->adc.IL;

    /* 扫频时暂停判稳；闭环还要求被控量已经接近参考值。 */
    if ((sweepRunning != 0U) ||
        ((bodeMode == BODE_VOLTAGE_LOOP) &&
         (fabsf(vout - p->ctr.V_Ref) > BODE_V_STABLE_BAND)) ||
        ((bodeMode == BODE_CURRENT_LOOP) &&
         (fabsf(il - p->ctr.I_Ref) > BODE_I_STABLE_BAND)))
    {
        stableTicks = 0U;
        return;
    }

    if ((stableTicks == 0U) || (fabsf(vout - stableVout) > BODE_V_STABLE_BAND) ||
        (fabsf(il - stableIL) > BODE_I_STABLE_BAND))
    {
        stableVout = vout;
        stableIL = il;
        stableTicks = 1U;
    }
    else if (stableTicks < BODE_STABLE_TICKS)
    {
        stableTicks++;
    }
}

/* 每次 SEQ1 采样后判定是否允许更新 PWM，并设置本次样本是否叠加扰动。 */
#pragma CODE_SECTION(Bode_BeginSample, ".TI.ramfunc")
Uint16 Bode_BeginSample(BoostController *p)
{
    Uint16 stop = 0U;
    Bode_Injecting = 0U;
    if ((armed == 0U) || (abortStatus != 0U))
    {
        return 0U;
    }

    /* 对这一次采到的原始码直接标定，供实验越限检查和功率级测量使用。 */
    rawIL = (float)p->adc.IL_Raw * BODE_ADC_SCALE * p->adc.IL_Gain + p->adc.IL_Offset;
    rawVout = (float)p->adc.Vout_Raw * BODE_ADC_SCALE * p->adc.Vout_Gain + p->adc.Vout_Offset;

    /* 启动前 OST 由软件主动置位，进入软启动并使能 PWM 后才把 OST 当作故障。 */
    if ((GpioDataRegs.GPADAT.bit.GPIO12 == 0U) ||
        ((EPwm1Regs.TZFLG.bit.OST != 0U) &&
         ((p->flag.RiseInitialized != 0U) || (p->flag.StateM == Run))))
    {
        stop = BODE_TRIP;
    }
    else if ((rawVout >= config.VoutLimit) || (rawIL >= config.ILimit))
    {
        stop = BODE_LIMIT;
    }
    else if (Bode_Arm == 0U)
    {
        stop = BODE_DISARMED;
    }

    if (stop != 0U)
    {
        PWM_Disable();
        p->flag.StateM = Err;
        abortStatus = stop;
        return 0U;
    }

    if (p->flag.StateM != Run)
    {
        return (p->flag.StateM == Rise) && (p->flag.RiseInitialized != 0U);
    }

    /* Stop 只撤掉正弦扰动；撤销 Arm 或发生故障时由上面的分支关断 PWM。 */
    if ((sweepRunning != 0U) && (Bode_Stop == 0U) && (pointState == POINT_ACTIVE))
    {
        Bode_Injecting = 1U;
    }
    return 1U;
}

/* 电压环测量的注入点：电压 PI 输出和电流 PI 输入之间的电流参考。 */
#pragma CODE_SECTION(Bode_InjectCurrentReference, ".TI.ramfunc")
float Bode_InjectCurrentReference(float reference, float minValue, float maxValue)
{
    if (bodeMode != BODE_VOLTAGE_LOOP)
    {
        return reference;
    }

    if (maxValue > config.ILimit)
    {
        maxValue = config.ILimit;
    }
    /* 保存内环实际接收到的参考值，供采集阶段作为比值的分母。 */
    injectedIRef = reference + config.Amplitude * phaseSin;
    if ((reference <= minValue) || (reference >= maxValue) ||
        (injectedIRef <= minValue) || (injectedIRef >= maxValue))
    {
        pointFlags |= BODE_POINT_CLIPPED;
        if (injectedIRef < minValue) injectedIRef = minValue;
        else if (injectedIRef > maxValue) injectedIRef = maxValue;
    }
    return injectedIRef;
}

/* 功率级和电流环在 PWM 前叠加占空比扰动；电压环在这里仅检查占空比限幅。 */
#pragma CODE_SECTION(Bode_InjectDuty, ".TI.ramfunc")
float Bode_InjectDuty(const BoostController *p)
{
    float duty = p->ctr.u;

    if (bodeMode != BODE_VOLTAGE_LOOP)
    {
        duty += config.Amplitude * phaseSin;
    }
    if ((p->ctr.u <= p->ctr.MIN_Duty) || (p->ctr.u >= p->ctr.MAX_Duty) ||
        (duty <= p->ctr.MIN_Duty) || (duty >= p->ctr.MAX_Duty))
    {
        pointFlags |= BODE_POINT_CLIPPED;
        if (duty < p->ctr.MIN_Duty) duty = p->ctr.MIN_Duty;
        else if (duty > p->ctr.MAX_Duty) duty = p->ctr.MAX_Duty;
    }
    return duty;
}

/* 单频 DFT：将样本投影到 cos(theta) 和 -sin(theta)，每次只更新两个和。 */
static inline void Bode_Accumulate(volatile BodePhasor *phasor, float value, Uint16 first)
{
    if (first != 0U)
    {
        phasor->Dc = value;
    }
    value -= phasor->Dc;
    phasor->I += value * phaseCos;
    phasor->Q -= value * phaseSin;
}

/* PWM 写入后调用。先完成当前相位的采集，再把振荡器推进到下一个采样相位。 */
#pragma CODE_SECTION(Bode_Collect, ".TI.ramfunc")
void Bode_Collect(const BoostController *p)
{
    float nextCos;
    float nextSin;

    /* 切换频点后先持续注入并等待响应稳定，等待结束才累加。 */
    if (settleCycles == 0U)
    {
        Uint16 first = (phaseIndex == 0U) && (measureCycles == 0U);
        /* 读取本次写入的影子值。CMPA 含 PWM 量化，CMPB 决定 SOCA 触发位置。 */
        Uint16 socCompare = EPwm1Regs.CMPB;
        float duty = (float)EPwm1Regs.CMPA.half.CMPA * dutyPerTick;
        if (first != 0U)
        {
            firstSocCompare = socCompare;
        }
        if (socCompare != firstSocCompare) pointFlags |= BODE_POINT_SOC_MOVED;
        if ((p->adc.IL_Raw == 0U) || (p->adc.IL_Raw == 4095U) ||
            ((bodeMode != BODE_CURRENT_LOOP) &&
             ((p->adc.Vout_Raw == 0U) || (p->adc.Vout_Raw == 4095U))))
        {
            pointFlags |= BODE_POINT_ADC_RAIL;
        }

        /* 功率级：D → 原始标定 Vout/IL。环路：注入后 → 注入前。 */
        if (bodeMode == BODE_PLANT)
        {
            Bode_Accumulate(&input, duty, first);
            Bode_Accumulate(&output1, rawVout, first);
            Bode_Accumulate(&output2, rawIL, first);
        }
        else if (bodeMode == BODE_CURRENT_LOOP)
        {
            Bode_Accumulate(&input, duty, first);
            /* ADC ISR 在写完 PWM 后已把 u 恢复为注入前的 PI 输出。 */
            Bode_Accumulate(&output1, p->ctr.u, first);
        }
        else
        {
            Bode_Accumulate(&input, injectedIRef, first);
            Bode_Accumulate(&output1, p->ctr.I_Ref, first);
            if ((p->ctr.V_Ref - p->adc.Vout >= p->ctr.V_Loop.ErrMax) ||
                (p->ctr.V_Ref - p->adc.Vout <= p->ctr.V_Loop.ErrMin))
            {
                pointFlags |= BODE_POINT_CLIPPED;
            }
        }
    }

    /* 每过一个整周期重置相位，降低浮点递推误差随周期累积。 */
    phaseIndex++;
    if (phaseIndex == periodSamples)
    {
        phaseIndex = 0U;
        phaseCos = 1.0f;
        phaseSin = 0.0f;
        if (settleCycles != 0U)
        {
            settleCycles--;
            if (settleCycles == 0U) pointFlags = 0U;
        }
        else if (++measureCycles == BODE_MEASURE_CYCLES)
        {
            pointState = POINT_COMPLETE;
        }
    }
    else
    {
        /* 用和角公式把 (cos, sin) 旋转一个采样步长，避免在 ISR 内求三角函数。 */
        nextCos = phaseCos + (phaseCos * rotateCosMinusOne - phaseSin * rotateSin);
        nextSin = phaseSin + (phaseSin * rotateCosMinusOne + phaseCos * rotateSin);
        phaseCos = nextCos;
        phaseSin = nextSin;
    }
}

/* 将目标频率折算为整数样本周期。量化后相同的相邻频点只保留一个。 */
static Uint16 Bode_AppendFrequency(float hz)
{
    Uint16 samples = (Uint16)(config.SampleRateHz / hz + 0.5f);
    if ((pointCount != 0U) && (pointPeriods[pointCount - 1U] == samples))
    {
        return 1U;
    }
    if (pointCount == BODE_MAX_POINTS)
    {
        return 0U;
    }
    pointPeriods[pointCount++] = samples;
    return 1U;
}

/* 后台处理 Arm 请求：复制 CCS 配置、检查约束、生成对数频率表。 */
static Uint16 Bode_LatchConfig(const BoostController *p)
{
    Uint16 i;
    float frequency;
    float step;

    config = Bode_Config;
    if ((SCI_COMM_ENABLE == 0U) || (config.Mode != bodeMode) ||
        (bodeMode < BODE_PLANT) || (bodeMode > BODE_VOLTAGE_LOOP) ||
        !(config.SampleRateHz >= 70000.0f && config.SampleRateHz <= 90000.0f) ||
        !(config.StartHz >= 2.0f && config.StartHz <= config.StopHz &&
          config.StopHz <= config.SampleRateHz / 20.0f) ||
        ((config.PointsPerDecade < 1U) || (config.PointsPerDecade > 20U)) ||
        !(config.Amplitude > 0.0f &&
          config.Amplitude <= ((bodeMode == BODE_VOLTAGE_LOOP) ? 0.5f : 0.02f)) ||
        !(config.VoutLimit > 0.0f && config.VoutLimit > p->adc.Vout &&
          config.VoutLimit <= 3.0f * p->adc.Vout_Gain + p->adc.Vout_Offset) ||
        !(config.ILimit > p->adc.IL && config.ILimit > 0.0f && config.ILimit <= 15.0f) ||
        !(p->adc.Vin >= 30.0f && p->adc.Vin <= 60.0f))
    {
        return 0U;
    }

    if (((bodeMode == BODE_PLANT) &&
         !(config.Duty - config.Amplitude > p->ctr.MIN_Duty &&
           config.Duty + config.Amplitude < p->ctr.MAX_Duty)) ||
        ((bodeMode == BODE_CURRENT_LOOP) &&
         !(config.CurrentRef >= 1.0f && config.CurrentRef < config.ILimit)) ||
        ((bodeMode == BODE_VOLTAGE_LOOP) && !(config.VoutLimit > 75.0f)))
    {
        return 0U;
    }

    /* 每步乘以同一个比值，最后单独补入 StopHz。 */
    pointCount = 0U;
    step = powf(10.0f, 1.0f / (float)config.PointsPerDecade);
    frequency = config.StartHz;
    for (i = 0U; (i < BODE_MAX_POINTS) && (frequency < config.StopHz); i++)
    {
        if (Bode_AppendFrequency(frequency) == 0U) return 0U;
        frequency *= step;
    }
    return (frequency >= config.StopHz) && Bode_AppendFrequency(config.StopHz);
}

/* 后台计算当前频点的步进系数和等待周期数，清零累加器后交给 ADC ISR。 */
static void Bode_PreparePoint(void)
{
    float angle;
    float angleSquared;
    periodSamples = pointPeriods[pointIndex];
    pointHz = config.SampleRateHz / (float)periodSamples;
    angle = BODE_TWO_PI / (float)periodSamples;
    /* 至少 20 个样本/周期，步进角足够小，可用级数绕开链接空间不足的 RTS 三角表。
     * 直接计算 cos(angle)-1，低频时不会因 cos(angle) 舍入到 1 而丢失修正量。 */
    angleSquared = angle * angle;
    rotateCosMinusOne = angleSquared *
                       (-0.5f + angleSquared * (1.0f / 24.0f - angleSquared / 720.0f));
    rotateSin = angle * (1.0f + angleSquared *
                        (-1.0f / 6.0f + angleSquared * (1.0f / 120.0f - angleSquared / 5040.0f)));
    settleCycles = (Uint16)ceilf(BODE_MIN_SETTLE * pointHz);
    if (settleCycles < 8U) settleCycles = 8U;
    phaseIndex = 0U;
    measureCycles = 0U;
    pointFlags = 0U;
    phaseCos = 1.0f;
    phaseSin = 0.0f;
    input = (BodePhasor){0.0f, 0.0f, 0.0f};
    output1 = input;
    output2 = input;
    pointState = POINT_ACTIVE;
}

#if SCI_COMM_ENABLE
/* 在后台发送本轮的模式、工作点和预期频点数。 */
static void Bode_SendHeader(const BoostController *p)
{
    char line[240];
    snprintf(line, sizeof(line),
             "BODE_BEGIN,%u,%.8e,%.8e,%.8e,%.8e,%.8e,%.8e,%.8e,%.8e,%.8e,%u\r\n",
             bodeMode, config.SampleRateHz, config.Amplitude,
             (float)EPwm1Regs.CMPA.half.CMPA * dutyPerTick,
             p->ctr.I_Ref, p->ctr.V_Ref, p->adc.Vin, p->adc.Vout,
             p->adc.IL, p->adc.Iout, pointCount);
    SCIA_SendString(line);
}

/* 把 N 个样本的累加结果乘以 2/N，还原单频分量的峰值量级，每个频点发一帧。 */
static void Bode_SendPoint(void)
{
    char line[160];
    float scale = 2.0f / ((float)periodSamples * (float)BODE_MEASURE_CYCLES);
    snprintf(line, sizeof(line),
             "BODE,%u,%.8e,%u,%.8e,%.8e,%.8e,%.8e,%.8e,%.8e\r\n",
             pointIndex + 1U, pointHz, pointFlags,
             input.I * scale, input.Q * scale, output1.I * scale, output1.Q * scale,
             output2.I * scale, output2.Q * scale);
    SCIA_SendString(line);
}
#endif

/* 停止注入和采集，并向 MATLAB 报告结束原因和已发送的频点数。 */
static void Bode_EndSweep(Uint16 status)
{
    sweepRunning = 0U;
    pointState = POINT_IDLE;
    Bode_Stop = 0U;
    Bode_Start = 0U;
    Bode_Status = status;
#if SCI_COMM_ENABLE
    {
        char line[32];
        snprintf(line, sizeof(line), "BODE_END,%u,%u\r\n", status, pointIndex);
        SCIA_SendString(line);
    }
#endif
}

/* 主循环入口：受理许可和启停请求，发送已完成的频点，准备下一点。 */
void Bode_Service(BoostController *p)
{
    if (abortStatus != 0U)
    {
        if (sweepRunning != 0U) Bode_EndSweep(abortStatus);
        else Bode_Status = abortStatus;
        return;
    }
    /* Arm 只允许建立工作点；Start 要等 Run 且稳定才会生效。 */
    if (armed == 0U)
    {
        Bode_Start = 0U;
        Bode_Stop = 0U;
        if ((Bode_Arm != 0U) && (p->flag.StateM == Wait))
        {
            if (Bode_LatchConfig(p) != 0U)
            {
                Bode_Status = BODE_WAIT_RUN;
                armed = 1U;
            }
            else
            {
                Bode_Status = BODE_BAD_CONFIG;
                Bode_Arm = 0U;
            }
        }
        return;
    }

    if (sweepRunning != 0U)
    {
        if (Bode_Stop != 0U)
        {
            Bode_EndSweep(BODE_STOPPED);
        }
        /* ADC 已停止写累加器，后台可以读取结果，不影响下一次采样。 */
        else if (pointState == POINT_COMPLETE)
        {
#if SCI_COMM_ENABLE
            Bode_SendPoint();
#endif
            pointIndex++;
            if ((abortStatus == 0U) && (Bode_Stop == 0U))
            {
                if (pointIndex == pointCount) Bode_EndSweep(BODE_DONE);
                else Bode_PreparePoint();
            }
        }
        return;
    }

    if (Bode_Stop != 0U)
    {
        Bode_Start = 0U;
        Bode_Stop = 0U;
    }
    if ((p->flag.StateM != Run) || (stableTicks < BODE_STABLE_TICKS))
    {
        Bode_Start = 0U;
        if (Bode_Status < BODE_DONE) Bode_Status = BODE_WAIT_RUN;
        return;
    }
    if ((Bode_Status < BODE_DONE) && (Bode_PowerAllowed() != 0U))
    {
        Bode_Status = BODE_READY;
    }
    if ((Bode_Start != 0U) && (Bode_PowerAllowed() != 0U))
    {
        Bode_Start = 0U;
        pointIndex = 0U;
        Bode_PreparePoint();
        Bode_Status = BODE_RUNNING;
#if SCI_COMM_ENABLE
        Bode_SendHeader(p);
#endif
        /* 实验头发完后才允许 ADC 开始注入。 */
        sweepRunning = 1U;
    }
}
