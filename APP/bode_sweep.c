#include "bode_sweep.h"
#include "control_pwm.h"
#include "sci.h"
#include <math.h>

/* DSP 只执行 MATLAB 下发的一个频点。ADC 注入/采样，Timer1 监督，
 * 后台用 SCI 收命令、发送已经采好的样本。 */
#define BODE_STABLE_TICKS  40U  /* Timer1 每 5 ms，约 200 ms。 */
#define BODE_LEASE_TICKS   400U /* 主机失联 2 s 时撤销扰动。 */
#define BODE_ADC_SCALE     (3.0f / 4095.0f)
#define BODE_TWO_PI        6.28318530718f
#define BODE_RING_MASK     (BODE_RING_SIZE - 1U)

enum
{
    BAD_CONFIG = 1, BAD_COMMAND, BUSY, LINK_LOST,
    TRIPPED, LIMIT_REACHED, DISARMED
};

volatile Uint16 Bode_EnableOnBoot = 0U;
volatile Uint16 Bode_Arm = 0U;
volatile Uint16 Bode_Fault;
volatile Uint16 Bode_OverflowCount;
Uint16 Bode_Enabled;
Uint16 Bode_Injecting;

/* CONFIG 只在 PWM 关断、首次 START 之前改变。 */
static Uint16 mode;
static Uint32 sampleRateMilliHz;
static float dutyTarget, currentTarget, voutLimit, ilLimit;
static volatile Uint16 started, readyRequested, stableTicks, leaseTicks, linkLost;
static float stableVout, stableIL;

/* SET_FREQ 停止注入后更新振荡器，最后发布 frequencyEnabled。 */
static volatile Uint16 frequencyEnabled, periodSamples, phaseIndex;
static volatile float amplitude, phaseCos, phaseSin, rotateCosMinusOne, rotateSin;
static Uint16 sampleFlags;
static float injectedIRef;

/* ADC 是唯一生产者。后台在 captureActive 清零后读取样本。 */
static volatile Uint16 captureActive, capturePending, captureFlags;
static volatile Uint16 ringWrite, ringRead, samplesLeft, decimation, decimationTick;
static volatile Uint16 ring[BODE_RING_SIZE][3];
static Uint16 previousDuty, previousBase, previousSoc, previousFlags, havePrevious;
static Uint16 firstSoc, haveFirstSoc;

/* 只记录当前频点。频点编号、采样请求和频率均由 MATLAB 指定。 */
static Uint16 pointId, sentSamples, blockSequence;
static Uint32 actualMilliHz, captureRateMilliHz;

void Bode_Init(void)
{
    Bode_Enabled = (Bode_EnableOnBoot != 0U);
    if (Bode_Enabled == 0U)
    {
        return;
    }

    /* 只在扫频服务模式将 GPIO12 配为低有效 TZ1。 */
    EALLOW;
    GpioCtrlRegs.GPAPUD.bit.GPIO12 = 0U;
    GpioCtrlRegs.GPAQSEL1.bit.GPIO12 = 3U;
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 1U;
    EDIS;
}

#pragma CODE_SECTION(Bode_PowerAllowed, ".TI.ramfunc")
Uint16 Bode_PowerAllowed(void)
{
    return (started != 0U) && (Bode_Arm != 0U) && (Bode_Fault == 0U) &&
           (GpioDataRegs.GPADAT.bit.GPIO12 != 0U);
}

#pragma CODE_SECTION(Bode_RiseTarget, ".TI.ramfunc")
float Bode_RiseTarget(float normalTarget)
{
    if (mode == BODE_PLANT) return dutyTarget;
    if (mode == BODE_CURRENT_LOOP) return currentTarget;
    return normalTarget;
}

/* 超时只撤销扰动，已进入 Rise/Run 的调节器恢复基础控制量。 */
#pragma CODE_SECTION(Bode_TimerTick, ".TI.ramfunc")
void Bode_TimerTick(const BoostController *p)
{
    float vout = p->adc.Vout;
    float il = p->adc.IL;

    if ((leaseTicks != 0U) && (--leaseTicks == 0U))
    {
        if ((frequencyEnabled != 0U) || (capturePending != 0U) ||
            (readyRequested != 0U))
        {
            frequencyEnabled = 0U;
            captureActive = 0U;
            if (p->flag.StateM == Wait) started = 0U;
            linkLost = 1U;
        }
    }

    if ((p->flag.StateM != Run) || (frequencyEnabled != 0U) ||
        ((mode == BODE_VOLTAGE_LOOP) && (fabsf(vout - p->ctr.V_Ref) > 0.5f)) ||
        ((mode == BODE_CURRENT_LOOP) && (fabsf(il - p->ctr.I_Ref) > 0.2f)))
    {
        stableTicks = 0U;
    }
    else if ((stableTicks == 0U) || (fabsf(vout - stableVout) > 0.5f) ||
             (fabsf(il - stableIL) > 0.2f))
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

/* SEQ1 已读入原始码。先保护，之后才允许更新控制/PWM。 */
#pragma CODE_SECTION(Bode_BeginSample, ".TI.ramfunc")
Uint16 Bode_BeginSample(BoostController *p)
{
    Uint16 fault = 0U;
    Bode_Injecting = 0U;
    if ((started == 0U) || (Bode_Fault != 0U))
    {
        return 0U;
    }

    if ((GpioDataRegs.GPADAT.bit.GPIO12 == 0U) ||
        ((EPwm1Regs.TZFLG.bit.OST != 0U) &&
         ((p->flag.RiseInitialized != 0U) || (p->flag.StateM == Run))))
    {
        fault = TRIPPED;
    }
    else if (((float)p->adc.Vout_Raw * BODE_ADC_SCALE * p->adc.Vout_Gain +
              p->adc.Vout_Offset >= voutLimit) ||
             ((float)p->adc.IL_Raw * BODE_ADC_SCALE * p->adc.IL_Gain +
              p->adc.IL_Offset >= ilLimit))
    {
        fault = LIMIT_REACHED;
    }
    else if (Bode_Arm == 0U)
    {
        fault = DISARMED;
    }

    if (fault != 0U)
    {
        PWM_Disable();
        p->flag.StateM = Err;
        frequencyEnabled = 0U;
        captureActive = 0U;
        Bode_Fault = fault;
        return 0U;
    }

    if (p->flag.StateM == Run)
    {
        Bode_Injecting = frequencyEnabled;
        sampleFlags = 0U;
        /* 当前 ADC 已经采完。若上一拍影子还未装载，不能拿它配对。 */
        if ((captureActive != 0U) &&
            ((havePrevious == 0U) || (EPwm1Regs.CMPCTL.bit.SHDWAFULL != 0U) ||
             (EPwm1Regs.CMPCTL.bit.SHDWBFULL != 0U)))
        {
            sampleFlags |= BODE_PWM_LATE;
        }
        return 1U;
    }
    return (p->flag.StateM == Rise) && (p->flag.RiseInitialized != 0U);
}

/* 电压 PI 输出仍在 p->ctr.I_Ref，仅用返回值驱动电流 PI。 */
#pragma CODE_SECTION(Bode_InjectCurrentReference, ".TI.ramfunc")
float Bode_InjectCurrentReference(float reference, float minValue, float maxValue)
{
    if ((Bode_Injecting == 0U) || (mode != BODE_VOLTAGE_LOOP))
    {
        return reference;
    }
    if (maxValue > ilLimit) maxValue = ilLimit;
    injectedIRef = reference + amplitude * phaseSin;
    if ((reference <= minValue) || (reference >= maxValue) ||
        (injectedIRef <= minValue) || (injectedIRef >= maxValue))
    {
        sampleFlags |= BODE_CLIPPED;
        if (injectedIRef < minValue) injectedIRef = minValue;
        else if (injectedIRef > maxValue) injectedIRef = maxValue;
    }
    return injectedIRef;
}

#pragma CODE_SECTION(Bode_InjectDuty, ".TI.ramfunc")
float Bode_InjectDuty(const BoostController *p)
{
    float duty = p->ctr.u;
    if ((Bode_Injecting != 0U) && (mode != BODE_VOLTAGE_LOOP))
    {
        duty += amplitude * phaseSin;
    }
    if ((p->ctr.u <= p->ctr.MIN_Duty) || (p->ctr.u >= p->ctr.MAX_Duty) ||
        (duty <= p->ctr.MIN_Duty) || (duty >= p->ctr.MAX_Duty))
    {
        sampleFlags |= BODE_CLIPPED;
        if (duty < p->ctr.MIN_Duty) duty = p->ctr.MIN_Duty;
        else if (duty > p->ctr.MAX_Duty) duty = p->ctr.MAX_Duty;
    }
    return duty;
}

/* 更新 PWM 后调用：先存当前样本对应的数据，再保存本拍写入的指令供下一拍使用。 */
#pragma CODE_SECTION(Bode_Collect, ".TI.ramfunc")
void Bode_Collect(const BoostController *p)
{
    if (Bode_Injecting == 0U) return;

    if (captureActive != 0U)
    {
        Uint16 slot = ringWrite;
        Uint16 next = (slot + 1U) & BODE_RING_MASK;
        if ((p->adc.IL_Raw == 0U) || (p->adc.IL_Raw == 4095U) ||
            ((mode != BODE_CURRENT_LOOP) &&
             ((p->adc.Vout_Raw == 0U) || (p->adc.Vout_Raw == 4095U))))
        {
            sampleFlags |= BODE_ADC_RAIL;
        }
        if ((mode == BODE_VOLTAGE_LOOP) &&
            ((p->ctr.V_Ref - p->adc.Vout >= p->ctr.V_Loop.ErrMax) ||
             (p->ctr.V_Ref - p->adc.Vout <= p->ctr.V_Loop.ErrMin)))
        {
            sampleFlags |= BODE_CLIPPED;
        }
        if (haveFirstSoc == 0U)
        {
            firstSoc = previousSoc;
            haveFirstSoc = 1U;
        }
        else if (firstSoc != previousSoc)
        {
            sampleFlags |= BODE_SOC_MOVED;
        }
        captureFlags |= sampleFlags | previousFlags;

        if (decimationTick != 0U)
        {
            decimationTick--;
        }
        else if (next == ringRead)
        {
            captureFlags |= BODE_OVERFLOW;
            if (Bode_OverflowCount != 0xFFFFU) Bode_OverflowCount++;
            captureActive = 0U;
        }
        else
        {
            decimationTick = decimation - 1U;
            if (mode == BODE_PLANT)
            {
                ring[slot][0] = previousDuty;
                ring[slot][1] = p->adc.Vout_Raw;
                ring[slot][2] = p->adc.IL_Raw;
            }
            else if (mode == BODE_CURRENT_LOOP)
            {
                ring[slot][0] = previousDuty;
                ring[slot][1] = previousBase;
            }
            else
            {
                ring[slot][0] = (Uint16)(injectedIRef * 1000.0f + 0.5f);
                ring[slot][1] = (Uint16)(p->ctr.I_Ref * 1000.0f + 0.5f);
            }
            ringWrite = next;  /* 先写样本，再发布写索引。 */
            if (--samplesLeft == 0U) captureActive = 0U;
        }
    }

    previousDuty = EPwm1Regs.CMPA.half.CMPA;
    previousSoc = EPwm1Regs.CMPB;
    if (mode == BODE_CURRENT_LOOP) previousBase = (Uint16)(p->ctr.u * 65535.0f + 0.5f);
    previousFlags = sampleFlags & BODE_CLIPPED;
    havePrevious = 1U;

    /* 无论是否采集，注入期间都以原 ADC 频率推进相位。 */
    if (++phaseIndex == periodSamples)
    {
        phaseIndex = 0U;
        phaseCos = 1.0f;
        phaseSin = 0.0f;
    }
    else
    {
        float nextCos = phaseCos + (phaseCos * rotateCosMinusOne - phaseSin * rotateSin);
        phaseSin += phaseSin * rotateCosMinusOne + phaseCos * rotateSin;
        phaseCos = nextCos;
    }
}

#if SCI_COMM_ENABLE
static Uint16 replyType, replyPoint, replyFlags;

/* 先断开注入和采集，再允许后台清理这批数据。正常调节继续运行。 */
static void Bode_StopMeasurement(const BoostController *p)
{
    frequencyEnabled = 0U;
    captureActive = 0U;
    capturePending = 0U;
    readyRequested = 0U;
    if (p->flag.StateM == Wait) started = 0U;
}

static void Bode_Reply(Uint16 type, Uint16 point, Uint16 flags)
{
    replyType = type;
    replyPoint = point;
    replyFlags = flags;
}

static Uint16 Bode_AmplitudeAllowed(const BoostController *p, Uint16 selected,
                                     float peak, float duty)
{
    float maxPeak = (selected == BODE_VOLTAGE_LOOP) ? 0.5f : 0.02f;
    return (peak > 0.0f) && (peak <= maxPeak) &&
           ((selected != BODE_PLANT) ||
            ((duty - peak > p->ctr.MIN_Duty) && (duty + peak < p->ctr.MAX_Duty)));
}

/* CONFIG 字段：幅值 (1e-6 duty/A)、占空比 (1e-6)、Iref (mA)、OVP (mV)、OCP (mA)。 */
static Uint16 Bode_ConfigCommand(BoostController *p, const Uint16 *rx)
{
    const Uint16 *data = rx + BODE_HEADER_BYTES;
    Uint16 selected = rx[W_MODE];
    Uint32 fs = SCIA_ReadLE32(rx + W_FS);
    float peak = (float)SCIA_ReadLE32(data) * 1e-6f;
    float duty = (float)SCIA_ReadLE32(data + 4) * 1e-6f;
    float current = (float)SCIA_ReadLE16(data + 8) * 0.001f;
    float voltage = (float)SCIA_ReadLE32(data + 10) * 0.001f;
    float limit = (float)SCIA_ReadLE16(data + 14) * 0.001f;

    if ((selected < BODE_PLANT) || (selected > BODE_VOLTAGE_LOOP) ||
        (fs < 70000000UL) || (fs > 90000000UL) ||
        !Bode_AmplitudeAllowed(p, selected, peak, duty) ||
        (voltage <= 0.0f) || (voltage > 3.0f * p->adc.Vout_Gain + p->adc.Vout_Offset) ||
        (limit <= 0.0f) || (limit > 15.0f) ||
        ((selected == BODE_CURRENT_LOOP) && ((current < 1.0f) || (current >= limit))) ||
        ((selected == BODE_VOLTAGE_LOOP) && (voltage <= 75.0f)))
    {
        return BAD_CONFIG;
    }

    if (started != 0U)
    {
        /* 重测可复用已启动的配置。换工作点或模式需先关断并复位。 */
        return ((selected == mode) && (fs == sampleRateMilliHz) &&
                (duty == dutyTarget) && (current == currentTarget) &&
                (voltage == voutLimit) && (limit == ilLimit)) ? 0U : BAD_CONFIG;
    }
    if (p->flag.StateM != Wait) return BUSY;

    mode = selected;
    sampleRateMilliHz = fs;
    dutyTarget = duty;
    currentTarget = current;
    voutLimit = voltage;
    ilLimit = limit;
    p->flag.SoftStartEn = SOFTSTART_ENABLE;
    p->flag.InnerLoopMode = INNER_LOOP_PI;
    p->flag.OuterLoopMode = OUTER_LOOP_PI;
    p->flag.VinFeedforwardEnable = 0U;
    p->flag.IoutFeedforwardEnable = 0U;
    if (mode == BODE_PLANT) p->flag.CtrlMode = CTRL_MODE_OPEN_LOOP;
    else if (mode == BODE_CURRENT_LOOP) p->flag.CtrlMode = CTRL_MODE_SINGLE_LOOP;
    else p->flag.CtrlMode = CTRL_MODE_DUAL_LOOP;
    return 0U;
}

static Uint16 Bode_SetFrequency(const BoostController *p, Uint16 point, Uint32 requested, float peak)
{
    float angle, angleSquared;
    if ((point == 0U) || (requested < 2000UL) ||
        (requested > sampleRateMilliHz / 20UL) ||
        !Bode_AmplitudeAllowed(p, mode, peak, dutyTarget))
    {
        return BAD_CONFIG;
    }
    if ((p->flag.StateM != Run) || !Bode_PowerAllowed() ||
        (readyRequested != 0U) || ((frequencyEnabled == 0U) && (stableTicks < BODE_STABLE_TICKS)))
    {
        return BUSY;
    }

    frequencyEnabled = 0U;
    pointId = point;
    periodSamples = (Uint16)((sampleRateMilliHz + requested / 2UL) / requested);
    actualMilliHz = (sampleRateMilliHz + periodSamples / 2U) / periodSamples;
    amplitude = peak;
    phaseIndex = 0U;
    phaseCos = 1.0f;
    phaseSin = 0.0f;
    havePrevious = 0U;
    previousFlags = 0U;
    /* 步进角 <= 2*pi/20。小角度级数避免引入放不进工程 ROM 表区的 RTS 三角表。 */
    angle = BODE_TWO_PI / (float)periodSamples;
    angleSquared = angle * angle;
    rotateCosMinusOne = angleSquared *
                       (-0.5f + angleSquared * (1.0f / 24.0f - angleSquared / 720.0f));
    rotateSin = angle * (1.0f + angleSquared *
                        (-1.0f / 6.0f + angleSquared * (1.0f / 120.0f - angleSquared / 5040.0f)));
    frequencyEnabled = 1U;
    return 0U;
}

/* CAPTURE 的 Count 是样本数，数据区为 uint16 降采样倍数。 */
static Uint16 Bode_StartCapture(Uint16 point, Uint16 count, Uint16 stride)
{
    if ((frequencyEnabled == 0U) || (point != pointId)) return BUSY;
    if ((count == 0U) || (count > BODE_RING_MASK) ||
        (stride == 0U) || (stride > periodSamples / 20U))
    {
        return BAD_CONFIG;
    }

    ringRead = 0U;
    ringWrite = 0U;
    samplesLeft = count;
    decimation = stride;
    decimationTick = 0U;
    captureRateMilliHz = (sampleRateMilliHz + stride / 2U) / stride;
    captureFlags = 0U;
    haveFirstSoc = 0U;
    sentSamples = 0U;
    blockSequence = 0U;
    capturePending = 1U;
    captureActive = 1U;
    return 0U;
}

static void Bode_Command(BoostController *p, const Uint16 *rx)
{
    Uint16 kind = rx[W_TYPE];
    Uint16 point = SCIA_ReadLE16(rx + W_POINT);
    Uint16 length = SCIA_ReadLE16(rx + W_LENGTH);
    const Uint16 *data = rx + BODE_HEADER_BYTES;
    Uint16 error = BAD_COMMAND;

    /* STOP 即使在发送数据时也立即撤销注入，当前已排队帧发完才回复。 */
    if ((kind == BODE_STOP) && (length == 0U))
    {
        Bode_StopMeasurement(p);
        Bode_Reply(BODE_ACK | BODE_STOP, point, 0U);
        return;
    }
    if ((kind == BODE_PING) && (length == 0U))
    {
        if ((Bode_Fault == 0U) && (linkLost == 0U)) leaseTicks = BODE_LEASE_TICKS;
        return;
    }
    if ((kind == BODE_HELLO) && (length == 0U))
    {
        Bode_Reply(BODE_ACK | BODE_HELLO, point, 0U);
        return;
    }
    if (Bode_Fault != 0U)
    {
        Bode_Reply(BODE_ERROR, point, Bode_Fault);
        return;
    }
    if ((capturePending != 0U) || (readyRequested != 0U))
    {
        Bode_Reply(BODE_ERROR, point, BUSY);
        return;
    }

    leaseTicks = BODE_LEASE_TICKS;
    if ((kind == BODE_CONFIG) && (length == RX_PAYLOAD_MAX) && (frequencyEnabled == 0U))
    {
        error = Bode_ConfigCommand(p, rx);
    }
    else if ((kind == BODE_START) && (length == 0U) && (frequencyEnabled == 0U))
    {
        if ((mode == 0U) || (Bode_Arm == 0U) || (GpioDataRegs.GPADAT.bit.GPIO12 == 0U) ||
            (p->adc.Vin < 30.0f) || (p->adc.Vin > 60.0f) ||
            (p->adc.Vout >= voutLimit) || (p->adc.IL >= ilLimit) ||
            ((p->flag.StateM != Wait) && (p->flag.StateM != Rise) && (p->flag.StateM != Run)))
        {
            error = BAD_CONFIG;
        }
        else
        {
            readyRequested = 1U;
            started = 1U;  /* 原 Timer1 状态机随后建立工作点。 */
            return;
        }
    }
    else if ((kind == BODE_SET_FREQ) && (length == 4U))
    {
        error = Bode_SetFrequency(p, point, SCIA_ReadLE32(rx + W_FREQ),
                                  (float)SCIA_ReadLE32(data) * 1e-6f);
    }
    else if ((kind == BODE_CAPTURE) && (length == 2U))
    {
        error = Bode_StartCapture(point, SCIA_ReadLE16(rx + W_COUNT), SCIA_ReadLE16(data));
        if (error == 0U) return;  /* DATA 和 CAPTURE_DONE 即本命令的回复。 */
    }
    if (error != 0U) Bode_Reply(BODE_ERROR, point, error);
    else Bode_Reply(BODE_ACK | kind, point, 0U);
}

/* CONFIG 回复提供设备实际标定系数（有符号 32 位、1e-6 单位）和 TBPRD。 */
static void Bode_SendReply(const BoostController *p)
{
    Uint16 *data = SCIA_BodeTxPayload();
    Uint16 length = 0U;
    Uint16 count = 0U;
    Uint32 freq = 0UL;
    if (replyType == (BODE_ACK | BODE_CONFIG))
    {
        SCIA_WriteLE32(data, (Uint32)(int32)(p->adc.Vout_Gain * 1e6f));
        SCIA_WriteLE32(data + 4, (Uint32)(int32)(p->adc.Vout_Offset * 1e6f));
        SCIA_WriteLE32(data + 8, (Uint32)(int32)(p->adc.IL_Gain * 1e6f));
        SCIA_WriteLE32(data + 12, (Uint32)(int32)(p->adc.IL_Offset * 1e6f));
        SCIA_WriteLE16(data + 16, (Uint16)p->pwm.TBPRD);
        length = 18U;
    }
    else if (replyType == (BODE_ACK | BODE_SET_FREQ))
    {
        count = periodSamples;
        freq = actualMilliHz;
    }
    else if (replyType == (BODE_ACK | BODE_HELLO))
    {
        count = BODE_RING_MASK;
    }
    SCIA_BodeQueueFrame(replyType, mode, replyPoint, 0U, count, sampleRateMilliHz, freq, length, replyFlags);
    replyType = 0U;
}

/* 缓冲冻结后每次打包至多 16 个样本。块序号和总样本数用于检查漏帧。 */
static void Bode_SendCapture(void)
{
    Uint16 *data = SCIA_BodeTxPayload();
    Uint16 count = 0U;
    Uint16 length = 0U;
    Uint16 channels = (mode == BODE_PLANT) ? 3U : 2U;
    while ((ringRead != ringWrite) && (count < BODE_BLOCK_SAMPLES))
    {
        Uint16 ch;
        for (ch = 0U; ch < channels; ch++)
        {
            SCIA_WriteLE16(data + length, ring[ringRead][ch]);
            length += 2U;
        }
        ringRead = (ringRead + 1U) & BODE_RING_MASK;
        count++;
    }
    if (count != 0U)
    {
        SCIA_BodeQueueFrame(BODE_DATA, mode, pointId, blockSequence++, count,
                        captureRateMilliHz, actualMilliHz, length, captureFlags);
        sentSamples += count;
    }
    else
    {
        capturePending = 0U;
        SCIA_BodeQueueFrame(BODE_CAPTURE_DONE, mode, pointId, blockSequence, sentSamples,
                        captureRateMilliHz, actualMilliHz, 0U, captureFlags);
    }
}
#endif

void Bode_Service(BoostController *p)
{
#if SCI_COMM_ENABLE
    static Uint16 reportedFault;
    const Uint16 *frame;
    Uint16 rxStatus = SCIA_BodeReadFrame(&frame);

    if (rxStatus == SCIA_FRAME_READY) Bode_Command(p, frame);
    else if (rxStatus == SCIA_FRAME_ERROR) linkLost = 1U;
    if ((Bode_Fault != 0U) && (reportedFault != Bode_Fault))
    {
        Bode_StopMeasurement(p);
        reportedFault = Bode_Fault;
        Bode_Reply(BODE_ERROR, pointId, Bode_Fault);
    }
    if (linkLost != 0U)
    {
        Bode_StopMeasurement(p);
        linkLost = 0U;
        SCIA_BodeResetRx();
        if (Bode_Fault == 0U) Bode_Reply(BODE_ERROR, pointId, LINK_LOST);
    }

    if (!SCIA_BodePump()) return;

    if (replyType != 0U)
    {
        Bode_SendReply(p);
    }
    else if ((readyRequested != 0U) && (p->flag.StateM == Run) &&
             (stableTicks >= BODE_STABLE_TICKS) && Bode_PowerAllowed())
    {
        readyRequested = 0U;
        SCIA_BodeQueueFrame(BODE_ACK | BODE_START, mode, 0U, 0U, 0U,
                        sampleRateMilliHz, 0UL, 0U, 0U);
    }
    else if ((capturePending != 0U) && (captureActive == 0U) && (Bode_Fault == 0U))
    {
        Bode_SendCapture();
    }
#else
    (void)p;
#endif
}
