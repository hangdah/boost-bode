/*
 * 控制算法模块
 * 负责PI、SMC、前馈计算及高速控制环调度。
 * 本文件中的实时函数继续映射到.TI.ramfunc段。
 */

#include "control_algorithm.h"
#include "bode_sweep.h"
#include "control_internal.h"

static inline float SMC_sat(float x);
static inline float Control_Clamp(float value, float minValue, float maxValue);
static void Vin_Feedforward_Reset(BoostController *p);
static void Iout_Feedforward_Reset(BoostController *p);
static float PI_ComputeIncremental_AntiWindupLimited(PIController *pi,
                                                      float ref,
                                                      float fbk,
                                                      float outMin,
                                                      float outMax);
static float Vin_Feedforward_Compute(BoostController *p);
static float Iout_Feedforward_Compute(BoostController *p);
static float VoltageSMC_Compute(SMController *smc,
                                float Vref,
                                float Vout,
                                float Iout,
                                float Duty,
                                float Cout,
                                float Ts);

//=================================================================================================
// PI_Reset
//=================================================================================================
/**
 * @brief     复位 PI 控制器的内部状态（误差历史和积分累加器）。
 * @details   通常在模式切换、软启动或故障恢复前调用，确保控制器从确定的状态开始运行。
 * @param[inout] pi  指向 PI 控制器结构体的指针。
 */
void PI_Reset(PIController *pi)
{
    pi->Error1   = 0.0f;
    pi->Error2   = 0.0f;
    pi->Out      = 0.0f;
    pi->DeltaOut = 0.0f;
}

//=================================================================================================
// PI_ComputeIncremental_AntiWindup
//=================================================================================================
/**
 * @brief     执行增量式 PI 控制器的一个计算步骤，带抗积分饱和。
 * @details   通用 PI 算法，可用于电压环、电流环或任何其他需要 PI 控制的环节。
 *            1. 计算误差 = ref - fbk。
 *            2. 可选：对误差进行限幅（当 ErrMax/ErrMin 非零时生效）。
 *            3. 增量式计算：DeltaOut = Kp*(e(k)-e(k-1)) + Ki*Ts*e(k)。
 *            4. 对输出进行饱和处理（钳位到 [OutMin, OutMax]）。
 *            5. 抗积分饱和：仅当输出未饱和时更新积分累加器 Out。
 *            6. 保存当前误差供下次迭代使用。
 * @param[inout] pi   指向 PI 控制器结构体的指针（状态就地更新）。
 * @param[in]    ref  参考值 / 设定点。
 * @param[in]    fbk  反馈值 / 测量值。
 * @return       float  饱和后的 PI 控制器输出。
 */
#pragma CODE_SECTION(PI_ComputeIncremental_AntiWindup, ".TI.ramfunc")
float PI_ComputeIncremental_AntiWindup(PIController *pi, float ref, float fbk)
{
    float pi_out_temp;

    // 步骤1: 计算误差
    pi->Error1 = ref - fbk;

    // 步骤2: 误差限幅（当限幅值非零时生效）
    if (pi->ErrMax != 0.0f || pi->ErrMin != 0.0f)
    {
        if (pi->Error1 > pi->ErrMax)       pi->Error1 = pi->ErrMax;
        else if (pi->Error1 < pi->ErrMin)  pi->Error1 = pi->ErrMin;
    }

    // 步骤3: 增量式 PI 计算
    pi->DeltaOut = pi->Kp * (pi->Error1 - pi->Error2) + pi->Ki_Ts * pi->Error1;

    // 步骤4: 计算饱和前输出
    pi_out_temp = pi->Out + pi->DeltaOut;

    // 步骤5: 输出饱和处理
    float result;
    if (pi_out_temp > pi->OutMax)       result = pi->OutMax;
    else if (pi_out_temp < pi->OutMin)  result = pi->OutMin;
    else                                result = pi_out_temp;

    // 步骤6: 抗积分饱和 — 仅当未饱和时更新积分累加器
    if (pi_out_temp > pi->OutMax || pi_out_temp < pi->OutMin)
        pi->Out = result;
    else
        pi->Out = pi_out_temp;

    // 步骤7: 保存当前误差
    pi->Error2 = pi->Error1;

    return result;
}


//=================================================================================================
// SMC_sat
//=================================================================================================
/**
 * @brief     SMC饱和函数，用于消除抖振。
 * @details   在边界层内部线性插值，在边界层外部硬切换。
 *            当 |x| < 1 时返回 x (线性区域)，
 *            否则返回 sign(x) (饱和区域)。
 * @param[in] x  归一化后的滑模面 (S / Phi)
 * @return    float  饱和函数输出, 范围 [-1, 1]
 */
static inline float SMC_sat(float x)
{
    if (x > 1.0f)       return 1.0f;
    else if (x < -1.0f) return -1.0f;
    else                return x;
}

/**
 * @brief  将输入值限制在指定的上下限范围内。
 */
static inline float Control_Clamp(float value, float minValue, float maxValue)
{
    if (value > maxValue)       return maxValue;
    else if (value < minValue)  return minValue;
    else                        return value;
}

//=================================================================================================
// 前馈辅助函数
//=================================================================================================
/**
 * @brief     更新电压参考值倒数缓存。
 * @details   除法仅在参考值变化的低速路径执行，输入电压前馈实时计算使用乘法。
 */
#pragma CODE_SECTION(Feedforward_UpdateVRefCache, ".TI.ramfunc")
void Feedforward_UpdateVRefCache(BoostController *p)
{
    if (p->ctr.V_Ref > p->ctr.VRefFF_Min)
    {
        p->ctr.VRef_Inv = 1.0f / p->ctr.V_Ref;
    }
    else
    {
        p->ctr.VRef_Inv = 0.0f;
    }
}

/**
 * @brief  清零输入电压前馈占空比及有效状态标志。
 */
#pragma CODE_SECTION(Vin_Feedforward_Reset, ".TI.ramfunc")
static void Vin_Feedforward_Reset(BoostController *p)
{
    p->ctr.Duty_FF = 0.0f;
    p->flag.VinFeedforwardActive = 0U;
}

/**
 * @brief  清零输出电流前馈参考值及有效状态标志。
 */
#pragma CODE_SECTION(Iout_Feedforward_Reset, ".TI.ramfunc")
static void Iout_Feedforward_Reset(BoostController *p)
{
    p->ctr.IRef_FF = 0.0f;
    p->ctr.IoutFF_Ramp = 0.0f;
    p->flag.IoutFeedforwardActive = 0U;
}

/**
 * @brief  复位两路前馈状态及对应的反馈控制分量。
 */
#pragma CODE_SECTION(Feedforward_Reset, ".TI.ramfunc")
void Feedforward_Reset(BoostController *p)
{
    Vin_Feedforward_Reset(p);
    Iout_Feedforward_Reset(p);
    p->ctr.Duty_Feedback = 0.0f;
    p->ctr.IRef_Feedback = 0.0f;
}

/**
 * @brief     使用临时输出限幅执行一次增量式抗饱和PI计算。
 * @details   前馈量与PI输出叠加时，通过临时调整PI输出范围，为前馈分量预留空间，
 *            从而保证合成结果不越界，并减少积分饱和。
 * @note      计算完成后恢复PI控制器原有的输出上下限。
 */
#pragma CODE_SECTION(PI_ComputeIncremental_AntiWindupLimited, ".TI.ramfunc")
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

/**
 * @brief     计算输入电压前馈占空比。
 * @details   使用控制框图关系 Dff = Kff * (1 - Vin/V_Ref) 计算前馈量。
 *            V_Ref的倒数由低速路径缓存，实时计算中不执行变量除法。
 * @return    实际参与占空比合成的输入电压前馈量。
 */
#pragma CODE_SECTION(Vin_Feedforward_Compute, ".TI.ramfunc")
static float Vin_Feedforward_Compute(BoostController *p)
{
    float dutyCalculated;
    Uint16 modeAllowed;

    // 输入电压前馈仅允许用于单电流环或电压电流双环模式。
    modeAllowed = (Uint16)((p->flag.CtrlMode == CTRL_MODE_SINGLE_LOOP) ||
                           (p->flag.CtrlMode == CTRL_MODE_DUAL_LOOP));

    // 状态、控制模式或采样值无效时，禁止使用前馈并清除历史状态。
    if ((p->flag.VinFeedforwardEnable == 0U) ||
        (p->flag.StateM != Run) ||
        (modeAllowed == 0U) ||
        (p->flag.InnerLoopMode != INNER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFF_Min) ||
        (p->ctr.V_Ref <= p->ctr.VRefFF_Min) ||
        (p->adc.Vin >= p->ctr.V_Ref))
    {
        Vin_Feedforward_Reset(p);
        return 0.0f;
    }

    // 计算理想Boost占空比前馈，并限制在系统允许的占空比范围内。
    dutyCalculated = p->ctr.VinFF_Gain *
                     (1.0f - p->adc.Vin * p->ctr.VRef_Inv);
    p->ctr.Duty_FF = Control_Clamp(dutyCalculated, 0.0f, p->ctr.MAX_Duty);
    p->flag.VinFeedforwardActive = (p->ctr.Duty_FF > 0.0f) ? 1U : 0U;

    return p->ctr.Duty_FF;
}

/**
 * @brief     计算输出电流前馈参考值。
 * @details   根据控制框图关系 ILff = Kff * V_Ref * Iout / Vin，将负载电流
 *            换算为输入侧电感电流参考。仅用于双环且电压外环为PI的运行状态；
 *            采样或模式无效时立即复位，每次有效调用均重新计算前馈值。
 * @return    实际与电压PI输出叠加的电感电流前馈参考值。
 */
#pragma CODE_SECTION(Iout_Feedforward_Compute, ".TI.ramfunc")
static float Iout_Feedforward_Compute(BoostController *p)
{
    float currentTarget;

    // 仅在双环电压PI路径及相关采样值有效时允许输出电流前馈。
    if ((p->flag.IoutFeedforwardEnable == 0U) ||
        (p->flag.StateM != Run) ||
        (p->flag.CtrlMode != CTRL_MODE_DUAL_LOOP) ||
        (p->flag.OuterLoopMode != OUTER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFF_Min) ||
        (p->ctr.V_Ref <= p->ctr.VRefFF_Min) ||
        (p->adc.Iout <= p->ctr.IoutFF_Min))
    {
        Iout_Feedforward_Reset(p);
        return 0.0f;
    }

    // 先计算完整前馈目标值，保留现有/Vin计算，不为渐入过程增加除法。
    currentTarget = p->ctr.IoutFF_Gain *
                    p->ctr.V_Ref *
                    p->adc.Iout /
                    p->adc.Vin;
    currentTarget = Control_Clamp(currentTarget,
                                  p->ctr.V_Loop.OutMin,
                                  p->ctr.V_Loop.OutMax);

    // 前馈有效后按固定步长从0渐入到1，仅增加一次加法和一次乘法。
    if (p->ctr.IoutFF_Ramp < 1.0f)
    {
        p->ctr.IoutFF_Ramp += p->ctr.IoutFF_RampStep;
        if (p->ctr.IoutFF_Ramp > 1.0f)
        {
            p->ctr.IoutFF_Ramp = 1.0f;
        }
    }

    p->ctr.IRef_FF = currentTarget * p->ctr.IoutFF_Ramp;
    p->flag.IoutFeedforwardActive = (p->ctr.IRef_FF > 0.0f) ? 1U : 0U;

    return p->ctr.IRef_FF;
}


//=================================================================================================
// SMC_Reset
//=================================================================================================
/**
 * @brief     复位SMC控制器的内部状态。
 * @details   用于软启动入口或模式切换时，确保控制器从确定状态开始。
 *            等效控制D_eq清零，滑模面S清零，输出复位到最小占空比。
 * @param[inout] smc  指向SMC控制器结构体的指针。
 */
void SMC_Reset(SMController *smc)
{
    smc->Integral = 0.0f;
    smc->D_eq     = 0.0f;
    smc->U_sw     = 0.0f;
    smc->RawOut   = smc->OutMin;
    smc->S        = 0.0f;
    smc->Out      = smc->OutMin;
}

//=================================================================================================
// SMC_Compute
//=================================================================================================
/**
 * @brief     执行SMC电流内环的一个计算步骤。
 * @details   滑模面 S = IL_ref - IL (电流误差)。
 *            等效控制 D_eq = 1 - Vin/Vout (Boost变换器稳态占空比)。
 *            总控制律 D = D_eq + K * sat(S/Phi)，输出钳位到 [OutMin, OutMax]。
 *
 *            sat(x) = x (|x|<=1), sign(x) (|x|>1)。
 *            边界层Phi使控制器在滑模面附近连续调节，消除抖振。
 *
 * @param[inout] smc    指向SMC控制器结构体的指针 (状态就地更新)。
 * @param[in]    IL_ref 电流参考值 (来自电压外环PI)。
 * @param[in]    IL     电感电流测量值。
 * @param[in]    Vin    输入电压测量值 (用于等效控制计算)。
 * @param[in]    Vout   输出电压测量值 (用于等效控制计算)。
 * @return       float  饱和后的SMC控制器输出 (占空比)。
 */
#pragma CODE_SECTION(SMC_Compute, ".TI.ramfunc")
float SMC_Compute(SMController *smc, float IL_ref, float IL, float Vin, float Vout)
{
    float phi;
    float result;

    // 步骤1: 计算滑模面 (电流误差)
    smc->S = IL_ref - IL;

    // 步骤2: 计算等效控制 D_eq = 1 - Vin/Vout (Boost变换器稳态关系)
    // Vin/Vout无效时令D_eq=0，避免除零或错误的等效占空比
    if ((Vout > 0.5f) && (Vin > 0.0f) && (Vin < Vout))
    {
        smc->D_eq = 1.0f - Vin / Vout;
    }
    else
    {
        smc->D_eq = 0.0f;
    }

    // 步骤3: 合成总控制输出: D = D_eq + K * sat(S/Phi)
    phi = (smc->Phi > 1.0e-6f) ? smc->Phi : 1.0e-6f;
    smc->U_sw = smc->K * SMC_sat(smc->S / phi);
    smc->RawOut = smc->D_eq + smc->U_sw;

    // 步骤4: 输出限幅
    result = Control_Clamp(smc->RawOut, smc->OutMin, smc->OutMax);

    smc->Out = result;
    return result;
}

//=================================================================================================
// VoltageSMC_Compute (私有)
//=================================================================================================
/**
 * @brief     计算Boost电压外环SMC，输出电感电流参考I_Ref。
 * @details   根据输出电压误差及其积分构造滑模面，结合输出电流、上一控制周期
 *            占空比和输出电容计算等效电感电流，并叠加切换控制量。
 *            输出经过限幅和抗积分饱和处理，作为电流内环参考值。
 */
#pragma CODE_SECTION(VoltageSMC_Compute, ".TI.ramfunc")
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

    // 参数无效时保持上一次输出，避免错误更新控制器内部状态。
    if ((Cout <= 0.0f) || (Ts <= 0.0f))
    {
        return smc->Out;
    }

    // 对电压误差积分并限幅，随后构造积分滑模面。
    error = Vref - Vout;
    oldIntegral = smc->Integral;
    smc->Integral += error * Ts;
    smc->Integral = Control_Clamp(smc->Integral,
                              smc->IntegralMin,
                              smc->IntegralMax);

    smc->S = error + smc->Lambda * smc->Integral;

    // 限制1-D的最小值，避免等效控制计算出现过大的除法增益。
    oneMinusDuty = 1.0f - Duty;
    oneMinusDuty = Control_Clamp(oneMinusDuty, 0.05f, 1.0f);

    // 合成负载相关的等效电流与滑模切换控制量，并限制I_Ref范围。
    smc->D_eq = (Iout + Cout * smc->Lambda * error) / oneMinusDuty;
    controlGain = Cout / oneMinusDuty;
    phi = (smc->Phi > 1.0e-6f) ? smc->Phi : 1.0e-6f;
    smc->U_sw = controlGain * smc->K * SMC_sat(smc->S / phi);
    smc->RawOut = smc->D_eq + smc->U_sw;
    smc->Out = Control_Clamp(smc->RawOut, smc->OutMin, smc->OutMax);

    // 输出饱和且误差仍推动积分向饱和方向发展时，撤销本次积分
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


// Control_Loop_Compute
//=================================================================================================
/**
 * @brief     控制环路计算。
 * @details   根据 CtrlMode、OuterLoopMode 和 InnerLoopMode 选择计算路径:
 *            - 开环: 无计算 (u 由 StateMRise 设定)
 *            - 单环: 电流内环 PI 或 SMC (I_Ref 由 StateMRise 设定)
 *            - 双环: 电压外环 PI/SMC → I_Ref → 电流内环 PI/SMC
 *            在 ADC ISR 中采样后调用，与 PWM_Update 配合使用。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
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
            p->ctr.IRef_Feedback = 0.0f;
            if (p->flag.InnerLoopMode == INNER_LOOP_PI)
            {
                // 将输入电压前馈与电流PI输出叠加。PI限幅减去Duty_FF，
                // 可保证合成占空比不越界，同时抑制积分饱和。
                p->ctr.Duty_FF = Vin_Feedforward_Compute(p);
                p->ctr.Duty_Feedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.I_Loop,
                    p->ctr.I_Ref,
                    p->adc.IL,
                    p->ctr.MIN_Duty - p->ctr.Duty_FF,
                    p->ctr.MAX_Duty - p->ctr.Duty_FF);
                p->ctr.u = Control_Clamp(p->ctr.Duty_Feedback + p->ctr.Duty_FF,
                                     p->ctr.MIN_Duty,
                                     p->ctr.MAX_Duty);
            }
            else
            {
                // 电流SMC内部已使用Vin和Vout计算等效占空比，不再叠加输入电压前馈。
                Vin_Feedforward_Reset(p);
                p->ctr.Duty_Feedback = 0.0f;
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop, p->ctr.I_Ref, p->adc.IL, p->adc.Vin, p->adc.Vout);
            }
            break;

        case CTRL_MODE_DUAL_LOOP:
        default:
            // 双环模式先由电压外环生成电流内环所需的I_Ref。
            if (p->flag.OuterLoopMode == OUTER_LOOP_PI)
            {
                p->ctr.VoltageLoopCounter = 0U;
                // 将输出电流前馈与电压PI输出叠加。PI限幅减去IRef_FF，
                // 使最终I_Ref保持在电压外环允许范围内。
                p->ctr.IRef_FF = Iout_Feedforward_Compute(p);
                p->ctr.IRef_Feedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.V_Loop,
                    p->ctr.V_Ref,
                    p->adc.Vout,
                    p->ctr.V_Loop.OutMin - p->ctr.IRef_FF,
                    p->ctr.V_Loop.OutMax - p->ctr.IRef_FF);
                p->ctr.I_Ref = Control_Clamp(p->ctr.IRef_Feedback + p->ctr.IRef_FF,
                                         p->ctr.V_Loop.OutMin,
                                         p->ctr.V_Loop.OutMax);
            }
            else
            {
                // 电压SMC已包含负载电流项，并按照设定的分频系数运行。
                Iout_Feedforward_Reset(p);
                p->ctr.IRef_Feedback = 0.0f;
                // 防止分频系数为0导致外环无法按预期执行。
                if (p->ctr.VoltageLoopDivider == 0U)
                {
                    p->ctr.VoltageLoopDivider = 1U;
                }

                p->ctr.VoltageLoopCounter++;
                if (p->ctr.VoltageLoopCounter >= p->ctr.VoltageLoopDivider)
                {
                    p->ctr.VoltageLoopCounter = 0U;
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
                // 电压环测量只扰动送给电流 PI 的局部参考，I_Ref 保留为注入前的量。
                float currentReference = p->ctr.I_Ref;
                if (Bode_Injecting != 0U)
                {
                    currentReference = Bode_InjectCurrentReference(currentReference,
                                                                  p->ctr.V_Loop.OutMin,
                                                                  p->ctr.V_Loop.OutMax);
                }
                // 叠加输入电压前馈，并对最终占空比指令再次限幅。
                p->ctr.Duty_FF = Vin_Feedforward_Compute(p);
                p->ctr.Duty_Feedback = PI_ComputeIncremental_AntiWindupLimited(
                    &p->ctr.I_Loop,
                    currentReference,
                    p->adc.IL,
                    p->ctr.MIN_Duty - p->ctr.Duty_FF,
                    p->ctr.MAX_Duty - p->ctr.Duty_FF);
                p->ctr.u = Control_Clamp(p->ctr.Duty_Feedback + p->ctr.Duty_FF,
                                     p->ctr.MIN_Duty,
                                     p->ctr.MAX_Duty);
            }
            else
            {
                // 电流SMC内部已包含电压相关的等效控制项，避免重复加入同类前馈。
                Vin_Feedforward_Reset(p);
                p->ctr.Duty_Feedback = 0.0f;
                p->ctr.u = SMC_Compute(&p->ctr.I_SMC_Loop, p->ctr.I_Ref, p->adc.IL, p->adc.Vin, p->adc.Vout);
            }
            break;
    }
}

