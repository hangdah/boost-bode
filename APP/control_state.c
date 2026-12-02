/*
 * 控制状态机与软件保护模块
 * 负责上电等待、软启动、运行、故障状态以及软件保护检查。
 * 状态转换、阈值和软启动参数保持不变。
 */

#include "control_state.h"
#include "bode_sweep.h"
#include "control_algorithm.h"
#include "control_internal.h"
#include "control_pwm.h"

// Rise状态下各控制模式的软启动参数
#define RISE_V_REF_START    60.0f    // 双环模式电压参考初值
#define RISE_V_TARGET       75.0f   // 双环模式电压参考目标值
#define RISE_V_REF_STEP     0.015f    // 每次状态机调用的电压参考步长
#define RISE_I_REF_START    1.0f    // 单环模式电流参考初值
#define RISE_I_TARGET       12.0f    // 单环模式电流参考目标值
#define RISE_I_REF_STEP     0.04f   // 每次状态机调用的电流参考步长
#define RISE_D_TARGET       0.2f    // 开环模式占空比目标值
#define RISE_D_STEP         0.002f   // 每次状态机调用的占空比步长

static void StateMInit(BoostController *p);
static void StateMWait(BoostController *p);
static void StateMRise(BoostController *p);
static void StateMControlConfigError(BoostController *p);
static Uint16 StateMRiseRampToTarget(float *value, float target, float step);
static Uint16 StateMRiseEnter(BoostController *p);
static Uint16 StateMRiseUpdate(BoostController *p, Uint16 rampEnabled);
static void StateMRun(BoostController *p);
static void StateMErr(BoostController *p);
static void SwOCP(BoostController *p);
static void SwOVP(BoostController *p);
static void SwUVP(BoostController *p);
static void ValInit(BoostController *p);

//=================================================================================================
// ShortOff
//=================================================================================================
/**
 * @brief     检测并处理输出短路情况。
 * @details   这是一个软件保护程序。如果输出电流超过一个高阈值，同时输出电压低于一个
 *            低阈值，则判定为短路故障，禁用PWM，并将状态机转换到错误状态。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(ShortOff, ".TI.ramfunc")
void ShortOff(BoostController *p)
{
    #define I_OUT_SHORT_MAX 15.0f
    #define V_OUT_SHORT_MIN 7.5f
    if((p->adc.Iout > I_OUT_SHORT_MAX) && (p->adc.Vout < V_OUT_SHORT_MIN)) {
        PWM_Disable();
        p->flag.Error = Error_OUT_SHORT;
        p->flag.StateM  = Err;
    }
}

//=================================================================================================
// State_M
//=================================================================================================
/**
 * @brief     主状态机调度器。
 * @details   该函数充当一个分发器。根据 `p->flag.StateM` 的当前值，
 *            它会调用当前状态（Init, Wait, Rise, Run, Err）对应的处理函数。
 *            它应该从一个慢速定时器中断（例如Timer1）中被周期性地调用。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(State_M, ".TI.ramfunc")
void State_M(BoostController *p)
{
    if (p->flag.StateM != Rise)
    {
        p->flag.RiseInitialized = 0U;
    }

    switch(p->flag.StateM) {
        case Init: StateMInit(p); break;
        case Wait: StateMWait(p); break;
        case Rise: StateMRise(p); break;
        case Run:  StateMRun(p);  break;
        case Err:  StateMErr(p);  break;

        default:
            p->flag.StateM = Init; // 或者转到 Err
            break;
    }
}

//=================================================================================================
// SlowP
//=================================================================================================
/**
 * @brief     慢速软件保护任务的调度器。
 * @details   此函数调用所有基于时间的软件保护检测函数（过流、过压、欠压）。
 *            它被设计为以比主控制环路低的频率运行，通常与状态机一起在慢速定时器中断中调用。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(SlowP, ".TI.ramfunc")
void SlowP(BoostController *p)
{
    SwOCP(p);
    SwOVP(p);
    SwUVP(p);
}


/*
 * =================================================================================================
 * 私有函数实现
 * =================================================================================================
 * @简介
 * 以下是状态机和保护逻辑的内部辅助函数。它们不应被此文件之外的任何模块调用。
 */

//=================================================================================================
// ValInit (私有)
//=================================================================================================
/**
 * @brief     初始化/复位系统值，主要是清除故障标志。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(ValInit, ".TI.ramfunc")
static void ValInit(BoostController *p)
{
    p->flag.Error = Error_NOERR;
}

//=================================================================================================
// StateMInit (私有)
//=================================================================================================
/**
 * @brief     `Init` (初始化) 状态的处理函数。
 * @details   这是上电后的初始状态。它会复位故障标志，设置一个初始的LED模式以指示
 *            系统处于初始化阶段，然后立即转换到 `Wait` (等待) 状态。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(StateMInit, ".TI.ramfunc")
static void StateMInit(BoostController *p)
{
    ValInit(p);
    LED1_ON;
//    LED1_ON; LED2_OFF; LED3_OFF; LED4_OFF; LED5_OFF;
    p->flag.StateM = Wait;
}

//=================================================================================================
// StateMWait (私有)
//=================================================================================================
/**
 * @brief     `Wait` (等待) 状态的处理函数。
 * @details   初始化后，系统会在此状态下停留一段预设的时间（约1.5秒）。这允许电源轨和
 *            外部组件稳定下来。如果在此期间没有发生故障，它将转换到 `Rise` (软启动) 状态。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(StateMWait, ".TI.ramfunc")
static void StateMWait(BoostController *p)
{
    static unsigned int CntS = 0;
//    LED1_OFF; LED2_ON; LED3_OFF; LED4_OFF; LED5_OFF;
    // 扫频可能长期等待 Arm，计数到达门槛后保持，避免溢出。
    if (CntS <= 300U) CntS++;
    // 等待约300次调用 (在5ms的中断周期下，约为1.5秒)
    if ((CntS > 300U) && (p->flag.Error == Error_NOERR) &&
        ((Bode_Enabled == 0U) || (Bode_PowerAllowed() != 0U)))
    {
        CntS = 0; // 为下次进入此状态复位计数器
        p->flag.StateM = Rise; // 转换到软启动状态
    }
}

//=================================================================================================
// StateMRise辅助函数（私有）
//=================================================================================================
/**
 * @brief     处理Rise状态中的控制配置错误。
 * @details   立即关闭PWM、记录配置错误，并将主状态机切换到Err状态。
 */
#pragma CODE_SECTION(StateMControlConfigError, ".TI.ramfunc")
static void StateMControlConfigError(BoostController *p)
{
    // 先关闭PWM，再记录错误并进入故障状态
    PWM_Disable();
    setRegBits(p->flag.Error, Error_CTRL_MODE);
    p->flag.RiseInitialized = 0U;
    p->flag.StateM = Err;
}

/**
 * @brief     将指定变量按固定步长斜坡调整到目标值。
 * @details   同时支持上升和下降过程；到达或越过目标值时进行钳位并返回完成标志。
 * @return    1U表示已到达目标值，0U表示斜坡尚未完成。
 */
#pragma CODE_SECTION(StateMRiseRampToTarget, ".TI.ramfunc")
static Uint16 StateMRiseRampToTarget(float *value, float target, float step)
{
    float nextValue;

    // 步长无效时直接设置目标值，避免斜坡无法结束
    if (step <= 0.0f)
    {
        *value = target;
        return 1U;
    }

    // 根据当前值与目标值的关系选择上升或下降
    if (*value < target)
    {
        nextValue = *value + step;
        // 防止最后一步超过目标值
        *value = (nextValue < target) ? nextValue : target;
    }
    else if (*value > target)
    {
        nextValue = *value - step;
        // 防止最后一步低于目标值
        *value = (nextValue > target) ? nextValue : target;
    }

    // 返回本次更新后是否已经到达目标值
    return (*value == target) ? 1U : 0U;
}

/**
 * @brief     执行Rise状态的首次进入初始化。
 * @details   复位全部PI/SMC控制器，设置当前控制模式的安全初值，然后更新并使能PWM。
 * @return    1U表示初始化成功，0U表示控制模式配置错误。
 */
#pragma CODE_SECTION(StateMRiseEnter, ".TI.ramfunc")
static Uint16 StateMRiseEnter(BoostController *p)
{
    // 清除各控制器的历史状态，保证每次软启动条件一致
    PI_Reset(&p->ctr.V_Loop);
    PI_Reset(&p->ctr.I_Loop);
    SMC_Reset(&p->ctr.I_SMC_Loop);
    SMC_Reset(&p->ctr.V_SMC_Loop);
    Feedforward_Reset(p);
    p->ctr.VoltageLoopCounter = 0U;

    // 先设置所有控制模式共用的安全初值
    p->ctr.V_Ref = RISE_V_REF_START;
    Feedforward_UpdateVRefCache(p);
    p->ctr.I_Ref = 0.0f;
    p->ctr.u = p->ctr.MIN_Duty;

    // 单环模式需要从非零电流参考开始
    switch (p->flag.CtrlMode)
    {
        case CTRL_MODE_DUAL_LOOP:
        case CTRL_MODE_OPEN_LOOP:
            break;

        case CTRL_MODE_SINGLE_LOOP:
            p->ctr.I_Ref = RISE_I_REF_START;
            break;

        default:
            StateMControlConfigError(p);
            return 0U;
    }

    // 将安全占空比写入PWM后再使能输出
    PWM_Update(p);
    PWM_Enable();
    p->flag.RiseInitialized = 1U;
    return 1U;
}

/**
 * @brief     更新当前控制模式对应的软启动变量。
 * @details   双环、单环和开环模式分别更新V_Ref、I_Ref和占空比u。
 *            禁用软启动时直接写入目标值。
 * @return    1U表示已到达目标值，0U表示尚未完成或发生配置错误。
 */
#pragma CODE_SECTION(StateMRiseUpdate, ".TI.ramfunc")
static Uint16 StateMRiseUpdate(BoostController *p, Uint16 rampEnabled)
{
    float *value;
    float target;
    float step;
    Uint16 rampDone;

    // 根据控制模式选择需要调整的变量、目标值和步长
    switch (p->flag.CtrlMode)
    {
        case CTRL_MODE_DUAL_LOOP:
            value = &p->ctr.V_Ref;
            target = RISE_V_TARGET;
            step = RISE_V_REF_STEP;
            break;

        case CTRL_MODE_SINGLE_LOOP:
            value = &p->ctr.I_Ref;
            target = RISE_I_TARGET;
            step = RISE_I_REF_STEP;
            break;

        case CTRL_MODE_OPEN_LOOP:
            value = &p->ctr.u;
            target = RISE_D_TARGET;
            step = RISE_D_STEP;
            break;

        default:
            StateMControlConfigError(p);
            return 0U;
    }

    // 用实验设定的工作点替代开环/单环默认目标，复用原来的斜坡。
    if (Bode_Enabled != 0U)
    {
        target = Bode_RiseTarget(target);
    }

    // 禁用软启动时直接跳到当前模式的目标值
    if (rampEnabled == 0U)
    {
        *value = target;
        rampDone = 1U;
    }
    else
    {
        // 启用软启动时按配置步长逐次逼近目标值
        rampDone = StateMRiseRampToTarget(value, target, step);
    }

    // 双环软启动修改V_Ref后同步刷新倒数缓存。
    if (p->flag.CtrlMode == CTRL_MODE_DUAL_LOOP)
    {
        Feedforward_UpdateVRefCache(p);
    }

    return rampDone;
}

//=================================================================================================
// StateMRise（私有）
//=================================================================================================
/**
 * @brief     `Rise`（软启动）状态处理函数。
 * @details   首次进入时初始化控制器和PWM；之后根据软启动配置更新当前模式的参考值。
 *            到达目标值后清除入口标志，并将主状态机切换到Run状态。
 * @param[inout] p  指向Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(StateMRise, ".TI.ramfunc")
static void StateMRise(BoostController *p)
{
    Uint16 rampDone;

    // Rise 首次使能 PWM 前再次确认扫频许可与 TZ1 状态。
    if ((Bode_Enabled != 0U) && (Bode_PowerAllowed() == 0U))
    {
        return;
    }

    // 每次重新进入Rise状态时只执行一次安全初始化
    if (p->flag.RiseInitialized == 0U)
    {
        StateMRiseEnter(p);
        return;
    }

    // 根据软启动配置选择斜坡更新或直接设置目标值
    if (p->flag.SoftStartEn == SOFTSTART_ENABLE)
    {
        rampDone = StateMRiseUpdate(p, 1U);
    }
    else if (p->flag.SoftStartEn == SOFTSTART_DISABLE)
    {
        rampDone = StateMRiseUpdate(p, 0U);
    }
    else
    {
        StateMControlConfigError(p);
        return;
    }

    // 配置错误函数可能已经将状态切换到Err，避免继续进入Run
    if (p->flag.StateM != Rise)
    {
        return;
    }

    // 当前模式到达目标值后结束软启动
    if (rampDone != 0U)
    {
        p->flag.RiseInitialized = 0U;
        p->flag.StateM = Run;
    }
}

//=================================================================================================
// StateMRun (私有)
//=================================================================================================
/**
 * @brief     `Run` (运行) 状态的处理函数。
 * @details   这是变换器的正常工作状态。高速控制环路（在ADC中断中）正在主动调节输出。
 *            此函数本身可以用于处理那些只应在正常运行时发生的低频任务，例如状态通信
 *            或根据外部命令调整操作。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(StateMRun, ".TI.ramfunc")
static void StateMRun(BoostController *p)
{
    // 进入 Run 后由 Timer1 判断工作点是否稳定，供后台受理 Start。
    if (Bode_Enabled != 0U)
    {
        Bode_CheckOperatingPoint(p);
    }
//    LED1_OFF; LED2_OFF; LED3_OFF; LED4_ON; LED5_OFF; // 指示正常运行状态
    // 在运行状态下，PI控制器应在定时器中断中持续运行。
    // 此函数可用于处理任何特定于运行状态的、以较慢速率检查的逻辑。
}

//=================================================================================================
// StateMErr (私有)
//=================================================================================================
/**
 * @brief     `Err` (错误) 状态的处理函数。
 * @details   当任何保护机制检测到故障时，系统进入此状态。首要动作是立即禁用PWM以保护
 *            硬件。系统将保持在此状态（锁定故障），直到复位或执行特定的恢复操作。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(StateMErr, ".TI.ramfunc")
static void StateMErr(BoostController *p)
{
//    LED1_OFF; LED2_OFF; LED3_OFF; LED4_OFF; LED5_ON; // 指示错误状态
    Feedforward_Reset(p);
    PWM_Disable();
    // 在实际应用中，您可能会在此处添加故障处理逻辑，
    // 例如锁定故障、延迟后尝试重启等。
}

//=================================================================================================
// SwOCP (私有)
//=================================================================================================
/**
 * @brief     实现带延时的软件过流保护。
 * @details   检查电感电流(`IL`)是否超过定义阈值。为了防止由短暂瞬变引起的误触发，
 *            故障条件必须持续一定数量的调用次数（即一个时间延迟）后，才会触发故障。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(SwOCP, ".TI.ramfunc")
static void SwOCP(BoostController *p)
{
    #define MAX_OCP_VAL 15.0f
    static unsigned int OCPCnt = 0; // 用于故障持续性计数的计数器
    if((p->adc.IL > MAX_OCP_VAL) && (p->flag.StateM == Run)) {
        OCPCnt++;
        if(OCPCnt > 100) { // 如果条件持续超过100次调用
            OCPCnt = 0;
            PWM_Disable();
            setRegBits(p->flag.Error, Error_OCP); // 设置OCP故障标志
            p->flag.StateM = Err; // 转换到错误状态
        }
    } else {
        OCPCnt = 0; // 如果条件不满足，则复位计数器
    }
}

//=================================================================================================
// SwOVP (私有)
//=================================================================================================
/**
 * @brief     实现带延时的软件过压保护。
 * @details   检查输出电压(`Vout`)是否超过定义阈值。使用时间延迟以避免在瞬态事件期间
 *            发生错误触发。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(SwOVP, ".TI.ramfunc")
static void SwOVP(BoostController *p)
{
    #define MAX_OVP_VAL 150.0f
    static unsigned int OVPCnt = 0;
    if (p->adc.Vout > MAX_OVP_VAL) {
        OVPCnt++;
        if(OVPCnt > 20)
        { // OVP可能更危险，所以延迟较短
            OVPCnt = 0;
            PWM_Disable();
            setRegBits(p->flag.Error, Error_OVP);
            p->flag.StateM = Err;
        }
    } else {
        OVPCnt = 0;
    }
}

//=================================================================================================
// SwUVP (私有)
//=================================================================================================
/**
 * @brief     实现带延时的软件欠压保护。
 * @details   检查在`Run`状态下，输出电压(`Vout`)是否低于定义阈值。这可能表示负载丢失
 *            或其他系统问题。时间延迟可以防止在大的负载阶跃期间发生误触发。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(SwUVP, ".TI.ramfunc")
static void SwUVP(BoostController *p)
{
    #define MIN_UVP_VAL 25.0f
    static unsigned int UVPCnt = 0;
    if ((p->adc.Vout < MIN_UVP_VAL) && (p->flag.StateM == Run)) {
        UVPCnt++;
        if(UVPCnt > 100) {
            UVPCnt = 0;
            PWM_Disable();
            setRegBits(p->flag.Error, Error_UVP);
            p->flag.StateM = Err;
        }
    } else {
        UVPCnt = 0;
    }
}

