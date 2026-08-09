/*
 * 控制配置模块
 * 负责Boost控制器、PI/SMC参数和控制模式的初始化。
 * 本文件仅重新归类原集中式控制文件中的实现，不改变任何控制参数或函数体。
 */

#include "control_config.h"
#include "control_internal.h"
#include "control_pwm.h"

//=================================================================================================
// PI_Init
//=================================================================================================
/**
 * @brief     初始化级联电压环和电流环的PI控制器参数。
 * @details   该函数配置外部电压环和内部电流环的比例(Kp)和积分(Ki)增益。它预先计算
 *            `Ki_Ts` 项 (Ki * 采样时间)，通过在控制中断服务程序中用一个预计算值替换
 *            乘法运算，来优化实时性能。它还为控制器设置了默认的参考值和操作限幅（最大/最小占空比）。
 * @param[inout] p  指向主Boost控制器结构体的指针。其 `ctr` 成员将被此函数填充。
 */
void PI_Init(BoostController *p)
{
    // 电流内环参数
    // 下面是半载(20oumu, 4.7A电感电流/60V输入电压单电流环参数, fc = 10e3hz, PM = 60，一号参数)
//    p->ctr.I_Loop.Ki       = 1204.5f;
//    p->ctr.I_Loop.Ki_Ts    = p->ctr.I_Loop.Ki * p->pwm.Ts;
//    p->ctr.I_Loop.Kp       = 0.0333f;
    // 下面是全载(10oumu, 12A电感电流/48V输入电压单电流环参数, fc = 5e3hz, PM = 60，二号参数)
//    p->ctr.I_Loop.Ki       = 298.0f;
//    p->ctr.I_Loop.Ki_Ts    = p->ctr.I_Loop.Ki * p->pwm.Ts;
//    p->ctr.I_Loop.Kp       = 0.0166f;
    // 下面是全载(10oumu, 12A电感电流/48V输入电压单电流环参数, fc = 16e3hz, PM = 60，三号参数)
    p->ctr.I_Loop.Ki       = 75.0f;
    p->ctr.I_Loop.Ki_Ts    = p->ctr.I_Loop.Ki * p->pwm.Ts;
    p->ctr.I_Loop.Kp       = 0.015f;

    // 电压外环参数
    p->ctr.V_Loop.Ki       = 25.0f;
    p->ctr.V_Loop.Ki_Ts    = p->ctr.V_Loop.Ki * p->pwm.Ts;
    p->ctr.V_Loop.Kp       = 0.01f;

    // 电压外环限幅
    p->ctr.V_Loop.OutMax   = 14.0f;   // I_Ref 最大 14A
    p->ctr.V_Loop.OutMin   = 0.0f;
    p->ctr.V_Loop.ErrMax   = 5.0f;   // 电压误差钳位 ±5V
    p->ctr.V_Loop.ErrMin   = -5.0f;

    // 电流内环限幅
    p->ctr.I_Loop.OutMax   = 0.7f;   // 最大占空比
    p->ctr.I_Loop.OutMin   = 0.1f;   // 最小占空比
    p->ctr.I_Loop.ErrMax   = 0.0f;   // 不限幅 (ErrMax=0 && ErrMin=0)
    p->ctr.I_Loop.ErrMin   = 0.0f;
}

//=================================================================================================
// Control_Init
//=================================================================================================
/**
 * @brief     控制器集中初始化。
 * @details   先设置控制模式、参考值与限幅，再初始化PWM参数、PI和SMC。
 *            该顺序保证PI使用有效的TBPRD/Ts，SMC使用有效的占空比限幅。
 *            所有控制相关的配置集中在此函数中，main.c 只需调用此函数。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
void Control_Init(BoostController *p)
{
    // 电流内环模式: INNER_LOOP_PI 或 INNER_LOOP_SMC
    p->flag.InnerLoopMode = INNER_LOOP_PI;
    // 电压外环模式: OUTER_LOOP_PI 或 OUTER_LOOP_SMC
    p->flag.OuterLoopMode = OUTER_LOOP_PI;
    // 控制模式: CTRL_MODE_DUAL_LOOP / CTRL_MODE_SINGLE_LOOP / CTRL_MODE_OPEN_LOOP
    p->flag.CtrlMode      = CTRL_MODE_DUAL_LOOP;
    // 软启动开关: SOFTSTART_ENABLE 或 SOFTSTART_DISABLE
    p->flag.SoftStartEn   = SOFTSTART_ENABLE;

    // 前馈使能为运行时配置，有效状态仅在前馈实际参与控制时置位。
    p->flag.VinFeedforwardEnable  = 0U;
    p->flag.IoutFeedforwardEnable = 1U;
    p->flag.VinFeedforwardActive  = 0U;
    p->flag.IoutFeedforwardActive = 0U;

    // ADC 标定系数: 物理量 = Gain * ADC电压 + Offset
//    p->adc.IL_Gain     = 7.5602f;
//    p->adc.IL_Offset   = -0.0194f;
    p->adc.IL_Gain     = 13.328f;
    p->adc.IL_Offset   = -0.0632f;
    p->adc.Vout_Gain   = 39.749f;
    p->adc.Vout_Offset = -0.1848f;
    p->adc.Vin_Gain    = 25.151f;
    p->adc.Vin_Offset  = -0.3459f;
    p->adc.Iout_Gain   = 4.9667f;
    p->adc.Iout_Offset = -0.0147f;

    // 初始控制值和限幅
    p->ctr.V_Ref    = 0.0f;
    p->ctr.I_Ref    = 0.0f;
    p->ctr.u        = 0.0f;
    p->ctr.MAX_Duty = 0.7f;
    p->ctr.MIN_Duty = 0.1f;
    // 当前30-60V输入、75V参考值功率级的前馈参数。
    p->ctr.VinFF_Gain      = 1.0f;   // 输入电压前馈增益，1.0表示采用完整理论前馈量
    p->ctr.IoutFF_Gain     = 0.5f;   // 输出电流前馈增益，按当前控制框图取0.5
    p->ctr.VinFF_Min       = 20.0f;  // 输入电压低于20V时禁止前馈，避免非法除法和异常控制量
    p->ctr.VRefFF_Min      = 30.0f;  // 电压参考值低于30V时禁止前馈
    p->ctr.VRef_Inv        = 0.0f;   // V_Ref倒数缓存，由统一缓存函数更新
    p->ctr.IoutFF_Min      = 0.1f;   // 输出电流小于0.1A时不使用负载电流前馈
    p->ctr.Duty_FF         = 0.0f;   // 输入电压前馈占空比初值
    p->ctr.IRef_FF         = 0.0f;   // 输出电流前馈参考值初值
    p->ctr.IoutFF_Ramp     = 0.0f;   // 输出电流前馈从0开始渐入
    p->ctr.IoutFF_RampStep = 0.00025f; // 约80kHz控制频率下对应约50ms渐入时间
    p->ctr.Duty_Feedback   = 0.0f;   // 电流PI占空比反馈分量初值
    p->ctr.IRef_Feedback   = 0.0f;   // 电压PI电流参考反馈分量初值
    Feedforward_UpdateVRefCache(p);

    // 控制器参数初始化，调用顺序不可随意调整
    PWM_Values_Init(p);
    PI_Init(p);
    SMC_Init(p);
}


//=================================================================================================
// SMC_Init
//=================================================================================================
/**
 * @brief     初始化电流内环和电压外环SMC参数。
 * @details   两个控制器使用独立状态。电压SMC参数仅为低功率初始调试值，
 *            必须根据实际Cout、负载和允许电流重新标定。
 *            K值越大响应越快但抖振越严重；
 *            Phi值越大抖振越小但稳态误差越大。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
void SMC_Init(BoostController *p)
{
    // 电流内环SMC：输出Duty，保持现有参数
    p->ctr.I_SMC_Loop.K       = 0.05f;           // 切换增益: ±5%占空比调节能力
    p->ctr.I_SMC_Loop.Phi     = 0.5f;            // 边界层: ±0.5A电流误差内线性控制
    p->ctr.I_SMC_Loop.Lambda  = 0.0f;
    p->ctr.I_SMC_Loop.Integral = 0.0f;
    p->ctr.I_SMC_Loop.IntegralMax = 0.0f;
    p->ctr.I_SMC_Loop.IntegralMin = 0.0f;
    p->ctr.I_SMC_Loop.D_eq    = 0.0f;            // 等效控制，运行时计算
    p->ctr.I_SMC_Loop.U_sw    = 0.0f;
    p->ctr.I_SMC_Loop.RawOut  = p->ctr.MIN_Duty;
    p->ctr.I_SMC_Loop.S       = 0.0f;            // 滑模面
    p->ctr.I_SMC_Loop.Out     = p->ctr.MIN_Duty; // 起始最小占空比
    p->ctr.I_SMC_Loop.OutMax  = p->ctr.MAX_Duty; // 与PI内环一致
    p->ctr.I_SMC_Loop.OutMin  = p->ctr.MIN_Duty; // 与PI内环一致

    // 电压外环SMC：输出I_Ref，以下参数仅供低功率初调
    p->ctr.V_SMC_Loop.K       = 100.0f;         // 初始趋近增益，需重新标定
    p->ctr.V_SMC_Loop.Phi     = 1.0f;           // 电压边界层，单位V
    p->ctr.V_SMC_Loop.Lambda  = 50.0f;          // 积分滑模面系数，单位1/s
    p->ctr.V_SMC_Loop.Integral = 0.0f;
    p->ctr.V_SMC_Loop.IntegralMax = 0.1f;       // 电压误差积分上限，单位V*s
    p->ctr.V_SMC_Loop.IntegralMin = -0.1f;
    p->ctr.V_SMC_Loop.D_eq    = 0.0f;           // 等效电感电流参考
    p->ctr.V_SMC_Loop.U_sw    = 0.0f;
    p->ctr.V_SMC_Loop.RawOut  = 0.0f;
    p->ctr.V_SMC_Loop.S       = 0.0f;
    p->ctr.V_SMC_Loop.Out     = 0.0f;
    p->ctr.V_SMC_Loop.OutMax  = 2.4f;           // 初始电流参考上限，单位A
    p->ctr.V_SMC_Loop.OutMin  = 0.0f;

    p->ctr.VoltageLoopCounter = 0U;
    p->ctr.VoltageLoopDivider = 20U;            // 40kHz控制调用分频到约2kHz
    p->ctr.VoltageLoopTs = p->pwm.Ts * 0.5f * (float)p->ctr.VoltageLoopDivider;
    p->ctr.Cout = 1.0e-3f;                      // 初始占位值1mF，需按实际硬件修改
}


void boost_converter_Init(BoostController *p)
{
    memset(p, 0, sizeof(BoostController));
}
