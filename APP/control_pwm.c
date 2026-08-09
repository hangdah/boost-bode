/*
 * 控制PWM接口模块
 * 负责PWM参数初始化、占空比更新和Trip-Zone启停控制。
 * PWM频率、死区和寄存器操作保持不变。
 */

#include "control_pwm.h"

//=================================================================================================
// PWM_Values_Init
//=================================================================================================
/**
 * @brief     初始化PWM相关的参数，并配置硬件死区。
 * @details   根据CPU频率和期望的PWM频率，计算ePWM时基周期寄存器(TBPRD)的值。
 *            此函数还直接配置ePWM1模块的硬件死区寄存器。
 * @param[inout] p  指向主Boost控制器结构体的指针。其 `pwm` 成员将被此函数填充。
 */
void PWM_Values_Init(BoostController *p)
{
    p->pwm.CPU_Freq = 150000000.0f;
    p->pwm.PWM_Freq = 160000.0f;
    p->pwm.Ts = 2.0f / p->pwm.PWM_Freq;
    p->pwm.Duty = p->ctr.MIN_Duty; // 以最小占空比启动
    // 为增减计数模式计算TBPRD: F_cpu / (2 * F_pwm)
    p->pwm.TBPRD = p->pwm.CPU_Freq/(2.0f * p->pwm.PWM_Freq);
    p->pwm.AComp = p->pwm.Duty * p->pwm.TBPRD;
    p->pwm.BComp = p->pwm.Duty * p->pwm.TBPRD;
    p->pwm.DeadTime = 0.2f; // 死区时间，单位为us
    EALLOW;
    EPwm1Regs.DBRED = (Uint16)(p->pwm.DeadTime * 150.0f);
    EPwm1Regs.DBFED = (Uint16)(p->pwm.DeadTime * 150.0f);
    EDIS;
}

//=================================================================================================
// Get_TBPRD
//=================================================================================================
/**
 * @brief     访问器(“Getter”)函数，用于安全地获取计算出的TBPRD值。
 * @details   该函数为模块的内部参数提供受控的、只读的访问，这是封装的良好实践。
 *            它允许其他模块（如ePWM初始化模块）获取必要的配置值，而无需直接访问内部数据结构。
 * @param[in] p  指向主Boost控制器结构体的指针。
 * @return    (float) 计算出的ePWM1时基周期寄存器(TBPRD)的值。
 */
float Get_TBPRD(BoostController *p)
{
    return p->pwm.TBPRD;
}


//=================================================================================================
// PWM_Update
//=================================================================================================
/**
 * @brief     根据PI控制器的输出Vc更新PWM的比较值（即占空比）。
 * @details   这是控制环路的最终执行步骤，它将控制变量`u`转换为硬件特定的比较值，
 *            以设定PWM的占空比。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(PWM_Update, ".TI.ramfunc")
void PWM_Update(BoostController *p)
{
    Uint16 CompareValue = 0;
    p->pwm.Duty = p->ctr.u;

    // 为Boost变换器的高边有效配置计算比较值
    CompareValue = (Uint16)(p->pwm.TBPRD * p->pwm.Duty);


    // 直接写入硬件寄存器
    EALLOW;
    EPwm1A_SetCompare(CompareValue);
    EDIS;
}

//=================================================================================================
// PWM_Disable
//=================================================================================================
/**
 * @brief     使用跳闸区(Trip-Zone)模块快速、可靠地禁用PWM输出。
 * @details   此函数强制一个单次跳闸事件，使ePWM输出进入预设的安全状态（通常是低电平）。
 *            这是在发生故障时关闭功率级最快、最可靠的方法。
 */
#pragma CODE_SECTION(PWM_Disable, ".TI.ramfunc")
void PWM_Disable(void) { EALLOW; EPwm1Regs.TZFRC.bit.OST = 1; EDIS; }

//=================================================================================================
// PWM_Enable
//=================================================================================================
/**
 * @brief     在跳闸事件后重新使能PWM输出。
 * @details   清除跳闸区模块中的单次跳闸标志，允许PWM恢复正常运行。
 */
#pragma CODE_SECTION(PWM_Enable, ".TI.ramfunc")
void PWM_Enable(void) { EALLOW; EPwm1Regs.TZCLR.bit.OST = 1; EDIS; }

