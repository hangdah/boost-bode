/*
 * 控制采样处理模块
 * 负责ADC结果换算、滤波以及谷值/峰值采样数据更新。
 * ADC通道、标定参数和数据处理函数体均保持不变。
 */

#include "control_sampling.h"

//=================================================================================================
// Process_Valley_Samples
//=================================================================================================
/**
 * @brief     处理在PWM周期波谷(TBCTR=0)时刻采样的ADC结果。
 * @details   该函数应在ADC SEQ1中断中调用。它读取原始的12位ADC转换结果，应用一阶IIR
 *            低通滤波器以减少噪声，将滤波后的值转换为物理单位（伏特、安培），并更新
 *            控制器句柄中相应的变量。
 * @param[inout] p  指向主Boost控制器结构体的指针。其 `adc` 成员将被更新。
 * @note      `static` 静态滤波器状态变量确保了每次调用之间的滤波连续性。
 */
#pragma CODE_SECTION(Process_Valley_Samples, ".TI.ramfunc")
void Process_Valley_Samples(BoostController *p)
{
    // 定义静态IIR滤波器状态变量
    static float TempIL_ = 0.0f;
    static float TempVo_  = 0.0f;
    static float TempVi_  = 0.0f;
    static float TempIo_  = 0.0f;
    const float ADC_Transform = 3.0f/4095.0f;
    // IL   -> ADCINA0
    // Vo   -> ADCINB0
    // Vin  -> ADCINA1
    // Iout -> ADCINB1

    // 读取所有ADC结果
    float Raw_Result_0 = (float)(AdcRegs.ADCRESULT0 >> 4);
    float Raw_Result_1 = (float)(AdcRegs.ADCRESULT1 >> 4);
    float Raw_Result_2 = (float)(AdcRegs.ADCRESULT2 >> 4);
    float Raw_Result_3 = (float)(AdcRegs.ADCRESULT3 >> 4);
    // 保留同一次 SEQ1 转换的原始码给扫频使用，控制反馈继续走下方 IIR。
    p->adc.IL_Raw = (Uint16)Raw_Result_0;
    p->adc.Vout_Raw = (Uint16)Raw_Result_1;

    // 滤波和单位转换后存入全局变量
    TempIL_ = (Raw_Result_0 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIL_;
    p->adc.IL = p->adc.IL_Gain * TempIL_ + p->adc.IL_Offset;


    TempVo_ = (Raw_Result_1 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVo_;
    p->adc.Vout = p->adc.Vout_Gain * TempVo_ + p->adc.Vout_Offset;


    TempVi_ = (Raw_Result_2 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVi_;
    p->adc.Vin = p->adc.Vin_Gain * TempVi_ + p->adc.Vin_Offset;


    TempIo_ = (Raw_Result_3 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIo_;
    p->adc.Iout = p->adc.Iout_Gain * TempIo_ + p->adc.Iout_Offset;
//    p->adc.IL = 2.0f;
//    p->adc.Vout = 40.0f;
//    p->adc.Vin = 30.0f;
//    p->adc.Iout = 1.5f;

}

//=================================================================================================
// Process_Peak_Samples
//=================================================================================================
/**
 * @brief     处理在PWM周期波峰(TBCTR=PRD)时刻采样的ADC结果。
 * @details   该函数应在ADC SEQ2中断中调用。与 Process_Valley_Samples 处理逻辑相同。
 * @param[inout] p  指向主Boost控制器结构体的指针。其 `adc` 成员将被更新。
 */
#pragma CODE_SECTION(Process_Peak_Samples, ".TI.ramfunc")
void Process_Peak_Samples(BoostController *p)
{
    // 定义静态IIR滤波器状态变量
    static float TempIL_ = 0.0f;
    static float TempVo_  = 0.0f;
    static float TempVi_  = 0.0f;
    static float TempIo_  = 0.0f;
    const float ADC_Transform = 3.0f/4095.0f;
    // IL   -> ADCINA0
    // Vo   -> ADCINB0
    // Vin  -> ADCINA1
    // Iout -> ADCINB1

    // 读取所有ADC结果
    float Raw_Result_4 = (float)(AdcRegs.ADCRESULT4 >> 4);
    float Raw_Result_5 = (float)(AdcRegs.ADCRESULT5 >> 4);
    float Raw_Result_6 = (float)(AdcRegs.ADCRESULT6 >> 4);
    float Raw_Result_7 = (float)(AdcRegs.ADCRESULT7 >> 4);

    // 滤波和单位转换后存入全局变量
    TempIL_ = (Raw_Result_4 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIL_;
    p->adc.IL = p->adc.IL_Gain * TempIL_ + p->adc.IL_Offset;

    TempVo_ = (Raw_Result_5 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVo_;
    p->adc.Vout = p->adc.Vout_Gain * TempVo_ + p->adc.Vout_Offset;

    TempVi_ = (Raw_Result_6 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempVi_;
    p->adc.Vin = p->adc.Vin_Gain * TempVi_ + p->adc.Vin_Offset;

    TempIo_ = (Raw_Result_7 * ADC_Transform) * IIR_ALPHA + (1.0f - IIR_ALPHA) * TempIo_;
    p->adc.Iout = p->adc.Iout_Gain * TempIo_ + p->adc.Iout_Offset;

}

//=================================================================================================
// Adc_Sample_Process
//=================================================================================================
/**
 * @brief     ADC采样处理的通用包装函数。
 * @details   为其他模块（如定时器中断）提供一个统一的调用接口，使其无需关心
 *            具体是哪个采样实例（峰值或谷值）是主控制循环使用的。
 * @param[inout] p  指向主Boost控制器结构体的指针。
 */
#pragma CODE_SECTION(Adc_Sample_Process, ".TI.ramfunc")
void Adc_Sample_Process(BoostController *p)
{
    // 此函数可以作为一个包装器或别名。
    // 假设波谷采样是快速控制环路的主采样点。
    Process_Valley_Samples(p);
}

//=================================================================================================
