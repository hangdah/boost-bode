/*
 * Boost控制采样处理接口。
 * 负责ADC采样结果的换算、滤波和控制量更新。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_SAMPLING_H_
#define APP_APP_LIBRARIES_CONTROL_SAMPLING_H_

#include "control_types.h"

void Adc_Sample_Process(BoostController *p);
void Process_Valley_Samples(BoostController *p);
void Process_Peak_Samples(BoostController *p);

#endif /* APP_APP_LIBRARIES_CONTROL_SAMPLING_H_ */
