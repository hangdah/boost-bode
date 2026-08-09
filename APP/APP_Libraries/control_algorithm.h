/*
 * Boost控制算法公共接口。
 * 包含PI、SMC以及高速控制环计算函数。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_ALGORITHM_H_
#define APP_APP_LIBRARIES_CONTROL_ALGORITHM_H_

#include "control_types.h"

void PI_Reset(PIController *pi);
float PI_ComputeIncremental_AntiWindup(PIController *pi, float ref, float fbk);

void SMC_Reset(SMController *smc);
float SMC_Compute(SMController *smc, float IL_ref, float IL, float Vin, float Vout);

void Control_Loop_Compute(BoostController *p);

#endif /* APP_APP_LIBRARIES_CONTROL_ALGORITHM_H_ */
