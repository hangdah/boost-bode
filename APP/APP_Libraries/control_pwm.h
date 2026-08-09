/*
 * Boost控制PWM接口。
 * 负责PWM参数、占空比更新和输出启停控制。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_PWM_H_
#define APP_APP_LIBRARIES_CONTROL_PWM_H_

#include "control_types.h"

void PWM_Values_Init(BoostController *p);
float Get_TBPRD(BoostController *p);
void PWM_Update(BoostController *p);
void PWM_Disable(void);
void PWM_Enable(void);

#endif /* APP_APP_LIBRARIES_CONTROL_PWM_H_ */
