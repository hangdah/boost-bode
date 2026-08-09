/*
 * Boost控制配置接口。
 * 负责控制对象、控制模式以及PI/SMC参数的初始化。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_CONFIG_H_
#define APP_APP_LIBRARIES_CONTROL_CONFIG_H_

#include "control_types.h"

void Control_Init(BoostController *p);
void PI_Init(BoostController *p);
void SMC_Init(BoostController *p);
void boost_converter_Init(BoostController *p);

#endif /* APP_APP_LIBRARIES_CONTROL_CONFIG_H_ */
