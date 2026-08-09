/*
 * Boost控制状态机与软件保护接口。
 * 负责慢速状态调度、软启动和软件保护入口。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_STATE_H_
#define APP_APP_LIBRARIES_CONTROL_STATE_H_

#include "control_types.h"

void State_M(BoostController *p);
void SlowP(BoostController *p);
void ShortOff(BoostController *p);

#endif /* APP_APP_LIBRARIES_CONTROL_STATE_H_ */
