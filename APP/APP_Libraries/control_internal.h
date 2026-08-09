/*
 * Boost控制模块内部接口。
 * 仅供控制模块源文件使用，不作为外部应用接口。
 */

#ifndef APP_APP_LIBRARIES_CONTROL_INTERNAL_H_
#define APP_APP_LIBRARIES_CONTROL_INTERNAL_H_

#include "control_types.h"

void Feedforward_UpdateVRefCache(BoostController *p);
void Feedforward_Reset(BoostController *p);

#endif /* APP_APP_LIBRARIES_CONTROL_INTERNAL_H_ */
