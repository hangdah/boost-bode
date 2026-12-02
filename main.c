/**
 * @file    main.c
 * @brief   Boost application entry point
 * @author  dah
 */

#include "boost_app.h"

void main(void)
{
    BoostApp_Init();
    // 在这里启动时基和中断。扫频模式需在调用前通过 CCS 选好。
    BoostScheduler_Start();

    for (;;)
    {
        // 主循环调度频点和 SCI 发送。正弦注入与采集由 ADC 中断按拍执行。
        BoostApp_BackgroundTask();
    }
}
