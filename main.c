/**
 * @file    main.c
 * @brief   Boost application entry point
 * @author  dah
 */

#include "boost_app.h"

void main(void)
{
    BoostApp_Init();
    // 启动时基和中断前，可通过 CCS 选择是否启用扫频服务。
    BoostScheduler_Start();

    for (;;)
    {
        // 主循环处理 MATLAB 命令和 SCI 发送。ADC 中断负责注入和同步采样。
        BoostApp_BackgroundTask();
    }
}
