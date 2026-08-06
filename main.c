/**
 * @file    main.c
 * @brief   Boost application entry point
 * @author  dah
 */

#include "boost_app.h"

void main(void)
{
    BoostApp_Init();
    BoostScheduler_Start();
    LED2_ON;
    LED3_OFF;

    for (;;)
    {
        BoostApp_BackgroundTask();
    }
}
