/* dm02_test_pure / drv_wdg.cpp，USTC-RoboWalker */
#include "drv_wdg.h"
#include "iwdg.h"

void IWDG_Independent_Feed(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg1);
}

void TIM_1ms_IWDG_PeriodElapsedCallback(void)
{
    IWDG_Independent_Feed();
}
