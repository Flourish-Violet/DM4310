//
// Created by DKM on 2025/10/7.
//
#include "cmsis_os.h"
#include "dm4310.h"
#include "pid.h"

//声明电机
DM4310_Motor_Handle motor0;
CONTROL_PARAM motor0_param;
//pid
PID_typedef motor0_pid;

float target;
void dm4310_task()
{
    can_filter_init();
    dm_motor_init(&motor0);
    motor0.enable(&motor0,MIT_MODE);
    motor0_param.T_ff = 0.0f;

    while (1)
    {
        motor0.mit_ctrl(&motor0,motor0_param.T_ff,0,0,0,0);

        osDelay(100);
    }

}