//
// Created by DKM on 2025/10/7.
//
#include "cmsis_os.h"
#include "dm4310.h"
#include "pid.h"
extern CONTROL_PARAM control_param;
PID_typedef dm4310_motor_pid;
float target;
void dm4310_task()
{
    can_filter_init();
    dm_motor_init();
    PID_init(&dm4310_motor_pid,0,0,0,0,0,0);
    motor_enable_cmd(0x02,MIT_MODE);
    control_param.T_ff = 0.0f;
    while (1)
    {

        control_param.T_ff = pid_calc();
        motor_cmd(0x02,MIT_MODE,&control_param);

        osDelay(100);
    }

}