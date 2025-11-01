//
// Created by DKM on 2025/10/7.
//
#include "cmsis_os.h"
#include "dm4310.h"
#include "pid.h"

//声明电机
DM4310_Motor_Handler motor0;
CONTROL_PARAM motor0_param;
//pid
PID_typedef motor0_pid;

float target_Pos,target_T_ff;
void dm4310_task()
{
    can_filter_init();
    dm_motor_init(&motor0);
    PID_init(&motor0_pid,0.5,0,0,10,10,1,0.07);
    motor0.enable(&motor0,MIT_MODE);
    motor0_param.T_ff = 0.0f;

    while (1)
    {
        target_T_ff = pid_calc_position(&motor0_pid,motor0.P_des,target_Pos);
        motor0.mit_ctrl(&motor0,target_T_ff,0,0,0,0);

        osDelay(100);
    }

}