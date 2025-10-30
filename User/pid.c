//
// Created by DKM on 2025/10/4.
//
/*
    要调的参数
    KP
    KI
    KD
    I_apart
    I_out_MAX
*/
#include "main.h"
#include "pid.h"


void PID_init(PID_typedef *pid,float kp,float ki,float kd,float i_out_max,float i_apart,int16_t pid_out_max)
{
    pid->KP =kp;
    pid->KI =ki;
    pid->KD =kd;

    pid->I_apart =i_apart;
    pid->speed_ratio =1;
    pid->I_out_MAX =i_out_max;

    pid->PID_OUTPUT = pid->P_out = pid->I_out = pid->D_out = 0.0f;
    pid->target =pid->current = pid->pre_error = pid->pre_current = pid->pre_target = pid->abs_error =pid->integral_error = 0.0f ;

    pid->DEAD_ZONE = 5;

    pid->PID_OUTPUT_MAX = pid_out_max;
}

int16_t pid_calc_position(PID_typedef *pid,float current,float target)
{
    if (pid == NULL)
    {
        return 0;
    }
    pid->current = current;
    pid->target = target;
    pid->error = target-current;

    pid->abs_error = my_fabs(target-current);
    //死区判断
     if (pid->abs_error <pid->DEAD_ZONE)
     {
         pid->target = pid->current ;
         pid->error  = 0;
         pid->abs_error = 0;
     }

    //角度控制过0保护
    if (pid->error>4096)
    {
        pid->error-=8191;
    }else if (pid->error<-4096)
    {
        pid->error+=8191;
    }


    //累积error
    pid->integral_error +=pid->error;

    //若target有较大改动则重新开始累积
    if (my_fabs(target-pid->pre_target) > 500 )
    {
        pid->integral_error = 0;
    }

    //累积error限幅
    float tmp = pid->I_out_MAX / pid->KI ;
    if (pid->integral_error > tmp)
    {
        pid->integral_error = tmp;
    }else if (pid->integral_error < -tmp)
    {
        pid->integral_error = -tmp;
    }

    //积分分离
    if (pid->abs_error > pid->I_apart)
    {
        pid->speed_ratio = 0;
    }else
    {
        pid->speed_ratio = 1;
    }

    //i计算
    pid->I_out  =  pid->KI * pid->integral_error * pid->speed_ratio;

    //积分限幅
    if (pid->I_out > pid->I_out_MAX)
    {
        pid->I_out = pid->I_out_MAX;
    }else if (pid->I_out < -pid->I_out_MAX )
    {
        pid->I_out = -pid->I_out_MAX;
    }

    //p计算
    pid->P_out = pid->KP * pid->error;

    //d计算
    pid->D_out =  -pid->KD * (pid->current - pid->pre_current);
    //pid->D_out =  -pid->KD *(pid->current - pid->pre_current);

    //输出计算
    pid->PID_OUTPUT = (int16_t) ( pid->P_out + pid->I_out + pid->D_out );

    //输出限幅
    if (pid->PID_OUTPUT > pid->PID_OUTPUT_MAX)
    {
        pid->PID_OUTPUT = pid->PID_OUTPUT_MAX;
    }else if (pid->PID_OUTPUT < -pid->PID_OUTPUT_MAX )
    {
        pid->PID_OUTPUT = -pid->PID_OUTPUT_MAX;
    }

    //善后
    pid->pre_current = current;
    pid->pre_target = target;
    pid->pre_error  = pid->error;

    return pid->PID_OUTPUT;
}
int16_t pid_calc(PID_typedef *pid,float current,float target)
{
    if (pid == NULL)
    {
        return 0;
    }
    pid->current = current;
    pid->target = target;

    pid->error = target-current;
    pid->integral_error +=pid->error;

    pid->abs_error = my_fabs(target-current);

    //死区判断
    float deadzone = 10;
    if (pid->abs_error <deadzone)
    {
        pid->target = pid->current ;
        pid->error  = 0;
        pid->abs_error = 0;
    }

    // //积分清0
    // if (pid->error == 0)
    // {
    //     pid->integral_error = 0;
    // }

    //error累积限幅
    float tmp = pid->I_out_MAX / pid->KI;
    if (pid->integral_error > tmp)
    {
        pid->integral_error = tmp;
    }else if (pid->integral_error < -tmp)
    {
        pid->integral_error = -tmp;
    }


    //积分分离
    if (pid->abs_error > pid->I_apart)
    {
        pid->speed_ratio = 0;
    }else
    {
        pid->speed_ratio = 1;
    }

    //i计算
    pid->I_out  =  pid->KI * pid->integral_error * pid->speed_ratio;
    //积分限幅
    if (pid->I_out > pid->I_out_MAX)
    {
        pid->I_out = pid->I_out_MAX;
    }else if (pid->I_out < -pid->I_out_MAX )
    {
        pid->I_out = -pid->I_out_MAX;
    }

    //p计算
    pid->P_out = pid->KP * pid->error;

    //d计算
    //pid->D_out =  -pid->KD * (pid->current - pid->pre_current);
    pid->D_out = pid->KD * (pid->error - pid->pre_error);
    //输出计算
    pid->PID_OUTPUT = (int16_t) ( pid->P_out + pid->I_out + pid->D_out );

    //输出限幅
    if (pid->PID_OUTPUT > pid->PID_OUTPUT_MAX)
    {
        pid->PID_OUTPUT = pid->PID_OUTPUT_MAX;
    }else if (pid->PID_OUTPUT < -pid->PID_OUTPUT_MAX )
    {
        pid->PID_OUTPUT = -pid->PID_OUTPUT_MAX;
    }

    //善后
    pid->pre_current = current;
    pid->pre_target = target;
    pid->pre_error  = pid->error;

    return pid->PID_OUTPUT;
}


float my_fabs(float x)
{
    return ((x > 0) ? x : -x);
}
