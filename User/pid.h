//
// Created by DKM on 2025/10/4.
//

#ifndef CAN_ZERO_PID_H
#define CAN_ZERO_PID_H

typedef struct
{
    float KP ;
    float KI ;
    float KD ;

    //积分分离阈值
    float I_apart ;
    float speed_ratio;
    //积分限幅
    float I_out_MAX ;
    float I_out ;

    float D_out;
    float P_out;

    float error ;
    float abs_error;
    float integral_error;

    float current;
    float target;

    float pre_target;
    float pre_current;
    float pre_error;

    float DEAD_ZONE;

    int16_t PID_OUTPUT_MAX;
    int16_t PID_OUTPUT;

}PID_typedef;

void PID_init(PID_typedef *pid,float kp,float ki,float kd,float i_out_max,float i_apart,int16_t pid_out_max);
int16_t pid_calc_position(PID_typedef *pid,float current,float target);
int16_t pid_calc(PID_typedef *pid,float current,float target);
float my_fabs(float x);

#define I_partToZeroValue_position 2000
#define I_partToZeroValue_Velocity 6000

#endif //CAN_ZERO_PID_H