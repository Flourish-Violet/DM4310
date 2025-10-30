//
// Created by DKM on 2025/10/5.
//

#ifndef DMJ4310_DM4310_H
#define DMJ4310_DM4310_H
#include "can.h"

#define POS_MIN -12.5f
#define POS_MAX 12.5f
#define VEL_MIN -45.0f
#define VEL_MAX 45.0f
#define T_MIN -18.0f
#define T_MAX 18.0f

//控制模式
typedef enum
{
    MIT_MODE,
    POSITION_VElOCITY_MODE,
    VELOCITY_MODE,
}ControlMode_dm4310;

//电机控制参数
typedef struct
{
    float P_des;
    float V_des;
    float Kp;
    float Kd;
    float T_ff;
    uint32_t canID;
    uint32_t masterID;
}CONTROL_PARAM ;

//关于dm4310电机的结构体
typedef struct _DM4310_Motor_Handle
{
    uint8_t ERR;
    float P_des;
    float V_des;
    float T_ff;  //扭矩
    float Kp;
    float Kd;
    uint16_t T_MOS; //驱动上MOS的平均温度，单位℃
    uint16_t T_Rotor;//电机内部线圈的平均温度，单位℃

    uint32_t canID;
    uint32_t masterID;
    //
    void (* init)(struct _DM4310_Motor_Handle *);
    void (* enable)(struct _DM4310_Motor_Handle * ,ControlMode_dm4310 );
    void (* disable)(struct _DM4310_Motor_Handle * ,ControlMode_dm4310 );
    void (* mit_ctrl)(struct _DM4310_Motor_Handle *,float ,float ,float ,float ,float );
    void (* pos_vel_ctrl)(struct _DM4310_Motor_Handle *,float ,float );
    void (* vel_ctrl)(struct _DM4310_Motor_Handle *,float );
    //void (*cmd)(uint32_t ,ControlMode_dm4310 ,CONTROL_PARAM *);

}DM4310_Motor_Handle;



void dm_motor_init(DM4310_Motor_Handle *hmotor);

void decode_message(DM4310_Motor_Handle * motor,uint8_t * data);
void motor_enable_cmd(DM4310_Motor_Handle * hmotor,ControlMode_dm4310 mode);
void motor_disenable_cmd(DM4310_Motor_Handle * hmotor,ControlMode_dm4310 mode);

void MIT_CTRL(DM4310_Motor_Handle *motor,float T_ff,float P_des,float V_des,float Kp,float Kd);
void POS_VEL_CTRL(DM4310_Motor_Handle *motor,float P_des,float V_des);
void VEL_CTRL(DM4310_Motor_Handle *motor,float V_des);

void motor_cmd(uint32_t stdID,ControlMode_dm4310 mode,DM4310_Motor_Handle *param);

void can_filter_init(void);
HAL_StatusTypeDef Can_send_data(uint32_t stdID,ControlMode_dm4310 mode,uint8_t cmd[]);
//数学
int Math_Float_To_Int(float x_float, float x_min, float x_max, int bits);
float Math_Int_TO_Float(int x_int, float x_min, float x_max, int bits);

#endif //DMJ4310_DM4310_H