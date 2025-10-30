//
// Created by DKM on 2025/10/5.
//
#include "dm4310.h"

DM4310_Motor_Handle motor;
CAN_TxHeaderTypeDef motor_tx_message1;

CONTROL_PARAM control_param;
DM4310_Motor_Handle motor1;
//与上位机设置一致
float Angle_MAX=12.5f;
float Velocity_MAX=45.0f;
float Torque_Max=18.0f;

//电机初始化
void dm_motor_init(DM4310_Motor_Handle *hmotor)
{   //id设置
    hmotor->canID = 0x02;
    hmotor->masterID = 0x12;

    hmotor->P_des = 0.0f;
    hmotor->V_des = 0.0f;
    hmotor->Kp = 0.0f;
    hmotor->Kd = 0.0f;
    hmotor->T_ff = 0.0f;


    //成员函数初始化
    hmotor->init = dm_motor_init;
    hmotor->enable = motor_enable_cmd;
    hmotor->disable = motor_disenable_cmd;
    hmotor->mit_ctrl = MIT_CTRL;
    hmotor->pos_vel_ctrl = POS_VEL_CTRL;
    hmotor->vel_ctrl = VEL_CTRL;

}


//电机使能
uint8_t motor_enable[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc};
//电机失能
uint8_t motor_disable[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfd};

//电机使能
void motor_enable_cmd(DM4310_Motor_Handle * hmotor,ControlMode_dm4310 mode)
{
    switch (mode)
    {
        case MIT_MODE:
            Can_send_data(hmotor->canID,mode,motor_enable);
            break;
        case POSITION_VElOCITY_MODE:
            Can_send_data(hmotor->canID+0x100,mode,motor_enable);
            break;
        case VELOCITY_MODE:
            Can_send_data(hmotor->canID+0x200,mode,motor_enable);
            break;
    }
}

//电机失能
void motor_disenable_cmd(DM4310_Motor_Handle * hmotor,ControlMode_dm4310 mode)
{
    switch (mode)
    {
    case MIT_MODE:
        Can_send_data(hmotor->canID,mode,motor_disable);
        break;
    case POSITION_VElOCITY_MODE:
        Can_send_data(hmotor->canID+0x100,mode,motor_disable);
        break;
    case VELOCITY_MODE:
        Can_send_data(hmotor->canID+0x200,mode,motor_disable);
        break;
    }
}
//mit
void MIT_CTRL(DM4310_Motor_Handle *motor,float T_ff,float P_des,float V_des,float Kp,float Kd)
{
    uint8_t cmd[8];
    //数学函数参数未知
    uint32_t tmp_P_des = Math_Float_To_Int(P_des,POS_MIN,POS_MAX,16);
    uint32_t tmp_V_des = Math_Float_To_Int(V_des,VEL_MIN,VEL_MAX,12);
    uint32_t tmp_Kp = Math_Float_To_Int(Kp,0,500.0f,12);
    uint32_t tmp_Kd = Math_Float_To_Int(Kd,0,5.0f,12);
    uint32_t tmp_T_ff = Math_Float_To_Int(T_ff,T_MIN,T_MAX,12);

    cmd[0] = (tmp_P_des>>8)&0xff;
    cmd[1] = (tmp_P_des)&0xff;
    cmd[2] = (tmp_V_des>>4)&0xff;
    cmd[3] = (tmp_V_des)&0x0f<<4 | (tmp_Kp>>8)&0x0f;
    cmd[4] = tmp_Kp&0x0f;
    cmd[5] = (tmp_Kd>>4)&0xff;
    cmd[6] = (tmp_Kd)&0x0f<<4 | (tmp_T_ff>>8)&0x0f;
    cmd[7] = (tmp_T_ff)&0xff;

    Can_send_data(motor->canID,MIT_MODE,cmd);
}
//速度位置
void POS_VEL_CTRL(DM4310_Motor_Handle *motor,float P_des,float V_des)
{

    uint8_t cmd_p_v[8];
    uint8_t *pos = (uint8_t *)&P_des;
    uint8_t *vel = (uint8_t *)&V_des;

    cmd_p_v[0] = *pos;
    cmd_p_v[1] = *(pos+1);
    cmd_p_v[2] = *(pos+2);
    cmd_p_v[3] = *(pos+3);

    cmd_p_v[4] = *vel;
    cmd_p_v[5] = *(vel+1);
    cmd_p_v[6] = *(vel+2);
    cmd_p_v[7] = *(vel+3);

    Can_send_data(motor->canID+0X100,POSITION_VElOCITY_MODE,cmd_p_v);
}
//速度
void VEL_CTRL(DM4310_Motor_Handle *motor,float V_des)
{
    uint8_t cmd_v[4];
    uint8_t *vel_pointer = (uint8_t *)&V_des;

    cmd_v[0] = *vel_pointer;
    cmd_v[1] = *(vel_pointer+1);
    cmd_v[2] = *(vel_pointer+2);
    cmd_v[3] = *(vel_pointer+3);

    Can_send_data(motor->canID+0x200,VELOCITY_MODE,cmd_v);
}


//暂时被以上三个函数代替
//电机控制命令
void motor_cmd(uint32_t stdID,ControlMode_dm4310 mode,DM4310_Motor_Handle *param)
{
    //发报数据处理
    switch (mode)
    {
     case MIT_MODE:
        uint8_t cmd[8];
        //数学函数参数未知
        uint32_t tmp_P_des = Math_Float_To_Int(param->P_des,POS_MIN,POS_MAX,16);
        uint32_t tmp_V_des = Math_Float_To_Int(param->V_des,VEL_MIN,VEL_MAX,12);
        uint32_t tmp_Kp = Math_Float_To_Int(param->Kp,0,500.0f,12);
        uint32_t tmp_Kd = Math_Float_To_Int(param->Kd,0,5.0f,12);
        uint32_t tmp_T_ff = Math_Float_To_Int(param->T_ff,T_MIN,T_MAX,12);

        cmd[0] = (tmp_P_des>>8)&0xff;
        cmd[1] = (tmp_P_des)&0xff;
        cmd[2] = (tmp_V_des>>4)&0xff;
        cmd[3] = (tmp_V_des)&0x0f<<4 | (tmp_Kp>>8)&0x0f;
        cmd[4] = tmp_Kp&0x0f;
        cmd[5] = (tmp_Kd>>4)&0xff;
        cmd[6] = (tmp_Kd)&0x0f<<4 | (tmp_T_ff>>8)&0x0f;
        cmd[7] = (tmp_T_ff)&0xff;

        Can_send_data(stdID,mode,cmd);
        break;
     case POSITION_VElOCITY_MODE:
        stdID += 0X100;
        uint8_t cmd_p_v[8];
        uint8_t *pos = (uint8_t *)&param->P_des;
        uint8_t *vel = (uint8_t *)&param->V_des;

        cmd_p_v[0] = *pos;
        cmd_p_v[1] = *(pos+1);
        cmd_p_v[2] = *(pos+2);
        cmd_p_v[3] = *(pos+3);

        cmd_p_v[4] = *vel;
        cmd_p_v[5] = *(vel+1);
        cmd_p_v[6] = *(vel+2);
        cmd_p_v[7] = *(vel+3);

        Can_send_data(stdID,mode,cmd_p_v);
        break;
     case VELOCITY_MODE:
        stdID += 0X200;
        uint8_t cmd_v[4];
        uint8_t *vel_pointer = (uint8_t *)&param->V_des;

        cmd_v[0] = *vel_pointer;
        cmd_v[1] = *(vel_pointer+1);
        cmd_v[2] = *(vel_pointer+2);
        cmd_v[3] = *(vel_pointer+3);

        Can_send_data(stdID,mode,cmd_v);
        break;
    }


}
//解码
void decode_message(DM4310_Motor_Handle * motor,uint8_t * data)
{
    motor->masterID = data[0] & 0x0f; //masterid
    motor->ERR = (data[0] & 0xf0)>>4 ;
    motor->P_des = Math_Int_TO_Float(( (uint16_t )data[1]<<8 | (uint16_t )data[2]>>8),POS_MIN,POS_MAX,16);
    motor->V_des =Math_Int_TO_Float((uint16_t)data[3]<<4 | (uint16_t)data[4]>>4,VEL_MIN,VEL_MAX,12);
    motor->T_ff = Math_Int_TO_Float((uint16_t)data[4] <<8 | (uint16_t)data[5],T_MIN,T_MAX,12);
    motor->T_MOS = data[6];
    motor->T_Rotor = data[7];
}


//can部分
//can发送
HAL_StatusTypeDef Can_send_data(uint32_t stdID,ControlMode_dm4310 mode,uint8_t *cmd)
{
    CAN_TxHeaderTypeDef motor_tx_message;
    uint32_t send_mailbox;

    motor_tx_message.StdId = stdID;//设置can id
    motor_tx_message.IDE = CAN_ID_STD; // 使用标准帧格式
    motor_tx_message.RTR = CAN_RTR_DATA;//数据帧类型
    motor_tx_message.DLC = 8;    //数据长度
    return HAL_CAN_AddTxMessage(&hcan1, &motor_tx_message, cmd, &send_mailbox);

}

//can接收
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef * hcan)
{
    if (hcan == &hcan1)
    {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_Data[8];

        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_Data);

        if (rx_header.StdId == control_param.masterID )
        {
            decode_message(&motor, rx_Data);
        }
    }
}

//can过滤
void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}


//数学函数

//浮点转整型
int Math_Float_To_Int(float x_float, float x_min, float x_max, int bits)
{

    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);

}
//整型转浮点
float Math_Int_TO_Float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

