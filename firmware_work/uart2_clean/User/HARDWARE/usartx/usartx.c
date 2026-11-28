/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V1.0（键盘控制版/OriginBot帧协议）
修改时间：2023-03-02
All rights reserved
***********************************************/
#include "usartx.h"

SEND_DATA Send_Data;
RECEIVE_DATA Receive_Data;

// 全局变量：控制的目标速度
extern volatile float Move_X, Move_Z;

/**************************************************************************
函数功能：串口发送的数据进行赋值（OriginBot协议 0x55/0xBB）
**************************************************************************/
void data_transition(void)
{
    unsigned short left_speed_mm  = 0;
    unsigned short right_speed_mm = 0;
    
    Send_Data.Sensor_Str.Frame_Header = FRAME_HEADER;
    Send_Data.Sensor_Str.ID          = 0x02;
    Send_Data.Sensor_Str.Length      = 0x06;
    
    left_speed_mm  = (unsigned short)(fabs(MotorA.Current_Encoder) * 1000.0f);
    right_speed_mm = (unsigned short)(fabs(MotorB.Current_Encoder) * 1000.0f);
    
    if(left_speed_mm  > 65535) left_speed_mm  = 65535;
    if(right_speed_mm > 65535) right_speed_mm = 65535;
    
    if(MotorA.Current_Encoder >= 0)
        Send_Data.Sensor_Str.Data[0] = 0xFF;
    else
        Send_Data.Sensor_Str.Data[0] = 0x00;
    
    Send_Data.Sensor_Str.Data[1] = (unsigned char)(left_speed_mm & 0xFF);
    Send_Data.Sensor_Str.Data[2] = (unsigned char)((left_speed_mm >> 8) & 0xFF);
    
    if(MotorB.Current_Encoder >= 0)
        Send_Data.Sensor_Str.Data[3] = 0xFF;
    else
        Send_Data.Sensor_Str.Data[3] = 0x00;
    
    Send_Data.Sensor_Str.Data[4] = (unsigned char)(right_speed_mm & 0xFF);
    Send_Data.Sensor_Str.Data[5] = (unsigned char)((right_speed_mm >> 8) & 0xFF);
    
    Send_Data.Sensor_Str.Check = (unsigned char)(
        (Send_Data.Sensor_Str.Data[0] + Send_Data.Sensor_Str.Data[1] +
         Send_Data.Sensor_Str.Data[2] + Send_Data.Sensor_Str.Data[3] +
         Send_Data.Sensor_Str.Data[4] + Send_Data.Sensor_Str.Data[5]) & 0xFF);
    
    Send_Data.Sensor_Str.Frame_Tail = FRAME_TAIL;
    
    Send_Data.buffer[0]  = Send_Data.Sensor_Str.Frame_Header;
    Send_Data.buffer[1]  = Send_Data.Sensor_Str.ID;
    Send_Data.buffer[2]  = Send_Data.Sensor_Str.Length;
    Send_Data.buffer[3]  = Send_Data.Sensor_Str.Data[0];
    Send_Data.buffer[4]  = Send_Data.Sensor_Str.Data[1];
    Send_Data.buffer[5]  = Send_Data.Sensor_Str.Data[2];
    Send_Data.buffer[6]  = Send_Data.Sensor_Str.Data[3];
    Send_Data.buffer[7]  = Send_Data.Sensor_Str.Data[4];
    Send_Data.buffer[8]  = Send_Data.Sensor_Str.Data[5];
    Send_Data.buffer[9]  = Send_Data.Sensor_Str.Check;
    Send_Data.buffer[10] = Send_Data.Sensor_Str.Frame_Tail;
}

void USART2_SEND(void)
{
    unsigned char i;
    for(i = 0; i < 11; i++)
    {
        USART2->DR = Send_Data.buffer[i];
        while((USART2->SR & 0x40) == 0);
    }
}

/**************************************************************************
函数功能：串口2接收中断处理（OriginBot 协议速度指令帧）
         PC→MCU: 0x55 + ID(0x01) + Len(0x06) + Data[6] + Check + 0xBB
**************************************************************************/
int USART2_IRQHandler(void)
{
    static unsigned char Count = 0;
    unsigned char Usart_Receive;
    
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
        Usart_Receive = USART_ReceiveData(USART2);
        
        ROS_ON_Flag = RC_ON;
        
        Receive_Data.buffer[Count] = Usart_Receive;
        
        if(Usart_Receive == FRAME_HEADER || Count > 0)
            Count++;
        else
            Count = 0;
        
        if(Count == 11)
        {
            Count = 0;
            
            if(Receive_Data.buffer[10] != FRAME_TAIL)
                return 0;
            
            if(Receive_Data.buffer[1] != 0x01)
                return 0;
            
            unsigned char sum = 0;
            sum += Receive_Data.buffer[3];
            sum += Receive_Data.buffer[4];
            sum += Receive_Data.buffer[5];
            sum += Receive_Data.buffer[6];
            sum += Receive_Data.buffer[7];
            sum += Receive_Data.buffer[8];
            
            if(Receive_Data.buffer[9] != (unsigned char)(sum & 0xFF))
                return 0;
            
            float left_speed  = (float)(Receive_Data.buffer[4] | 
                                       ((unsigned short)Receive_Data.buffer[5] << 8));
            float right_speed = (float)(Receive_Data.buffer[7] | 
                                       ((unsigned short)Receive_Data.buffer[8] << 8));
            
            if(Receive_Data.buffer[3] == 0x00) left_speed  = -left_speed;
            if(Receive_Data.buffer[6] == 0x00) right_speed = -right_speed;
            
            left_speed  = left_speed  / 1000.0f;
            right_speed = right_speed / 1000.0f;
            
            switch(Car_Num)
            {
                case Diff_Car:
                    Move_X = (left_speed + right_speed) / 2.0f;
                    Move_Z = (right_speed - left_speed) / Diff_wheelspacing;
                    break;
                case Akm_Car:
                    Move_X = (left_speed + right_speed) / 2.0f;
                    Move_Z = (right_speed - left_speed) / Akm_wheelspacing;
                    break;
                case Small_Tank_Car:
                    Move_X = (left_speed + right_speed) / 2.0f;
                    Move_Z = (right_speed - left_speed) / Small_Tank_wheelspacing;
                    break;
                case Big_Tank_Car:
                    Move_X = (left_speed + right_speed) / 2.0f;
                    Move_Z = (right_speed - left_speed) / Big_Tank_wheelspacing;
                    break;
                default:
                    Move_X = (left_speed + right_speed) / 2.0f;
                    Move_Z = (right_speed - left_speed) / Diff_wheelspacing;
                    break;
            }
        }
    }
    return 0;
}

u8 Check_Sum(unsigned char Count_Number, unsigned char Mode)
{
    unsigned char check_sum = 0, k;
    
    if(Mode == 1)
    {
        for(k = 0; k < Count_Number; k++)
            check_sum += Send_Data.buffer[k];
    }
    
    if(Mode == 0)
    {
        for(k = 0; k < Count_Number; k++)
            check_sum += Receive_Data.buffer[k];
    }
    
    return (check_sum & 0xFF);
}

float float_abs(float insert)
{
    if(insert >= 0) return insert;
    else return -insert;
}