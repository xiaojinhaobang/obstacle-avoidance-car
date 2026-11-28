/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V1.0
修改时间：2023-03-02
All rights reserved
***********************************************/
#ifndef __USRATX_H
#define __USRATX_H 

#include "Header.h"


#define FRAME_HEADER      0X55 //OriginBot帧头
#define FRAME_TAIL        0XBB //OriginBot帧尾
#define SEND_DATA_SIZE    11
#define RECEIVE_DATA_SIZE 11


//阿克曼车型的最小转弯半径
#define MINI_AKM_MIN_TURN_RADIUS 0.350f 

/*******OriginBot协议发送结构体 (MCU→PC)************/
typedef struct _SEND_DATA_  
{
	unsigned char buffer[SEND_DATA_SIZE];
	struct _Sensor_Str_
	{
		unsigned char Frame_Header; //0x55
		unsigned char ID;           //0x02=速度帧
		unsigned char Length;       //0x06
		unsigned char Data[6];      //左右轮速数据
		unsigned char Check;        //校验和
		unsigned char Frame_Tail;   //0xBB
	}Sensor_Str;
}SEND_DATA;

/*******OriginBot协议接收结构体 (PC→MCU)************/
typedef struct _RECEIVE_DATA_  
{
	unsigned char buffer[RECEIVE_DATA_SIZE];
	struct _Control_Str_
	{
		unsigned char Frame_Header; //0x55
		unsigned char ID;           //0x01=速度指令
		unsigned char Length;       //0x06
		unsigned char Data[6];      //左右轮速数据
		unsigned char Check;        //校验和
		unsigned char Frame_Tail;   //0xBB
	}Control_Str;
}RECEIVE_DATA;


void data_transition(void);
void USART2_SEND(void);
float float_abs(float insert);
int USART2_IRQHandler(void);
u8 Check_Sum(unsigned char Count_Number,unsigned char Mode);

void Telemetry_Init(void);
void Telemetry_Poll(void);
void Telemetry_TickISR(void);
#define PWM_CAPTURE_NONZERO_TARGET 0x01u
#define PWM_CAPTURE_ZERO_TARGET    0x02u
#define PWM_CAPTURE_NO_PERMIT      0x04u

/* Encoder deltas and signed timer compare differences for the preceding control tick. */
void Telemetry_EncoderISR(int left, int right, int left_pwm, int right_pwm, u8 target_mode);
void USART2_QueueWheel(void);

#endif