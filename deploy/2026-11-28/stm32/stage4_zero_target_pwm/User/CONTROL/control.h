/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V2.0（精简版，仅保留底盘运动控制）
修改时间：2024-07-23
All rights reserved
***********************************************/

#ifndef __CONTROL_H
#define __CONTROL_H

#include "Header.h"
#include <math.h>  // 修复 tan/pow 隐式声明

//PWM限制最大最小值
#define PWM_MAX  6900
#define PWM_MIN  -6900

#define FILTERING_TIMES  10

//车轮直径
#define Diff_Car_Wheel_diameter  0.0670f
#define Small_Tank_WheelDiameter 0.0430f
#define Big_Tank_WheelDiameter   0.0440f

//车轮轮距
#define Diff_wheelspacing    0.177
#define Akm_wheelspacing     0.162
#define Small_Tank_wheelspacing 0.1350
#define Big_Tank_wheelspacing   0.2330

#define Akm_axlespacing  0.144f
#define Diff_axlespacing 0.155f

#define Gear_Ratio  28.0f
#define Pi  3.14159265358979f
#define Frequency  200.0f
#define SERVO_INIT 1500

#define Encoder_resolution_Hall 13.0f

#define Normal   0
#define Abnormal 1

// 模式定义（保留，show/key 要用）
#define Normal_Mode         0
#define Lidar_Avoid_Mode    1
#define Lidar_Follow_Mode   2
#define Lidar_Along_Mode    3
#define ELE_Line_Patrol_Mode 4
#define CCD_Line_Patrol_Mode 5

// 通用常量
#define RC_ON  1
#define RC_OFF 0

// 雷达型号宏（编译通过用，实际不使用）
#define LD14   0
#define LD14P  0

// 雷达波特率定义 (雷达直连RDK X5，STM32不处理雷达，但保留定义供编译通过)
#define LIDAR_USART_BAUDRATE 115200
#define Lidar_Detect_ON  1
#define Lidar_Detect_OFF 0

// 默认遥控速度常量 (保留给默认初始化)
#define Default_Velocity  350
#define Default_Turn_Bias 1.57f  // Pi/4

//编码器数据读取频率
#define CONTROL_FREQUENCY 100
// MG513XP28 Hall encoder: 13 PPR * 28 reduction * quadrature x4.
#define Encoder_precision (4.0f * Encoder_resolution_Hall * Gear_Ratio)

//电机速度控制相关参数结构体
typedef struct {
	float Current_Encoder;
	float Motor_Pwm;
	float Target_Encoder;
	float Velocity;
} Motor_parameter;

//编码器结构体
typedef struct {
	int A;
	int B;
} Encoder;

extern volatile float Move_X, Move_Z;
extern Motor_parameter MotorA, MotorB;
extern int Servo_PWM;
extern Encoder OriginalEncoder;

// 底盘变量
extern float RC_Velocity, RC_Turn_Velocity;
extern u8 Mode;
extern u8 Lidar_Detect;
extern u8 PS2_ON_Flag, APP_ON_Flag, Remote_ON_Flag;
extern u8 ROS_ON_Flag;
extern u8 Lidar_Success_Receive_flag;

// 巡线变量
//只保留底盘核心函数
void Get_Target_Encoder(float Vx, float Vz);
void Get_Motor_PWM(void);
void Get_Velocity_From_Encoder(void);
float target_limit_float(float insert, float low, float high);
int target_limit_int(int insert, int low, int high);
float PWM_Limit(float IN, float max, float min);
u8 Turn_Off(void);
void Car_Perimeter_Init(void);

/** Command gate initialization, valid-frame submission, and atomic 0D snapshot. */
void Control_CommandInit(void);
u8 Control_CommandFrame(const u8 frame[11]);
void Control_CommandStatus(u8 payload[6]);

#endif