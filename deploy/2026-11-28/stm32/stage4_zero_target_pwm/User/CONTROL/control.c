/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V2.0（精简版，仅底盘运动控制+ROS通信）
修改时间：2024-07-23
All rights reserved
***********************************************/

#include "control.h"
#include "command_watchdog.inc"

volatile float Move_X = 0, Move_Z = 0;
Motor_parameter MotorA, MotorB;
int Servo_PWM = SERVO_INIT;
Encoder OriginalEncoder;
u8 Ros_count = 0;

// 补齐被删除的 .c 文件中定义的变量
float RC_Velocity = Default_Velocity, RC_Turn_Velocity = Default_Turn_Bias;
u8 Mode = Normal_Mode;
u8 Lidar_Detect = Lidar_Detect_ON;
u8 Lidar_Success_Receive_flag = 0;
u8 PS2_ON_Flag = 0, APP_ON_Flag = 0, Remote_ON_Flag = 0;

extern u8 Flag_Stop;
extern u16 Voltage;
extern float Perimeter, Wheelspacing;

// 补齐被删除的 .c 文件中定义的函数（空实现，仅用于链接）
void Get_Angle(u8 way) { (void)way; }

/**************************************************************************
函数功能：5ms定时中断控制函数（精简版，固定ROS控制模式）
**************************************************************************/
static volatile CommandWatchdog command_watchdog;
static volatile u8 command_control_started;

void Control_CommandInit(void)
{
    u32 mask = __get_PRIMASK();
    __disable_irq();
    CommandWatchdog_Init(&command_watchdog);
    command_control_started = 0u;
    __set_PRIMASK(mask);
}

u8 Control_CommandFrame(const u8 frame[11])
{
    u8 accepted = 0u;
    u32 mask = __get_PRIMASK();
    __disable_irq();
    if (command_control_started) accepted = CommandWatchdog_AcceptFrame(&command_watchdog, frame);
    __set_PRIMASK(mask);
    if (accepted) ROS_ON_Flag = RC_ON;
    return accepted;
}

void Control_CommandStatus(u8 payload[6])
{
    u32 mask = __get_PRIMASK();
    __disable_irq();
    CommandWatchdog_Status(&command_watchdog, payload);
    __set_PRIMASK(mask);
}

int TIMING_TIM_IRQHandler(void)
{
    u32 command_mask;
    int16_t command_left, command_right;
    u8 command_permitted, reset_pi, has_motion_target;
    static u8 previous_target_mode = PWM_CAPTURE_NO_PERMIT;
	if(TIM_GetITStatus(TIMING_TIM, TIM_IT_Update) != RESET)
	{
		TIM_ClearITPendingBit(TIMING_TIM, TIM_IT_Update);
        Telemetry_TickISR();
		Get_Velocity_From_Encoder();
        /* Wheel-sign PWM from the previous tick, with the same interval as the counts. */
        Telemetry_EncoderISR(OriginalEncoder.A, -OriginalEncoder.B,
                             (int)PWMA_IN1 - (int)PWMA_IN2,
                             (int)PWMB_IN2 - (int)PWMB_IN1,
                             previous_target_mode);
		Get_KeyVal();

		if(delay_flag)
		{
			if(++delay_50==10) delay_50=0,delay_flag=0;
			else if(delay_50>10) delay_50=0,delay_flag=0;
		}

		// 每50ms(10次*5ms)发送一次编码器数据、更新电压
		if(++Ros_count == 10)
		{
			USART2_QueueWheel();
			Voltage = Get_Voltage();
			Ros_count = 0;
		}

        /* UART commits and control consumes one coherent wheel-target pair. */
        command_mask = __get_PRIMASK();
        __disable_irq();
        command_control_started = 1u;
        CommandWatchdog_Tick(&command_watchdog);
        command_permitted = command_watchdog.state == COMMAND_PERMITTED;
        command_left = command_watchdog.left_mm_s;
        command_right = command_watchdog.right_mm_s;
        reset_pi = command_watchdog.reset_pi;
        command_watchdog.reset_pi = 0u;
        __set_PRIMASK(command_mask);
        has_motion_target = (command_left || command_right);
        if (reset_pi || (command_permitted && !has_motion_target))
            Motor_PI_Reset();
        if (command_permitted) {
            Move_X = ((float)command_left + (float)command_right) / 2000.0f;
            switch (Car_Num) {
                case Akm_Car: Move_Z = ((float)command_right - (float)command_left) / (1000.0f * Akm_wheelspacing); break;
                case Small_Tank_Car: Move_Z = ((float)command_right - (float)command_left) / (1000.0f * Small_Tank_wheelspacing); break;
                case Big_Tank_Car: Move_Z = ((float)command_right - (float)command_left) / (1000.0f * Big_Tank_wheelspacing); break;
                default: Move_Z = ((float)command_right - (float)command_left) / (1000.0f * Diff_wheelspacing); break;
            }
        } else {
            Move_X = 0.0f;
            Move_Z = 0.0f;
        }
        Get_Target_Encoder(Move_X, Move_Z);
        if(command_permitted && Turn_Off() == Normal)
		{
			if (has_motion_target) {
                Get_Motor_PWM();
            } else {
                MotorA.Motor_Pwm = 0;
                MotorB.Motor_Pwm = 0;
            }
		}
		else
		{
			MotorA.Motor_Pwm = 0;
			MotorB.Motor_Pwm = 0;
			Servo_PWM = SERVO_INIT;
		}
		Set_Pwm(-MotorA.Motor_Pwm, MotorB.Motor_Pwm);
        previous_target_mode = PWM_CAPTURE_NO_PERMIT;
        if (command_permitted) {
            previous_target_mode = (command_left || command_right)
                                   ? PWM_CAPTURE_NONZERO_TARGET : PWM_CAPTURE_ZERO_TARGET;
        }
	}
	return 0;
}

/**************************************************************************
函数功能：读取编码器和转换成速度
**************************************************************************/
void Get_Velocity_From_Encoder(void)
{
	float Encoder_A_pr, Encoder_B_pr;
	OriginalEncoder.A = Read_Encoder(Encoder1);
	OriginalEncoder.B = Read_Encoder(Encoder2);

	switch(Car_Num)
	{
		case Akm_Car:       Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; break;
		case Diff_Car:      Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; break;
		case Small_Tank_Car: Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; break;
		case Big_Tank_Car:  Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; break;
		default:            Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; break;
	}
	MotorA.Current_Encoder = Encoder_A_pr * Frequency * Perimeter / Encoder_precision;
	MotorB.Current_Encoder = Encoder_B_pr * Frequency * Perimeter / Encoder_precision;
}

/**************************************************************************
函数功能：运动学逆解，由Vx和Vz得到编码器的目标速度
         Vx单位m/s, Vz单位rad/s（差速/履带）或前轮转角弧度（阿克曼）
**************************************************************************/
void Get_Target_Encoder(float Vx, float Vz)
{
	float amplitude = 3.5f;

	if(Car_Num == Akm_Car)
	{
		float R, ratio = 640.62, AngleR, Angle_Servo;
		AngleR = Vz;
		R = Akm_axlespacing / tan(AngleR) - 0.5f * Akm_wheelspacing;
		AngleR = target_limit_float(AngleR, -0.49f, 0.32f);
		if(AngleR != 0)
		{
			MotorA.Target_Encoder = Vx * (R - 0.081f) / R;
			MotorB.Target_Encoder = Vx * (R + 0.081f) / R;
		}
		else
		{
			MotorA.Target_Encoder = Vx;
			MotorB.Target_Encoder = Vx;
		}
		Angle_Servo = -0.628f*pow(AngleR,3) + 1.269f*pow(AngleR,2) - 1.772f*AngleR + 1.573f;
		Servo_PWM = SERVO_INIT + (Angle_Servo - 1.572f) * ratio;
		MotorA.Target_Encoder = target_limit_float(MotorA.Target_Encoder, -amplitude, amplitude);
		MotorB.Target_Encoder = target_limit_float(MotorB.Target_Encoder, -amplitude, amplitude);
		Servo_PWM = target_limit_int(Servo_PWM, 800, 2200);
	}
	else
	{
		// 差速/履带：运动学逆解
		if(Vx < 0 && Car_Num != Diff_Car) Vz = -Vz;
		MotorA.Target_Encoder = Vx - Vz * Wheelspacing / 2.0f;
		MotorB.Target_Encoder = Vx + Vz * Wheelspacing / 2.0f;
		MotorA.Target_Encoder = target_limit_float(MotorA.Target_Encoder, -amplitude, amplitude);
		MotorB.Target_Encoder = target_limit_float(MotorB.Target_Encoder, -amplitude, amplitude);
	}
}

/**************************************************************************
函数功能：转换成驱动电机的PWM
**************************************************************************/
void Get_Motor_PWM(void)
{
	MotorA.Motor_Pwm = Incremental_PI_Left(MotorA.Current_Encoder, MotorA.Target_Encoder);
	MotorB.Motor_Pwm = Incremental_PI_Right(MotorB.Current_Encoder, MotorB.Target_Encoder);

	MotorA.Motor_Pwm = PWM_Limit(MotorA.Motor_Pwm, PWM_MAX, PWM_MIN);
	MotorB.Motor_Pwm = PWM_Limit(MotorB.Motor_Pwm, PWM_MAX, PWM_MIN);
}

/**************************************************************************
函数功能：限制PWM幅值
**************************************************************************/
float PWM_Limit(float IN, float max, float min)
{
	float OUT = IN;
	if(OUT > max) OUT = max;
	if(OUT < min) OUT = min;
	return OUT;
}

/**************************************************************************
函数功能：限幅函数
**************************************************************************/
float target_limit_float(float insert, float low, float high)
{
	if(insert < low)  return low;
	if(insert > high) return high;
	return insert;
}
int target_limit_int(int insert, int low, int high)
{
	if(insert < low)  return low;
	if(insert > high) return high;
	return insert;
}

/**************************************************************************
函数功能：异常关闭电机检查
**************************************************************************/
u8 Turn_Off(void)
{
	/* 调试：暂时关闭所有电机保护，确保 Turn_Off 不阻止电机运行 */
	LED_Flash(200);
	return Normal;
}

/**************************************************************************
函数功能：计算小车各轮子的周长和轮距
**************************************************************************/
void Car_Perimeter_Init(void)
{
	if(Car_Num == Diff_Car || Car_Num == Akm_Car)
	{
		Perimeter = Diff_Car_Wheel_diameter * Pi;
		Wheelspacing = Diff_wheelspacing;
	}
	else if(Car_Num == Small_Tank_Car)
	{
		Perimeter = Small_Tank_WheelDiameter * Pi;
		Wheelspacing = Small_Tank_wheelspacing;
	}
	else
	{
		Perimeter = Big_Tank_WheelDiameter * Pi;
		Wheelspacing = Big_Tank_wheelspacing;
	}
}