#include <assert.h>
#include <math.h>
#include <stdio.h>
#define Diff_Car 0
#define Akm_Car 1
#define Small_Tank_Car 2
#define Big_Tank_Car 3
#define SERVO_INIT 1500
#define Akm_axlespacing .144f
#define Akm_wheelspacing .162f
#define Diff_wheelspacing .177f
#define Small_Tank_wheelspacing .135f
#define Big_Tank_wheelspacing .233f
unsigned char Car_Num;
float Wheelspacing=.177f;
int Servo_PWM;
struct Motor { float Target_Encoder,Current_Encoder,Motor_Pwm; };
struct Motor MotorA,MotorB;
float Velocity_KP=200,Velocity_KI=140;
#include <stdint.h>
#include "command_watchdog.inc"
typedef uint8_t u8;typedef uint16_t u16;typedef uint32_t u32;
#define TIMING_TIM 0
#define TIM_IT_Update 1
#define RESET 0
#define RC_ON 1
#define Normal 0
#define PWM_MAX 6900
#define PWM_MIN -6900
u8 ROS_ON_Flag,delay_flag,delay_50,Ros_count;
u16 Voltage;
volatile float Move_X,Move_Z;
struct {int A,B;} OriginalEncoder;
static u32 irq_mask;
static int observed_pwm_a,observed_pwm_b;
static u32 __get_PRIMASK(void){return irq_mask;}
static void __disable_irq(void){irq_mask=1;}
static void __set_PRIMASK(u32 mask){irq_mask=mask;}
static int TIM_GetITStatus(int t,int bit){(void)t;(void)bit;return 1;}
static void TIM_ClearITPendingBit(int t,int bit){(void)t;(void)bit;}
static void Telemetry_TickISR(void){}
static void Get_Velocity_From_Encoder(void){}
static void Telemetry_EncoderISR(int a,int b){(void)a;(void)b;}
static void Get_KeyVal(void){}
static void USART2_QueueWheel(void){}
static u16 Get_Voltage(void){return 1200;}
static u8 Turn_Off(void){return Normal;}
static void Set_Pwm(int a,int b){assert(!irq_mask);observed_pwm_a=a;observed_pwm_b=b;}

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
float PWM_Limit(float IN, float max, float min)

{

	float OUT = IN;

	if(OUT > max) OUT = max;

	if(OUT < min) OUT = min;

	return OUT;

}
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
/* PI accumulators are owned by the control ISR; reset only at gate transitions. */

static float left_pwm, left_last_bias, right_pwm, right_last_bias;



void Motor_PI_Reset(void)

{

    left_pwm = 0.0f;

    left_last_bias = 0.0f;

    right_pwm = 0.0f;

    right_last_bias = 0.0f;

}



int Incremental_PI_Left(float Encoder, float Target)

{

    float Bias = Target - Encoder;

    left_pwm += Velocity_KP * (Bias - left_last_bias) + Velocity_KI * Bias;

    left_last_bias = Bias;

    return (int)left_pwm;

}



int Incremental_PI_Right(float Encoder, float Target)

{

    float Bias = Target - Encoder;

    right_pwm += Velocity_KP * (Bias - right_last_bias) + Velocity_KI * Bias;

    right_last_bias = Bias;

    return (int)right_pwm;

}




void Get_Motor_PWM(void)

{

	MotorA.Motor_Pwm = Incremental_PI_Left(MotorA.Current_Encoder, MotorA.Target_Encoder);

	MotorB.Motor_Pwm = Incremental_PI_Right(MotorB.Current_Encoder, MotorB.Target_Encoder);



	MotorA.Motor_Pwm = PWM_Limit(MotorA.Motor_Pwm, PWM_MAX, PWM_MIN);

	MotorB.Motor_Pwm = PWM_Limit(MotorB.Motor_Pwm, PWM_MAX, PWM_MIN);

}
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

    u8 command_permitted, reset_pi;

	if(TIM_GetITStatus(TIMING_TIM, TIM_IT_Update) != RESET)

	{

		TIM_ClearITPendingBit(TIMING_TIM, TIM_IT_Update);

        Telemetry_TickISR();

		Get_Velocity_From_Encoder();

        Telemetry_EncoderISR(OriginalEncoder.A, -OriginalEncoder.B);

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

        if (reset_pi) Motor_PI_Reset();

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

			Get_Motor_PWM();

		}

		else

		{

			MotorA.Motor_Pwm = 0;

			MotorB.Motor_Pwm = 0;

			Servo_PWM = SERVO_INIT;

		}

		Set_Pwm(-MotorA.Motor_Pwm, MotorB.Motor_Pwm);

	}

	return 0;

}
int main(void){
 uint8_t zero[11]={85,1,6,255,0,0,255,0,0,254,187};
 uint8_t move[11]={85,1,6,255,40,0,255,40,0,78,187};
 uint8_t payload[6];unsigned i;
 Control_CommandInit();
 assert(!Control_CommandFrame(zero));
 TIMING_TIM_IRQHandler();assert(observed_pwm_a==0 && observed_pwm_b==0);
 assert(Control_CommandFrame(zero));assert(Control_CommandFrame(move));
 for(i=0;i<59;++i)TIMING_TIM_IRQHandler();
 assert(observed_pwm_a<0 && observed_pwm_b>0);
 TIMING_TIM_IRQHandler();assert(observed_pwm_a==0 && observed_pwm_b==0);
 assert(MotorA.Target_Encoder==0 && MotorB.Target_Encoder==0);
 assert(left_pwm==0 && right_pwm==0 && left_last_bias==0 && right_last_bias==0);
 Control_CommandStatus(payload);assert(payload[4]==2 && payload[5]==2);
 assert(payload[2]==44 && payload[3]==1);
 assert(!Control_CommandFrame(move));
 for(i=0;i<5;++i)TIMING_TIM_IRQHandler();
 assert(observed_pwm_a==0 && observed_pwm_b==0);
 assert(Control_CommandFrame(zero));assert(Control_CommandFrame(move));
 TIMING_TIM_IRQHandler();assert(observed_pwm_a<0 && observed_pwm_b>0);
 puts("PASS actual control ISR blocks prestart/boot, drives only when permitted, and forces Set_Pwm(0,0) at tick60");
 puts("PASS actual control ISR resets PI history on timeout and requires fresh zero before restart");
 return 0;
}
