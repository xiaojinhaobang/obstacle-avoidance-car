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
unsigned char Car_Num;
float Wheelspacing=.177f;
int Servo_PWM;
struct Motor { float Target_Encoder; };
struct Motor MotorA,MotorB;
float Velocity_KP=200,Velocity_KI=140;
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


int main(void) {
 float vectors[][2]={{.04f,.1f},{-.04f,.1f},{-.04f,-.1f},{0.f,.2f},{.04f,0.f}};
 unsigned i;
 Car_Num=Diff_Car;
 for(i=0;i<5;++i) {
  float v=vectors[i][0],w=vectors[i][1];
  Get_Target_Encoder(v,w);
  assert(fabsf(MotorA.Target_Encoder-(v-w*Wheelspacing/2))<1e-6f);
  assert(fabsf(MotorB.Target_Encoder-(v+w*Wheelspacing/2))<1e-6f);
 }
 puts("PASS actual Diff inverse function: forward/reverse/reverse-turn/spin vectors");
 Car_Num=Small_Tank_Car;Get_Target_Encoder(-.04f,.1f);
 assert(MotorA.Target_Encoder>MotorB.Target_Encoder);
 puts("PASS non-Diff legacy reverse sign behavior retained");
 Motor_PI_Reset();assert(Incremental_PI_Left(0,.04f)>0);assert(Incremental_PI_Right(0,.04f)>0);
 Motor_PI_Reset();assert(Incremental_PI_Left(0,0)==0);assert(Incremental_PI_Right(0,0)==0);
 assert(Velocity_KP==200 && Velocity_KI==140);
 puts("PASS actual PI reset clears accumulators/history; gains unchanged");return 0;
}
