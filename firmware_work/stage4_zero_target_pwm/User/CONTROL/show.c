/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V2.0（精简版）
修改时间：2024-07-23
All rights reserved
***********************************************/

#include "show.h"

/**************************************************************************
函数功能：显示屏显示函数（精简版）
**************************************************************************/	 	
void Show(void)
{
	memset(OLED_GRAM,0, 128*8*sizeof(u8));

	//第一行：模式
	OLED_ShowString(0,0, "Mode:");
	if(Mode==Normal_Mode)           OLED_ShowString(50,0,"Normal ");
	else if(Mode==Lidar_Avoid_Mode) OLED_ShowString(50,0,"Avoid  ");
	else if(Mode==Lidar_Follow_Mode)OLED_ShowString(50,0,"Follow ");
	else if(Mode==Lidar_Along_Mode) OLED_ShowString(50,0,"Along  ");

	//第二行：控制方式
	if(Mode==Lidar_Avoid_Mode||Mode==Lidar_Follow_Mode||Mode==Lidar_Along_Mode)
	{
		if(Lidar_Success_Receive_flag==1) OLED_ShowString(0,10,"Success   ");
		else                              OLED_ShowString(0,10,"Failure   ");
	}
	else if(Mode==Normal_Mode)
	{
		if(APP_ON_Flag==RC_ON)      OLED_ShowString(0,10,"Bluetooth ");
		else if(PS2_ON_Flag==RC_ON) OLED_ShowString(0,10,"PS2       ");
		else if(ROS_ON_Flag==RC_ON) OLED_ShowString(0,10,"ROS       ");
		else if(Remote_ON_Flag==RC_ON) OLED_ShowString(0,10,"R-C      ");
		else                        OLED_ShowString(0,10,"LINKING...");
	}

	//第三行：速度
	if(Car_Num == Akm_Car)
	{
		OLED_ShowString(00,20,"SPEED:");
		if(RC_Velocity<0) OLED_ShowString(50,20,"-");
		else              OLED_ShowString(50,20,"+");
		OLED_ShowNumber(60,20,myabs(RC_Velocity),4,12);
		if(APP_ON_Flag == RC_ON)     OLED_ShowString(98,20,"Pi/5");
		else if(PS2_ON_Flag == RC_ON)OLED_ShowString(98,20,"Pi/4");
		else if(Remote_ON_Flag == RC_ON) OLED_ShowString(98,20,"Pi/4");
	}
	else
	{
		OLED_ShowString(00,20,"SPEED:");
		if(RC_Velocity<0) OLED_ShowString(50,20,"-");
		else              OLED_ShowString(50,20,"+");
		OLED_ShowNumber(60,20,myabs(RC_Velocity),4,12);
		if(RC_Turn_Velocity<0) OLED_ShowString(94,20,"-");
		else                   OLED_ShowString(94,20,"+");
		OLED_ShowNumber(106,20,myabs(RC_Turn_Velocity),3,12);
	}

	//第四行：左电机PWM
	OLED_ShowString(00,30,"L-P:");
	if(MotorA.Motor_Pwm<0){
		OLED_ShowString(30,30,"-"),
		OLED_ShowNumber(36,30,-MotorA.Motor_Pwm,4,12);
	}
	else{
		OLED_ShowString(30,30,"+"),
		OLED_ShowNumber(36,30,MotorA.Motor_Pwm,4,12);
	}
	OLED_ShowString(66,30,"L-E:");
	if(MotorA.Target_Encoder<0){
		OLED_ShowString(94,30,"-");
		OLED_ShowNumber(104,30,-MotorA.Target_Encoder*1000,4,12);
	}
	else{
		OLED_ShowString(94,30,"+");
		OLED_ShowNumber(104,30,MotorA.Target_Encoder*1000,4,12);
	}

	//第五行：右电机PWM
	OLED_ShowString(00,40,"R-P:");
	if(MotorB.Motor_Pwm<0){
		OLED_ShowString(30,40,"-"),
		OLED_ShowNumber(36,40,-MotorB.Motor_Pwm,4,12);
	}
	else{
		OLED_ShowString(30,40,"+"),
		OLED_ShowNumber(36,40,MotorB.Motor_Pwm,4,12);
	}
	OLED_ShowString(66,40,"R-E:");
	if(MotorB.Target_Encoder<0){
		OLED_ShowString(94,40,"-");
		OLED_ShowNumber(104,40,-MotorB.Target_Encoder*1000,4,12);
	}
	else{
		OLED_ShowString(94,40,"+");
		OLED_ShowNumber(104,40,MotorB.Target_Encoder*1000,4,12);
	}

	//第六行：车型、电压、电机开关
	if(Car_Num == Akm_Car)           OLED_ShowString(0,50,"AKM  ");
	else if(Car_Num == Diff_Car)     OLED_ShowString(0,50,"DIFF ");
	else if(Car_Num == Small_Tank_Car) OLED_ShowString(0,50,"STANK");
	else                             OLED_ShowString(0,50,"BTANK");
	OLED_ShowString(62,50,".");
	OLED_ShowString(86,50,"V");
	OLED_ShowNumber(48,50,Voltage/100,2,12);
	OLED_ShowNumber(70,50,Voltage/10%10,1,12);
	OLED_ShowNumber(78,50,Voltage%10,1,12);
	if(Flag_Stop) OLED_ShowString(105,50, "OFF");
	else          OLED_ShowString(105,50, "ON ");

	OLED_Refresh_Gram();	
}

/**************************************************************************
函数功能：上位机示波器
**************************************************************************/
void DataScope(void)
{
    /* USART2 is reserved for ROS wheel feedback; no scope debug stream. */
}

u16 myabs(int Input)
{
	if(Input > 0) return Input;
	else return -Input;
}

void Car_Select_Show(void)
{
	OLED_ShowString(0,00,"Rotate Resistor");
	OLED_ShowString(0,10,"To Select Car");
	OLED_ShowString(0,20,"Current Car Is");
	if(Car_Num==Diff_Car)           OLED_ShowString(24,30," Diff Car ");
	if(Car_Num==Akm_Car)            OLED_ShowString(24,30,"  Akm Car ");
	if(Car_Num==Small_Tank_Car)     OLED_ShowString(24,30,"S_Tank Car");
	if(Car_Num==Big_Tank_Car)       OLED_ShowString(24,30,"B_Tank Car");
	OLED_ShowString(0,40,"Press User Key");
	OLED_ShowString(0,50,"To End Selection");
	OLED_Refresh_Gram();	
}

void Robot_Select(void)
{
	u8 Car_Select_Count = 0;
	u32 Car_Select_Sum = 0;
	for(Car_Select_Count=0;Car_Select_Count<2;Car_Select_Count++)
	{
		Car_Select_Sum += Get_Adc(CAR_ADC_CHANNEL);
	}
	Car_Num = Car_Select_Sum/2/(Max_Car_ADC/Num_Of_Car);
	Car_Select_Sum = 0;
}