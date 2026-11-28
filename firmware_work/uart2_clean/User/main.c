#include "Header.h"

/*
 * 小车的全局变量，供各个模块使用
 */

/* 定时器相关变量 */
volatile u8 delay_50 = 0;
volatile u8 delay_flag = 0;

/* 小车状态相关变量 */
u16 Voltage = 0;
u8 Flag_Stop = 0;
u8 ROS_ON_Flag = 0;
u8 Car_Num = 0;
u8 Flag_Show = 1;

/* 小车参数 */
float Perimeter = 0.0f;
float Wheelspacing = 0.0f;

/* 以下变量在 control.c 中定义，此处声明为 extern */
extern u8 PS2_ON_Flag, APP_ON_Flag, Remote_ON_Flag;
extern volatile float Move_X, Move_Z;
extern Motor_parameter MotorA, MotorB;
extern int Servo_PWM;
extern Encoder OriginalEncoder;
extern u8 Mode;
extern u8 Lidar_Detect;
extern u8 Lidar_Success_Receive_flag;
extern float RC_Velocity, RC_Turn_Velocity;

int main(void)
{
    /*
     * 配置 NVIC 优先级分组
     */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /*
     * 配置调试接口
     */
    JTAG_Set(JTAG_SWD_DISABLE);
    JTAG_Set(SWD_ENABLE);

    /*
     * 初始化串口
     * USART2 - 键盘控制串口 (PA2=TX, PA3=RX)
     * USART3 - 蓝牙串口 (PB10=TX, PB11=RX)
     */
    DEBUG_USART_Init();       // USART2 初始化
    BLUETOOTH_USART_Init();   // USART3 蓝牙初始化

    /*
     * 初始化外设
     */
    LED_GPIO_Config();        // LED初始化
    BEEP_GPIO_Config();       // 蜂鸣器初始化
    Key_GPIO_Config();        // 按键初始化
    OLED_Init();              // OLED屏幕初始化
    Motor_Init(7199, 0);      // 电机PWM初始化: 7200分频, 10KHz
    Servo_Init(19999, 71);    // 舵机PWM初始化: 50Hz
    Encoder_Init();           // 编码器初始化
    TIMING_TIM_Init(4999, 71); // 5ms定时中断: (4999+1)*(71+1)/72MHz=5ms
    Voltage_ADC_Init();       // 电池电压ADC初始化
    Car_Select_ADC_Init();    // 车型选择ADC初始化
    MPU6050_Init();           // MPU6050初始化

    /*
     * 等待系统稳定
     */
    delay_ms(500);

    /*
     * 小车初始化选择
     * 通过旋转电阻选择车型
     */
    Robot_Select();
    Car_Perimeter_Init();

    /*
     * OLED显示启动画面
     */
    OLED_Clear();
    OLED_ShowString(0, 0, "WHEELTEC Car");
    OLED_ShowString(0, 20, "Keyboard Control");
    OLED_ShowString(0, 40, "Ready...");
    OLED_Refresh_Gram();

    delay_ms(1000);

    /*
     * 默认参数初始化
     */
    RC_Velocity = Default_Velocity;
    RC_Turn_Velocity = Default_Turn_Bias;
    Mode = Normal_Mode;
    Lidar_Detect = Lidar_Detect_OFF;

    while (1)
    {
        /*
         * 循环显示函数
         * Flag_Show=0: 上位机示波器模式
         * Flag_Show=1: OLED显示屏模式
         */
        if (Flag_Show == 0)
        {
            DataScope();
        }
        else
        {
            Show();
        }

        delay_ms(50); // 20Hz刷新率
    }
}