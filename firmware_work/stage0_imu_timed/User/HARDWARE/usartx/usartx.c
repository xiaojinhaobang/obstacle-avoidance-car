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
/* ICM-40607 / YB-MSA02: PB10=SCL, PB11=SDA, AD0=0 => 0x68.
 * Datasheet DS-000240 rev1.7: bank0 WHO_AM_I(0x75)=0x38.
 * Foreground is the only UART TX owner; TIM5 only queues wheel snapshots.
 * Raw frames: 0x03 accel(+/-2g), 0x04 gyro(+/-500dps), signed LE16.
 * Diagnostic 0x09: WHOAMI,status,address,Car_Num,gyro_cfg,accel_cfg.
 * status: 0=offline,1=ready,2=read failure,3=config mismatch.
 */
static volatile u32 telemetry_ticks;
static volatile u8 wheel_ready;
static volatile signed long delta_left, delta_right;
static volatile u16 delta_ticks;
static u8 encoder_sequence, encoder_first;
static u32 imu_last_sample, imu_last_retry, imu_last_diag, imu_last_valid;
static u8 icm_status, icm_who, icm_failures;
static u16 imu_sequence;
static u8 imu_first;
#define ICM_ADDR 0x68u
#define ICM_SCL GPIO_Pin_10
#define ICM_SDA GPIO_Pin_11
#define ICM_GYRO_CFG 0x48u
#define ICM_ACCEL_CFG 0x68u

static void icm_sda(u8 high)
{
    if (high) GPIO_SetBits(GPIOB, ICM_SDA);
    else GPIO_ResetBits(GPIOB, ICM_SDA);
    delay_us(3);
}
static u8 icm_scl(u8 high)
{
    u16 count;
    if (!high) { GPIO_ResetBits(GPIOB, ICM_SCL); delay_us(3); return 1; }
    GPIO_SetBits(GPIOB, ICM_SCL);
    for (count=0; count<100; ++count) {
        if (GPIO_ReadInputDataBit(GPIOB,ICM_SCL)) { delay_us(3); return 1; }
        delay_us(3);
    }
    return 0;
}
static void icm_stop(void)
{
    icm_scl(0); icm_sda(0); icm_scl(1); icm_sda(1);
}
static u8 icm_start(void)
{
    icm_sda(1);
    if (!icm_scl(1) || !GPIO_ReadInputDataBit(GPIOB,ICM_SDA)) return 0;
    icm_sda(0); icm_scl(0); return 1;
}
static u8 icm_write_byte(u8 value)
{
    u8 bit,ack;
    for (bit=0; bit<8; ++bit) {
        icm_sda((value & 0x80u)!=0); value<<=1;
        if (!icm_scl(1)) return 0;
        icm_scl(0);
    }
    icm_sda(1);
    if (!icm_scl(1)) return 0;
    ack=!GPIO_ReadInputDataBit(GPIOB,ICM_SDA); icm_scl(0);
    return ack;
}
static u8 icm_read_byte(u8 *value,u8 ack)
{
    u8 bit,result=0;
    icm_sda(1);
    for (bit=0; bit<8; ++bit) {
        if (!icm_scl(1)) return 0;
        result=(u8)((result<<1)|GPIO_ReadInputDataBit(GPIOB,ICM_SDA));
        icm_scl(0);
    }
    icm_sda(!ack);
    if (!icm_scl(1)) return 0;
    icm_scl(0); icm_sda(1); *value=result; return 1;
}
static u8 icm_read(u8 reg,u8 *data,u8 size)
{
    u8 i;
    if (!icm_start() || !icm_write_byte(ICM_ADDR<<1) ||
        !icm_write_byte(reg) || !icm_start() ||
        !icm_write_byte((ICM_ADDR<<1)|1u)) goto failed;
    for (i=0;i<size;++i)
        if (!icm_read_byte(&data[i],i+1u<size)) goto failed;
    icm_stop(); return 1;
failed:
    icm_stop(); return 0;
}
static u8 icm_write(u8 reg,u8 value)
{
    u8 ok=icm_start() && icm_write_byte(ICM_ADDR<<1) &&
          icm_write_byte(reg) && icm_write_byte(value);
    icm_stop(); return ok;
}
static void icm_bus_init(void)
{
    GPIO_InitTypeDef io;
    u8 i;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
    GPIO_SetBits(GPIOB,ICM_SCL|ICM_SDA);
    io.GPIO_Pin=ICM_SCL|ICM_SDA;
    io.GPIO_Mode=GPIO_Mode_Out_OD;
    io.GPIO_Speed=GPIO_Speed_2MHz;
    GPIO_Init(GPIOB,&io);
    /* Recover an interrupted read, bounded to nine clocks. */
    for (i=0;i<9 && !GPIO_ReadInputDataBit(GPIOB,ICM_SDA);++i) {
        icm_scl(0); if (!icm_scl(1)) break;
    }
    icm_stop();
}
static u8 icm_configure(void)
{
    u8 cfg[3];
    icm_who=0; icm_status=0; icm_bus_init();
    if (!icm_read(0x75,&icm_who,1) || icm_who!=0x38) return 0;
    /* Do not write configuration to unidentified devices. */
    if (!icm_write(0x76,0) || !icm_write(0x4e,0) ||
        !icm_write(0x16,0) || /* FIFO bypass */
        !icm_write(0x4c,0x32) || /* big endian, I2C enabled, SPI disabled */
        !icm_write(0x4f,ICM_GYRO_CFG) || !icm_write(0x50,ICM_ACCEL_CFG) ||
        !icm_write(0x4e,0x0f)) { icm_status=2; return 0; }
    /* No writes for >=200us after power-on; gyro warm-up >=45ms. */
    delay_ms(50);
    if (!icm_read(0x4e,cfg,3)) { icm_status=2; return 0; }
    if (cfg[0]!=0x0f || cfg[1]!=ICM_GYRO_CFG || cfg[2]!=ICM_ACCEL_CFG) {
        icm_status=3; return 0;
    }
    icm_failures=0; icm_status=1; imu_last_valid=telemetry_ticks; return 1;
}
static u8 telemetry_write(const u8 *bytes,u8 size)
{
    u8 i;
    u32 began=telemetry_ticks;
    for (i=0;i<size;++i) {
        while (!(USART2->SR & USART_FLAG_TXE)) {
            if ((u32)(telemetry_ticks-began)>4u) return 0;
        }
        USART2->DR=bytes[i];
    }
    return 1;
}
static void telemetry_frame(u8 id,const u8 *data)
{
    u8 frame[11],i,sum=0;
    frame[0]=0x55; frame[1]=id; frame[2]=6;
    for (i=0;i<6;++i) { frame[3+i]=data[i]; sum+=data[i]; }
    frame[9]=sum; frame[10]=0xbb; telemetry_write(frame,11);
}
/* Relative read-start time from the existing 1MHz TIM5; no timer reconfiguration.
 * Foreground only. Brief IRQ mask covers rollover snapshot, never I2C/UART.
 * TIM5 ISR clears UIF then increments telemetry_ticks before returning.
 */
static u32 telemetry_read_time_us(void)
{
    u32 mask, ticks, counter;
    mask=__get_PRIMASK(); __disable_irq();
    ticks=telemetry_ticks;
    counter=TIMING_TIM->CNT;
    if (TIMING_TIM->SR & TIM_SR_UIF) {
        ++ticks;
        counter=TIMING_TIM->CNT;
    }
    __set_PRIMASK(mask);
    return ticks*5000u+counter;
}
void Telemetry_TickISR(void) { ++telemetry_ticks; }
void Telemetry_EncoderISR(int left, int right)
{
    /* Signed 16-bit hardware delta, summed in the original 5ms control ISR. */
    if (delta_ticks < 128u) {
        delta_left += left; delta_right += right;
    }
    if (delta_ticks < 65535u) ++delta_ticks;
}
void USART2_QueueWheel(void) { wheel_ready=1; }
void Telemetry_Init(void)
{
    telemetry_ticks=0; wheel_ready=0;
    imu_sequence=0; imu_first=1;
    delta_left=0; delta_right=0; delta_ticks=0; encoder_sequence=0; encoder_first=1;
    imu_last_sample=0; imu_last_retry=0; imu_last_diag=0;
    icm_configure();
}
void Telemetry_Poll(void)
{
    u8 frame[11],have=0,i,status,raw[12],accel[6],gyro_raw[6],diag[6],meta[6];
    u32 mask,now,sample_time_us;
    u16 sample_sequence;
    signed long left=0,right=0;
    u16 ticks=0;
    mask=__get_PRIMASK(); __disable_irq();
    if (wheel_ready) {
        left=delta_left; right=delta_right; ticks=delta_ticks;
        delta_left=0; delta_right=0; delta_ticks=0;
        wheel_ready=0; have=1;
    }
    __set_PRIMASK(mask);
    if (have) {
        frame[0]=(u8)left; frame[1]=(u8)((u16)left>>8);
        frame[2]=(u8)right; frame[3]=(u8)((u16)right>>8);
        frame[4]=encoder_sequence++;
        frame[5]=(u8)ticks | (encoder_first ? 0x80u : 0u);
        if (ticks==0u || ticks>127u || left < -32768L || left>32767L ||
            right < -32768L || right>32767L) {
            frame[0]=1; /* overflow: receiver must stop odometry until restarted */
            telemetry_frame(0x0b,frame);
        } else telemetry_frame(0x0a,frame);
        encoder_first=0;
    }
    now=telemetry_ticks;
    if (icm_status!=1 && (u32)(now-imu_last_retry)>=200u) {
        imu_last_retry=now; icm_configure();
    }
    if (icm_status==1 && (u32)(now-imu_last_sample)>=2u) {
        imu_last_sample=now;
        if (!icm_read(0x2d,&status,1)) {
            if (++icm_failures>=3u) icm_status=2;
        } else if (status & 0x08u) {
            sample_time_us=telemetry_read_time_us();
            if (icm_read(0x1f,raw,12)) {
                /* Discard -32768: documented invalid/no-data sentinel. */
                for (i=0;i<12;i+=2) if (raw[i]==0x80 && raw[i+1]==0) break;
                if (i==12) {
                    for (i=0;i<6;i+=2) {
                        accel[i]=raw[i+1]; accel[i+1]=raw[i];
                        gyro_raw[i]=raw[7+i]; gyro_raw[i+1]=raw[6+i];
                    }
                    /* 0C = relative read-start us + 15-bit sequence, bit15 boot.
                     * All three frames share one data group; no ISR UART writer.
                     */
                    sample_sequence=(imu_sequence++ & 0x7fffu) | (imu_first ? 0x8000u : 0u);
                    meta[0]=(u8)sample_time_us; meta[1]=(u8)(sample_time_us>>8);
                    meta[2]=(u8)(sample_time_us>>16); meta[3]=(u8)(sample_time_us>>24);
                    meta[4]=(u8)sample_sequence; meta[5]=(u8)(sample_sequence>>8);
                    telemetry_frame(0x0c,meta);
                    telemetry_frame(3,accel); telemetry_frame(4,gyro_raw);
                    imu_first=0;
                    icm_failures=0; imu_last_valid=now;
                    /* Vendor I2C interrupt-release workaround; WHOAMI is read-only. */
                    if (!icm_write(0x75,0)) icm_status=2;
                } else if (++icm_failures>=3u) icm_status=2;
            } else if (++icm_failures>=3u) icm_status=2;
        }
    }
    if (icm_status==1 && (u32)(now-imu_last_valid)>200u) icm_status=2;
    if ((u32)(now-imu_last_diag)>=200u) {
        imu_last_diag=now;
        diag[0]=icm_who; diag[1]=icm_status; diag[2]=ICM_ADDR;
        diag[3]=Car_Num; diag[4]=ICM_GYRO_CFG; diag[5]=ICM_ACCEL_CFG;
        telemetry_frame(9,diag);
    }
}
