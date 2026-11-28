
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32;
static struct {volatile u32 CNT,SR;} timer;
#define TIMING_TIM (&timer)
#define TIM_SR_UIF 1u
static u32 irq_mask;
static u8 regs[256], packets[500][11],packet_count,Car_Num;
static unsigned writes;
static u32 __get_PRIMASK(void){return irq_mask;}
static void __disable_irq(void){irq_mask=1;}
static void __set_PRIMASK(u32 n){irq_mask=n;}
static void delay_ms(unsigned n){(void)n;}
static void icm_bus_init(void){}
static u8 icm_read(u8 reg,u8 *data,u8 size){memcpy(data,regs+reg,size);if(reg==0x2d)data[0]=8;return 1;}
static u8 icm_write(u8 reg,u8 value){++writes;if(reg!=0x75)regs[reg]=value;return 1;}
static u8 telemetry_write(const u8 *b,u8 n){assert(!irq_mask);assert(n==11);memcpy(packets[packet_count++],b,n);return 1;}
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
#include "command_watchdog.inc"
static volatile CommandWatchdog test_watchdog;
static u32 command_last_diag;
void Control_CommandInit(void){CommandWatchdog_Init(&test_watchdog);}
void Control_CommandStatus(u8 payload[6]){CommandWatchdog_Status(&test_watchdog,payload);}
void Telemetry_Init(void)
{
    Control_CommandInit();
    telemetry_ticks=0; wheel_ready=0;
    imu_sequence=0; imu_first=1;
    delta_left=0; delta_right=0; delta_ticks=0; encoder_sequence=0; encoder_first=1;
    command_last_diag=0;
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
    if ((u32)(now-command_last_diag) >= 20u) {
        command_last_diag = now;
        Control_CommandStatus(frame);
        telemetry_frame(0x0d, frame);
    }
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

static u32 packet_tick(unsigned i){return (u32)packets[i][3]|((u32)packets[i][4]<<8)|((u32)packets[i][5]<<16)|((u32)packets[i][6]<<24);}
static u16 packet_seq(unsigned i){return packets[i][7]|((u16)packets[i][8]<<8);}
int main(void){
 telemetry_ticks=12;timer.CNT=345;timer.SR=0;assert(telemetry_read_time_us()==60345);assert(!irq_mask);puts("PASS normal 1us snapshot");
 timer.CNT=45;timer.SR=1;irq_mask=1;assert(telemetry_read_time_us()==65045);assert(irq_mask==1);irq_mask=0;timer.SR=0;puts("PASS pending overflow and saved IRQ state");
 telemetry_ticks=858993;timer.CNT=4500;assert(telemetry_read_time_us()==(u32)(858993u*5000u+4500u));puts("PASS unsigned microsecond wrap");
 regs[0x75]=0x38;Telemetry_Init();timer.CNT=100;telemetry_ticks=2;Telemetry_Poll();assert(packet_count==3);assert(packets[0][1]==12&&packets[1][1]==3&&packets[2][1]==4);assert(packet_tick(0)==10100);assert(packet_seq(0)==0x8000);puts("PASS timed group order and first boot flag");
 timer.CNT=120;telemetry_ticks=4;Telemetry_Poll();assert(packet_tick(3)==20120);assert(packet_seq(3)==1);puts("PASS measured time and increasing sequence");
 imu_sequence=32767;telemetry_ticks=6;Telemetry_Poll();assert(packet_seq(6)==32767);telemetry_ticks=8;Telemetry_Poll();assert(packet_seq(9)==0);puts("PASS sequence wrap without boot flag");
 packet_count=0;Telemetry_EncoderISR(20,30);Telemetry_EncoderISR(40,50);USART2_QueueWheel();telemetry_ticks=9;Telemetry_Poll();assert(packets[0][1]==10&&packets[0][3]==60&&packets[0][5]==80);puts("PASS existing encoder accumulation");
 writes=0;regs[0x75]=0;assert(!icm_configure());assert(!writes);puts("PASS unidentified IMU receives no configuration writes");
 regs[0x75]=0x38;assert(icm_configure());packet_count=0;telemetry_ticks=20;Telemetry_Poll();
 assert(packets[0][1]==0x0d);assert(packets[0][7]==0 && packets[0][8]==0);
 assert(packets[1][1]==0x0c && packets[2][1]==3 && packets[3][1]==4);
 puts("PASS new 0D boot state at 100ms; original 0C/03/04 group stays adjacent");
 packet_count=0;telemetry_ticks=21;Telemetry_Poll();assert(packet_count==0);
 telemetry_ticks=40;Telemetry_Poll();assert(packets[0][1]==0x0d);
 puts("PASS 0D rate is 20 ticks while existing stream identifiers remain compatible");
 return 0;
}
