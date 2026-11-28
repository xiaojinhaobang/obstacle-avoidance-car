
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32;
static u8 regs[256], packets[100][11], packet_count, nack, no_ready, mismatch;
static unsigned writes, mask;
static u8 Car_Num;
static struct { u8 buffer[11]; } Send_Data;
static u32 __get_PRIMASK(void){return mask;}
static void __disable_irq(void){mask=1;}
static void __set_PRIMASK(u32 n){mask=n;}
static void delay_ms(unsigned n){(void)n;}
static void icm_bus_init(void){}
static u8 icm_read(u8 reg,u8 *data,u8 size){
 if(nack)return 0;
 memcpy(data,regs+reg,size);
 if(reg==0x2d)data[0]=no_ready?0:8;
 if(reg==0x4e && mismatch)data[0]=0;
 return 1;
}
static u8 icm_write(u8 reg,u8 value){
 if(nack)return 0;
 ++writes;if(reg!=0x75)regs[reg]=value;return 1;
}
static u8 telemetry_write(const u8 *b,u8 n){
 assert(!mask);assert(n==11);assert(packet_count<100);
 memcpy(packets[packet_count++],b,n);return 1;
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
static volatile u8 wheel_snapshot[11];
static u32 imu_last_sample, imu_last_retry, imu_last_diag, imu_last_valid;
static u8 icm_status, icm_who, icm_failures;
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
void Telemetry_TickISR(void) { ++telemetry_ticks; }
void USART2_QueueWheel(void)
{
    u8 i;
    /* Latest snapshot wins if the foreground was delayed; no partial copies. */
    for (i=0;i<11;++i) wheel_snapshot[i]=Send_Data.buffer[i];
    wheel_ready=1;
}
void Telemetry_Init(void)
{
    telemetry_ticks=0; wheel_ready=0;
    imu_last_sample=0; imu_last_retry=0; imu_last_diag=0;
    icm_configure();
}
void Telemetry_Poll(void)
{
    u8 frame[11],have=0,i,status,raw[12],accel[6],gyro_raw[6],diag[6];
    u32 mask,now;
    mask=__get_PRIMASK(); __disable_irq();
    if (wheel_ready) {
        for (i=0;i<11;++i) frame[i]=wheel_snapshot[i];
        wheel_ready=0; have=1;
    }
    __set_PRIMASK(mask);
    if (have) telemetry_write(frame,11);
    now=telemetry_ticks;
    if (icm_status!=1 && (u32)(now-imu_last_retry)>=200u) {
        imu_last_retry=now; icm_configure();
    }
    if (icm_status==1 && (u32)(now-imu_last_sample)>=2u) {
        imu_last_sample=now;
        if (!icm_read(0x2d,&status,1)) {
            if (++icm_failures>=3u) icm_status=2;
        } else if (status & 0x08u) {
            if (icm_read(0x1f,raw,12)) {
                /* Discard -32768: documented invalid/no-data sentinel. */
                for (i=0;i<12;i+=2) if (raw[i]==0x80 && raw[i+1]==0) break;
                if (i==12) {
                    for (i=0;i<6;i+=2) {
                        accel[i]=raw[i+1]; accel[i+1]=raw[i];
                        gyro_raw[i]=raw[7+i]; gyro_raw[i+1]=raw[6+i];
                    }
                    telemetry_frame(3,accel); telemetry_frame(4,gyro_raw);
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

static void fresh(void){
 memset(regs,0,sizeof regs);regs[0x75]=0x38;
 regs[0x23]=0x40; /* +1g on Z at +/-2g */
 regs[0x29]=0xe8;regs[0x2a]=0xf6; /* -5898 ~= -90dps at +/-500dps */
 nack=no_ready=mismatch=0;writes=packet_count=0;mask=0;Car_Num=2;
 Telemetry_Init();
}
static void ticks(unsigned n){while(n--)Telemetry_TickISR();}
static void valid_packets(void){
 unsigned i,j;for(i=0;i<packet_count;++i){
  unsigned sum=0;assert(packets[i][0]==0x55 && packets[i][2]==6 && packets[i][10]==0xbb);
  for(j=3;j<9;++j)sum+=packets[i][j];assert((sum&255)==packets[i][9]);
 }
}
int main(void){
 fresh();assert(icm_status==1 && regs[0x4f]==0x48 && regs[0x50]==0x68);
 ticks(2);Telemetry_Poll();assert(packet_count==2);
 assert(packets[0][1]==3 && packets[0][7]==0 && packets[0][8]==0x40);
 assert(packets[1][1]==4 && packets[1][7]==0xf6 && packets[1][8]==0xe8);
 valid_packets();puts("PASS raw signed LE16, correct scales, checksums");
 fresh();regs[0x75]=0x68;writes=0;icm_configure();assert(icm_status==0 && writes==0);
 ticks(200);Telemetry_Poll();assert(packet_count==1 && packets[0][1]==9 && packets[0][3]==0x68);
 puts("PASS wrong identity: no config writes, no IMU samples");
 fresh();nack=1;for(int i=0;i<3;++i){ticks(2);Telemetry_Poll();}
 assert(icm_status==2 && packet_count==0);nack=0;ticks(200);Telemetry_Poll();assert(icm_status==1);
 ticks(2);Telemetry_Poll();assert(packets[packet_count-1][1]==4);puts("PASS read failure cutoff and timed recovery");
 fresh();no_ready=1;ticks(201);Telemetry_Poll();assert(icm_status==2 && packet_count==1 && packets[0][1]==9);
 puts("PASS no data-ready: timeout without fabricated samples");
 fresh();mismatch=1;assert(!icm_configure() && icm_status==3);puts("PASS config readback mismatch");
 fresh();regs[0x1f]=0x80;regs[0x20]=0;for(int i=0;i<3;++i){ticks(2);Telemetry_Poll();}
 assert(icm_status==2 && packet_count==0);puts("PASS invalid sensor sentinel rejected");
 fresh();for(int i=0;i<11;++i)Send_Data.buffer[i]=(u8)i;
 USART2_QueueWheel();memset(Send_Data.buffer,99,11);Telemetry_Poll();
 assert(packet_count==1 && packets[0][4]==4 && !wheel_ready);puts("PASS wheel snapshot ownership and IRQ mask restoration");
 fresh();imu_last_sample=telemetry_ticks=0xfffffffeu;imu_last_valid=telemetry_ticks;imu_last_diag=telemetry_ticks;
 ticks(2);Telemetry_Poll();assert(packet_count==2);puts("PASS 32-bit tick wraparound");
 return 0;
}
