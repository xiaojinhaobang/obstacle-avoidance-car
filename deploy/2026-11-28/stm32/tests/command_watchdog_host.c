#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "command_watchdog.inc"

static void frame(uint8_t f[11], int left, int right)
{
    uint8_t i, sum = 0u;
    unsigned a = left < 0 ? (unsigned)-left : (unsigned)left;
    unsigned b = right < 0 ? (unsigned)-right : (unsigned)right;
    f[0]=0x55; f[1]=1; f[2]=6; f[3]=left<0 ? 0 : 255;
    f[4]=(uint8_t)a; f[5]=(uint8_t)(a>>8); f[6]=right<0 ? 0 : 255;
    f[7]=(uint8_t)b; f[8]=(uint8_t)(b>>8);
    for(i=3;i<9;++i)sum=(uint8_t)(sum+f[i]);
    f[9]=sum; f[10]=0xbb;
}
static void checksum(uint8_t f[11])
{
    uint8_t i,sum=0;
    for(i=3;i<9;++i)sum=(uint8_t)(sum+f[i]);
    f[9]=sum;
}
static void arm(volatile CommandWatchdog *w)
{
    uint8_t f[11];frame(f,0,0);assert(CommandWatchdog_AcceptFrame(w,f));
}
int main(void)
{
    volatile CommandWatchdog w;
    uint8_t f[11],payload[6];
    unsigned i,offset;
    CommandWatchdog_Init(&w);
    assert(w.state==COMMAND_BOOT_DISARMED && w.reason==COMMAND_REASON_BOOT && w.reset_pi);
    frame(f,20,20);
    assert(!CommandWatchdog_AcceptFrame(&w,f));
    assert(w.received_count==0 && w.age_ticks==0 && w.left_mm_s==0);
    puts("PASS boot disarmed and nonzero cannot arm");

    arm(&w);assert(w.state==COMMAND_PERMITTED && w.received_count==1);
    assert(CommandWatchdog_AcceptFrame(&w,f));
    assert(w.left_mm_s==20 && w.right_mm_s==20 && w.received_count==2);
    w.reset_pi=0;
    for(i=0;i<59;++i)CommandWatchdog_Tick(&w);
    assert(w.state==COMMAND_PERMITTED && w.age_ticks==59);
    CommandWatchdog_Tick(&w);
    assert(w.state==COMMAND_TIMEOUT_STOP && w.reason==COMMAND_REASON_TIMEOUT && w.reset_pi);
    assert(w.left_mm_s==0 && w.right_mm_s==0 && w.age_ticks==60);
    puts("PASS exact 59/60 tick boundary and zero targets");

    assert(!CommandWatchdog_AcceptFrame(&w,f));
    assert(w.age_ticks==60 && w.received_count==2);
    arm(&w);assert(w.state==COMMAND_PERMITTED && w.age_ticks==0 && w.received_count==3);
    assert(CommandWatchdog_AcceptFrame(&w,f));
    puts("PASS timeout cannot replay nonzero; fresh zero required");

    for(offset=0;offset<6;++offset) {
        CommandWatchdog_Init(&w);arm(&w);CommandWatchdog_Tick(&w);
        frame(f,20,20);
        if(offset==0)f[0]=0x54;
        if(offset==1)f[1]=2;
        if(offset==2)f[2]=5;
        if(offset==3){f[3]=1;checksum(f);}
        if(offset==4)f[9]^=1;
        if(offset==5)f[10]=0xba;
        assert(!CommandWatchdog_AcceptFrame(&w,f));
        assert(w.age_ticks==1 && w.received_count==1 && w.left_mm_s==0);
    }
    puts("PASS bad header/id/length/sign/checksum/tail do not feed watchdog");

    frame(f,0,0);f[6]=1;checksum(f);assert(!CommandWatchdog_AcceptFrame(&w,f));
    frame(f,3501,0);assert(!CommandWatchdog_AcceptFrame(&w,f));
    frame(f,65535,0);assert(!CommandWatchdog_AcceptFrame(&w,f));
    frame(f,-3500,3500);assert(CommandWatchdog_AcceptFrame(&w,f));
    assert(w.left_mm_s==-3500 && w.right_mm_s==3500);
    puts("PASS signed magnitudes and existing amplitude boundary, no overflow");

    w.received_count=65535u;frame(f,0,0);assert(CommandWatchdog_AcceptFrame(&w,f));
    assert(w.received_count==0u);
    for(i=0;i<70000u;++i)CommandWatchdog_Tick(&w);
    assert(w.age_ticks==65535u && w.state==COMMAND_TIMEOUT_STOP);
    CommandWatchdog_Status(&w,payload);
    assert(payload[0]==0 && payload[1]==0 && payload[2]==255 && payload[3]==255);
    assert(payload[4]==COMMAND_TIMEOUT_STOP && payload[5]==COMMAND_REASON_TIMEOUT);
    puts("PASS receive count wrap, saturated age, exact little-endian 0D payload");

    CommandWatchdog_Init(&w);arm(&w);
    for(i=0;i<1000u;++i) {
        if(i%10u==0)arm(&w);
        CommandWatchdog_Tick(&w);
        assert(w.state==COMMAND_PERMITTED);
    }
    puts("PASS idle fresh zeros remain permitted without false timeout");
    return 0;
}
