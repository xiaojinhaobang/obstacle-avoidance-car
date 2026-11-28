#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "fixture_config.h"
#include "command_watchdog.inc"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define TIMING_TIM 0
#define TIM_IT_Update 1
#define RESET 0
#define SERVO_TIM_SetCompareX_FUN(timer, pwm) ((void)(pwm))

static u8 Car_Num = Diff_Car;
static float Wheelspacing = Diff_wheelspacing;
static int Servo_PWM;
static u8 ROS_ON_Flag, delay_flag, delay_50, Ros_count;
static u16 Voltage;
static volatile float Move_X, Move_Z;
static struct { int A, B; } OriginalEncoder;
static struct { float Target_Encoder, Current_Encoder, Motor_Pwm; } MotorA, MotorB;
static unsigned PWMA_IN1, PWMA_IN2, PWMB_IN1, PWMB_IN2;
static u32 irq_mask;
static u8 sampled_mode;

static u32 __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1; }
static void __set_PRIMASK(u32 mask) { irq_mask = mask; }
static int TIM_GetITStatus(int timer, int bit) { (void)timer; return bit; }
static void TIM_ClearITPendingBit(int timer, int bit) { (void)timer; (void)bit; }
static void Telemetry_TickISR(void) {}
static void Get_Velocity_From_Encoder(void) {} /* Feedback is injected before each tick. */
static void Telemetry_EncoderISR(int left, int right, int left_pwm, int right_pwm, u8 mode)
{
    (void)left;
    (void)right;
    (void)left_pwm;
    (void)right_pwm;
    sampled_mode = mode;
}
static void Get_KeyVal(void) {}
static void USART2_QueueWheel(void) {}
static u16 Get_Voltage(void) { return 1200; }
static u8 Turn_Off(void) { return Normal; }

#include "control_under_test.inc"

static int left_output(void) { return (int)PWMA_IN1 - (int)PWMA_IN2; }
static int right_output(void) { return (int)PWMB_IN2 - (int)PWMB_IN1; }

static void tick(float left_speed, float right_speed)
{
    MotorA.Current_Encoder = left_speed;
    MotorB.Current_Encoder = right_speed;
    TIMING_TIM_IRQHandler();
    assert(irq_mask == 0);
}

static u8 send_target(int left, int right)
{
    unsigned a = left < 0 ? (unsigned)-left : (unsigned)left;
    unsigned b = right < 0 ? (unsigned)-right : (unsigned)right;
    u8 frame[11] = {0x55, 1, 6, left < 0 ? 0 : 255, (u8)a, (u8)(a >> 8),
                    right < 0 ? 0 : 255, (u8)b, (u8)(b >> 8), 0, 0xbb};
    for (unsigned i = 3; i < 9; ++i) frame[9] = (u8)(frame[9] + frame[i]);
    return Control_CommandFrame(frame);
}

static void start_permitted(void)
{
    Control_CommandInit();
    assert(!send_target(0, 0));
    tick(0, 0);
    assert(left_output() == 0 && right_output() == 0);
    assert(!send_target(19, -19));
    assert(send_target(0, 0));
    tick(0, 0);
    assert(left_output() == 0 && right_output() == 0);
}

static void check_stop_and_resume(void)
{
    start_permitted();
    for (unsigned i = 0; i < 100; ++i) {
        if (i % 4 == 0) assert(send_target(19, -19));
        tick(0.007f, -0.009f);
    }
    assert(left_output() > 0 && right_output() < 0);
    assert(send_target(0, 0));
    tick(0.008f, -0.010f);
    int first_left = left_output(), first_right = right_output();
    assert(sampled_mode == PWM_CAPTURE_NONZERO_TARGET);
    if (PWM_FIX) assert(first_left == 0 && first_right == 0);
    else assert(first_left > 0 && first_right < 0);
    for (unsigned i = 0; i < 240; ++i) {
        if (i % 4 == 0) assert(send_target(0, 0));
        tick(i < 20 ? 0.003f : 0, i < 20 ? -0.004f : 0);
        assert(command_watchdog.state == COMMAND_PERMITTED);
        assert(sampled_mode == PWM_CAPTURE_ZERO_TARGET);
        if (PWM_FIX) assert(left_output() == 0 && right_output() == 0);
    }
    int held_left = left_output(), held_right = right_output();
    if (!PWM_FIX) assert(held_left > 0 && held_right < 0);
    printf("ordinary zero: first tick %d/%d, after 240 hold ticks %d/%d, permit retained\n",
           first_left, first_right, held_left, held_right);

    assert(send_target(-19, 19));
    tick(0, 0);
    int resume_left = left_output(), resume_right = right_output();
    start_permitted();
    assert(send_target(-19, 19));
    tick(0, 0);
    if (PWM_FIX) assert(resume_left == left_output() && resume_right == right_output());
    else assert(resume_left != left_output() && resume_right != right_output());
    printf("resume after ordinary zero: %d/%d, clean start reference %d/%d\n",
           resume_left, resume_right, left_output(), right_output());
}

static void check_single_wheel_target(void)
{
    start_permitted();
    assert(send_target(19, 0));
    tick(0, 0);
    assert(left_output() > 0 && right_output() == 0);
    printf("single-wheel command remains active: %d/%d\n", left_output(), right_output());
}

static void check_timeout(void)
{
    start_permitted();
    assert(send_target(19, -19));
    for (unsigned i = 0; i < COMMAND_TIMEOUT_TICKS - 1; ++i) tick(0, 0);
    assert(command_watchdog.state == COMMAND_PERMITTED);
    assert(left_output() > 0 && right_output() < 0);
    tick(0, 0);
    assert(left_output() == 0 && right_output() == 0);
    assert(command_watchdog.state == COMMAND_TIMEOUT_STOP);
    assert(left_pwm == 0 && right_pwm == 0 && left_last_bias == 0 && right_last_bias == 0);
    assert(!send_target(19, -19));
    assert(send_target(0, 0));
    tick(0, 0);
    assert(left_output() == 0 && right_output() == 0);
    assert(send_target(19, -19));
    tick(0, 0);
    assert(left_output() > 0 && right_output() < 0);
    printf("timeout at tick %u: output cleared, nonzero rejected until zero handshake\n",
           COMMAND_TIMEOUT_TICKS);
}

static void check_measured_plateau(void)
{
    start_permitted();
    left_pwm = FIELD_LEFT_PWM;
    right_pwm = FIELD_RIGHT_PWM;
    for (unsigned i = 0; i < FIELD_TICKS; ++i) {
        if (i % 4 == 0) assert(send_target(0, 0));
        tick(0, 0);
        assert(left_output() == (PWM_FIX ? 0 : FIELD_LEFT_PWM));
        assert(right_output() == (PWM_FIX ? 0 : FIELD_RIGHT_PWM));
    }
    printf("field-seeded plateau for %u ticks: %d/%d\n", (unsigned)FIELD_TICKS,
           left_output(), right_output());
}

int main(void)
{
    check_stop_and_resume();
    check_single_wheel_target();
    check_timeout();
    check_measured_plateau();
    return 0;
}

