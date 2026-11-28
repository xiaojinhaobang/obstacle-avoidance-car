#ifndef COMMAND_WATCHDOG_H
#define COMMAND_WATCHDOG_H
#include <stdint.h>

#define COMMAND_TIMEOUT_TICKS 60u
#define COMMAND_BOOT_DISARMED 0u
#define COMMAND_PERMITTED 1u
#define COMMAND_TIMEOUT_STOP 2u
#define COMMAND_REASON_BOOT 0u
#define COMMAND_REASON_ZERO_HANDSHAKE 1u
#define COMMAND_REASON_TIMEOUT 2u

/** Shared UART/control state; caller protects each operation against IRQ preemption. */
typedef struct {
    uint16_t received_count;
    uint16_t age_ticks;
    int16_t left_mm_s;
    int16_t right_mm_s;
    uint8_t state;
    uint8_t reason;
    uint8_t reset_pi;
} CommandWatchdog;

/** Initialize disarmed; pre-start bytes must not be submitted by the integration. */
void CommandWatchdog_Init(volatile CommandWatchdog *watchdog);
/** Consume one 5ms control tick. At tick 60 output is no longer permitted. */
void CommandWatchdog_Tick(volatile CommandWatchdog *watchdog);
/** Accept a complete ID01 velocity frame; rejected frames do not refresh age. */
uint8_t CommandWatchdog_AcceptFrame(volatile CommandWatchdog *watchdog, const uint8_t frame[11]);
/** Pack <HHBB accepted count, saturated age milliseconds, state, reason. */
void CommandWatchdog_Status(const volatile CommandWatchdog *watchdog, uint8_t payload[6]);
#endif
