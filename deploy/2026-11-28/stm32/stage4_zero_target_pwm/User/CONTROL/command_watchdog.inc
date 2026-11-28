/* Included exactly once by control.c and directly by the host regression test.
 * Keeping this implementation separate lets tests exercise the real watchdog,
 * without adding another translation unit to the existing Keil project file.
 */
#include "command_watchdog.h"

void CommandWatchdog_Init(volatile CommandWatchdog *watchdog)
{
    watchdog->received_count = 0u;
    watchdog->age_ticks = 0u;
    watchdog->left_mm_s = 0;
    watchdog->right_mm_s = 0;
    watchdog->state = COMMAND_BOOT_DISARMED;
    watchdog->reason = COMMAND_REASON_BOOT;
    watchdog->reset_pi = 1u;
}

void CommandWatchdog_Tick(volatile CommandWatchdog *watchdog)
{
    if (watchdog->age_ticks < 65535u) ++watchdog->age_ticks;
    if (watchdog->state == COMMAND_PERMITTED && watchdog->age_ticks >= COMMAND_TIMEOUT_TICKS) {
        watchdog->state = COMMAND_TIMEOUT_STOP;
        watchdog->reason = COMMAND_REASON_TIMEOUT;
        watchdog->left_mm_s = 0;
        watchdog->right_mm_s = 0;
        watchdog->reset_pi = 1u;
    }
}

uint8_t CommandWatchdog_AcceptFrame(volatile CommandWatchdog *watchdog, const uint8_t frame[11])
{
    uint8_t i, sum = 0u;
    uint16_t left, right;
    int16_t signed_left, signed_right;
    if (frame[0] != 0x55u || frame[1] != 1u || frame[2] != 6u || frame[10] != 0xbbu) return 0u;
    if ((frame[3] != 0u && frame[3] != 0xffu) || (frame[6] != 0u && frame[6] != 0xffu)) return 0u;
    for (i = 3u; i < 9u; ++i) sum = (uint8_t)(sum + frame[i]);
    if (sum != frame[9]) return 0u;
    left = (uint16_t)((uint16_t)frame[4] | ((uint16_t)frame[5] << 8));
    right = (uint16_t)((uint16_t)frame[7] | ((uint16_t)frame[8] << 8));
    /* Match the existing 3.5m/s target amplitude; reject overflow, never wrap. */
    if (left > 3500u || right > 3500u) return 0u;
    signed_left = frame[3] ? (int16_t)left : (int16_t)(-(int16_t)left);
    signed_right = frame[6] ? (int16_t)right : (int16_t)(-(int16_t)right);
    if (watchdog->state != COMMAND_PERMITTED) {
        if (left != 0u || right != 0u) return 0u;
        watchdog->state = COMMAND_PERMITTED;
        watchdog->reason = COMMAND_REASON_ZERO_HANDSHAKE;
        watchdog->reset_pi = 1u;
    }
    watchdog->left_mm_s = signed_left;
    watchdog->right_mm_s = signed_right;
    watchdog->age_ticks = 0u;
    watchdog->received_count = (uint16_t)(watchdog->received_count + 1u);
    return 1u;
}

void CommandWatchdog_Status(const volatile CommandWatchdog *watchdog, uint8_t payload[6])
{
    uint16_t count = watchdog->received_count;
    uint16_t age_ms = watchdog->age_ticks > 13107u ? 65535u : (uint16_t)(watchdog->age_ticks * 5u);
    payload[0] = (uint8_t)count;
    payload[1] = (uint8_t)(count >> 8);
    payload[2] = (uint8_t)age_ms;
    payload[3] = (uint8_t)(age_ms >> 8);
    payload[4] = watchdog->state;
    payload[5] = watchdog->reason;
}
