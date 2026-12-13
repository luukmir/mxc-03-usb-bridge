/**
 * @file link_sync.hpp
 * @brief I2S LinkSync handshake state machine for STM32F411 USB-I2S bridge.
 */

#pragma once

#include <cstdint>

namespace LinkSync {
constexpr int16_t PatternWordLeft{static_cast<int16_t>(0x96A5)};
constexpr int16_t PatternWordRight{static_cast<int16_t>(0x5A69)};
constexpr uint32_t RetryChunksBeforeRestart{32};
constexpr uint32_t ReadyDeassertHoldMs{5};

/** @brief Runtime LinkSync state (visible to debugger Live Expressions). */
struct State {
  volatile uint32_t streamLockAcquired{0U};
  volatile uint32_t dummyChunksWithoutLock{0U};
  volatile uint32_t requestTxRestart{0U};
  volatile uint32_t h723ReadyWasAsserted{0U};
};

/**
 * @brief Fill a stereo interleaved I2S buffer range with the L/R sync pattern.
 * @param buffer Target I2S TX buffer.
 * @param start Start sample index (even).
 * @param end End sample index (exclusive).
 */
void fillDummyPattern(int16_t *buffer, uint32_t start, uint32_t end);

/**
 * @brief Update lock state from H723 READY GPIO level.
 * @param state LinkSync runtime state.
 * @param h723ReadyNow Current H723 READY pin state (true = High).
 * @param shouldResetRxBuffer Set true when a disconnect requires RX ring reset.
 * @return true if stream lock is currently acquired.
 */
bool updateLockState(State &state, bool h723ReadyNow,
                     bool &shouldResetRxBuffer);

/**
 * @brief Account for one unlocked DMA half-buffer and request DMA restart on timeout.
 * @param state LinkSync runtime state.
 */
void onDummyChunkRendered(State &state);

/**
 * @brief Atomically check and consume a pending I2S TX DMA restart request.
 * @param state LinkSync runtime state.
 * @return true if caller should restart I2S TX DMA.
 */
bool consumeTxRestartRequest(State &state);
} // namespace LinkSync
