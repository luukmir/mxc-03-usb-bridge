/**
 * @file audio_ring_buffer.hpp
 * @brief Lock-free ring buffer for audio sample streaming.
 */

#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define RINGBUF_HOT_FN __attribute__((optimize("O2")))
#else
#define RINGBUF_HOT_FN
#endif

/**
 * @brief Single-producer/single-consumer ring buffer for audio blocks.
 * @tparam T Sample type.
 * @tparam Size Buffer capacity in samples (must be power of 2).
 */
template <typename T, size_t Size> class AudioRingBuffer {
  static_assert((Size & (Size - 1)) == 0, "Size must be a power of 2");

public:
  /** @brief Construct an empty ring buffer. */
  AudioRingBuffer()
      : pWrite_(0), pRead_(0), isReady_(false), overrunCount_(0),
        underrunCount_(0) {}

  /**
   * @brief Write samples into the ring buffer with overflow protection.
   * @param input Source sample pointer.
   * @param length Number of samples to write.
   * @return Number of samples actually written (even-aligned on partial write).
   */
  RINGBUF_HOT_FN size_t write(const T *input, size_t length) {
    if (input == nullptr || length == 0U) {
      return 0U;
    }

    const size_t current_write = pWrite_.load(std::memory_order_relaxed);
    const size_t current_read = pRead_.load(std::memory_order_acquire);
    const size_t used = current_write - current_read;

    if (used >= Size) {
      overrunCount_.store(overrunCount_.load(std::memory_order_relaxed) + 1U,
                          std::memory_order_relaxed);
      return 0U;
    }

    const size_t free_space = Size - used;
    size_t to_write = length;
    if (to_write > free_space) {
      // Preserve stereo frame (L/R pair) alignment on partial write.
      to_write = free_space & ~static_cast<size_t>(1U);
      overrunCount_.store(overrunCount_.load(std::memory_order_relaxed) + 1U,
                          std::memory_order_relaxed);
    }

    for (size_t i = 0; i < to_write; ++i) {
      data_[(current_write + i) & (Size - 1U)] = input[i];
    }

    pWrite_.store(current_write + to_write, std::memory_order_release);
    return to_write;
  }

  /**
   * @brief Read samples from the ring buffer.
   * @param output Destination sample pointer.
   * @param length Number of samples to read.
   * @note Outputs zeros while the buffer is not ready or underflowed.
   */
  RINGBUF_HOT_FN void read(T *output, size_t length) {
    if (output == nullptr || length == 0U) {
      return;
    }

    const size_t current_read = pRead_.load(std::memory_order_relaxed);
    const size_t current_write = pWrite_.load(std::memory_order_acquire);
    const size_t available = current_write - current_read;

    if (!isReady_.load(std::memory_order_relaxed)) {
      if (available >= (Size / 2U)) {
        isReady_.store(true, std::memory_order_relaxed);
      } else {
        std::memset(output, 0, length * sizeof(T));
        return;
      }
    }

    if (available >= length) {
      for (size_t i = 0; i < length; ++i) {
        output[i] = data_[(current_read + i) & (Size - 1U)];
      }
      pRead_.store(current_read + length, std::memory_order_release);
    } else {
      std::memset(output, 0, length * sizeof(T));
      pRead_.store(current_write, std::memory_order_release);
      isReady_.store(false, std::memory_order_relaxed);
      underrunCount_.store(underrunCount_.load(std::memory_order_relaxed) + 1U,
                           std::memory_order_relaxed);
    }
  }

  /** @brief Reset read/write pointers and ready state. */
  void reset() {
    pWrite_.store(0U, std::memory_order_release);
    pRead_.store(0U, std::memory_order_release);
    isReady_.store(false, std::memory_order_release);
  }

  /** @brief Clear overrun and underrun diagnostic counters. */
  void clearStats() {
    overrunCount_.store(0U, std::memory_order_relaxed);
    underrunCount_.store(0U, std::memory_order_relaxed);
  }

  /**
   * @brief Get number of currently available samples.
   * @return Available sample count.
   */
  size_t getAvailableSamples() const {
    const size_t current_write = pWrite_.load(std::memory_order_acquire);
    const size_t current_read = pRead_.load(std::memory_order_acquire);
    return current_write - current_read;
  }

  /**
   * @brief Get number of currently available stereo frames.
   * @return Available frame count.
   */
  size_t getAvailableFrames() const { return getAvailableSamples() / 2U; }

  /**
   * @brief Query whether buffer has reached ready threshold.
   * @return true if ready, false otherwise.
   */
  bool getIsReady() const { return isReady_.load(std::memory_order_relaxed); }

  /** @brief Get cumulative write overrun count. */
  uint32_t getOverrunCount() const {
    return overrunCount_.load(std::memory_order_relaxed);
  }

  /** @brief Get cumulative read underrun count. */
  uint32_t getUnderrunCount() const {
    return underrunCount_.load(std::memory_order_relaxed);
  }

private:
  std::array<T, Size> data_;
  std::atomic<size_t> pWrite_{};
  std::atomic<size_t> pRead_{};
  std::atomic<bool> isReady_{};
  std::atomic<uint32_t> overrunCount_{};
  std::atomic<uint32_t> underrunCount_{};
};
