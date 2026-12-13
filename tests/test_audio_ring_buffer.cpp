/**
 * @file test_audio_ring_buffer.cpp
 * @brief Unit tests for lock-free SPSC AudioRingBuffer.
 */

#include "audio_ring_buffer.hpp"
#include "test_framework.hpp"
#include <array>
#include <cstdint>

TEST_CASE(ring_buffer_prebuffer_and_read_write) {
  AudioRingBuffer<int16_t, 64U> rb;
  std::array<int16_t, 16U> in{};
  std::array<int16_t, 16U> out{};

  for (size_t i = 0U; i < in.size(); ++i) {
    in[i] = static_cast<int16_t>(100 + i);
  }
  CHECK(rb.write(in.data(), in.size()) == 16U);
  CHECK(!rb.getIsReady());

  out.fill(999);
  rb.read(out.data(), out.size());
  for (int16_t s : out) {
    CHECK(s == 0);
  }
  CHECK(rb.getAvailableSamples() == 16U);
  CHECK(rb.getUnderrunCount() == 0U);

  CHECK(rb.write(in.data(), in.size()) == 16U);
  rb.read(out.data(), out.size());
  CHECK(rb.getIsReady());
  for (size_t i = 0U; i < out.size(); ++i) {
    CHECK(out[i] == static_cast<int16_t>(100 + i));
  }
  CHECK(rb.getAvailableSamples() == 16U);
}

TEST_CASE(ring_buffer_overrun_preserves_stereo_alignment) {
  AudioRingBuffer<int16_t, 16U> rb;
  std::array<int16_t, 13U> first{};
  for (size_t i = 0U; i < first.size(); ++i) {
    first[i] = static_cast<int16_t>(i + 1U);
  }
  CHECK(rb.write(first.data(), first.size()) == 13U);

  std::array<int16_t, 6U> second{{100, -100, 200, -200, 300, -300}};
  CHECK(rb.write(second.data(), second.size()) == 2U);
  CHECK(rb.getOverrunCount() == 1U);
  CHECK(rb.getAvailableSamples() == 15U);
}

TEST_CASE(ring_buffer_underrun_mutes_and_re_prebuffers) {
  AudioRingBuffer<int16_t, 32U> rb;
  std::array<int16_t, 16U> in{};
  in.fill(1234);
  CHECK(rb.write(in.data(), 16U) == 16U);

  std::array<int16_t, 16U> out{};
  rb.read(out.data(), 16U);
  CHECK(rb.getIsReady());
  CHECK(out[0] == 1234);

  CHECK(rb.write(in.data(), 4U) == 4U);
  out.fill(777);
  rb.read(out.data(), 8U);
  for (size_t i = 0U; i < 8U; ++i) {
    CHECK(out[i] == 0);
  }
  CHECK(!rb.getIsReady());
  CHECK(rb.getUnderrunCount() == 1U);
  CHECK(rb.getAvailableSamples() == 0U);
}

TEST_CASE(ring_buffer_wraparound_integrity) {
  AudioRingBuffer<int16_t, 32U> rb;
  std::array<int16_t, 16U> block{};
  std::array<int16_t, 16U> out{};

  for (size_t i = 0U; i < 16U; ++i) {
    block[i] = static_cast<int16_t>(i);
  }
  CHECK(rb.write(block.data(), 16U) == 16U);

  int16_t seq = 16;
  for (int iter = 0; iter < 10; ++iter) {
    rb.read(out.data(), 12U);
    for (size_t i = 0U; i < 12U; ++i) {
      CHECK(out[i] == static_cast<int16_t>(iter * 12 + static_cast<int>(i)));
    }
    for (size_t i = 0U; i < 12U; ++i) {
      block[i] = seq++;
    }
    CHECK(rb.write(block.data(), 12U) == 12U);
  }
  CHECK(rb.getOverrunCount() == 0U);
  CHECK(rb.getUnderrunCount() == 0U);
}
