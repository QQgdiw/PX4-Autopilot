// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Fill one channel of the interleaved timer DMA buffer. The following idle slot stays zero.
static inline void dshot_fill_frame(uint32_t *channel, unsigned stride, uint16_t raw, bool telemetry,
				    bool inverted_crc, unsigned high_zero, unsigned high_one)
{
	const uint16_t payload = (raw << 1) | (telemetry ? 1u : 0u);
	const uint16_t crc = (payload ^ (payload >> 4) ^ (payload >> 8) ^ (inverted_crc ? 15u : 0u)) & 15u;
	uint16_t packet = (payload << 4) | crc;

	for (unsigned bit = 0; bit < 16; ++bit) {
		channel[bit * stride] = (packet & 0x8000) ? high_one : high_zero;
		packet <<= 1;
	}
}
