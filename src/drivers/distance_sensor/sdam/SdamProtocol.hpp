// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdint>
#include <cstring>

namespace sdam
{
constexpr uint8_t StartStream[] = {0xa5, 3, 0x20, 1, 0, 0, 0, 0x6e, 2};
// Configured near-field limit on the medium airframe; the datasheet specifies 200 mm.
constexpr unsigned MinMm = 50;
constexpr unsigned MaxMm = 20000;

constexpr bool inRange(unsigned mm)
{
	return mm >= MinMm && mm <= MaxMm;
}

constexpr float meters(unsigned mm)
{
	return mm * 0.001f;
}

inline uint16_t crc16(const uint8_t *bytes, unsigned len)
{
	uint16_t crc = 0xffff;

	for (unsigned i = 0; i < len; ++i) {
		crc ^= bytes[i];

		for (unsigned bit = 0; bit < 8; ++bit) {
			crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
		}
	}

	return crc;
}

class Parser
{
public:
	bool feed(uint8_t byte, uint16_t &millimeters)
	{
		static constexpr uint8_t header[] = {0xa5, 3, 0x20, 1, 0, 0, 14};
		_frame[_used++] = byte;

		while (_used && memcmp(_frame, header, _used < sizeof(header) ? _used : sizeof(header)) != 0) {
			discard();
		}

		if (_used < sizeof(_frame)) {
			return false;
		}

		if (crc16(_frame, 21) != (uint16_t(_frame[21]) << 8 | _frame[22])) {
			++errors;
			discard();
			return false;
		}

		// Main peak centroid is little endian; length and CRC are big endian.
		millimeters = uint16_t(_frame[14]) << 8 | _frame[13];
		_used = 0;
		return true;
	}

	unsigned errors{};
private:
	void discard()
	{
		--_used;
		memmove(_frame, _frame + 1, _used);
	}
	uint8_t _frame[23]{};
	unsigned _used{};
};
}
