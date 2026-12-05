// SPDX-License-Identifier: BSD-3-Clause
#include "../SdamProtocol.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	static_assert(!sdam::inRange(0) && !sdam::inRange(49), "Reject below 5 cm");
	static_assert(sdam::inRange(50) && sdam::inRange(51) && sdam::inRange(110), "Accept near-field readings");
	static_assert(sdam::inRange(20000) && !sdam::inRange(20001), "Keep the 20 m far limit");
	static_assert(sdam::meters(sdam::MinMm) == 0.05f && sdam::meters(sdam::MaxMm) == 20.f,
		      "Advertise the same limits used by the measurement filter");
	// Manufacturer's continuous-read example: main peak centroid = 843 mm.
	const uint8_t reply[] = {0xa5,3,0x20,1,0,0,14,0xff,0xff,0xff,0xff,0xff,0xff,0x4b,3,0x5e,0,0x24,0x23,1,0,0xbb,0xd8};
	sdam::Parser parser;
	uint16_t mm = 0;
	auto frame = [&]() {
		for (unsigned i = 0; i < sizeof(reply); ++i) {
			assert(parser.feed(reply[i], mm) == (i + 1 == sizeof(reply)));
		}
		assert(mm == 843);
	};
	assert(!parser.feed(0xff, mm));
	assert(!parser.feed(0xa5, mm));
	frame();
	for (unsigned i = 0; i < sizeof(reply); ++i) { assert(!parser.feed(reply[i] ^ (i == 13 ? 1 : 0), mm)); }
	assert(parser.errors == 1);
	frame();
	for (unsigned i = 0; i < 12; ++i) { assert(!parser.feed(reply[i], mm)); }
	frame();
	frame();
	std::puts("PASS: SDAM 843 mm manual sample, CRC rejection, noise, truncated and consecutive frames");
}
