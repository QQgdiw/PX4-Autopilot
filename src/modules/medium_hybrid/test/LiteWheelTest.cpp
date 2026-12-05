// SPDX-License-Identifier: BSD-3-Clause
// Host interoperability test. Link the Lite receiver's unmodified src/dshot_frame.c.
#include <drivers/dshot/DShotTiming.h>
#include <drivers/dshot/LiteWheel.h>
#include <drivers/dshot/DShotFrame.h>
extern "C" {
#include <dshot_frame.h>
}
#include <cassert>
#include <cstdio>

namespace
{
uint16_t transmit(lite_wheel::Lane &lane, uint16_t output, uint64_t now, bool fault = false, unsigned delay = 0)
{
	const uint16_t raw = lane.next(output, now, fault);
	lane.sent(now + delay);
	return raw;
}

uint16_t wire(uint16_t raw, unsigned period, uint32_t start, uint16_t *packet = nullptr)
{
	// Simulate a channel in the actual strided CCR DMA buffer, including the idle entry.
	uint32_t dma[17 * 2]{};
	// Both wheel timers on DM-FC01 run at 240 MHz. Lite captures edges at 24 MHz.
	const unsigned rate = 24000000u / period;
	const auto timing = dshot_timing(240000000u, rate);
	assert(timing.ticks * timing.prescaler * rate == 240000000u);
	assert(timing.bit_0 * 8 == timing.ticks * 3 && timing.bit_1 * 4 == timing.ticks * 3);
	dshot_fill_frame(dma + 1, 2, raw, false, false, timing.bit_0, timing.bit_1);
	dshot_stream stream{};
	stream.idle = true;
	dshot_word result{};
	uint16_t bits = 0;

	for (unsigned i = 0; i < 16; ++i) {
		assert(dma[2 * i] == 0);
		const unsigned compare = dma[2 * i + 1];
		assert(compare == timing.bit_0 || compare == timing.bit_1);
		bits = (bits << 1) | (compare == timing.bit_1);
		const uint16_t rising = start + i * period;
		const uint16_t falling = rising + compare * period / timing.ticks;
		assert(dshot_edge(&stream, rising, period, &result) == 0);
		assert(dshot_edge(&stream, falling, period, &result) == 0);
	}

	assert(dma[33] == 0);
	// The next frame's rising edge completes the preceding capture in the Lite receiver.
	assert(dshot_edge(&stream, uint16_t(start + 24000), period, &result) == 1);
	assert(!result.telemetry_request && result.value == raw);

	if (packet) { *packet = bits; }
	return result.value;
}

void checkVectors(unsigned period)
{
	struct Vector { int demand; uint16_t raw; uint16_t packet; };
	const Vector examples[] = {{0, 0, 0x0000}, {-1, 48, 0x0606}, {-500, 547, 0x4466},
		{-1000, 1047, 0x82e4}, {1, 1048, 0x830b}, {500, 1547, 0xc16b}, {1000, 2047, 0xffee}};

	for (const auto &v : examples) {
		uint16_t packet{};
		assert(wire(lite_wheel::encode(v.demand), period, 64950, &packet) == v.raw && packet == v.packet);
	}

	for (int u = -1000; u <= 1000; ++u) {
		dshot_lane receiver{};
		receiver.armed = true;
		const uint16_t value = wire(lite_wheel::encode(u), period, 64950);
		assert(dshot_target(&receiver, value, 1, true) == u);
	}

	assert(lite_wheel::encode(-1001) == 1047 && lite_wheel::encode(1001) == 2047);
}

void checkLanes(unsigned period)
{
	lite_wheel::Lane sender[4];
	dshot_lane receiver[4]{};
	const int demands[] = {500, -500, 1, 0};

	for (unsigned ms = 0; ms <= 3000; ++ms) {
		for (unsigned ch = 0; ch < 4; ++ch) {
			// Local scheduling gap for lane 1, known FC fault on lane 3.
			if (ch == 0 && ms >= 1250 && ms < 1360) { continue; }
			const bool fault = ch == 2 && ms >= 1400 && ms < 1500;
			int u = demands[ch];

			if (ch == 1 && ms >= 1200) { u = 500; }
			const uint16_t value = transmit(sender[ch], lite_wheel::MixCenter + u, ms * 1000ull, fault);
			const uint16_t raw = wire(value, period, ms * 24000);

			// An unobservable broken wire on lane 2: the FC continues sending until the operator stops.
			if (ch == 1 && ms >= 1800 && ms < 1920) { continue; }
			const int out = dshot_target(&receiver[ch], raw, ms, true);
			bool stop = ms < 1100 || (ch == 0 && ms >= 1360 && ms < 2460)
				    || (ch == 1 && ms >= 1200 && ms < 1210)
				    || (ch == 2 && ms >= 1400 && ms < 2600);
			assert(raw == (stop ? 0 : lite_wheel::encode(u)));
			assert(out == (stop || (ch == 1 && ms >= 1920) ? 0 : u));
		}
	}

	for (unsigned ms = 3001; ms <= 4101; ++ms) {
		const int u = ms < 4101 ? 0 : -1;
		const auto raw = transmit(sender[1], lite_wheel::MixCenter + u, ms * 1000ull, false);
		assert(dshot_target(&receiver[1], wire(raw, period, ms * 24000), ms, true) == u);
	}
}

void checkNeutral()
{
	lite_wheel::Lane lane;
	for (unsigned ms = 0; ms < 1100; ++ms) { assert(transmit(lane, 0, ms * 1000ull, false) == 0); }
	assert(transmit(lane, lite_wheel::MixMin, 1100000, false) == 1047);
	assert(transmit(lane, 0, 1101000, false, 4000) == 0);
	assert(transmit(lane, lite_wheel::MixMax, 1114999, false) == 0);
	assert(transmit(lane, lite_wheel::MixMax, 1115000, false) == 2047);
	assert(transmit(lane, UINT16_MAX, 1116000, false) == 0);
	assert(transmit(lane, lite_wheel::MixCenter, 1117000, false) == 0);
	assert(transmit(lane, lite_wheel::MixMax, 1167000, false) == 2047);
	assert(transmit(lane, lite_wheel::MixMax, 1217001, false) == 0);
}
}

int main()
{
	checkVectors(80); // Lite capture clock is 24 MHz. 80 ticks = DShot300.
	checkVectors(40);
	checkLanes(80);
	checkLanes(40);
	checkNeutral();
	puts("PASS Lite RX: 7 reference words and all 2001 demands at both rates, 4-lane qualification, reversal, faults and reconnection");
}
