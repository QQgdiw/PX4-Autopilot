#pragma once
#include "Sha256.hpp"
#include "Protocol.hpp"
#include <nuttx/cache.h>
#include <malloc.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

extern "C" const uint8_t remote_ram_probe_start[], remote_ram_probe_end[];

namespace remote_maintenance
{
inline bool ram_probe(uint8_t result[64])
{
	const size_t size = remote_ram_probe_end - remote_ram_probe_start;

	if (!size || size > 512) { return false; }

	void *buffer = memalign(32, (size + 31) & ~size_t(31));

	if (!buffer) { return false; }

	memcpy(buffer, remote_ram_probe_start, size);
	const uintptr_t begin = reinterpret_cast<uintptr_t>(buffer);
	up_coherent_dcache(begin, size);
	asm volatile("dsb\n\tisb" ::: "memory");
	uint32_t snapshot[8] {};
	reinterpret_cast<void (*)(uint32_t *)>(begin | 1)(snapshot);
	const bool executed_in_ram = snapshot[0] >= begin && snapshot[0] < begin + size;

	for (unsigned i = 0; i < 8; ++i) { put(result + 4 * i, snapshot[i], 4); }

	free(buffer);
	sha256(reinterpret_cast<const void *>(0x08000000), 128 * 1024, result + 32);
	return executed_in_ram;
}
}
