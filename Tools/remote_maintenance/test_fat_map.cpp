// SPDX-License-Identifier: BSD-3-Clause
#include "Fat32ImageMap.hpp"
#include "Sha256.hpp"
#include <array>
#include <map>
#include <string>
#include <assert.h>
#include <stdio.h>
using namespace remote_maintenance;
using Sector = std::array<uint8_t, 512>;

struct Disk {
	std::map<uint32_t, Sector> blocks;
	uint32_t start, fat, data, total;
	unsigned reads{0};
	uint32_t failed{UINT32_MAX};
	static constexpr uint32_t VolumeSize = 1 + 513 + 65536;
	explicit Disk(bool partition = false) : start(partition ? 2048 : 0), fat(start + 1), data(start + 514),
		total(start + VolumeSize)
	{
		if (partition) {
			auto &m = blocks[0]; m[510] = 0x55; m[511] = 0xaa;
			m[450] = 0x0c; put(m.data() + 454, start, 4); put(m.data() + 458, VolumeSize, 4);
		}

		auto &b = blocks[start];
		b[510] = 0x55; b[511] = 0xaa; put(b.data() + 11, 512, 2); b[13] = 1;
		put(b.data() + 14, 1, 2); b[16] = 1; put(b.data() + 32, VolumeSize, 4);
		put(b.data() + 36, 513, 4); put(b.data() + 44, 2, 4);
		entry(2, 0x0fffffff); entry(3, 0x0fffffff); entry(4, 6); entry(6, 0x0fffffff);
		directory(blocks[data], "maintenance", "MAINTE~1   ", 3, 0, true);
		directory(blocks[data + 1], "application.bin", "APPLIC~1BIN", 4, 1000, false);

		for (unsigned i = 0; i < 512; ++i) { blocks[data + 2][i] = i; blocks[data + 4][i] = i ^ 0x55; }
	}
	void entry(unsigned cluster, uint32_t value) { put(blocks[fat + cluster / 128].data() + 4 * (cluster % 128), value, 4); }
	static void directory(Sector &block, const std::string &long_name, const char *alias, unsigned cluster, unsigned size,
			      bool dir)
	{
		uint8_t sum = 0;

		for (unsigned i = 0; i < 11; ++i) { sum = uint8_t((sum >> 1) | (sum << 7)) + uint8_t(alias[i]); }

		const unsigned parts = (long_name.size() + 12) / 13;
		unsigned offset = 0;

		for (unsigned ordinal = parts; ordinal; --ordinal) {
			uint8_t *e = block.data() + offset; offset += 32;
			e[0] = ordinal | (ordinal == parts ? 0x40 : 0); e[11] = 0x0f; e[13] = sum;
			const unsigned slots[] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};

			for (unsigned i = 0; i < 13; ++i) {
				unsigned n = (ordinal - 1) * 13 + i;
				put(e + slots[i], n < long_name.size() ? uint8_t(long_name[n]) : n == long_name.size() ? 0 : 0xffff, 2);
			}
		}

		uint8_t *e = block.data() + offset;
		memcpy(e, alias, 11); e[11] = dir ? 0x10 : 0x20;
		put(e + 20, cluster >> 16, 2); put(e + 26, cluster & 0xffff, 2); put(e + 28, size, 4);
	}
	static bool read(void *ctx, uint32_t lba, uint8_t *out)
	{
		auto &disk = *static_cast<Disk *>(ctx); ++disk.reads;

		if (lba >= disk.total || lba == disk.failed) { return false; }

		auto it = disk.blocks.find(lba);

		if (it == disk.blocks.end()) { memset(out, 0, 512); }

		else { memcpy(out, it->second.data(), 512); }

		return true;
	}
	bool maps(unsigned size = 1000) { Fat32ImageMap map(read, this, total); return map.build(size); }
};

int main()
{
	for (bool partition : {false, true}) {
		Disk disk(partition);
		Fat32ImageMap map(Disk::read, &disk, disk.total);
		assert(map.build(1000)); assert(map.count() == 2);
		assert(map.sectors()[0] == disk.data + 2 && map.sectors()[1] == disk.data + 4);
		uint8_t digest[32], expected[32], image[1000];
		memcpy(image, disk.blocks[disk.data + 2].data(), 512);
		memcpy(image + 512, disk.blocks[disk.data + 4].data(), 488);
		sha256(image, sizeof(image), expected);
		assert(hash_sectors(Disk::read, &disk, map.sectors(), map.count(), sizeof(image), digest) == 0);
		assert(equal(expected, digest, 32));
		disk.blocks[disk.data + 4][511] ^= 1;
		assert(hash_sectors(Disk::read, &disk, map.sectors(), 2, 1000, digest) == 0 && equal(expected, digest, 32));
		disk.failed = disk.data + 4;
		assert(hash_sectors(Disk::read, &disk, map.sectors(), 2, 1000, digest) != 0);
		assert(hash_sectors(Disk::read, &disk, map.sectors(), 1, 1000, digest) != 0);
	}
	{ Disk d; assert(!d.maps(999)); assert(!d.maps(0)); assert(!d.maps(1966081)); }
	{ Disk d; d.entry(4, 4); assert(!d.maps()); } // cluster loop
	{ Disk d; d.entry(4, 0x0fffffff); assert(!d.maps()); } // premature EOC
	{ Disk d; d.entry(6, 7); assert(!d.maps()); } // unused tail/preallocation rejected
	{ Disk d; d.entry(4, 0x0ffffff7); assert(!d.maps()); } // bad cluster
	{ Disk d; d.entry(4, 65538); assert(!d.maps()); } // data out of volume
	{ Disk d; d.blocks[d.data][13] ^= 1; assert(!d.maps()); } // bad LFN checksum
	{ Disk d; d.blocks[d.data + 1][32] = 2; assert(!d.maps()); } // bad LFN ordering
	{ Disk d; d.blocks[d.data + 1][64 + 11] = 0x10; assert(!d.maps()); } // directory not file
	{ Disk d; put(d.blocks[0].data() + 36, 1, 4); assert(!d.maps()); } // FAT too small
	{ Disk d; d.blocks[0][13] = 3; assert(!d.maps()); } // invalid cluster geometry
	{ Disk d; d.blocks[0][510] = 0; assert(!d.maps()); }
	{ Disk d; d.blocks[0][40] = 0x81; assert(!d.maps()); } // nonexistent active FAT
	{ Disk d(true); d.blocks[0][466] = 0x0b; assert(!d.maps()); } // ambiguous partitions
	{ Disk d(true); put(d.blocks[0].data() + 458, UINT32_MAX, 4); assert(!d.maps()); }
	{ Disk d; d.failed = d.fat; assert(!d.maps()); }
	{ Disk d; d.blocks[d.data].fill(0xe5); d.entry(2, 2); assert(!d.maps()); assert(d.reads < 600); }
	{
		Disk d;
		d.blocks[d.data + 1].fill(0);
		Disk::directory(d.blocks[d.data + 1], "application.bin", "APPLIC~1BIN", 4, 1966080, false);

		for (unsigned i = 0; i < 3840; ++i) { d.entry(4 + 2 * i, i == 3839 ? 0x0fffffff : 6 + 2 * i); }

		Fat32ImageMap map(Disk::read, &d, d.total);
		assert(map.build(1966080) && map.count() == 3840);
		assert(map.sectors()[3839] == d.data + 2 + 2 * 3839);
	}
	puts("FAT32 mapping: fragmented MBR/superfloppy image hashes, malformed chains/LFN/geometry and bounded failures passed");
}
