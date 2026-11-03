/* SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "Protocol.hpp"
#include <stdint.h>
#include <string.h>

namespace remote_maintenance
{
// Read-only FAT32 walker for the TWO FIXED names maintenance/application.bin.
// No allocation, libc filesystem, writes or device registers. Sector read is
// supplied by the caller. The current caller still uses the live NuttX driver.
class Fat32ImageMap
{
public:

	using Reader = bool (*)(void *, uint32_t, uint8_t *);
	static constexpr unsigned MaxSectors = 3840;
	Fat32ImageMap(Reader read, void *context, uint64_t sectors) : _read(read), _context(context),
		_device_sectors(sectors) {}
	bool build(uint32_t expected_size)
	{
		_count = 0;

		if (expected_size < 32 || expected_size > MaxSectors * 512 || !_device_sectors || _device_sectors > UINT32_MAX
		    || !fetch(0)) { return false; }

		uint32_t part_size = _device_sectors;
		_start = 0;

		if (!boot_signature()) { return false; }

		// Accept superfloppy FAT32 or exactly one FAT32 MBR partition, never GPT.
		if (get(_buffer + 11, 2) != 512 || get(_buffer + 17, 2) != 0 || get(_buffer + 22, 2) != 0) {
			unsigned matches = 0;

			for (unsigned i = 0; i < 4; ++i) {
				const uint8_t *entry = _buffer + 446 + 16 * i;

				if (entry[4] == 0x0b || entry[4] == 0x0c) {
					_start = get(entry + 8, 4); part_size = get(entry + 12, 4); ++matches;
				}
			}

			if (matches != 1 || !_start || !part_size || uint64_t(_start) + part_size > _device_sectors || !fetch(_start)) { return false; }
		}

		if (!boot_signature() || get(_buffer + 11, 2) != 512 || get(_buffer + 17, 2) != 0
		    || get(_buffer + 19, 2) != 0 || get(_buffer + 22, 2) != 0 || get(_buffer + 42, 2) != 0) { return false; }

		_spc = _buffer[13];
		const uint32_t reserved = get(_buffer + 14, 2), fats = _buffer[16], total = get(_buffer + 32, 4);
		const uint32_t fat_size = get(_buffer + 36, 4), flags = get(_buffer + 40, 2);
		const uint32_t root = get(_buffer + 44, 4);
		const uint32_t active = (flags & 0x80) ? flags & 0xf : 0;

		if (!_spc || _spc > 128 || (_spc & (_spc - 1)) || !reserved || !fat_size || !fats || fats > 2
		    || active >= fats || total > part_size || uint64_t(reserved) + uint64_t(fats) * fat_size >= total) { return false; }

		const uint32_t overhead = reserved + fats * fat_size;
		_clusters = (total - overhead) / _spc;

		if (_clusters < 65525 || _clusters >= 0x0ffffff5 || uint64_t(fat_size) * 128 < _clusters + 2) { return false; }

		_fat = _start + reserved + active * fat_size;
		_data = _start + overhead;
		_end = uint64_t(_start) + total;

		if (_end > _device_sectors || !cluster_valid(root)) { return false; }

		uint32_t directory, file, size;

		if (!find(root, "maintenance", true, directory, size)
		    || !find(directory, "application.bin", false, file, size) || size != expected_size) { return false; }

		uint32_t remaining = (size + 511) / 512;

		while (remaining) {
			if (!cluster_valid(file)) { return false; }

			const uint64_t first = uint64_t(_data) + uint64_t(file - 2) * _spc;

			if (first + _spc > _end) { return false; }

			for (unsigned i = 0; i < _count; ++i) { if (_sectors[i] == first) { return false; } }

			for (unsigned i = 0; i < _spc && remaining; ++i) { _sectors[_count++] = first + i; --remaining; }

			uint32_t next;

			if (!next_cluster(file, next)) { return false; }

			if (remaining) { file = next; }

			else if (next < 0x0ffffff8) { return false; } // fail closed on preallocated/long chains
		}

		return true;
	}
	unsigned count() const { return _count; }
	const uint32_t *sectors() const { return _sectors; }

private:

	bool fetch(uint32_t sector) { return sector < _device_sectors && _read(_context, sector, _buffer); }
	bool boot_signature() const { return _buffer[510] == 0x55 && _buffer[511] == 0xaa; }
	bool cluster_valid(uint32_t c) const { return c >= 2 && c < _clusters + 2; }
	bool next_cluster(uint32_t c, uint32_t &next)
	{
		if (!cluster_valid(c) || !fetch(_fat + c / 128)) { return false; }

		next = get(_buffer + (c % 128) * 4, 4) & 0x0fffffff;
		return true;
	}
	static char lower(char c) { return c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c; }
	static bool same(const char *a, const char *b)
	{
		while (*a && *b && lower(*a) == lower(*b)) { ++a; ++b; }

		return !*a && !*b;
	}
	bool find(uint32_t cluster, const char *wanted, bool directory, uint32_t &found, uint32_t &size)
	{
		char lfn[27] {};
		unsigned expected = 0, checksum = 0, budget = 256;

		while (cluster_valid(cluster) && budget) {
			const uint64_t first = uint64_t(_data) + uint64_t(cluster - 2) * _spc;

			if (first + _spc > _end) { return false; }

			for (unsigned sector = 0; sector < _spc; ++sector) {
				if (!budget || !fetch(first + sector)) { return false; }

				--budget;

				for (unsigned offset = 0; offset < 512; offset += 32) {
					const uint8_t *e = _buffer + offset;

					if (e[0] == 0) { return false; }

					if (e[0] == 0xe5) { expected = 0; lfn[0] = 0; continue; }

					if (e[11] == 0x0f) {
						const unsigned ordinal = e[0] & 0x1f;

						if (e[0] & 0x40) { expected = ordinal; checksum = e[13]; memset(lfn, 0, sizeof(lfn)); }

						if (!expected || expected > 2 || (e[0] & 0xa0) || ordinal != expected || checksum != e[13] || e[12] || get(e + 26, 2)) {
							expected = 0; lfn[0] = 0; continue;
						}

						const unsigned slots[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
						bool valid = true;

						for (unsigned i = 0; i < 13; ++i) {
							unsigned c = get(e + slots[i], 2);

							if (c == 0xffff) { c = 0; }

							if (c > 127 || c == '/' || c == '\\') { valid = false; }

							lfn[(ordinal - 1) * 13 + i] = c;
						}

						--expected;

						if (!valid) { expected = 0; lfn[0] = 0; }

						continue;
					}

					uint8_t sum = 0;

					for (unsigned i = 0; i < 11; ++i) { sum = uint8_t((sum >> 1) | (sum << 7)) + e[i]; }

					char short_name[13] {};
					unsigned n = 0;

					for (unsigned i = 0; i < 8 && e[i] != ' '; ++i) { short_name[n++] = e[i]; }

					if (e[8] != ' ') { short_name[n++] = '.'; }

					for (unsigned i = 8; i < 11 && e[i] != ' '; ++i) { short_name[n++] = e[i]; }

					const bool match = same(short_name, wanted) || (!expected && lfn[0] && sum == checksum && same(lfn, wanted));
					expected = 0; lfn[0] = 0;

					if (match && !(e[11] & 8) && bool(e[11] & 0x10) == directory) {
						found = (get(e + 20, 2) << 16) | get(e + 26, 2); size = get(e + 28, 4);
						return cluster_valid(found);
					}
				}
			}

			uint32_t next;

			if (!next_cluster(cluster, next)) { return false; }

			cluster = next;
		}

		return false;
	}
	Reader _read;
	void *_context;
	uint64_t _device_sectors;
	uint32_t _start{}, _fat{}, _data{}, _clusters{}, _spc{}, _count{};
	uint64_t _end{};
	uint32_t _sectors[MaxSectors] {};
	uint8_t _buffer[512] {};
};
}
