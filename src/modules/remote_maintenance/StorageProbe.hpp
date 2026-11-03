/* SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "Fat32ImageMap.hpp"
#include "Sha256.hpp"
#include <nuttx/fs/fs.h>
#include <sys/mount.h>

namespace remote_maintenance
{
class StorageProbe
{
public:

	explicit StorageProbe(bool (*permit)()) : _permit(permit) {}
	~StorageProbe() { if (_inode) { close_blockdriver(_inode); } }
	bool verify(const uint8_t descriptor[96], uint8_t result[56])
	{
		if (!_permit() || open_blockdriver("/dev/mmcsd0", MS_RDONLY, &_inode) < 0) { return false; }

		struct geometry geo {};

		if (!_inode->u.i_bops->geometry || _inode->u.i_bops->geometry(_inode, &geo) < 0
		    || !geo.geo_available || geo.geo_sectorsize != 512 || geo.geo_nsectors <= 0) { return false; }

		_sector_count = geo.geo_nsectors;
		auto *map = new Fat32ImageMap(read_sector, this, _sector_count);

		if (!map) { return false; }

		const uint32_t size = get(descriptor + 12, 4);
		uint8_t digest[32];
		bool ok = map->build(size) && hash_sectors(read_sector, this, map->sectors(), map->count(), size, digest) == 0
			  && equal(digest, descriptor + 16, 32);

		if (ok) {
			put(result, 1, 4);
			put(result + 4, 512, 4);
			put(result + 8, _sector_count, 8);
			put(result + 16, size, 4);
			put(result + 20, map->count(), 4);
			memcpy(result + 24, digest, 32);
		}

		delete map;
		return ok;
	}

private:

	static bool read_sector(void *context, uint32_t sector, uint8_t *out)
	{
		auto &self = *static_cast<StorageProbe *>(context);

		if (sector >= self._sector_count || !self._permit()) { return false; }

		alignas(32) uint8_t block[512];

		if (self._inode->u.i_bops->read(self._inode, block, sector, 1) != 1) { return false; }

		memcpy(out, block, 512);
		usleep(1000);
		return true;
	}
	bool (*_permit)();
	struct inode *_inode {nullptr};
	uint64_t _sector_count{0};
};
}
