/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include "Protocol.hpp"
#include "Sha256.hpp"
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>

namespace remote_maintenance
{
// SD staging only. This class has NO Flash API and cannot install an image.
// Descriptor: AP01, board:u32, base:u32, size:u32, sha256:32, commit:40,
// DDS-contract:u32 (=2), reserved:u32 (=0). All integers little endian.
class ApplicationStage
{
public:

	static constexpr unsigned DescriptorSize = 96;
	static constexpr uint32_t Base = 0x08020000, Capacity = 1966080;
	enum class State : uint32_t { Idle, Receiving, Verified };
	enum class Result { Ok, Invalid, Busy, Io, Mismatch };
	explicit ApplicationStage(const char *root) : _root(root) {}
	~ApplicationStage() { abort(); }
	ApplicationStage(const ApplicationStage &) = delete;
	ApplicationStage &operator=(const ApplicationStage &) = delete;
	bool receiving() const { return _state == State::Receiving; }
	bool verified() const { return _state == State::Verified; }
	const uint8_t *descriptor() const { return _descriptor; }
	static bool descriptor_valid(const uint8_t *d, size_t n)
	{
		if (n != DescriptorSize || memcmp(d, "AP01", 4) || get(d + 4, 4) != 5600
		    || get(d + 8, 4) != Base || get(d + 12, 4) < 32 || get(d + 12, 4) > Capacity
		    || get(d + 88, 4) != 2 || get(d + 92, 4) != 0) { return false; }

		for (unsigned i = 48; i < 88; ++i) {
			if (!((d[i] >= '0' && d[i] <= '9') || (d[i] >= 'a' && d[i] <= 'f'))) { return false; }
		}

		return true;
	}
	static bool vector_valid(const uint8_t *v, uint32_t size)
	{
		const uint32_t sp = get(v, 4), entry = get(v + 4, 4);
		const bool ram = (sp > 0x20000000 && sp <= 0x20020000)
				 || (sp > 0x24000000 && sp <= 0x24080000)
				 || (sp > 0x30000000 && sp <= 0x30048000)
				 || (sp > 0x38000000 && sp <= 0x38010000);
		return ram && (entry & 1) && (entry & ~1u) >= Base && (entry & ~1u) - Base < size;
	}
	Result begin(const uint8_t *descriptor, size_t length)
	{
		if (receiving()) { return Result::Busy; }

		if (!descriptor_valid(descriptor, length)) { return Result::Invalid; }

		char path[160];

		if (!name(path, "application.part")) { return Result::Io; }

		// Delete only this module's fixed partial file. No path arrives on the wire.
		unlink(path);
		_fd = open(path, O_CREAT | O_EXCL | O_RDWR, 0600);

		if (_fd < 0) { return Result::Io; }

		memcpy(_descriptor, descriptor, DescriptorSize);
		_received = 0;
		_state = State::Receiving;
		return Result::Ok;
	}
	Result append(uint32_t offset, const uint8_t *bytes, size_t count)
	{
		if (!receiving() || offset != _received || !count || count > 4088
		    || count > get(_descriptor + 12, 4) - _received) { return Result::Invalid; }

		if (!write_all(_fd, bytes, count)) { abort(); return Result::Io; }

		_received += count;
		return Result::Ok;
	}
	Result verify(bool (*permit)())
	{
		if (!receiving() || _received != get(_descriptor + 12, 4)) { return Result::Invalid; }

		uint8_t digest[32], vector[8];
		struct stat st {};

		if (fsync(_fd) || fstat(_fd, &st) || !S_ISREG(st.st_mode) || st.st_size != static_cast<off_t>(_received)
		    || lseek(_fd, 0, SEEK_SET) != 0 || read(_fd, vector, 8) != 8
		    || lseek(_fd, 0, SEEK_SET) != 0 || hash_file(_fd, digest, permit)) { abort(); return Result::Io; }

		if (!equal(digest, _descriptor + 16, 32) || !vector_valid(vector, _received)) { abort(); return Result::Mismatch; }

		// Publication is manifest-last. A future installer MUST rehash, never
		// treat a file's presence or this session's Verified state as permission.
		if (close(_fd)) { _fd = -1; abort(); return Result::Io; }

		_fd = -1;
		char part[160], image[160], manifest[160];

		if (!name(part, "application.part") || !name(image, "application.bin")
		    || !name(manifest, "application.meta")) { abort(); return Result::Io; }

		unlink(manifest);

		if (rename(part, image)) { abort(); return Result::Io; }

		int meta = open(manifest, O_CREAT | O_EXCL | O_WRONLY, 0600);
		bool ok = meta >= 0 && write_all(meta, _descriptor, DescriptorSize) && fsync(meta) == 0;

		if (meta >= 0 && close(meta)) { ok = false; }

		if (!ok) { unlink(manifest); abort(); return Result::Io; }

		_state = State::Verified;
		return Result::Ok;
	}
	void status(uint8_t out[104]) const
	{
		put(out, static_cast<uint32_t>(_state), 4);
		put(out + 4, _received, 4);
		memcpy(out + 8, _descriptor, DescriptorSize);
	}
	void abort()
	{
		if (_fd >= 0) { close(_fd); _fd = -1; }

		if (receiving()) {
			char path[160];

			if (name(path, "application.part")) { unlink(path); }
		}

		_state = State::Idle;
		_received = 0;
		memset(_descriptor, 0, sizeof(_descriptor));
	}

private:

	static bool write_all(int fd, const uint8_t *p, size_t n)
	{
		while (n) {
			const ssize_t written = write(fd, p, n);

			if (written <= 0) { return false; }

			p += written;
			n -= written;
		}

		return true;
	}
	bool name(char out[160], const char *leaf) const
	{
		int n = snprintf(out, 160, "%s/%s", _root, leaf);
		return n > 0 && n < 160;
	}
	const char *_root;
	int _fd{-1};
	State _state{State::Idle};
	uint32_t _received{0};
	uint8_t _descriptor[DescriptorSize] {};
};
}
