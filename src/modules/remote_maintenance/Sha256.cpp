#include "Sha256.hpp"
#include <unistd.h>
#include <string.h>
#include <errno.h>
#define MAVLINK_HELPER static inline
#include <mavlink_sha256.h>

namespace remote_maintenance
{
static void finish(mavlink_sha256_ctx &ctx, uint8_t digest[32])
{
	uint8_t unused[6];
	mavlink_sha256_final_48(&ctx, unused);

	// final_48 truncates the output, not the SHA-256 compression state.
	for (unsigned i = 0; i < 8; ++i) {
		for (unsigned j = 0; j < 4; ++j) {
			digest[i * 4 + j] = ctx.counter[i] >> (24 - 8 * j);
		}
	}
}

void sha256(const void *data, size_t length, uint8_t digest[32])
{
	mavlink_sha256_ctx ctx;
	mavlink_sha256_init(&ctx);
	mavlink_sha256_update(&ctx, data, length);
	finish(ctx, digest);
}

void hmac(const uint8_t key[32], const void *a, size_t na, const void *b, size_t nb, uint8_t digest[32])
{
	uint8_t pad[64];
	memset(pad, 0x36, sizeof(pad));

	for (unsigned i = 0; i < 32; ++i) { pad[i] ^= key[i]; }

	mavlink_sha256_ctx ctx;
	mavlink_sha256_init(&ctx);
	mavlink_sha256_update(&ctx, pad, sizeof(pad));
	mavlink_sha256_update(&ctx, a, na);
	mavlink_sha256_update(&ctx, b, nb);
	finish(ctx, digest);
	memset(pad, 0x5c, sizeof(pad));

	for (unsigned i = 0; i < 32; ++i) { pad[i] ^= key[i]; }

	mavlink_sha256_init(&ctx);
	mavlink_sha256_update(&ctx, pad, sizeof(pad));
	mavlink_sha256_update(&ctx, digest, 32);
	finish(ctx, digest);
}

bool equal(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t diff = 0;

	for (size_t i = 0; i < n; ++i) { diff |= a[i] ^ b[i]; }

	return diff == 0;
}

int hash_file(int fd, uint8_t digest[32], bool (*permit)())
{
	mavlink_sha256_ctx ctx;
	mavlink_sha256_init(&ctx);
	uint8_t buffer[1024];

	if (lseek(fd, 0, SEEK_SET) != 0) { return -EIO; }

	for (;;) {
		if (!permit()) { return -ECANCELED; }

		ssize_t n = read(fd, buffer, sizeof(buffer));

		if (n < 0) { return -EIO; }

		if (n == 0) { break; }

		mavlink_sha256_update(&ctx, buffer, n);
		usleep(8000); // <=128 KiB/s, including the full-file identity pass.
	}

	finish(ctx, digest);
	return 0;
}

int hash_sectors(bool (*read)(void *, uint32_t, uint8_t *), void *context,
		 const uint32_t *sectors, unsigned count, uint32_t size, uint8_t digest[32])
{
	if (!size || size > 1966080 || count != (size + 511u) / 512u) { return -EINVAL; }

	mavlink_sha256_ctx ctx;
	mavlink_sha256_init(&ctx);
	uint8_t buffer[512];

	for (unsigned i = 0; i < count; ++i) {
		if (!read(context, sectors[i], buffer)) { return -EIO; }

		const unsigned n = size > 512 ? 512 : size;
		mavlink_sha256_update(&ctx, buffer, n);
		size -= n;

		if (i & 1) { usleep(8000); }
	}

	finish(ctx, digest);
	return 0;
}
}
