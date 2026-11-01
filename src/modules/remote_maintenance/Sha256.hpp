#pragma once
#include <stdint.h>
#include <stddef.h>

namespace remote_maintenance
{
// Kept out of the control loop. Reuses PX4's pinned MAVLink SHA-256 primitive.
void sha256(const void *data, size_t length, uint8_t digest[32]);
void hmac(const uint8_t key[32], const void *a, size_t na, const void *b, size_t nb, uint8_t digest[32]);
bool equal(const uint8_t *a, const uint8_t *b, size_t n);
int hash_file(int fd, uint8_t digest[32], bool (*permit)());
}
