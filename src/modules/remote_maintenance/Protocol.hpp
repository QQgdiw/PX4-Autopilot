#pragma once
#include <stdint.h>
#include <string.h>

namespace remote_maintenance
{
inline void put(uint8_t *p, uint64_t value, unsigned size)
{
	for (unsigned i = 0; i < size; ++i) { p[i] = value >> (i * 8); }
}

inline uint64_t get(const uint8_t *p, unsigned size)
{
	uint64_t value = 0;

	for (unsigned i = 0; i < size; ++i) { value |= uint64_t(p[i]) << (i * 8); }

	return value;
}

inline bool valid_request(const uint8_t header[24], uint64_t session, uint32_t last_sequence)
{
	return memcmp(header, "RM01", 4) == 0 && get(header + 4, 8) == session
	       && last_sequence != UINT32_MAX && get(header + 12, 4) == last_sequence + 1
	       && get(header + 16, 2) >= 1 && get(header + 16, 2) <= 15
	       && get(header + 18, 2) == 0 && get(header + 20, 4) <= 4096;
}

inline bool safe_path(const char *relative)
{
	const size_t length = strlen(relative);

	if (length < 5 || length > 100 || relative[0] == '/' || strstr(relative, "..")
	    || strcmp(relative + length - 4, ".ulg")) { return false; }

	unsigned slashes = 0;

	for (const char *p = relative; *p; ++p) {
		if (*p == '/') {
			if (++slashes > 1 || p == relative || !p[1]) { return false; }

		} else if (!((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z')
			     || (*p >= '0' && *p <= '9') || *p == '_' || *p == '-' || *p == '.')) { return false; }
	}

	return true;
}
}
