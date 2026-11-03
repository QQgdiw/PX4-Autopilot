#include <lib/remote_maintenance/Guard.hpp>
#include <lib/remote_maintenance/LogFiles.hpp>
#include "Sha256.hpp"
#include "Protocol.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <thread>

static void expect_hex(const uint8_t digest[32], const char *expected)
{
	char hex[65];

	for (unsigned i = 0; i < 32; ++i) { snprintf(hex + 2 * i, 3, "%02x", digest[i]); }

	assert(strcmp(hex, expected) == 0);
}

int main()
{
	using namespace remote_maintenance;
	uint8_t digest[32];
	uint8_t header[24] {};
	memcpy(header, "RM01", 4);
	put(header + 4, 12345, 8);
	put(header + 12, 1, 4);
	put(header + 16, 5, 2);
	put(header + 20, 12, 4);
	assert(valid_request(header, 12345, 0));
	put(header + 16, 14, 2); assert(valid_request(header, 12345, 0));
	put(header + 16, 15, 2); assert(valid_request(header, 12345, 0));
	put(header + 16, 16, 2); assert(!valid_request(header, 12345, 0));
	put(header + 16, 5, 2);
	assert(!valid_request(header, 12346, 0));
	assert(!valid_request(header, 12345, 1)); // replay
	assert(!valid_request(header, 12345, UINT32_MAX));
	put(header + 20, 4097, 4); assert(!valid_request(header, 12345, 0));
	put(header + 20, 12, 4);
	put(header + 16, 0x8005, 2); assert(!valid_request(header, 12345, 0)); // reflected response
	put(header + 16, 5, 2);
	put(header + 18, 1, 2); assert(!valid_request(header, 12345, 0));
	assert(safe_path("2026-11-01/12_00_00.ulg"));
	assert(!safe_path("../parameters.ulg"));
	assert(!safe_path("/etc/secret.ulg"));
	assert(!safe_path("a/b/c.ulg"));
	assert(!safe_path("a/file.bin"));
	assert(!safe_path("a\\file.ulg"));
	assert(!safe_path("a/%2e%2e.ulg"));
	assert(!safe_path("a//file.ulg"));
	sha256("", 0, digest);
	expect_hex(digest, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
	sha256("abc", 3, digest);
	expect_hex(digest, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
	uint8_t key[32] {};
	memset(key, 0x0b, 20);
	hmac(key, "Hi ", 3, "There", 5, digest);
	expect_hex(digest, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7");
	uint8_t changed[32];
	memcpy(changed, digest, 32);
	assert(equal(changed, digest, 32));
	changed[31] ^= 1;
	assert(!equal(changed, digest, 32));
	Guard guard;
	assert(!guard.blocked() && !guard.acknowledged());
	assert(!guard.test_recent(100));
	guard.note_test(100);
	assert(guard.test_recent(500));
	assert(!guard.test_recent(1101));
	guard.request();
	guard.acknowledge(Guard::Commander);
	assert(guard.blocked() && !guard.acknowledged());
	std::thread hybrid([&guard] { guard.acknowledge(Guard::Hybrid); });
	hybrid.join();
	guard.request();
	assert(guard.blocked() && guard.acknowledged());
	LogFiles registry;
	uint32_t generation = 0;
	int owner;
	assert(registry.readable("/fs/microsd/log/day/old.ulg", generation));
	const auto initial = generation;
	registry.opening(&owner, "/fs/microsd/log/day/live.ulg");
	assert(!registry.readable("/fs/microsd/log/day/live.ulg", generation));
	assert(registry.readable("/fs/microsd/log/day/old.ulg", generation));
	assert(generation != initial);
	registry.closed(&owner);
	assert(registry.readable("/fs/microsd/log/day/live.ulg", generation));
	char long_path[200];
	memset(long_path, 'a', sizeof(long_path) - 1);
	long_path[199] = 0;
	registry.opening(&owner, long_path);
	assert(!registry.readable("/fs/microsd/log/day/old.ulg", generation));
	puts("SHA-256/HMAC vectors, constant-time equality, sticky guard/ack, log registry: PASS");
}
