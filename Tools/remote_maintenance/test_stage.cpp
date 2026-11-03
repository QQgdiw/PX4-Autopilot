// SPDX-License-Identifier: BSD-3-Clause
#include "ApplicationStage.hpp"
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <initializer_list>
using namespace remote_maintenance;
static bool yes() { return true; }
static bool no() { return false; }

int main()
{
	char directory[] = "/tmp/px4-stage-test-XXXXXX";
	assert(mkdtemp(directory));
	uint8_t bytes[1000] {}, d[96] {}, status[104] {};
	put(bytes, 0x24018c3a, 4); // actual NuttX vector need not be 8-byte aligned
	put(bytes + 4, ApplicationStage::Base + 9, 4);
	memcpy(d, "AP01", 4); put(d + 4, 5600, 4); put(d + 8, ApplicationStage::Base, 4);
	put(d + 12, sizeof(bytes), 4); sha256(bytes, sizeof(bytes), d + 16);
	memset(d + 48, 'a', 40); put(d + 88, 2, 4);
	using R = ApplicationStage::Result;
	ApplicationStage s(directory);
	assert(ApplicationStage::descriptor_valid(d, sizeof(d)));
	assert(!ApplicationStage::descriptor_valid(d, sizeof(d) - 1));
	assert(s.begin(d, sizeof(d)) == R::Ok);
	assert(s.begin(d, sizeof(d)) == R::Busy);
	assert(s.append(1, bytes, 10) == R::Invalid);
	assert(s.append(0, bytes, 0) == R::Invalid);
	assert(s.append(0, bytes, sizeof(bytes) + 1) == R::Invalid);
	assert(s.verify(yes) == R::Invalid);
	assert(s.append(0, bytes, 500) == R::Ok);
	assert(s.append(0, bytes, 500) == R::Invalid); // no duplicate/replay acceptance
	assert(s.append(500, bytes + 500, 500) == R::Ok);
	assert(s.verify(yes) == R::Ok);
	s.status(status); assert(get(status, 4) == 2 && get(status + 4, 4) == sizeof(bytes));
	assert(!memcmp(status + 8, d, sizeof(d)));
	s.abort(); s.status(status); assert(get(status, 4) == 0);
	// Re-open never promotes an old file to verified/authorized.
	ApplicationStage fresh(directory); fresh.status(status); assert(get(status, 4) == 0);
	assert(s.begin(d, sizeof(d)) == R::Ok);
	assert(s.append(0, bytes, sizeof(bytes)) == R::Ok);
	assert(s.verify(no) == R::Io); assert(!s.receiving());
	assert(s.begin(d, sizeof(d)) == R::Ok);
	bytes[100] ^= 1;
	assert(s.append(0, bytes, sizeof(bytes)) == R::Ok);
	assert(s.verify(yes) == R::Mismatch);
	bytes[100] ^= 1;
	put(bytes + 4, 0x08000001, 4); // matching digest cannot authorize a BOOT vector
	sha256(bytes, sizeof(bytes), d + 16);
	assert(s.begin(d, sizeof(d)) == R::Ok);
	assert(s.append(0, bytes, sizeof(bytes)) == R::Ok);
	assert(s.verify(yes) == R::Mismatch);
	put(d + 8, 0x08000000, 4); assert(s.begin(d, sizeof(d)) == R::Invalid);
	put(d + 8, ApplicationStage::Base, 4);
	put(d + 12, ApplicationStage::Capacity + 1, 4); assert(s.begin(d, sizeof(d)) == R::Invalid);
	put(d + 12, sizeof(bytes), 4); d[92] = 1; assert(s.begin(d, sizeof(d)) == R::Invalid);
	d[92] = 0; d[48] = 'z'; assert(s.begin(d, sizeof(d)) == R::Invalid);
	d[48] = 'a'; put(d + 88, 1, 4); assert(s.begin(d, sizeof(d)) == R::Invalid);
	char path[160];

	for (const char *leaf : {"application.bin", "application.meta", "application.part"}) {
		snprintf(path, sizeof(path), "%s/%s", directory, leaf); unlink(path);
	}
	assert(rmdir(directory) == 0);
	puts("Application staging: bounds, identity, cancellation, restart and BOOT rejection passed; no Flash writes");
}
