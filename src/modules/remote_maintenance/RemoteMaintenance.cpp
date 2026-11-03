/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#include <px4_platform_common/px4_config.h>
#ifndef CONFIG_ARCH_BOARD_ZEROONE_X6
#error Remote maintenance application layout is only defined for ZEROONE_X6
#endif
#include "Sha256.hpp"
#include "Admission.hpp"
#include "Protocol.hpp"
#include "ApplicationStage.hpp"
#include "RamProbe.hpp"
#include "StorageProbe.hpp"
#include <lib/remote_maintenance/Guard.hpp>
#include <lib/remote_maintenance/LogFiles.hpp>
#include <lib/version/version.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/shutdown.h>
#include <parameters/param.h>
#include <drivers/drv_hrt.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/hybrid_vehicle_status.h>
#include <uORB/topics/m2006_motor_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <netinet/in.h>
#include <poll.h>
#include <fcntl.h>
#include <dirent.h>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

namespace remote_maintenance
{
static constexpr unsigned Block = 4096;
static constexpr const char *Root = "/fs/microsd/log";
static constexpr const char *KeyFile = "/fs/microsd/maintenance/key";
static constexpr const char *CounterFile = "/fs/microsd/maintenance/counter";
static px4::atomic<bool> running{false};
static px4::atomic<bool> stopping{false};
static int client = -1;
static char opened_path[128] {};
static uint32_t opened_generation = 0;

enum Operation : uint16_t {
	Info = 1, Prepare = 2, List = 3, Open = 4, Read = 5, Close = 6, Bootloader = 7, Exit = 8,
	StageBegin = 9, StageData = 10, StageVerify = 11, StageStatus = 12, StageAbort = 13, Probe = 14, MapProbe = 15
};
enum Result : uint16_t { Ok = 0, Invalid = 1, Unsafe = 2, Busy = 3, Io = 4, Changed = 5, Unprepared = 6 };

static bool parked()
{
	if (guard().test_recent(hrt_absolute_time() / 1000)) { return false; }

	actuator_armed_s armed{};
	hybrid_vehicle_status_s hybrid{};
	vehicle_land_detected_s land{};
	m2006_motor_status_s wheels{};
	vehicle_status_s vehicle{};
	actuator_motors_s motors{};
	// Only the single maintenance worker calls this function. Reuse subscriptions
	// during the hash pass instead of subscribing/unsubscribing for every chunk.
	static uORB::Subscription a{ORB_ID(actuator_armed)}, h{ORB_ID(hybrid_vehicle_status)}, l{ORB_ID(vehicle_land_detected)};
	static uORB::Subscription w{ORB_ID(m2006_motor_status)}, v{ORB_ID(vehicle_status)}, m{ORB_ID(actuator_motors)};

	if (!a.copy(&armed) || !h.copy(&hybrid) || !l.copy(&land) || !w.copy(&wheels)
	    || !v.copy(&vehicle) || !m.copy(&motors)) { return false; }

	const uint64_t now = hrt_absolute_time();

	if (!admit(now, armed, hybrid, land, wheels, vehicle, motors)) { return false; }

	hx8_servo_status_s gear{};
	hx65_servo_status_s pair{};
	static uORB::Subscription gear_sub{ORB_ID(hx8_servo_status)}, pair_sub{ORB_ID(hx65_servo_status)};

	if (hybrid.actuator_backend != hybrid_vehicle_status_s::ACTUATOR_PWM && !gear_sub.copy(&gear)) { return false; }

	if (hybrid.actuator_backend == hybrid_vehicle_status_s::ACTUATOR_HX65 && !pair_sub.copy(&pair)) { return false; }

	return admit_hx(now, hybrid.actuator_backend, gear, pair);
}

static bool transfer_permitted()
{
	if (stopping.load() || !guard().acknowledged() || !parked()) { return false; }

	pollfd p{client, POLLIN, 0};

	// Any input while hashing is an explicit cancel, including disconnect.
	if (poll(&p, 1, 0) > 0) { return false; }

	uint32_t generation;
	return log_files().readable(opened_path, generation) && generation == opened_generation;
}

static bool stage_permitted()
{
	if (stopping.load() || !guard().acknowledged() || !parked()) { return false; }

	pollfd p{client, POLLIN, 0};
	return poll(&p, 1, 0) == 0; // disconnect, pipelining or any input cancels hashing
}

static Result stage_result(ApplicationStage::Result result)
{
	switch (result) {
	case ApplicationStage::Result::Ok: return Ok;

	case ApplicationStage::Result::Invalid: return Invalid;

	case ApplicationStage::Result::Busy: return Busy;

	case ApplicationStage::Result::Mismatch: return Changed;

	default: return Io;
	}
}

static bool socket_io(int fd, void *buffer, size_t size, bool transmit)
{
	uint8_t *bytes = static_cast<uint8_t *>(buffer);
	const uint64_t deadline = hrt_absolute_time() + 2000000;

	while (size) {
		if (stopping.load() || hrt_absolute_time() >= deadline) { return false; }

		pollfd p{};
		p.fd = fd;
		p.events = transmit ? POLLOUT : POLLIN;

		if (poll(&p, 1, 100) <= 0) { continue; }

		if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { return false; }

		ssize_t n = transmit ? send(fd, bytes, size, 0) : recv(fd, bytes, size, 0);

		if (n < 0 && (errno == EAGAIN || errno == EINTR)) { continue; }

		if (n <= 0) { return false; }

		bytes += n;
		size -= n;
	}

	return true;
}

static bool load_key(uint8_t key[32])
{
	int fd = ::open(KeyFile, O_RDONLY);

	if (fd < 0) { return false; }

	uint8_t data[33];
	const ssize_t n = read(fd, data, sizeof(data));
	::close(fd);

	if (n != 32) { return false; }

	memcpy(key, data, 32);
	return true;
}

static bool next_session(uint64_t &session)
{
	// The counter is provisioned locally, never recreated on missing/corrupt SD.
	// Durability of successful fsync is a provisioning/storage prerequisite.
	int fd = ::open(CounterFile, O_RDWR);

	if (fd < 0) { return false; }

	uint8_t data[17] {};
	bool ok = read(fd, data, sizeof(data)) == 16;
	session = get(data, 8);
	ok = ok && get(data + 8, 8) == ~session && session != UINT64_MAX;

	if (ok) {
		++session;
		put(data, session, 8);
		put(data + 8, ~session, 8);
		ok = lseek(fd, 0, SEEK_SET) == 0 && write(fd, data, 16) == 16 && fsync(fd) == 0;
		uint8_t check[16] {};
		ok = ok && lseek(fd, 0, SEEK_SET) == 0 && read(fd, check, sizeof(check)) == 16
		     && equal(data, check, sizeof(check));
	}

	::close(fd);
	return ok;
}

static bool persistent_lock(int32_t value)
{
	const char *marker = "/fs/microsd/maintenance/locked";

	if (value) {
		int fd = ::open(marker, O_WRONLY | O_CREAT | O_TRUNC, 0600);

		if (fd < 0) { return false; }

		const bool ok = write(fd, "RM01", 4) == 4 && fsync(fd) == 0;
		::close(fd);

		if (!ok) { return false; }
	}

	param_t p = param_find("RM_LOCK");

	if (p == PARAM_INVALID || param_set(p, &value) || param_save_default(true)) { return false; }

	if (!value && unlink(marker) != 0 && errno != ENOENT) { return false; }

	return true;
}

static bool file_info(const char *relative, char path[128], struct stat &st)
{
	if (!safe_path(relative)) { return false; }

	snprintf(path, 128, "%s/%s", Root, relative);
	struct stat root_stat {};

	if (lstat(Root, &root_stat) || !S_ISDIR(root_stat.st_mode)) { return false; }

	char *slash = strrchr(path + strlen(Root) + 1, '/');

	if (slash) {
		*slash = '\0';
		const bool valid = lstat(path, &root_stat) == 0 && S_ISDIR(root_stat.st_mode);
		*slash = '/';

		if (!valid) { return false; }
	}

	return lstat(path, &st) == 0 && S_ISREG(st.st_mode) && st.st_size >= 0;
}

static void file_token(const uint8_t key[32], uint64_t session, const char *relative,
		       const struct stat &st, uint32_t generation, uint8_t token[32])
{
	uint8_t metadata[28];
	put(metadata, session, 8);
	put(metadata + 8, st.st_size, 8);
	put(metadata + 16, st.st_mtime, 8);
	put(metadata + 24, generation, 4);
	hmac(key, metadata, sizeof(metadata), relative, strlen(relative), token);
}

// Paginated traversal: cursor is not a file identifier. Tokens are connection-
// scoped and OPEN returns a full content hash before any resumable data.
static unsigned list_files(uint8_t *out, uint32_t cursor, const uint8_t key[32], uint64_t session)
{
	DIR *root = opendir(Root);

	if (!root) { return 0; }

	unsigned used = 4, index = 0;
	put(out, UINT32_MAX, 4);
	dirent *entry;
	bool full = false;
	bool aborted = false;
	const uint64_t deadline = hrt_absolute_time() + 3000000;
	const auto cancelled = [deadline]() {
		pollfd p{client, POLLIN, 0};
		return stopping.load() || hrt_absolute_time() >= deadline || poll(&p, 1, 0) > 0;
	};

	while (!full && (entry = readdir(root))) {
		if (cancelled()) { aborted = true; break; }

		if (entry->d_name[0] == '.') { continue; }

		char directory[128];

		if (strlen(Root) + strlen(entry->d_name) + 2 > sizeof(directory)) { continue; }

		snprintf(directory, sizeof(directory), "%s/%s", Root, entry->d_name);
		struct stat st {};

		if (lstat(directory, &st) || !S_ISDIR(st.st_mode)) { continue; }

		DIR *sub = opendir(directory);

		if (!sub) { aborted = true; break; }

		dirent *file;

		while ((file = readdir(sub))) {
			if (cancelled()) { aborted = true; break; }

			char relative[104], path[128];

			if (strlen(entry->d_name) + strlen(file->d_name) + 2 > sizeof(relative)) { continue; }

			snprintf(relative, sizeof(relative), "%s/%s", entry->d_name, file->d_name);

			if (!file_info(relative, path, st)) { continue; }

			if (index++ < cursor) { continue; }

			const size_t n = strlen(relative);

			if (used + 42 + n > Block) { put(out, index - 1, 4); full = true; break; }

			uint32_t generation;
			const bool readable = log_files().readable(path, generation);
			file_token(key, session, relative, st, generation, out + used);
			put(out + used + 32, st.st_size, 8);
			out[used + 40] = readable ? 0 : 1;
			out[used + 41] = n;
			memcpy(out + used + 42, relative, n);
			used += 42 + n;
		}

		closedir(sub);

		if (aborted) { break; }
	}

	closedir(root);
	return aborted ? 0 : used;
}

static bool reply(uint8_t header[24], uint8_t *data, unsigned length, const uint8_t key[32], Result result)
{
	put(header + 16, get(header + 16, 2) | 0x8000, 2);
	put(header + 18, result, 2);
	put(header + 20, length, 4);
	uint8_t mac[32];
	hmac(key, header, 24, data, length, mac);
	return socket_io(client, header, 24, true) && socket_io(client, data, length, true)
	       && socket_io(client, mac, 32, true);
}

static void serve(const uint8_t key[32])
{
	uint8_t header[24] {}, mac[32], expected[32], data[Block];
	// Pre-authentication avoids unauthenticated clients writing the SD counter.
	uint8_t hello[36];

	if (!socket_io(client, hello, sizeof(hello), false) || memcmp(hello, "RM01", 4)
	    || !socket_io(client, mac, 32, false)) { return; }

	hmac(key, hello, sizeof(hello), nullptr, 0, expected);

	if (!equal(mac, expected, 32)) { return; }

	uint64_t session;

	if (!next_session(session)) { return; }

	memcpy(header, "RM01", 4);
	put(header + 4, session, 8);
	memcpy(data, hello + 4, 32);

	if (!reply(header, data, 32, key, Ok)) { return; }

	unsigned sequence = 0;
	int file_fd = -1;
	struct stat original {};
	bool prepared = false;
	bool done = false;
	ApplicationStage stage("/fs/microsd/maintenance");

	while (!done && !stopping.load()) {
		if (sequence == UINT32_MAX) { break; }

		if (!socket_io(client, header, 24, false)) { break; }

		const unsigned length = get(header + 20, 4);
		const unsigned op = get(header + 16, 2);

		if (!valid_request(header, session, sequence)) { break; }

		++sequence;

		if (!socket_io(client, data, length, false) || !socket_io(client, mac, 32, false)) { break; }

		hmac(key, header, 24, data, length, expected);

		if (!equal(mac, expected, 32)) { break; }

		unsigned response_length = 0;
		Result result = Ok;
		bool reboot = false;

		if (op == Info && length == 0) {
			response_length = snprintf(reinterpret_cast<char *>(data), Block,
						   "api=1\nboard=5600\napp_base=0x08020000\napp_capacity=1966080\nfirmware=%s\n"
						   "dds=hybrid-rover-v1.16.1-r2\nlock=%u\nparked=%u\nblock=4096\nrate_ceiling=262144\n"
						   "transport=tcp-hmac-sha256\nupdate=ethernet-app-staging-only\n"
						   "app_stage=1\nram_probe=1\nmap_probe=1\napp_install=0\nrecovery=existing-usb-bootloader\n",
						   px4_firmware_version_string(), unsigned(guard().blocked()), unsigned(parked()));

		} else if (op == Prepare && length == 32) {
			// Payload is a unique NX supervisor task-stop receipt, not a user/UI claim.
			// The NX backend must issue it only after fencing ALL task producers.
			bool nonzero = false;

			for (unsigned i = 0; i < 32; ++i) { nonzero |= data[i] != 0; }

			if (file_fd >= 0 || stage.receiving()) { result = Busy; }

			else if (!nonzero || !parked()) { result = Unsafe; }

			else {
				guard().request();
				const uint64_t deadline = hrt_absolute_time() + 1000000;

				while (!guard().acknowledged() && hrt_absolute_time() < deadline) { usleep(10000); }

				if (!guard().acknowledged() || !parked()) { result = Unsafe; }

				else if (!persistent_lock(1)) { result = Io; }

				else { prepared = true; }
			}

		} else if (op == Close && length == 0) {
			if (file_fd >= 0) { ::close(file_fd); file_fd = -1; }

		} else if (op == StageAbort && length == 0) {
			stage.abort(); // always release upload resources, even when safety goes stale

		} else if (!prepared) { result = Unprepared; }

		else if (!guard().acknowledged() || !parked()) { result = Unsafe; }

		else if (op == StageStatus && length == 0) {
			stage.status(data);
			response_length = 104;

		} else if (op == StageBegin) {
			if (file_fd >= 0) { result = Busy; }

			else { result = stage_result(stage.begin(data, length)); }

		} else if (op == StageData && length > 8) {
			if (get(data, 8) > UINT32_MAX) { result = Invalid; }

			else {
				result = stage_result(stage.append(get(data, 8), data + 8, length - 8));

				if (result == Ok) { usleep(16000); } // bounded ~250 KiB/s ceiling
			}

		} else if (op == StageVerify && length == 0) {
			result = stage_result(stage.verify(stage_permitted));

			if (result == Ok) { stage.status(data); response_length = 104; }

		} else if (stage.receiving()) { result = Busy; }

		else if (op == Probe && length == 0) {
			if (file_fd >= 0) { result = Busy; }

			else if (!ram_probe(data)) { result = Io; }

			else { response_length = 64; }

		} else if (op == MapProbe && length == 0) {
			if (file_fd >= 0) { result = Busy; }

			else if (!stage.verified()) { result = Invalid; }

			else {
				StorageProbe storage(stage_permitted);

				if (storage.verify(stage.descriptor(), data)) { response_length = 56; }

				else { result = Io; }
			}

		} else if (op == List && length == 4) {
			response_length = list_files(data, get(data, 4), key, session);

			if (!response_length) { result = Io; }

		} else if (op == Open && length > 32 && length < 136) {
			if (file_fd >= 0) { result = Busy; }

			else {
				char relative[104] {};
				memcpy(relative, data + 32, length - 32);

				if (memchr(relative, 0, length - 32) || !file_info(relative, opened_path, original)) { result = Invalid; }

				else if (!log_files().readable(opened_path, opened_generation)) { result = Busy; }

				else {
					file_token(key, session, relative, original, opened_generation, expected);

					if (!equal(expected, data, 32)) { result = Changed; }

					else {
						file_fd = ::open(opened_path, O_RDONLY);

						if (file_fd < 0 || hash_file(file_fd, data, transfer_permitted)) { result = Io; }

						else { put(data + 32, original.st_size, 8); response_length = 40; }

						if (result != Ok && file_fd >= 0) { ::close(file_fd); file_fd = -1; }
					}
				}
			}

		} else if (op == Read && length == 12 && file_fd >= 0) {
			const uint64_t offset = get(data, 8);
			const unsigned count = get(data + 8, 4);
			struct stat current {};
			uint32_t generation;

			if (!log_files().readable(opened_path, generation) || generation != opened_generation
			    || fstat(file_fd, &current) || current.st_size != original.st_size || current.st_mtime != original.st_mtime) {
				result = Changed;

			} else if (count == 0 || count > Block || offset > uint64_t(original.st_size)
				   || count > uint64_t(original.st_size) - offset) { result = Invalid; }

			else if (lseek(file_fd, offset, SEEK_SET) != off_t(offset) || read(file_fd, data, count) != ssize_t(count)) {
				result = Io;

			} else { response_length = count; usleep(16000); }

		} else if ((op == Bootloader || op == Exit) && length == 32) {
			// NX stores the staged image SHA-256 (Bootloader) or verified health
			// receipt (Exit). Never accept either operation with an open log.
			bool nonzero = false;

			for (unsigned i = 0; i < 32; ++i) { nonzero |= data[i] != 0; }

			if (file_fd >= 0) { result = Busy; }

			else if (!nonzero) { result = Invalid; }

			else if (op == Exit && !persistent_lock(0)) { result = Io; }

			else { reboot = true; }

		} else { result = Invalid; }

		if (reboot) {
			// Check actual scheduler acceptance before ACK; leave its 2 s send
			// budget before reboot. No new session may race an accepted EXIT.
			if (px4_reboot_request(op == Bootloader ? REBOOT_TO_BOOTLOADER : REBOOT_REQUEST, 2500000) != 0) {
				if (op == Exit) { persistent_lock(1); }

				result = Io;
				reboot = false;
			}
		}

		const bool sent = reply(header, data, response_length, key, result);

		if (reboot) { stopping.store(true); }

		done = reboot || !sent;
	}

	if (file_fd >= 0) { ::close(file_fd); }
}

static int worker(int, char **)
{
	uint8_t key[32];
	int32_t port = 15000;
	param_get(param_find("RM_PORT"), &port);

	if (port < 1024 || port > 65535 || !load_key(key)) {
		PX4_ERR("invalid configuration or missing provisioning");
		running.store(false);
		return -1;
	}

	int listener = socket(AF_INET, SOCK_STREAM, 0);
	const int reuse = 1;

	if (listener >= 0) { setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)); }

	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_port = htons(port);
	address.sin_addr.s_addr = INADDR_ANY;

	if (listener < 0 || bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)) || listen(listener, 1)) {
		if (listener >= 0) { ::close(listener); }

		running.store(false);
		return -1;
	}

	while (!stopping.load()) {
		pollfd p{listener, POLLIN, 0};

		if (poll(&p, 1, 200) <= 0) { continue; }

		client = accept(listener, nullptr, nullptr);

		if (client < 0) { continue; }

		fcntl(client, F_SETFL, O_NONBLOCK);
		serve(key);
		::close(client);
		client = -1;
		usleep(1000000); // rate-limit connection/counter churn
	}

	::close(listener);
	memset(key, 0, sizeof(key));
	running.store(false);
	return 0;
}
}

extern "C" __EXPORT int remote_maintenance_main(int argc, char *argv[])
{
	using namespace remote_maintenance;

	if (argc == 2 && strcmp(argv[1], "start") == 0) {
		int32_t enabled = 0;
		param_get(param_find("RM_EN"), &enabled);
		bool expected = false;

		if (enabled != 1 || !running.compare_exchange(&expected, true)) { return -1; }

		stopping.store(false);

		if (px4_task_spawn_cmd("remote_maint", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT - 40,
				       9000, worker, nullptr) < 0) { running.store(false); return -1; }

		return 0;
	}

	if (argc == 2 && strcmp(argv[1], "stop") == 0) { stopping.store(true); return 0; }

	PX4_INFO("running=%u locked=%u acknowledged=%u", unsigned(running.load()),
		 unsigned(guard().blocked()), unsigned(guard().acknowledged()));
	PX4_INFO("usage: remote_maintenance {start|stop|status}; stop does not unlock");
	return 0;
}
