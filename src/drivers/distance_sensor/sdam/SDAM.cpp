// SPDX-License-Identifier: BSD-3-Clause
#include "SdamProtocol.hpp"

#include <drivers/drv_hrt.h>
#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/tasks.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>

using namespace time_literals;

class SDAM final : public ModuleBase
{
public:
	static Descriptor desc;
	static int spawn(int, char **argv)
	{
		desc.task_id = px4_task_spawn_cmd("sdam", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 2200, entry, argv);
		return desc.task_id < 0 ? -errno : 0;
	}

	static int usage(const char *reason = nullptr)
	{
		if (reason) { PX4_WARN("%s", reason); }
		PRINT_MODULE_USAGE_NAME("sdam", "driver");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<device>", "SDAM UART at 921600", false);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int entry(int argc, char **argv)
	{
		return run_trampoline_impl(desc, [](int n, char **v) -> ModuleBase * {
			if (n != 3 || strcmp(v[1], "-d") || strncmp(v[2], "/dev/ttyS", 9)
			    || strlen(v[2]) != 10 || v[2][9] < '0' || v[2][9] > '9') { return nullptr; }
			auto *sensor = new SDAM();
			if (sensor && !sensor->init(v[2])) { delete sensor; return nullptr; }
			return sensor;
		}, argc, argv);
	}

	~SDAM() override { if (_fd >= 0) { ::close(_fd); } }

	void run() override
	{
		hrt_abstime last_frame = 0, last_request = 0;
		while (!should_exit()) {
			const auto now = hrt_absolute_time();
			if ((!last_frame || now - last_frame > 300_ms) && (!last_request || now - last_request >= 500_ms)) {
				last_request = now;
				if (write(_fd, sdam::StartStream, sizeof(sdam::StartStream)) != sizeof(sdam::StartStream)) {
					PX4_WARN("stream request write failed");
				}
			}

			uint8_t bytes[256];
			uint16_t mm{};
			bool received = false;
			// Drain the UART before publishing the most recent complete frame.
			ssize_t n;
			do {
				n = read(_fd, bytes, sizeof(bytes));
				for (ssize_t i = 0; i < n; ++i) {
					if (_parser.feed(bytes[i], mm)) { received = true; }
				}
			} while (n == sizeof(bytes) && !should_exit());

			if (received) {
				last_frame = hrt_absolute_time();
				const bool valid = sdam::inRange(mm);
				_sensor.update(last_frame, valid ? sdam::meters(mm) : NAN, valid ? -1 : 0);
				_last_mm.store(mm);
			}
			_crc_errors.store(_parser.errors);
			px4_usleep(4000);
		}
	}

	int print_status() override
	{
		PX4_INFO("last frame %d mm, CRC errors %u", _last_mm.load(), _crc_errors.load());
		return 0;
	}
private:
	bool init(const char *path)
	{
		_fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
		termios cfg{};
		if (_fd < 0 || tcgetattr(_fd, &cfg)) { PX4_ERR("open %s", path); return false; }
		cfg.c_iflag = cfg.c_oflag = cfg.c_lflag = 0;
		cfg.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
		cfg.c_cflag |= CS8 | CREAD | CLOCAL;
		cfg.c_cc[VMIN] = cfg.c_cc[VTIME] = 0;
		if (cfsetispeed(&cfg, B921600) || cfsetospeed(&cfg, B921600) || tcsetattr(_fd, TCSANOW, &cfg)) {
			PX4_ERR("configure %s", path); return false;
		}
		device::Device::DeviceId id{};
		id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
		id.devid_s.bus = path[9] - '0';
		id.devid_s.devtype = DRV_DIST_DEVTYPE_SDAM;
		_sensor.set_device_id(id.devid);
		_sensor.set_min_distance(sdam::meters(sdam::MinMm));
		_sensor.set_max_distance(sdam::meters(sdam::MaxMm));
		_sensor.set_fov(1.3f * M_DEG_TO_RAD_F);
		return true;
	}
	int _fd{-1};
	sdam::Parser _parser;
	PX4Rangefinder _sensor{0, distance_sensor_s::ROTATION_DOWNWARD_FACING};
	px4::atomic<int> _last_mm{-1};
	px4::atomic<unsigned> _crc_errors{0};
};

ModuleBase::Descriptor SDAM::desc{spawn, [](int, char **) { return usage("unknown command"); }, usage};
extern "C" __EXPORT int sdam_main(int argc, char **argv)
{
	return ModuleBase::main(SDAM::desc, argc, argv);
}
