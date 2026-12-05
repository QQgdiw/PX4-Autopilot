// SPDX-License-Identifier: BSD-3-Clause
// Linux host regression using the firmware UART implementation and a pseudo terminal.
#include "../Sp15Bus.hpp"
#include "../MotorRouting.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <pty.h>
#include <string>
#include <unistd.h>

using namespace medium;

static const Calibration calibration{{800, 2200}, {2200, 800}, 20, 1000};

static void sample(Feedback &f, uint64_t t, int left, int right)
{
	f.position[0] = left;
	f.position[1] = right;

	for (int i = 0; i < 2; ++i) {
		f.time[i] = f.mode_time[i] = t;
		f.mode[i] = 1;
	}
}

static void testState()
{
	Feedback f{};
	ArmState s;
	Calibration invalid = calibration;
	invalid.air[0] = -1;
	sample(f, 100000, 800, 2200);
	assert(!s.request(Shape::Ground, invalid, f, 100000, true));
	assert(!s.request(Shape::Ground, calibration, f, 100000, false));
	s.observe(calibration, f, 100000, true);
	s.observe(calibration, f, 170000, true);
	assert(s.shape == Shape::Unknown); // Re-reading one sample cannot confirm.
	sample(f, 180000, 800, 2200);
	s.observe(calibration, f, 180000, true);
	assert(s.shape == Shape::Air);
	s.observe(calibration, f, 510000, false);
	assert(s.shape == Shape::Air); // Airborne feedback loss.
	sample(f, 520000, 800, 2200);
	assert(!s.request(Shape::Ground, calibration, f, 520000, false));
	assert(s.request(Shape::Ground, calibration, f, 520000, true));
	assert(!s.request(Shape::Air, calibration, f, 520000, true));
	sample(f, 600000, 2200, 2200);
	s.observe(calibration, f, 600000, true);
	assert(s.shape == Shape::Moving);
	sample(f, 700000, 2200, 800);
	s.observe(calibration, f, 700000, true);
	sample(f, 790000, 2200, 800);
	s.observe(calibration, f, 790000, true);
	assert(s.shape == Shape::Moving); // Both arrived before the motion interval.
	sample(f, 1540000, 2200, 800);
	s.observe(calibration, f, 1540000, true);
	assert(s.shape == Shape::Ground);
	s.observe(calibration, f, 1840000, false);
	assert(s.shape == Shape::Unknown); // Wheels stop on lost confirmation.
	sample(f, 2000000, 2200, 800);
	f.mode[1] = 5;
	assert(!s.request(Shape::Air, calibration, f, 2000000, true));
	f.mode[1] = 2;
	assert(s.request(Shape::Air, calibration, f, 2000000, true));
	sample(f, 4600000, 1250, 900);
	s.observe(calibration, f, 4600000, true);
	assert(s.shape == Shape::Fault && s.fault == Fault::Timeout);
	assert(!s.request(Shape::Ground, calibration, f, 4600000, true));

	ArmState interrupted;
	assert(interrupted.request(Shape::Air, calibration, f, 4600000, true));
	interrupted.observe(calibration, f, 4900000, true);
	assert(interrupted.shape == Shape::Fault && interrupted.fault == Fault::Feedback);
}

static void reply(int fd, const char *data)
{
	assert(write(fd, data, strlen(data)) == static_cast<ssize_t>(strlen(data)));
}

static void expectFrame(int fd, const char *expected)
{
	char buf[80];
	ssize_t n = read(fd, buf, sizeof(buf));
	assert(n > 0 && std::string(buf, static_cast<size_t>(n)) == expected);
}

static void testBus()
{
	int master, slave;
	char tty[128];
	assert(openpty(&master, &slave, tty, nullptr, nullptr) == 0);
	assert(fcntl(master, F_SETFL, O_NONBLOCK) == 0);
	Sp15Bus bus;
	assert(!bus.openPort(tty, 1, 1, false));
	assert(!bus.openPort(tty, 255, 2, false));
	assert(bus.openPort(tty, 1, 2, false));
	assert(bus.poll(20000));
	expectFrame(master, "#001PRAD!");
	reply(master, "bad#002P0800!#001P9999!#001P08");
	assert(bus.poll(25000));
	assert(!bus.feedback.time[0]);
	reply(master, "00!");
	assert(bus.poll(30000));
	assert(bus.feedback.position[0] == 800 && bus.feedback.time[0] == 30000);
	assert(bus.poll(40000));
	expectFrame(master, "#002PRAD!");
	reply(master, "#002P2200!");
	assert(bus.poll(45000));
	assert(bus.feedback.position[1] == 2200);
	assert(bus.poll(60000));
	expectFrame(master, "#001PMOD!");
	reply(master, "#001PMOD!#001PMOD1!");
	assert(bus.poll(65000));
	assert(bus.poll(80000));
	expectFrame(master, "#002PMOD!");
	reply(master, "#002PMOD2!");
	assert(bus.poll(85000));
	assert(bus.feedback.fresh(85000) && bus.feedback.positionMode(85000));

	assert(bus.move(calibration.ground, 1000));
	assert(bus.poll(90000)); // No write in the pending reply slot.
	char ch;
	assert(read(master, &ch, 1) == -1);
	assert(bus.poll(100000));
	expectFrame(master, "#001P2200T1000!#002P0800T1000!");
	assert(bus.move(calibration.air, 1000));
	bus.stop(); // Cancels a not-yet-sent move. Stop replies have separate slots.
	assert(bus.poll(120000));
	expectFrame(master, "#001PDST!");
	assert(bus.poll(140000));
	expectFrame(master, "#002PDST!");
	assert(!bus.stopPending(160000));
	assert(bus.poll(160000));
	expectFrame(master, "#001PRAD!");
	reply(master, "#001P1500!");
	assert(bus.poll(185000)); // Late response cannot refresh position.
	assert(bus.feedback.time[0] == 30000);
	const auto &diag = bus.diagnostics();
	expectFrame(master, "#002PRAD!");
	assert(diag.queries == 6 && diag.tx_errors == 0 && diag.rx_errors == 0 && diag.rx_bytes > 0);
	assert(diag.positions == 2 && diag.modes == 2 && diag.echoes == 1 && diag.late == 1);
	assert(diag.frames == 8 && strcmp(diag.last_frame, "#001P1500!") == 0);
	close(master);
	close(slave);
}

static void testMotors()
{
	actuator_motors_s flight{}, ground{};
	flight.timestamp = ground.timestamp = 145000;
	flight.timestamp_sample = 143000;
	ground.timestamp_sample = 144000;
	flight.control[0] = .1f;
	flight.control[1] = .2f;
	flight.control[2] = .3f;
	flight.control[3] = .4f;
	ground.control[0] = -.7f;
	ground.control[1] = .6f;
	const auto air = routeMotors(Shape::Air, true, 150000, 140000, flight, ground);
	const auto land = routeMotors(Shape::Ground, true, 150000, 140000, flight, ground);
	assert(air.timestamp_sample == flight.timestamp_sample && land.timestamp_sample == ground.timestamp_sample);

	for (int i = 0; i < 12; ++i) {
		if (i < 4) {
			assert(air.control[i] == flight.control[i]);

		} else {
			assert(std::isnan(air.control[i]));
		}

		if (i == 4 || i == 6) {
			assert(land.control[i] == ground.control[1]);

		} else if (i == 5 || i == 7) {
			assert(land.control[i] == ground.control[0]);

		} else {
			assert(std::isnan(land.control[i]));
		}
	}

	const actuator_motors_s inhibited[] = {
		routeMotors(Shape::Unknown, true, 150000, 140000, flight, ground),
		routeMotors(Shape::Fault, true, 150000, 140000, flight, ground),
		routeMotors(Shape::Moving, true, 150000, 140000, flight, ground),
		routeMotors(Shape::Air, false, 150000, 140000, flight, ground),
		routeMotors(Shape::Ground, true, 150000, 145000, flight, ground),
		routeMotors(Shape::Air, true, 250001, 140000, flight, ground),
		routeMotors(Shape::Ground, true, 140001, 140000, flight, ground)
	};

	for (const auto &frame : inhibited) {
		assert(frame.reversible_flags == 0xf0);

		for (float v : frame.control) {
			assert(std::isnan(v));
		}
	}

	assert(air.reversible_flags == 0xf0 && land.reversible_flags == 0xf0);
}

int main()
{
	testState();
	testMotors();
	testBus();
	puts("PASS: arm state, motor routing and SP-15D UART PTY regressions");
}
