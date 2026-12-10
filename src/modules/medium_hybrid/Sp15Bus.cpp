// SPDX-License-Identifier: BSD-3-Clause
#include "Sp15Bus.hpp"
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/ioctl.h>
#ifdef __PX4_NUTTX
#include <nuttx/serial/tioctl.h>
#endif

namespace medium
{
Sp15Bus::~Sp15Bus()
{
#ifdef __PX4_NUTTX
	if (_uart.f_inode) {
		if (_single_wire) {
			file_ioctl(&_uart, TIOCSSINGLEWIRE, 0UL);
		}

		file_close(&_uart);
	}

#else
	if (_fd >= 0) {
		::close(_fd);
	}

#endif
}

bool Sp15Bus::openPort(const char *port, int left, int right, bool single_wire)
{
	if (left < 0 || left > 254 || right < 0 || right > 254 || left == right) {
		return false;
	}

	const int flags = O_RDWR | O_NOCTTY | O_NONBLOCK;
	termios config{};
#ifdef __PX4_NUTTX

	if (_uart.f_inode || file_open(&_uart, port, flags, 0) < 0
	    || file_ioctl(&_uart, TCGETS, reinterpret_cast<unsigned long>(&config)) < 0) {
		return false;
	}

#else

	if (_fd >= 0 || single_wire) {
		return false;
	}

	_fd = ::open(port, flags);

	if (_fd < 0 || tcgetattr(_fd, &config) != 0) {
		return false;
	}

#endif
	cfmakeraw(&config);
	config.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
	config.c_cflag |= CS8 | CREAD | CLOCAL;

	if (cfsetispeed(&config, B115200) || cfsetospeed(&config, B115200)) {
		return false;
	}

#ifdef __PX4_NUTTX

	if (file_ioctl(&_uart, TCSETS, reinterpret_cast<unsigned long>(&config)) < 0) {
		return false;
	}

	if (single_wire && file_ioctl(&_uart, TIOCSSINGLEWIRE,
				      static_cast<unsigned long>(SER_SINGLEWIRE_ENABLED | SER_SINGLEWIRE_PULLUP)) < 0) {
		return false;
	}

	_single_wire = single_wire;

	if (file_ioctl(&_uart, TCFLSH, static_cast<unsigned long>(TCIOFLUSH)) < 0) {
		return false;
	}

#else

	if (tcsetattr(_fd, TCSANOW, &config) != 0 || tcflush(_fd, TCIOFLUSH) != 0) {
		return false;
	}

#endif
	_id[0] = left;
	_id[1] = right;
	return true;
}

bool Sp15Bus::send(const char *data, size_t size)
{
#ifdef __PX4_NUTTX
	const ssize_t written = file_write(&_uart, data, size);
#else
	const ssize_t written = ::write(_fd, data, size);
#endif
	const bool ok = written == static_cast<ssize_t>(size);

	if (!ok) {
		++_diag.tx_errors;
	}

	return ok;
}

void Sp15Bus::receive(char ch, uint64_t now)
{
	if (ch == '#') {
		_length = 0;

	} else if (_length == 0) {
		return;
	}

	if (_length >= sizeof(_frame)) {
		_length = 0;
		return;
	}

	_frame[_length++] = ch;

	if (ch != '!') {
		return;
	}

	++_diag.frames;

	for (size_t i = 0; i < _length; ++i) {
		_diag.last_frame[i] = _frame[i] >= ' ' && _frame[i] <= '~' ? _frame[i] : '.';
	}

	_diag.last_frame[_length] = '\0';

	if (_length == 9 && (memcmp(_frame + 4, "PRAD!", 5) == 0 || memcmp(_frame + 4, "PMOD!", 5) == 0)) {
		++_diag.echoes;
	}

	const bool reply_frame = _length == 10 && _frame[4] == 'P';
	_length = 0;

	if (!reply_frame || _pending < 0) {
		return;
	}

	int id = 0;

	for (int i = 1; i < 4; ++i) {
		if (_frame[i] < '0' || _frame[i] > '9') {
			return;
		}

		id = id * 10 + _frame[i] - '0';
	}

	if (id != _id[_pending]) {
		return;
	}

	int value = 0;

	if (_query_mode) {
		if (_frame[5] != 'M' || _frame[6] != 'O' || _frame[7] != 'D' || _frame[8] < '1' || _frame[8] > '8') {
			return;
		}

		value = _frame[8] - '0';

	} else {
		for (int i = 5; i < 9; ++i) {
			if (_frame[i] < '0' || _frame[i] > '9') {
				return;
			}

			value = value * 10 + _frame[i] - '0';
		}

		if (value < 500 || value > 2500) {
			return;
		}

	}

	if (now - _last_query >= 20000) {
		++_diag.late;
		return;
	}

	if (_query_mode) {
		feedback.mode[_pending] = value;
		feedback.mode_time[_pending] = now;
		++_diag.modes;

	} else {
		feedback.position[_pending] = value;
		feedback.time[_pending] = now;
		++_diag.positions;
	}

	_reply_received = true;
	_pending = -1;
}

bool Sp15Bus::poll(uint64_t now)
{
	char data[64];
#ifdef __PX4_NUTTX
	const ssize_t received = file_read(&_uart, data, sizeof(data));
	const int read_error = received < 0 ? -received : 0;
#else
	const ssize_t received = ::read(_fd, data, sizeof(data));
	const int read_error = received < 0 ? errno : 0;
#endif

	if (received > 0) {
		_diag.rx_bytes += static_cast<unsigned>(received);

	} else if (read_error && read_error != EAGAIN && read_error != EWOULDBLOCK && read_error != EINTR) {
		++_diag.rx_errors;
	}

	for (ssize_t i = 0; i < received; ++i) {
		receive(data[i], now);
	}

	// Use the next slot early only after a valid reply. A slow reply keeps the full 20 ms window.
	const unsigned interval = _position_priority && _reply_received && _stop_side >= 2 ? 10000 : 20000;
	if (now - _last_query < interval) {
		return true;
	}

	_reply_received = false;
	if (_stop_side < 2) {
		char command[16];
		const int n = snprintf(command, sizeof(command), "#%03dPDST!", _id[_stop_side]);
		_last_query = now;
		if (!send(command, n)) { return false; }
		++_stop_side;
		return true;
	}

	if (_move_mask) {
		char outgoing[40];
		size_t size = 0;
		for (unsigned i = 0; i < 2; ++i) {
			if (_move_mask & (1u << i)) {
				size += snprintf(outgoing + size, sizeof(outgoing) - size, "#%03dP%04dT%04d!",
						 _id[i], _move_target[i], _move_ms[i]);
			}
		}
		const bool ok = send(outgoing, size);
		_move_mask = 0;
		_pending = -1;
		_last_query = now;
		return ok;
	}

	char query[12];
	// Moving manually: position gaps are <=60 ms without command slots, modes <=160 ms.
	static constexpr unsigned position_sides[] {0, 1, 0, 0, 1, 0, 1, 1};
	const unsigned side = _position_priority ? position_sides[_slot] : _slot % 2;
	_query_mode = _position_priority ? (_slot == 3 || _slot == 7) : _slot >= 2;
	const int n = snprintf(query, sizeof(query), "#%03d%s!", _id[side], _query_mode ? "PMOD" : "PRAD");
	_pending = send(query, n) ? static_cast<int>(side) : -1;

	if (_pending >= 0) {
		++_diag.queries;
	}

	_last_query = now;
	_slot = (_slot + 1) % (_position_priority ? 8 : 4);
	return true;
}

bool Sp15Bus::move(const int (&target)[2], int travel_ms)
{
	if (travel_ms < 100 || travel_ms > 9000 || target[0] < 500 || target[0] > 2500
	    || target[1] < 500 || target[1] > 2500 || _stop_side < 2) {
		return false;
	}

	// Send in the next bus slot so neither command collides with a query reply.
	return moveOne(0, target[0], travel_ms) && moveOne(1, target[1], travel_ms);
}

bool Sp15Bus::moveOne(unsigned side, int target, int travel_ms)
{
	if (side > 1 || target < 500 || target > 2500 || travel_ms < 100 || travel_ms > 9000 || _stop_side < 2) {
		return false;
	}
	_pending = -1;
	_move_target[side] = target;
	_move_ms[side] = travel_ms;
	_move_mask |= 1u << side;
	return true;
}

void Sp15Bus::stop()
{
	_pending = -1;
	_move_mask = 0;
	_stop_side = 0;
}

bool Sp15Bus::stopPending(uint64_t now) const
{
	return _stop_side < 2 || now - _last_query < 20000;
}
}
