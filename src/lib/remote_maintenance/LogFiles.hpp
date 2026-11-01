#pragma once
#include <pthread.h>
#include <stdint.h>
#include <string.h>

namespace remote_maintenance
{
// The writer registers BEFORE open and unregisters only AFTER successful close.
// No filesystem work is performed under this mutex. An overflow fails closed.
class LogFiles
{
public:

	void opening(const void *owner, const char *path)
	{
		pthread_mutex_lock(&_mutex);
		++_generation;
		bool found = false;

		for (auto &entry : _entries) {
			if (!entry.owner || entry.owner == owner) {
				entry.owner = owner;

				if (strlen(path) >= sizeof(entry.path)) { _invalid = true; }

				strncpy(entry.path, path, sizeof(entry.path) - 1);
				found = true;
				break;
			}
		}

		_invalid |= !found || _generation == 0;
		pthread_mutex_unlock(&_mutex);
	}

	void closed(const void *owner)
	{
		pthread_mutex_lock(&_mutex);

		for (auto &entry : _entries) { if (entry.owner == owner) { entry.owner = nullptr; } }

		pthread_mutex_unlock(&_mutex);
	}

	bool readable(const char *path, uint32_t &generation)
	{
		pthread_mutex_lock(&_mutex);
		bool readable = !_invalid;
		generation = _generation;

		for (const auto &entry : _entries) {
			if (entry.owner && strcmp(entry.path, path) == 0) { readable = false; }
		}

		pthread_mutex_unlock(&_mutex);
		return readable;
	}

private:

	struct Entry { const void *owner{nullptr}; char path[128] {}; };
	pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER;
	Entry _entries[4] {};
	uint32_t _generation{1};
	bool _invalid{false};
};

inline LogFiles &log_files()
{
	static LogFiles instance;
	return instance;
}
}
