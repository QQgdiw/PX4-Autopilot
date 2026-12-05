#!/bin/sh
# Run from the configured NuttX source directory before refreshing context.
if [ -f include/nuttx/config.h ] || [ -f libs/libc/libc.a ]; then
	exec make --no-print-directory --silent clean
fi
