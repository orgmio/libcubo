# SPDX-License-Identifier: GPL-2.0-only

KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build
PWD  := $(CURDIR)

CC       ?= gcc
CFLAGS   := -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude
TEST_BIN := tests/test_cubo.out

.PHONY: all module test check install clean

all: module

module:
	@if [ ! -d "$(KDIR)" ]; then \
		echo "Error: kernel build headers not found at $(KDIR)." >&2; \
		echo "Install headers for kernel $(KVER) (e.g. linux-headers) or pass KDIR=/path/to/headers." >&2; \
		exit 1; \
	fi
	$(MAKE) -C "$(KDIR)" M="$(PWD)" modules

$(TEST_BIN): src/cubo_core.c tests/test_cubo.c include/cubo_core.h include/cubo_compat.h
	$(CC) $(CFLAGS) src/cubo_core.c tests/test_cubo.c -o $(TEST_BIN)

test: $(TEST_BIN)
	./$(TEST_BIN)

check: test

install: module
	$(MAKE) -C "$(KDIR)" M="$(PWD)" modules_install
	depmod -a "$(KVER)"

clean:
	@if [ -d "$(KDIR)" ]; then \
		$(MAKE) -C "$(KDIR)" M="$(PWD)" clean; \
	fi
	rm -f $(TEST_BIN) src/*.o src/.*.cmd *.o *.ko *.mod *.mod.c *.mod.o modules.order Module.symvers
	rm -rf .tmp_versions
