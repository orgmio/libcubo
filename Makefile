# SPDX-License-Identifier: GPL-2.0-only

VERSION := 0.2.1
KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build
PWD  := $(CURDIR)

CC       ?= gcc
CFLAGS   := -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude
TEST_BIN := tests/test_cubo.out

DKMS_NAME := libcubo
DKMS_SRC  := /usr/src/$(DKMS_NAME)-$(VERSION)

.PHONY: all module test check install dkms.conf dkms-install dkms-uninstall clean dkms-preflight

all: module

module:
	@if [ ! -d "$(KDIR)" ]; then \
		echo "Error: kernel build headers not found at $(KDIR)." >&2; \
		echo "Install headers for kernel $(KVER) (e.g. linux-headers) or pass KDIR=/path/to/headers." >&2; \
		exit 1; \
	fi
	$(MAKE) -C "$(KDIR)" M="$(PWD)" CUBO_VERSION="$(VERSION)" modules

$(TEST_BIN): src/cubo_core.c tests/test_cubo.c include/cubo_core.h include/cubo_compat.h
	$(CC) $(CFLAGS) src/cubo_core.c tests/test_cubo.c -o $(TEST_BIN)

test: $(TEST_BIN)
	./$(TEST_BIN)

check: test

clean:
	@if [ -d "$(KDIR)" ]; then \
		$(MAKE) -C "$(KDIR)" M="$(PWD)" clean; \
	fi
	rm -f $(TEST_BIN) src/*.o src/.*.cmd *.o *.ko *.mod *.mod.c *.mod.o modules.order Module.symvers
	rm -rf .tmp_versions

install: module
	$(MAKE) -C "$(KDIR)" M="$(PWD)" modules_install
	depmod -a "$(KVER)"

dkms.conf: Makefile
	@printf '%s\n' \
		'PACKAGE_NAME="$(DKMS_NAME)"' \
		'PACKAGE_VERSION="$(VERSION)"' \
		'BUILT_MODULE_NAME[0]="tcp_cubo"' \
		'DEST_MODULE_LOCATION[0]="/updates/dkms"' \
		'AUTOINSTALL="yes"' \
		'MAKE[0]="make KVER=$$kernelver VERSION=$(VERSION) module"' \
		'CLEAN="make KVER=$$kernelver clean"' > $@

dkms-preflight:
	@command -v dkms >/dev/null || { echo "Error: install dkms first." >&2; exit 1; }
	@test -f "$(KDIR)/Makefile" || { echo "Error: install matching kernel headers for $(KVER) (missing $(KDIR)/Makefile)." >&2; exit 1; }

dkms-install: dkms-preflight dkms.conf
	install -d "$(DKMS_SRC)/include" "$(DKMS_SRC)/src"
	install -m 0644 Makefile Kbuild dkms.conf LICENSE README.md "$(DKMS_SRC)/"
	install -m 0644 include/*.h "$(DKMS_SRC)/include/"
	install -m 0644 src/*.c "$(DKMS_SRC)/src/"
	# build automatically registers new versions; --force rebuilds same-version updates.
	dkms build -m "$(DKMS_NAME)" -v "$(VERSION)" -k "$(KVER)" --force
	dkms install -m "$(DKMS_NAME)" -v "$(VERSION)" -k "$(KVER)" --force

dkms-uninstall:
	dkms remove -m "$(DKMS_NAME)" -v "$(VERSION)" --all
	rm -rf "$(DKMS_SRC)"
