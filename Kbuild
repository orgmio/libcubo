# SPDX-License-Identifier: GPL-2.0-only

obj-m := tcp_cubo.o
tcp_cubo-y := src/tcp_cubo.o src/cubo_core.o

ccflags-y := -I$(src)/include -Wall -Wextra
ifdef CUBO_VERSION
ccflags-y += -DCUBO_VERSION=\"$(CUBO_VERSION)\"
endif
