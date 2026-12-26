# SPDX-License-Identifier: GPL-2.0-only

obj-m := tcp_cubo.o
tcp_cubo-y := src/tcp_cubo.o src/cubo_core.o

ccflags-y := -I$(src)/include -Wall -Wextra
ifndef CUBO_VERSION
CUBO_VERSION := $(shell sed -n 's/^VERSION[[:space:]]*:=[[:space:]]*//p; s/^VERSION[[:space:]]*=[[:space:]]*//p' "$(src)/Makefile" | head -n 1)
endif
ifeq ($(strip $(CUBO_VERSION)),)
$(error Missing CUBO version in $(src)/Makefile)
endif
ccflags-y += -DCUBO_VERSION=\"$(CUBO_VERSION)\"

# Probe target kernel tcp_congestion_ops ABI directly from net/tcp.h so distro
# backports and 7.0 vs 7.1+ transitions build without version-number guesswork.
CUBO_ISYS_DIRS := $(shell printf '%s\n' $(LINUXINCLUDE) | awk '/^-isystem$$/{if (getline > 0) print; next} /^-isystem/{print substr($$0, 9)}')
CUBO_INC_CANDS := $(patsubst -I%,%,$(filter -I%,$(LINUXINCLUDE))) $(CUBO_ISYS_DIRS) $(srctree)/include $(objtree)/include
CUBO_TCP_H := $(firstword $(wildcard $(addsuffix /net/tcp.h,$(CUBO_INC_CANDS))))

ifeq ($(CUBO_TCP_H),)
ifeq ($(filter clean%,$(MAKECMDGOALS)),)
$(error Could not locate net/tcp.h in $(CUBO_INC_CANDS) for Cubo ABI probing)
endif
else
ccflags-y += -DCUBO_KBUILD_PROBED=1
ifeq ($(shell grep -qE '\*cwnd_event_tx_start' "$(CUBO_TCP_H)" && echo 1),1)
ccflags-y += -DCUBO_HAVE_CWND_EVENT_TX_START=1
else
ccflags-y += -DCUBO_HAVE_CWND_EVENT_TX_START=0
endif
ifeq ($(shell tr '\n' ' ' < "$(CUBO_TCP_H)" | grep -qE '\*cong_control[^;]*u32[^;]*rate_sample' && echo 1),1)
ccflags-y += -DCUBO_HAVE_CONG_CONTROL_FLAGS=1
else
ccflags-y += -DCUBO_HAVE_CONG_CONTROL_FLAGS=0
endif
ifeq ($(shell grep -qw "tcp_snd_cwnd_set" "$(CUBO_TCP_H)" && echo 1),1)
ccflags-y += -DCUBO_HAVE_TCP_SND_CWND=1
else
ccflags-y += -DCUBO_HAVE_TCP_SND_CWND=0
endif
endif
