# SPDX-License-Identifier: MIT
CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -Werror -std=c99 -D_POSIX_C_SOURCE=200809L
LDLIBS  := -lm -lpthread

TARGETS := fpga_selftest ode_hw_selftest

.PHONY: all clean

all: $(TARGETS)

fpga_selftest: fpga_selftest.c ../common/fpga_filter_regs.h ../driver/od_cma.h
	$(CC) $(CFLAGS) -o $@ fpga_selftest.c

ode_hw_selftest: ode_hw_selftest.c ../common/ode_regs.h ../common/ode_ipc_shm.h ../common/fpga_filter_regs.h ../driver/od_cma.h
	$(CC) $(CFLAGS) -o $@ ode_hw_selftest.c $(LDLIBS)

clean:
	rm -f $(TARGETS) fpga_out_*.ppm fpga_tile*.ppm
