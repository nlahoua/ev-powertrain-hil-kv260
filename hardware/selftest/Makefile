# SPDX-License-Identifier: MIT
CC      = gcc
CFLAGS  = -O2 -Wall -Wextra -std=c99 -D_POSIX_C_SOURCE=200809L
TARGET  = fpga_selftest

all: $(TARGET)

$(TARGET): fpga_selftest.c ../common/fpga_filter_regs.h ../driver/od_cma.h
	$(CC) $(CFLAGS) -o $@ fpga_selftest.c

clean:
	rm -f $(TARGET) fpga_out_*.ppm fpga_tile*.ppm
