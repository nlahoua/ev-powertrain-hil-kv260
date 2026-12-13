# SPDX-License-Identifier: MIT
# Host C99 unit tests for Ocean Drive KV260 (math3d, atmosphere, PL register ABI).
# Auto-detects hardware/common for fpga_filter_regs.h.

CC      ?= gcc
CFLAGS   = -O2 -Wall -Wextra -Werror -std=c99 -D_POSIX_C_SOURCE=200809L -I../../engine
LDLIBS   = -lm

HW_COMMON_DIR := $(firstword $(wildcard ../../hardware/common ../../overlay/common))
ifneq ($(HW_COMMON_DIR),)
  CFLAGS += -I$(HW_COMMON_DIR) -DHAVE_FPGA_FILTER_REGS=1
endif

TARGET   = test_math3d
SRCS     = test_math3d.c ../../engine/atmosphere.c

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS) ../../engine/math3d.h ../../engine/atmosphere.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LDLIBS)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) *.o
