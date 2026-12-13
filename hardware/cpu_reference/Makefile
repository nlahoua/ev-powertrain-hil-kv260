# SPDX-License-Identifier: MIT
CC       ?= gcc
PLATFORM ?= host

ifeq ($(PLATFORM),kv260)
  OPT_FLAGS ?= -O3 -mcpu=cortex-a53
else
  OPT_FLAGS ?= -O3
endif

CFLAGS   = $(OPT_FLAGS) -Wall -Wextra -Werror -std=c99 -D_POSIX_C_SOURCE=200809L -pthread -I../common
LDFLAGS  = -pthread

TARGET   = bench_cpu_filters
SRCS     = bench_cpu_filters.c cpu_filters.c
OBJS     = $(SRCS:.c=.o)

.PHONY: all test clean

all: $(TARGET)

%.o: %.c cpu_filters.h ../common/fpga_filter_regs.h
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(OBJS)

test: $(TARGET)
	./$(TARGET) --iters 5 --threads 4 --mode both --verify-threads
	./$(TARGET) --iters 5 --threads 1 --mode both

clean:
	rm -f $(TARGET) $(OBJS)
