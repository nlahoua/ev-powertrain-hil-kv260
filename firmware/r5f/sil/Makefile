# SPDX-License-Identifier: MIT
# Ocean Drive E — C99 SIL Harness & FOC Core Unit Test Makefile (ARC-07)

CC      ?= gcc
CFLAGS   = -O2 -std=c99 -Wall -Wextra -Werror -I.. -I.
LDLIBS   = -lm

FOC_SRCS  = ../foc_core.c
SIL_SRCS  = sil_plant.c
TEST_SRC  = ../../../tests/c/test_foc_core.c

TARGETS   = sil_runner test_foc_core

.PHONY: all test run clean

all: $(TARGETS)

sil_runner: sil_runner.c $(FOC_SRCS) $(SIL_SRCS) ../foc_core.h sil_plant.h
	$(CC) $(CFLAGS) -o $@ sil_runner.c $(FOC_SRCS) $(SIL_SRCS) $(LDLIBS)

test_foc_core: $(TEST_SRC) $(FOC_SRCS) $(SIL_SRCS) ../foc_core.h sil_plant.h
	$(CC) $(CFLAGS) -o $@ $(TEST_SRC) $(FOC_SRCS) $(SIL_SRCS) $(LDLIBS)

test: test_foc_core
	./test_foc_core

run: sil_runner
	./sil_runner --scenario all

clean:
	rm -f $(TARGETS) *.o
