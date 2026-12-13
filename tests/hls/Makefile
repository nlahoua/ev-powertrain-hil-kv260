# SPDX-License-Identifier: MIT
# Host C++17 C-simulation compile & smoke test for Vitis HLS filter IP (`ocean_drive_filters`).

CC       ?= gcc
CXX      ?= g++
CFLAGS    = -O2 -Wall -Wextra -Werror -std=c99 -D_POSIX_C_SOURCE=200809L -pthread
CXXFLAGS  = -O2 -std=c++17 -Wall -Wextra -Werror -Wno-unknown-pragmas -Ishim
PYTHON   ?= python3

HLS_DIR       := $(wildcard ../../hardware/hls)
CPU_REF_DIR   := $(wildcard ../../hardware/cpu_reference)
HW_COMMON_DIR := $(wildcard ../../hardware/common)
ifeq ($(HLS_DIR),)
  $(error ../../hardware/hls not found)
endif
ifeq ($(CPU_REF_DIR),)
  $(error ../../hardware/cpu_reference not found)
endif
ifeq ($(HW_COMMON_DIR),)
  $(error ../../hardware/common not found)
endif

HLS_SRC     := $(wildcard $(HLS_DIR)/ocean_drive_filters.cpp)
HLS_TB      := $(wildcard $(HLS_DIR)/tb_ocean_drive_filters.cpp)
CPU_REF_SRC := $(wildcard $(CPU_REF_DIR)/cpu_filters.c)
CPU_REF_HDR := $(wildcard $(CPU_REF_DIR)/cpu_filters.h)

ifeq ($(HLS_SRC),)
  $(error No HLS kernel .cpp found in $(HLS_DIR))
endif
ifeq ($(HLS_TB),)
  $(error No HLS testbench .cpp found in $(HLS_DIR))
endif
ifeq ($(CPU_REF_SRC),)
  $(error No cpu_filters.c found in $(CPU_REF_DIR))
endif

BUILD_DIR ?= build
TARGET     = $(BUILD_DIR)/tb_hls_filters
CPU_OBJ    = $(BUILD_DIR)/cpu_filters.o
GOLDEN_SHA = golden_sha256.txt

.PHONY: all test clean

all: $(TARGET)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(CPU_OBJ): $(CPU_REF_SRC) $(CPU_REF_HDR) $(HW_COMMON_DIR)/fpga_filter_regs.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(HW_COMMON_DIR) -c $(CPU_REF_SRC) -o $@

$(TARGET): $(HLS_SRC) $(HLS_TB) $(CPU_OBJ) shim/ap_int.h shim/hls_stream.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -DOD_WITH_CPU_REF -I$(HLS_DIR) -I$(CPU_REF_DIR) -I$(HW_COMMON_DIR) -o $@ $(HLS_TB) $(HLS_SRC) $(CPU_OBJ) -lpthread

test: $(TARGET)
	@echo "[tests/hls] Using HLS_DIR=$(HLS_DIR) ($(notdir $(HLS_SRC)))"
	@$(PYTHON) -c 'import math, pathlib; \
w, h = 1280, 720; \
buf = bytearray(); \
[buf.extend((((x * 3 + y * 5) & 255), ((int(127 + 120 * math.sin(x * 0.03) * math.cos(y * 0.04))) & 255), (((x ^ y) * 7) & 255))) for y in range(h) for x in range(w)]; \
p = pathlib.Path("$(BUILD_DIR)/test_frame_1280x720.ppm"); \
p.write_bytes(f"P6\n{w} {h}\n255\n".encode("ascii") + bytes(buf))'
	@cd $(BUILD_DIR) && ./$(notdir $(TARGET))
	@$(PYTHON) -c 'import hashlib, pathlib; \
data = pathlib.Path("$(BUILD_DIR)/csim_atlas_640x360.ppm").read_bytes(); \
assert data.startswith(b"P6\n640 360\n255\n"), "Invalid PPM header"; \
payload = len(data) - len(b"P6\n640 360\n255\n"); \
assert payload == 640 * 360 * 3, f"Unexpected PPM payload {payload}"; \
got = hashlib.sha256(data).hexdigest(); \
golden_line = pathlib.Path("$(GOLDEN_SHA)").read_text(encoding="ascii").strip(); \
expected = golden_line.split()[0]; \
assert got == expected, f"SHA-256 mismatch: got {got}, expected {expected}"; \
print(f"[tests/hls] PASS: csim_atlas_640x360.ppm verified ({payload} RGB bytes, sha256={got})")'

clean:
	rm -rf $(BUILD_DIR)
