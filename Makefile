# SPDX-License-Identifier: MIT
# Ocean Drive KV260 — Root Evaluation, Benchmark & Deploy Makefile
# Works on Linux, KV260 Ubuntu 24.04, Git Bash, and Docker (kv260-preview).

SHELL := /bin/bash
.DEFAULT_GOAL := help

DOCKER_IMAGE ?= kv260-preview
WARMUP_SEC ?= 5.0
SCENARIO ?= S3
RUN_ID ?= run01
DURATION_SEC ?= 96
SAMPLE_HZ ?= 2
QUALITY ?= 1
DEMO_OUT_DIR ?= /tmp/od_demo_replay
BOARD ?= kv260
BOARD_DIR ?= ~/ocean_drive_src

# Auto-detect Python 3 with Pillow; fall back to Docker kv260-preview if needed.
PYTHON_BIN := $(shell \
	if command -v python3 >/dev/null 2>&1 && python3 -c "import PIL" >/dev/null 2>&1; then \
		echo "python3"; \
	elif command -v python >/dev/null 2>&1 && python -c "import PIL" >/dev/null 2>&1; then \
		echo "python"; \
	elif command -v docker >/dev/null 2>&1; then \
		echo "docker run --rm -v $$(pwd):/work -w /work $(DOCKER_IMAGE) python3"; \
	else \
		echo ""; \
	fi)

PYTHON_RAW := $(shell \
	if command -v python3 >/dev/null 2>&1; then \
		echo "python3"; \
	elif command -v python >/dev/null 2>&1; then \
		echo "python"; \
	else \
		echo "docker run --rm -v $$(pwd):/work -w /work $(DOCKER_IMAGE) python3"; \
	fi)

MEASURED_DIR := $(shell ls -1dt data/measured/20*_kv260/ 2>/dev/null | head -n 1)
LATEST_RAW := $(shell ls -1dt data/raw/*/ 2>/dev/null | head -n 1)
REPORT_INPUT ?= $(if $(INPUT),$(INPUT),$(if $(MEASURED_DIR),$(MEASURED_DIR),$(LATEST_RAW)))

.PHONY: help benchmark report demo-replay deploy logger-dry-run clean-processed

help:
	@echo "Ocean Drive KV260 — Evaluation & Deploy Targets"
	@echo ""
	@echo "  make demo-replay    Evaluate synthetic data/sample/ offline -> $(DEMO_OUT_DIR)/"
	@echo "  make report         Evaluate measured campaign (data/measured/20*_kv260/ or data/raw/*/)"
	@echo "                      Override input: make report INPUT=data/measured/20261213_kv260"
	@echo "  make deploy         Copy engine, hardware, os scripts, and analysis to $(BOARD):$(BOARD_DIR)"
	@echo "  make benchmark      Show KV260 board capture instructions (or run logger with RUN_LOGGER=1)"
	@echo "  make logger-dry-run Smoke-test analysis/logger.py locally with --mock-sysfs --once"
	@echo "  make clean-processed Remove generated files in data/processed/"

benchmark:
	@echo "=== Ocean Drive KV260 Board Benchmark Protocol ==="
	@echo "1. Deploy sources cleanly: make deploy BOARD=$(BOARD) BOARD_DIR=$(BOARD_DIR)"
	@echo "2. Load PL overlay & od_cma.ko on KV260: sudo ~/ocean_drive_pkg/install_on_kv260.sh"
	@echo "3. Stop desktop compositor for exclusive DRM/KMS scanout: sudo systemctl stop gdm3"
	@echo "4. Start synchronized sysfs logger on KV260:"
	@echo "     python3 analysis/logger.py --scenario $(SCENARIO) --run-id $(RUN_ID) --duration-sec $(DURATION_SEC) --sample-hz $(SAMPLE_HZ) --quality $(QUALITY)"
	@echo "5. Run engine concurrently (example S3):"
	@echo "     ./ocean_drive --mode 1280x720 --presentation-once --hud --fpga-tiles --log-raw-csv /tmp/raw_$(SCENARIO).csv"
	@echo "See docs/evaluation.md for scenarios S0-S4, warmup rules, and confounders."
ifeq ($(RUN_LOGGER),1)
	$(PYTHON_RAW) analysis/logger.py \
		--scenario $(SCENARIO) \
		--run-id $(RUN_ID) \
		--duration-sec $(DURATION_SEC) \
		--sample-hz $(SAMPLE_HZ) \
		--quality $(QUALITY) \
		--out-dir data/raw \
		$(if $(filter 1,$(MOCK_SYSFS)),--mock-sysfs,)
endif

logger-dry-run:
	$(PYTHON_RAW) analysis/logger.py --scenario S0 --run-id dryrun --once --mock-sysfs --out-dir data/raw

report:
	@test -n "$(PYTHON_BIN)" || { echo "ERROR: Python 3 with Pillow not found (install analysis/requirements.txt or Docker $(DOCKER_IMAGE))." >&2; exit 1; }
	@if [ -n "$(REPORT_INPUT)" ]; then \
		echo "[make report] Measured input: $(REPORT_INPUT) -> docs/assets + data/processed"; \
		$(PYTHON_BIN) analysis/evaluate.py \
			--input "$(REPORT_INPUT)" \
			--assets-dir docs/assets \
			--out-dir data/processed \
			--warmup-sec $(WARMUP_SEC); \
	else \
		echo "[make report] No measured dataset under data/measured/20*_kv260/ or data/raw/; verifying synthetic sample into $(DEMO_OUT_DIR) (docs/assets/ unchanged)."; \
		$(PYTHON_BIN) analysis/evaluate.py \
			--input data/sample \
			--assets-dir "$(DEMO_OUT_DIR)/assets" \
			--out-dir "$(DEMO_OUT_DIR)/processed" \
			--warmup-sec $(WARMUP_SEC) \
			--strict; \
	fi

demo-replay:
	@test -n "$(PYTHON_BIN)" || { echo "ERROR: Python 3 with Pillow not found (install analysis/requirements.txt or Docker $(DOCKER_IMAGE))." >&2; exit 1; }
	@echo "[make demo-replay] Evaluating synthetic sample replay data/sample/ -> $(DEMO_OUT_DIR)/"
	$(PYTHON_BIN) analysis/evaluate.py \
		--input data/sample \
		--assets-dir "$(DEMO_OUT_DIR)/assets" \
		--out-dir "$(DEMO_OUT_DIR)/processed" \
		--warmup-sec $(WARMUP_SEC) \
		--strict

deploy:
	ssh $(BOARD) "mkdir -p $(BOARD_DIR) ~/ocean_drive_pkg"
	scp -r engine hardware os analysis $(BOARD):$(BOARD_DIR)/
	scp os/scripts/start_ocean_drive.sh os/scripts/present_ocean_drive.sh $(BOARD):~/
	ssh $(BOARD) "chmod +x $(BOARD_DIR)/os/scripts/*.sh $(BOARD_DIR)/hardware/package/*.sh ~/start_ocean_drive.sh ~/present_ocean_drive.sh"

clean-processed:
	rm -f data/processed/summary.json data/processed/summary.md
