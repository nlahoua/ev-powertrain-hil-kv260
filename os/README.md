# Embedded Linux OS & Board Setup (`os/`)

Provisioning, flash instructions, `systemd` telemetry unit, and launch wrappers for **Ocean Drive KV260** on **Canonical Ubuntu 24.04 LTS for AMD Kria (`6.8.0-1036-xilinx`)**.

## Contents

- [`flash.md`](flash.md) — SD flashing, direct Ethernet / ICS networking, SSH setup, isolated Mali-400 libraries (`~/mali-test/lib`), `gdm3` DRM-master handoff, USB warm-reboot workaround, and `vermagic` kernel notes
- [`provisioning.sh`](provisioning.sh) — Idempotent package, group (`video`, `render`), and isolated Mali setup script
- [`scripts/`](scripts/) — [`start_ocean_drive.sh`](scripts/start_ocean_drive.sh) & [`present_ocean_drive.sh`](scripts/present_ocean_drive.sh)
- [`systemd/`](systemd/) — [`ocean-drive-logger.service`](systemd/ocean-drive-logger.service) telemetry logger unit

## Host-to-Board Deploy & Launch

1. Flash and provision Ubuntu 24.04 on the KV260 ([`flash.md`](flash.md), `sudo ./os/provisioning.sh`).
2. Transfer engine, hardware, OS launchers, and analysis scripts from the host to KV260 (ensuring executable permissions on shell scripts):
   ```bash
   make deploy BOARD=kv260 BOARD_DIR=~/ocean_drive_src
   ```
3. Compile `od_cma.ko`, load `ocean-drive-filters`, build `engine/`, and launch ([`hardware/README.md`](../hardware/README.md), [`docs/hardware.md`](../docs/hardware.md)):
   ```bash
   ssh kv260 'cd ~/ocean_drive_src/engine && make PLATFORM=mali -j4'
   ssh -t kv260 '~/present_ocean_drive.sh --once'
   ```
