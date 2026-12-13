# Ubuntu `xmutil` Firmware Packaging & Installer (`hardware/package`)

> **Tools:** Vivado `2026.2` (`bootgen`) + Linux `dtc` · **Target Kernel:** `6.8.0-1036-xilinx`

Packages `.bit` -> `.bit.bin` (`bit.bif`), compiles `ocean-drive-filters.dtsi` -> `.dtbo` (`clocking0` `xlnx,fclk`, `afi0` 128-bit `S_AXI_HP0/HP1`, `generic-uio` `@ 0xA0000000` + GIC SPI 89), and installs `/lib/firmware/xilinx/ocean-drive-filters/` alongside `shell.json`.

- **Windows Host (.bit.bin):** `cd hardware\package && .\build_ubuntu_pkg.ps1` (compile `.dtbo` on Linux with `dtc`)
- **Linux / KV260:** `cd hardware/package && ./build_ubuntu_pkg.sh && sudo ./install_on_kv260.sh`
- **Verify:** `sudo xmutil listapps` and `cat /sys/class/fpga_manager/fpga0/state` (routed closure in [`vivado_timing_summary.rpt`](../../docs/assets/reports/vivado_timing_summary.rpt)).
