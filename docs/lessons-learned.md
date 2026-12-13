# Lessons Learned — KV260 Hardware, OS & GPU Engineering

Verified engineering findings from bringing up **Ocean Drive KV260** on the **AMD Kria KV260** (Ubuntu 24.04 `6.8.0-1036-xilinx`, Arm Mali-400 MP2, Vitis HLS / Vivado `2026.2`).

---

## 1. DRM/KMS/GBM vs. X11, Wayland & `gdm3`

- **Desktop Rendering Falls Back to CPU `llvmpipe`:** On stock Ubuntu 24.04 for Kria, `/dev/dri/card0` belongs to `zynqmp-display` (display-only KMS) with no upstream `lima` driver, so X11/Wayland sessions run Mesa `llvmpipe` (`glmark2-es2` score `22` at `800x600`).
- **Wayland Fails with `libMali`:** `glmark2-es2-wayland` fails under GNOME/mutter with `EGL_BAD_ALLOC` (`0x3003`), and Weston 13 fails because `libMali` `r9p0-01rel0` omits `EGL_KHR_surfaceless_context` and GLES 3.0 entry points.
- **Direct DRM/KMS + GBM Implementation Rules:** Stopping `gdm3` releases `/dev/dri/card0` DRM master (`glmark2-es2-drm` reaches `148` at `1080p`). Required conventions in `engine/`:
  - `#include <gbm.h>` **before** EGL headers so Mali's `eglplatform.h` does not pull in X11 types.
  - Initialize via `eglGetPlatformDisplayEXT(EGL_PLATFORM_GBM_KHR, gbm_device, NULL)`.
  - Match `GBM_FORMAT_ARGB8888` (`AR24`) with Depth 24 / Stencil 8 (`glmark2-es2-drm` requires `--visual-config stencil=8`).
  - Never call `eglMakeCurrent` without a surface; use a PBuffer for offscreen work.

## 2. Isolating `libMali` (`LD_LIBRARY_PATH`)

- Installing `libegl-mali-xlnx` globally adds `dpkg-divert` overrides over Mesa, causing GNOME Shell (`mutter` 46) and Xorg crash loops.
- Extracting `libegl-mali-xlnx` into `~/mali-test/lib` with `LD_LIBRARY_PATH` isolation (`os/provisioning.sh`) keeps GNOME working normally while letting the engine verify `GL_RENDERER == "Mali-400 MP"` at startup.

## 3. Onboard USB Hub Warm-Reboot Quirk (`dwc3-xilinx`)

- After a software `sudo reboot`, the carrier's onboard Microchip USB5744 hub (`0424:2744` / `0424:5744`) disappears from `lsusb` (killing USB HID keyboards while leaving Ethernet online).
- **Recovery over SSH:** Unbind and rebind `ff9d0000.usb` (`dwc3-xilinx`), or prefer `sudo poweroff` plus a cold power cycle.

## 4. Kernel `vermagic` on Out-of-Tree CMA Driver

- `od_cma.ko` compiles against `/lib/modules/$(uname -r)/build`. Any Xilinx kernel bump (such as `6.8.0-1015-xilinx` -> `6.8.0-1036-xilinx`) rejects stale `.ko` binaries with `Invalid module format` until rebuilt (`hardware/driver/README.md`).

## 5. FPGA UIO & CMA Device Permissions

- `/dev/uio*` (created dynamically by `xmutil loadapp`) and `/dev/od_cma` default to root-only permissions. Configuring persistent `udev` permissions for `video`/`render` (pair with non-root device handoff in [`os/scripts/start_ocean_drive.sh`](../os/scripts/start_ocean_drive.sh)) avoids running the graphics binary as `root` and creating root-owned shader/bake caches.

## 6. Clock Alignment, Monotonic Time & Cross-Host Tooling

- **PS PLL Rounding (`142.857 MHz` vs. `150 MHz`):** `CYCLE_COUNT` conversion must use the routed `clk_pl_0` (`142,857,143 Hz`) rather than the `150 MHz` request in `build_overlay.tcl`.
- **Monotonic Clock:** Frame pacing and hardware polling timeouts must use `CLOCK_MONOTONIC` rather than wall-clock time so NTP adjustments never introduce timing jumps.
- **Windows-to-KV260 Shell Hygiene:** PowerShell UTF-8 BOMs corrupt `authorized_keys` (transfer keys with `scp`), remote `sudo` over SSH needs `-t` or non-interactive checks, and shell scripts deployed from Windows must use Unix LF (`\n`) and `+x` (`100755`).
