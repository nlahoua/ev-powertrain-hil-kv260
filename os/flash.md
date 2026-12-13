# Flashing & Provisioning Ubuntu 24.04 on AMD Kria KV260

> **Hardware:** AMD Kria KV260 Vision AI Starter Kit (`revB`, K26 SOM) · **OS:** Ubuntu 24.04 LTS for Kria (`noble`, kernel `6.8.0-1036-xilinx`) · **User:** `ubuntu`

## 1. Flashing & Firmware Verification

1. Flash **Ubuntu 24.04 LTS Desktop/Server for AMD Kria SOMs** onto a `>= 32 GB` UHS-I microSD card (Raspberry Pi Imager, `balenaEtcher`, or `xzcat ... | sudo dd of=/dev/sdX bs=4M status=progress conv=fsync`).
2. Boot the KV260 with Ethernet, HDMI, and 12 V / 3 A power, then check boot firmware and kernel:
   ```bash
   sudo xmutil bootfw_status
   cat /etc/os-release
   uname -r   # expected: 6.8.0-1036-xilinx
   ```

## 2. Networking & SSH (`eth0`)

For direct laptop-to-KV260 links (with optional Windows ICS forwarding), assign an isolated subnet via `nmcli` (RFC 5737 example addresses `192.0.2.2/24`, gateway `192.0.2.1` — substitute your actual LAN or ICS subnet) and copy an `ed25519` public key using `scp` (avoid piping `Get-Content` in PowerShell 5.1, which adds a UTF-8 BOM):

```bash
scp "$env:USERPROFILE\.ssh\id_ed25519.pub" kv260:/tmp/k.pub
ssh kv260 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat /tmp/k.pub >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys && rm /tmp/k.pub"
```

After verifying SSH login, change the default `ubuntu` password (`passwd`) and disable unnecessary passwordless sudo rules. Over SSH on Windows Git Bash, use `/c/Windows/System32/OpenSSH/ssh.exe` when reading Windows `~/.ssh/config`, and pass `-t` for interactive `sudo`.

## 3. Base Packages & Groups

```bash
sudo apt-get -o DPkg::Lock::Timeout=1800 update
sudo apt-get -o DPkg::Lock::Timeout=1800 install -y --only-upgrade snapd apparmor
sudo apt-get -o DPkg::Lock::Timeout=1800 install -y build-essential pkg-config libdrm-dev libgbm-dev device-tree-compiler wayland-utils "linux-headers-$(uname -r)"
sudo usermod -aG video,render "$USER"
```

## 4. Isolating `libegl-mali-xlnx` (`~/mali-test/lib`)

Do **not** install `libegl-mali-xlnx` via `sudo apt install` system-wide: it overrides Mesa with `dpkg-divert` and breaks GNOME/mutter 46 (lack of `EGL_KHR_surfaceless_context` in `libMali r9p0-01rel0`). Instead extract it locally (`os/provisioning.sh`) into `~/mali-test/lib` and launch the engine with `LD_LIBRARY_PATH=$HOME/mali-test/lib`, checking:
- `<gbm.h>` included before EGL headers
- `eglGetPlatformDisplayEXT(EGL_PLATFORM_GBM_KHR, gbm_device, NULL)`
- `GBM_FORMAT_ARGB8888` (`AR24`), Depth `24`, Stencil `8` (and PBuffer for offscreen work)

## 5. DRM Master (`gdm3`), USB Warm Reboot, `kria-dashboard`, and Kernel `vermagic`

- **Single DRM Master:** Stop `gdm3` before running DRM/KMS scanout (`sudo systemctl stop gdm3`), and restart it on exit (`os/scripts/start_ocean_drive.sh`).
- **USB Hub Quirk:** Software `sudo reboot` leaves the carrier Microchip USB5744 hub unenumerated (`dwc3-xilinx`). Prefer cold power-cycles (`sudo poweroff`), or rebind `ff9d0000.usb` over SSH:
  ```bash
  sudo sh -c 'echo ff9d0000.usb > /sys/bus/platform/drivers/dwc3-xilinx/unbind; sleep 2; echo ff9d0000.usb > /sys/bus/platform/drivers/dwc3-xilinx/bind'
  ```
- **`kria-dashboard`:** Stop `snap stop kria-dashboard` during isolated power/CPU benchmarks (earlier offline capture [`perf_kv260_fixed_timestep.csv`](../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv) ran with `kria-dashboard` active, contributing CPU spikes).
- **Out-of-Tree `od_cma.ko`:** Always rebuild against `/lib/modules/$(uname -r)/build` after updating from `6.8.0-1015-xilinx` to `6.8.0-1036-xilinx` (or later).
