# Linux Coherent CMA Kernel Driver (`hardware/driver`)

> **License:** `GPL-2.0-only` (`od_cma.c`) / `GPL-2.0 WITH Linux-syscall-note` (`od_cma.h`) · **Kernel:** `6.8.0-1036-xilinx`

Out-of-tree misc driver exposing `/dev/od_cma`. Allocates physically contiguous, DMA-coherent buffers (`dma_alloc_coherent()`, up to `64 MiB` per fd) and maps them into userspace (`dma_mmap_coherent()`), returning the 64-bit physical DMA address (`OD_CMA_IOC_ALLOC`) for `m_axi_gmem_in` / `m_axi_gmem_out`.

## Build & Load (KV260)

```bash
make KDIR="/lib/modules/$(uname -r)/build"
sudo rmmod od_cma 2>/dev/null || true
sudo insmod od_cma.ko
```

- **Kernel `vermagic`:** Modules built against `6.8.0-1015-xilinx` fail `insmod` on `6.8.0-1036-xilinx`; rebuild with `make clean && make` after kernel upgrades.
- **Evidence:** [`vivado_utilization.rpt`](../../docs/assets/reports/vivado_utilization.rpt) (`S_AXI_HP0/HP1` integration) and [`perf_kv260_fixed_timestep.csv`](../../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv).
