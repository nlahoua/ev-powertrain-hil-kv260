<!-- SPDX-License-Identifier: MIT -->
# Ocean Drive E — Open Questions & Decisions Log (`GEM-11`)

Tracked open questions and locked-in project-owner decisions for **Ocean Drive E**.

## Open Questions (Pending Project Owner Input)

- [ ] **Target GitHub repository name under `https://github.com/nlahoua/`:** Confirmed that Ocean Drive E will be published in a new public repository with a custom name (keeping `ocean-drive-kv260` and tag `v1.0.0` untouched per `GEM-08`). Please provide the exact repository name/URL once created so `origin` can be switched and pushed cleanly.

## Resolved Decisions (Locked In)

- [x] **Board execution (`A2`):** Direct `ssh kv260` builds, R5F/PL overlay bring-up, and hardware measurement campaigns are approved; all board execution scripts are also committed in the repository for full reproducibility (`GEM-05`).
- [x] **Language (`A3` / `VIS-19`):** UI starts in **German** by default (live switchable between German and English via external text files), while GitHub `README.md` and technical documentation are written in **English** to match the CTO portfolio standard of `ocean-drive-kv260` and `edge-ai-dpu-kv260`.
- [x] **Project name, display resolution, demo length & presenter (`A4`):** Name stays **Ocean Drive E**; both `1280x720` and `1920x1080` are supported and tested; 14-minute 7-act script; standard presenter (`PageUp` / `PageDown`) plus keyboard controls.
- [x] **M0 Risk #1 (Cortex-R5F `remoteproc` under Ubuntu 24.04):** Verified on KV260 (`6.8.0-1036-xilinx`) via dynamic configfs DT overlay (`ode-r5f.dtbo`). Plan B (FOC in PL) is **not needed** — real Cortex-R5F_0 TCM execution (`ARC-01`, `ARC-03`) works natively!
