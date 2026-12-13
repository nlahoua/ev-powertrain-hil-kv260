# SPDX-License-Identifier: MIT
"""Unit tests for Ocean Drive KV260 telemetry datasets and analysis tooling."""

from __future__ import annotations

import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image

sys.dont_write_bytecode = True
REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "analysis"))

HAS_COSTS = (REPO_ROOT / "analysis" / "costs.py").is_file()
if HAS_COSTS:
    import costs  # noqa: E402
import evaluate  # noqa: E402
import logger  # noqa: E402
import merge_campaign  # noqa: E402


class TestSampleDatasetAndEvaluate(unittest.TestCase):
    def test_sample_csv_and_meta_schema(self) -> None:
        sample_dir = REPO_ROOT / "data" / "sample"
        meta_path = sample_dir / "meta.json"
        csv_path = sample_dir / "perf_kv260_sample.csv"

        self.assertTrue(meta_path.is_file(), "Missing data/sample/meta.json")
        self.assertTrue(csv_path.is_file(), "Missing data/sample/perf_kv260_sample.csv")

        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        self.assertIs(meta.get("synthetic"), True)
        self.assertEqual(meta.get("pl_clk_hz"), 142857143)
        for sid in ("S0", "S1", "S2", "S3", "S4", "S5"):
            self.assertIn(sid, meta.get("scenarios", {}))

        with csv_path.open("r", encoding="utf-8", newline="") as fh:
            reader = csv.DictReader(fh)
            self.assertEqual(reader.fieldnames, logger.CSV_COLUMNS)
            rows = list(reader)

        self.assertEqual(len(rows), 300)
        scenarios = {r["scenario_id"] for r in rows}
        self.assertEqual(scenarios, {"S0", "S1", "S2", "S3", "S4", "S5"})
        self.assertTrue(all(r["synthetic"] == "true" for r in rows))

    def test_evaluate_sample_replay_strict_passes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            assets_dir = tmp_path / "assets"
            out_dir = tmp_path / "processed"

            rc = evaluate.main([
                "--input", str(REPO_ROOT / "data" / "sample"),
                "--assets-dir", str(assets_dir),
                "--out-dir", str(out_dir),
                "--warmup-sec", "5.0",
                "--strict",
            ])
            self.assertEqual(rc, 0)

            summary_json = out_dir / "summary.json"
            summary_md = out_dir / "summary.md"
            self.assertTrue(summary_json.is_file())
            self.assertTrue(summary_md.is_file())

            report = json.loads(summary_json.read_text(encoding="utf-8"))
            self.assertEqual(report["rows_total"], 300)
            self.assertEqual(report["rows_evaluated"], 240)
            self.assertEqual(report["rows_warmup_discarded"], 60)
            self.assertIs(report["metadata"]["synthetic"], True)

            checks = {c["name"]: c for c in report["plausibility_checks"]}
            self.assertEqual(
                set(checks.keys()),
                {
                    "power_ui_consistency",
                    "pl_cycle_latency_consistency",
                    "timestamp_monotonicity",
                    "physical_range_bounds",
                },
            )
            for name, chk in checks.items():
                self.assertEqual(chk["status"], "PASS", f"Check {name} failed: {chk}")

            for chart_name in (
                "eval_scenario_overview.png",
                "eval_timeseries_small_multiples.png",
                "eval_frametime_distribution.png",
            ):
                chart_path = assets_dir / chart_name
                self.assertTrue(chart_path.is_file(), f"Missing generated chart {chart_name}")
                with Image.open(chart_path) as im:
                    self.assertGreater(im.size[0], 400)
                    self.assertGreater(im.size[1], 300)

    def test_evaluate_strict_rejects_inconsistent_power(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bad_csv = tmp_path / "bad.csv"
            bad_csv.write_text(
                "timestamp_utc,t_rel_s,scenario_id,run_id,synthetic,power_mw,voltage_mv,current_ma,temp_fpd_c,cpu_pct\n"
                "2026-12-13T14:00:00Z,0.0,S0,bad01,true,9000.0,12000.0,250.0,30.0,15.0\n",
                encoding="utf-8",
            )
            rc = evaluate.main([
                "--input", str(bad_csv),
                "--assets-dir", str(tmp_path / "assets"),
                "--out-dir", str(tmp_path / "out"),
                "--warmup-sec", "0.0",
                "--strict",
            ])
            self.assertNotEqual(rc, 0)
            report = json.loads((tmp_path / "out" / "summary.json").read_text(encoding="utf-8"))
            checks = {c["name"]: c for c in report["plausibility_checks"]}
            self.assertEqual(checks["power_ui_consistency"]["status"], "FAIL")


class TestLoggerMockSysfs(unittest.TestCase):
    def test_logger_mock_sysfs_once_schema(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "raw"
            rc = logger.main([
                "--scenario", "S3",
                "--run-id", "utest",
                "--once",
                "--mock-sysfs",
                "--out-dir", str(out_dir),
            ])
            self.assertEqual(rc, 0)

            run_dirs = list(out_dir.glob("*_S3_utest"))
            self.assertEqual(len(run_dirs), 1)
            run_dir = run_dirs[0]

            csv_path = run_dir / "telemetry.csv"
            meta_path = run_dir / "meta.json"
            self.assertTrue(csv_path.is_file())
            self.assertTrue(meta_path.is_file())

            with csv_path.open("r", encoding="utf-8", newline="") as fh:
                reader = csv.DictReader(fh)
                self.assertEqual(reader.fieldnames, logger.CSV_COLUMNS)
                rows = list(reader)

            self.assertEqual(len(rows), 1)
            row = rows[0]
            self.assertEqual(row["scenario_id"], "S3")
            self.assertEqual(row["run_id"], "utest")
            self.assertEqual(row["synthetic"], "true")
            self.assertGreater(float(row["power_mw"]), 0.0)
            self.assertGreater(float(row["voltage_mv"]), 0.0)
            self.assertGreater(float(row["current_ma"]), 0.0)

            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.assertIs(meta.get("synthetic"), True)
            self.assertEqual(meta.get("samples_written"), 1)
            self.assertEqual(meta.get("pl_clk_hz"), logger.DEFAULT_PL_CLK_HZ)


class TestCostsBom(unittest.TestCase):
    def test_bom_csv_and_optional_costs(self) -> None:
        bom_path = REPO_ROOT / "hardware" / "bom.csv"
        self.assertTrue(bom_path.is_file(), "Missing hardware/bom.csv")

        if HAS_COSTS:
            items = costs.load_bom(bom_path)
            self.assertGreaterEqual(len(items), 8)
            self.assertTrue(any("KV260" in item.item for item in items))

            complete_total, priced_count, open_count, known_sum = costs.summarize_bom(items)
            self.assertEqual(priced_count + open_count, len(items))
            self.assertGreaterEqual(priced_count, 1)
            self.assertGreaterEqual(known_sum, 0.0)
            if open_count == 0:
                self.assertIsNotNone(complete_total)
            else:
                self.assertIsNone(complete_total)
        else:
            with bom_path.open("r", encoding="utf-8", newline="") as fh:
                rows = list(csv.DictReader(fh))
            self.assertGreaterEqual(len(rows), 8)
            self.assertTrue(any("KV260" in row.get("item", "") for row in rows))
            for row in rows:
                for col, val in row.items():
                    text = (val or "").strip()
                    self.assertNotIn("[PRICE]", text, f"Unresolved [PRICE] in {col}: {row}")
                    self.assertNotIn("[VALUE]", text, f"Unresolved [VALUE] in {col}: {row}")


class TestCampaignMergeAndRawFrames(unittest.TestCase):
    def test_merge_campaign_and_evaluate_raw_frames(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            camp_dir = tmp_path / "campaign"
            for scen, raw_ms in (("S0", 0.0), ("S3", 38.5)):
                run_dir = camp_dir / f"20261213_{scen}_run01"
                run_dir.mkdir(parents=True)
                rc = logger.main([
                    "--scenario", scen,
                    "--run-id", "run01",
                    "--duration-sec", "2.0",
                    "--sample-hz", "5.0",
                    "--mock-sysfs",
                    "--out-dir", str(tmp_path / f"tmp_{scen}"),
                ])
                self.assertEqual(rc, 0)
                gen = next((tmp_path / f"tmp_{scen}").glob(f"*_{scen}_run01"))
                (run_dir / "telemetry.csv").write_text((gen / "telemetry.csv").read_text(encoding="utf-8"), encoding="utf-8")
                (run_dir / "meta.json").write_text((gen / "meta.json").read_text(encoding="utf-8"), encoding="utf-8")
                if raw_ms > 0.0:
                    lines = [
                        "frame,t_mono_s,sim_t,chapter,vp_w,vp_h,dyn_tier,raw_frame_ms,ema_frame_ms,"
                        "build_ms,flip_wait_ms,swap_ms,present_ms,late_delta,draws,verts,"
                        "fpga_on,fpga_preset,fpga_fullres,fpga_cycles,fpga_ms,power_w,ps_temp_c,pl_temp_c,cpu_pct"
                    ]
                    for i in range(40):
                        val = 42.0 if i == 35 else raw_ms
                        late = 1 if i == 35 else 0
                        lines.append(
                            f"{i + 1},{100.0 + i * 0.04:.6f},{i * 0.04:.3f},1,960,540,0,{val:.3f},39.000,"
                            f"2.100,15.000,18.000,3.400,{late},80,45000,1,0,0,205227,1.437,3.900,26.00,24.50,22.0"
                        )
                    (run_dir / "raw_frames.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")

            merged_dir = tmp_path / "merged"
            meta = merge_campaign.merge_campaign(camp_dir, merged_dir)
            self.assertEqual(len(meta["runs"]), 2)
            self.assertTrue((merged_dir / "raw_frames" / "S3_run01.csv").is_file())

            out_dir = tmp_path / "processed"
            assets_dir = tmp_path / "assets"
            rc = evaluate.main([
                "--input", str(merged_dir),
                "--assets-dir", str(assets_dir),
                "--out-dir", str(out_dir),
                "--warmup-sec", "0.4",
                "--strict",
            ])
            self.assertEqual(rc, 0)
            rep = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(rep["scenarios"]["S3"]["raw_frame_count"], 30)
            self.assertGreater(rep["scenarios"]["S3"]["metrics"]["frame_ms"]["max"], 41.0)
            self.assertEqual(rep["scenarios"]["S3"]["derived"]["vblank_late_events"], 1)


if __name__ == "__main__":
    unittest.main()
