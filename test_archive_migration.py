import json
import os
import tempfile
import unittest
from pathlib import Path

from tools import archive_migration as am


class ArchiveMigrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.base = Path(self.tmp.name)
        self.src = self.base / "source"
        (self.src / "run_a").mkdir(parents=True)
        (self.src / "run_b").mkdir(parents=True)
        (self.src / "run_a" / "summary.json").write_text('{"ok": true}\n', encoding="utf-8")
        (self.src / "run_b" / "data.txt").write_text("reusable run content\n", encoding="utf-8")

    def tearDown(self):
        self.tmp.cleanup()

    def test_end_to_end_manifest_preflight_copy_verify_restore(self):
        manifest = self.base / "out" / "manifest.jsonl"
        rc = am.main(["manifest", "--source", str(self.src), "--output", str(manifest), "--candidate", "TEST"])
        self.assertEqual(rc, 0)
        self.assertTrue(manifest.is_file())

        # Create a pre-existing reused archive for run_b
        reused = self.base / "existing_archive" / "run_b"
        reused.mkdir(parents=True)
        (reused / "data.txt").write_text("reusable run content\n", encoding="utf-8")
        st = (self.src / "run_b" / "data.txt").lstat()
        os.utime(reused / "data.txt", ns=(st.st_mtime_ns, st.st_mtime_ns))

        target = self.base / "archive_target"
        copy_out = self.base / "copy_output"

        # Preflight passes with reuse
        rc = am.main([
            "preflight",
            "--manifest", str(manifest),
            "--source", str(self.src),
            "--target", str(target),
            "--reuse-prefix", f"run_b={reused}",
            "--full-hash",
        ])
        self.assertEqual(rc, 0)

        # Dry-run copy does not create target
        rc = am.main([
            "copy",
            "--manifest", str(manifest),
            "--source", str(self.src),
            "--target", str(target),
            "--output-dir", str(copy_out),
            "--reuse-prefix", f"run_b={reused}",
        ])
        self.assertEqual(rc, 0)
        self.assertFalse(target.exists())

        # Execute copy writes only run_a, reuses run_b without duplicating
        rc = am.main([
            "copy",
            "--manifest", str(manifest),
            "--source", str(self.src),
            "--target", str(target),
            "--output-dir", str(copy_out),
            "--reuse-prefix", f"run_b={reused}",
            "--execute",
        ])
        self.assertEqual(rc, 0)
        self.assertTrue((target / "run_a" / "summary.json").is_file())
        self.assertFalse((target / "run_b").exists())
        self.assertTrue((copy_out / "archive-path-map.jsonl").is_file())

        # Refuses overwrite without --resume
        rc = am.main([
            "copy",
            "--manifest", str(manifest),
            "--source", str(self.src),
            "--target", str(target),
            "--output-dir", str(copy_out),
            "--reuse-prefix", f"run_b={reused}",
            "--execute",
        ])
        self.assertEqual(rc, 2)

        # Full verify passes across canonical + reused
        rc = am.main([
            "verify",
            "--manifest", str(manifest),
            "--root", str(target),
            "--reuse-prefix", f"run_b={reused}",
            "--mode", "full",
            "--check-extra",
        ])
        self.assertEqual(rc, 0)

        # Restore into independent empty working-copy combines both sources
        wc = self.base / "restore_job" / "working-copy"
        rest_out = self.base / "restore_job" / "output"
        rc = am.main([
            "restore",
            "--manifest", str(manifest),
            "--archive-root", str(target),
            "--working-copy", str(wc),
            "--output-dir", str(rest_out),
            "--reuse-prefix", f"run_b={reused}",
            "--execute",
        ])
        self.assertEqual(rc, 0)
        self.assertTrue((wc / "run_a" / "summary.json").is_file())
        self.assertTrue((wc / "run_b" / "data.txt").is_file())
        self.assertTrue((rest_out / "restore-verify.json").is_file())

        # Modifying working-copy never alters archive
        (wc / "run_a" / "summary.json").write_text('{"modified": true}\n', encoding="utf-8")
        self.assertEqual(
            (target / "run_a" / "summary.json").read_text(encoding="utf-8"),
            '{"ok": true}\n',
        )

    def test_restore_rejects_target_inside_archive(self):
        manifest = self.base / "m.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        archive = self.base / "arch"
        archive.mkdir()
        rc = am.main([
            "restore",
            "--manifest", str(manifest),
            "--archive-root", str(archive),
            "--working-copy", str(archive / "nested_wc"),
            "--output-dir", str(self.base / "out2"),
            "--execute",
        ])
        self.assertEqual(rc, 2)

    def test_release_gate_blocked_when_any_condition_missing(self):
        manifest = self.base / "m2.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        gate_out = self.base / "gate.json"
        rc = am.main([
            "release-gate",
            "--manifest", str(manifest),
            "--archive-verified",
            "--restore-verified",
            "--output", str(gate_out),
        ])
        self.assertEqual(rc, 2)
        gate = json.loads(gate_out.read_text(encoding="utf-8"))
        self.assertEqual(gate["decision"], "BLOCKED")
        self.assertFalse(gate["checks"]["global_handles_verified"])

    def test_release_gate_blocked_by_unknown_consumers(self):
        manifest = self.base / "m_unk.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        gate_out = self.base / "gate_unk.json"
        rc = am.main([
            "release-gate",
            "--manifest", str(manifest),
            "--archive-verified",
            "--restore-verified",
            "--consumers-closed",
            "--global-handles-verified",
            "--unknown-consumers", "2",
            "--output", str(gate_out),
        ])
        self.assertEqual(rc, 2)
        gate = json.loads(gate_out.read_text(encoding="utf-8"))
        self.assertEqual(gate["decision"], "BLOCKED")
        self.assertFalse(gate["checks"]["consumers_closed"])
        self.assertEqual(gate["unknown_consumer_count"], 2)

    def test_release_gate_ready_with_auditable_cto_risk_acceptance(self):
        manifest = self.base / "m_ready.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        gate_out = self.base / "gate_ready.json"
        rc = am.main([
            "release-gate",
            "--manifest", str(manifest),
            "--archive-verified",
            "--restore-verified",
            "--consumers-closed",
            "--global-handles-verified",
            "--unknown-consumers", "0",
            "--cto-risk-acceptance", "U-12:UNSUPPORTED_BY_POLICY/EXTERNAL_USAGE_UNKNOWN",
            "--output", str(gate_out),
        ])
        self.assertEqual(rc, 0)
        gate = json.loads(gate_out.read_text(encoding="utf-8"))
        self.assertEqual(gate["decision"], "RELEASE_READY")
        self.assertTrue(gate["awaiting_final_delete_approval"])
        self.assertEqual(gate["cto_accepted_residual_risks"], ["U-12:UNSUPPORTED_BY_POLICY/EXTERNAL_USAGE_UNKNOWN"])

    def test_interrupted_copy_resume_and_target_conflict(self):
        manifest = self.base / "m_res.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        target = self.base / "target_partial"
        copy_out = self.base / "out_partial"
        # Simulate interrupted copy: only run_a was copied accurately
        (target / "run_a").mkdir(parents=True)
        (target / "run_a" / "summary.json").write_text('{"ok": true}\n', encoding="utf-8")
        st = (self.src / "run_a" / "summary.json").lstat()
        os.utime(target / "run_a" / "summary.json", ns=(st.st_mtime_ns, st.st_mtime_ns))

        # Resume completes remaining run_b without duplicating or overwriting run_a
        rc = am.main([
            "copy", "--manifest", str(manifest), "--source", str(self.src),
            "--target", str(target), "--output-dir", str(copy_out), "--resume", "--execute",
        ])
        self.assertEqual(rc, 0)
        self.assertTrue((target / "run_b" / "data.txt").is_file())

        # Target hash conflict fails explicitly even with --resume
        (target / "run_b" / "data.txt").write_text("CORRUPTED CONTENT!!\n", encoding="utf-8")
        rc = am.main([
            "copy", "--manifest", str(manifest), "--source", str(self.src),
            "--target", str(target), "--output-dir", str(copy_out), "--resume", "--execute",
        ])
        self.assertEqual(rc, 2)

    def test_source_changed_during_copy_fails_and_cleans_partial(self):
        manifest = self.base / "m_chg.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        # Mutate source after manifest generation
        (self.src / "run_a" / "summary.json").write_text('{"ok": false}\n', encoding="utf-8")
        target = self.base / "target_chg"
        rc = am.main([
            "copy", "--manifest", str(manifest), "--source", str(self.src),
            "--target", str(target), "--output-dir", str(self.base / "out_chg"), "--execute",
        ])
        self.assertEqual(rc, 2)
        self.assertFalse((target / "run_a" / "summary.json").exists())

    def test_manifest_drift_and_restore_failure_on_corrupt_archive(self):
        manifest = self.base / "m_drift.jsonl"
        am.main(["manifest", "--source", str(self.src), "--output", str(manifest)])
        target = self.base / "arch_drift"
        rc = am.main([
            "copy", "--manifest", str(manifest), "--source", str(self.src),
            "--target", str(target), "--output-dir", str(self.base / "out_drift"), "--execute",
        ])
        self.assertEqual(rc, 0)

        # Introduce extra file -> verify --check-extra detects drift
        (target / "extra.tmp").write_text("unexpected", encoding="utf-8")
        rc = am.main([
            "verify", "--manifest", str(manifest), "--root", str(target), "--check-extra",
        ])
        self.assertEqual(rc, 2)
        (target / "extra.tmp").unlink()

        # Corrupt archive file -> restore fails cleanly
        (target / "run_a" / "summary.json").write_text('{"corrupt": 1}\n', encoding="utf-8")
        rc = am.main([
            "restore", "--manifest", str(manifest), "--archive-root", str(target),
            "--working-copy", str(self.base / "wc_fail"), "--output-dir", str(self.base / "out_fail"),
            "--execute",
        ])
        self.assertEqual(rc, 2)

    def test_symlink_reparse_point_not_traversed(self):
        from unittest.mock import patch

        secret = self.base / "outside_secret"
        secret.mkdir()
        (secret / "secret.txt").write_text("do not traverse", encoding="utf-8")
        fake_link = self.src / "linked_dir"
        fake_link.mkdir()
        (fake_link / "nested.txt").write_text("hidden", encoding="utf-8")

        real_is_reparse = am.is_reparse_or_symlink
        def mock_reparse(p: Path) -> bool:
            if p.resolve() == fake_link.resolve():
                return True
            return real_is_reparse(p)

        with patch.object(am, "is_reparse_or_symlink", side_effect=mock_reparse):
            meta, entries = am.scan_tree(self.src, compute_sha256=False)
        self.assertEqual(meta["reparse_count"], 1)
        paths = [e["path"] for e in entries]
        self.assertIn("linked_dir", paths)
        self.assertNotIn("linked_dir/nested.txt", paths)


if __name__ == "__main__":
    unittest.main()
