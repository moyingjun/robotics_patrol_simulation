#!/usr/bin/env python3
"""Reusable, auditable historical-asset migration tool (W2.70 standard).

Design invariants:
- Read-only / dry-run by default (`copy` and `restore` require `--execute`).
- Strictly separates copying from deletion (no delete command exists here).
- Never overwrites existing archive files; refuses reparse-point traversal.
- Reuses W2.70.3 JSONL manifests directly without rescanning unchanged trees.
- Keeps all outputs (`manifest`, `path-map`, `reports`) outside source & archive roots.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import stat
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPARSE_ATTR = 0x0400  # FILE_ATTRIBUTE_REPARSE_POINT on Windows
CHUNK_SIZE = 1024 * 1024  # 1 MiB


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def is_reparse_or_symlink(path: Path) -> bool:
    info = path.lstat()
    if stat.S_ISLNK(info.st_mode):
        return True
    attrs = getattr(info, "st_file_attributes", 0)
    return bool(attrs & REPARSE_ATTR)


def ensure_no_reparse_ancestors(path: Path) -> Path:
    resolved_parent = Path(os.path.abspath(str(path)))
    cur = resolved_parent
    while True:
        if cur.exists() or cur.is_symlink():
            if is_reparse_or_symlink(cur):
                raise ValueError(f"Reparse point or symlink in path ancestry: {cur}")
        if cur.parent == cur:
            break
        cur = cur.parent
    return resolved_parent


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        while True:
            chunk = fh.read(CHUNK_SIZE)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def norm_rel(rel: str) -> str:
    return rel.replace("\\", "/").lstrip("./") or "."


def paths_overlap(a: Path, b: Path) -> bool:
    ra = Path(os.path.abspath(str(a)))
    rb = Path(os.path.abspath(str(b)))
    return ra == rb or ra.is_relative_to(rb) or rb.is_relative_to(ra)


def scan_tree(source: Path, *, compute_sha256: bool) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    source = ensure_no_reparse_ancestors(source)
    if not source.is_dir():
        raise ValueError(f"Source directory does not exist: {source}")

    entries: list[dict[str, Any]] = []
    file_count = 0
    dir_count = 0
    logical_bytes = 0
    reparse_count = 0
    errors: list[str] = []

    root_st = source.lstat()
    entries.append({
        "path": ".",
        "size": root_st.st_size,
        "mtime_ns": root_st.st_mtime_ns,
        "type": "directory",
        "sha256": None,
        "reparse": False,
    })
    dir_count += 1

    stack = [source]
    while stack:
        current = stack.pop()
        try:
            children = sorted(os.scandir(current), key=lambda e: e.name)
        except OSError as exc:
            errors.append(f"{current}: {exc}")
            continue

        subdirs: list[Path] = []
        for entry in children:
            child = Path(entry.path)
            rel = norm_rel(str(child.relative_to(source)))
            try:
                st = child.lstat()
            except OSError as exc:
                errors.append(f"{rel}: {exc}")
                continue

            reparse = is_reparse_or_symlink(child)
            if reparse:
                reparse_count += 1
                entries.append({
                    "path": rel,
                    "size": st.st_size,
                    "mtime_ns": st.st_mtime_ns,
                    "type": "reparse",
                    "sha256": None,
                    "reparse": True,
                })
                continue

            if stat.S_ISDIR(st.st_mode):
                dir_count += 1
                entries.append({
                    "path": rel,
                    "size": st.st_size,
                    "mtime_ns": st.st_mtime_ns,
                    "type": "directory",
                    "sha256": None,
                    "reparse": False,
                })
                subdirs.append(child)
            elif stat.S_ISREG(st.st_mode):
                file_count += 1
                logical_bytes += st.st_size
                digest = sha256_file(child) if compute_sha256 else None
                entries.append({
                    "path": rel,
                    "size": st.st_size,
                    "mtime_ns": st.st_mtime_ns,
                    "type": "file",
                    "sha256": digest,
                    "reparse": False,
                    "hardlinks": st.st_nlink,
                })
            else:
                errors.append(f"Unsupported special file skipped: {rel}")

        for d in reversed(subdirs):
            stack.append(d)

    meta = {
        "type": "manifest_metadata",
        "generated_at": utc_now_iso(),
        "source": str(source),
        "file_count": file_count,
        "directory_count": dir_count,
        "logical_bytes": logical_bytes,
        "reparse_count": reparse_count,
        "errors": errors,
    }
    return meta, entries


def load_manifest(manifest_path: Path) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    meta: dict[str, Any] = {}
    entries: list[dict[str, Any]] = []
    with manifest_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            if rec.get("type") == "manifest_metadata":
                meta = rec
            else:
                entries.append(rec)
    return meta, entries


def parse_reuse_prefixes(items: list[str] | None) -> dict[str, Path]:
    mapping: dict[str, Path] = {}
    for item in items or []:
        if "=" not in item:
            raise ValueError(f"Invalid --reuse-prefix (expected PREFIX=PATH): {item}")
        prefix, raw_path = item.split("=", 1)
        prefix = norm_rel(prefix).rstrip("/")
        path = ensure_no_reparse_ancestors(Path(raw_path))
        if not path.is_dir():
            raise ValueError(f"Reused archive path does not exist: {path}")
        mapping[prefix] = path
    return mapping


def resolve_archive_path(
    rel: str,
    target_root: Path,
    reuse_map: dict[str, Path],
) -> tuple[Path, str]:
    rel_norm = norm_rel(rel)
    for prefix, reuse_root in reuse_map.items():
        if rel_norm == prefix:
            return reuse_root, "reused"
        if rel_norm.startswith(prefix + "/"):
            return reuse_root / rel_norm[len(prefix) + 1 :], "reused"
    if rel_norm == ".":
        return target_root, "canonical"
    return target_root / rel_norm, "canonical"


def verify_tree_against_manifest(
    root: Path,
    entries: list[dict[str, Any]],
    *,
    mode: str = "incremental",
    reuse_map: dict[str, Path] | None = None,
    check_extra: bool = False,
) -> dict[str, Any]:
    reuse_map = reuse_map or {}
    checked_files = 0
    reused_files = 0
    hashed_files = 0
    reparse_skipped = 0
    missing: list[str] = []
    size_mismatch: list[str] = []
    hash_mismatch: list[str] = []
    mtime_drift: list[str] = []
    unexpected_reparse: list[str] = []
    expected_canonical_files: set[str] = set()

    for rec in entries:
        rel = norm_rel(rec["path"])
        rtype = rec.get("type")
        if rec.get("reparse") or rtype in ("reparse", "symlink"):
            reparse_skipped += 1
            continue
        if rtype == "directory":
            continue
        if rtype != "file":
            continue

        physical, origin = resolve_archive_path(rel, root, reuse_map)
        if origin == "reused":
            reused_files += 1
        else:
            expected_canonical_files.add(rel)

        if not physical.exists() and not physical.is_symlink():
            missing.append(rel)
            continue

        if is_reparse_or_symlink(physical):
            unexpected_reparse.append(rel)
            continue

        st = physical.lstat()
        checked_files += 1
        size_ok = st.st_size == rec.get("size")
        mtime_ok = rec.get("mtime_ns") is None or st.st_mtime_ns == rec.get("mtime_ns")

        if not size_ok:
            size_mismatch.append(rel)
            continue
        if not mtime_ok:
            mtime_drift.append(rel)

        need_hash = mode == "full" or (mode == "incremental" and not mtime_ok)
        if need_hash and rec.get("sha256"):
            hashed_files += 1
            if sha256_file(physical) != rec["sha256"]:
                hash_mismatch.append(rel)

    extra_files: list[str] = []
    known_reparse = {
        norm_rel(r["path"]) for r in entries
        if r.get("reparse") or r.get("type") in ("reparse", "symlink")
    }
    if check_extra and root.is_dir():
        for dirpath, dirnames, filenames in os.walk(root):
            dp = Path(dirpath)
            dirnames[:] = [d for d in dirnames if not is_reparse_or_symlink(dp / d)]
            for fname in filenames:
                fp = dp / fname
                rel = norm_rel(str(fp.relative_to(root)))
                if is_reparse_or_symlink(fp) and rel in known_reparse:
                    continue
                if rel not in expected_canonical_files:
                    extra_files.append(rel)

    ok = not (missing or size_mismatch or hash_mismatch or unexpected_reparse or extra_files)
    return {
        "status": "PASS" if ok else "FAIL",
        "mode": mode,
        "root": str(root),
        "checked_files": checked_files,
        "reused_files": reused_files,
        "hashed_files": hashed_files,
        "reparse_skipped": reparse_skipped,
        "missing_count": len(missing),
        "size_mismatch_count": len(size_mismatch),
        "hash_mismatch_count": len(hash_mismatch),
        "mtime_drift_count": len(mtime_drift),
        "unexpected_reparse_count": len(unexpected_reparse),
        "extra_files_count": len(extra_files),
        "missing_examples": missing[:10],
        "size_mismatch_examples": size_mismatch[:10],
        "hash_mismatch_examples": hash_mismatch[:10],
        "unexpected_reparse_examples": unexpected_reparse[:10],
        "extra_files_examples": extra_files[:10],
    }


def copy_file_exclusive(
    src: Path,
    dst: Path,
    mtime_ns: int | None,
    *,
    expected_size: int | None = None,
    expected_sha256: str | None = None,
) -> str:
    dst.parent.mkdir(parents=True, exist_ok=True)
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    if hasattr(os, "O_BINARY"):
        flags |= os.O_BINARY
    fd = os.open(str(dst), flags, 0o644)
    h = hashlib.sha256()
    copied_bytes = 0
    try:
        with os.fdopen(fd, "wb") as out_fh, src.open("rb") as in_fh:
            while True:
                chunk = in_fh.read(CHUNK_SIZE)
                if not chunk:
                    break
                out_fh.write(chunk)
                h.update(chunk)
                copied_bytes += len(chunk)
        digest = h.hexdigest()
        if expected_size is not None and copied_bytes != expected_size:
            raise ValueError(
                f"Source file size changed during copy ({copied_bytes} != {expected_size}): {src}"
            )
        if expected_sha256 and digest != expected_sha256:
            raise ValueError(
                f"Source file SHA256 mismatch during copy ({digest} != {expected_sha256}): {src}"
            )
    except BaseException:
        if dst.exists():
            dst.unlink()
        raise
    if mtime_ns is not None:
        os.utime(dst, ns=(mtime_ns, mtime_ns))
    return digest


def cmd_inventory(args: argparse.Namespace) -> int:
    source = Path(args.source)
    meta, entries = scan_tree(source, compute_sha256=False)
    reparse_paths = [e["path"] for e in entries if e.get("reparse")]
    result = dict(meta, reparse_paths=reparse_paths[:50])
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if not meta["errors"] else 2


def cmd_manifest(args: argparse.Namespace) -> int:
    source = ensure_no_reparse_ancestors(Path(args.source))
    out_path = ensure_no_reparse_ancestors(Path(args.output))
    if paths_overlap(source, out_path):
        raise ValueError("Manifest output must be outside the source directory")
    if out_path.exists() and not args.overwrite:
        raise ValueError(f"Output manifest already exists (refusing to overwrite): {out_path}")

    meta, entries = scan_tree(source, compute_sha256=True)
    if args.candidate:
        meta["candidate"] = args.candidate
    if args.target:
        meta["target"] = args.target

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps(meta, ensure_ascii=False) + "\n")
        for rec in entries:
            fh.write(json.dumps(rec, ensure_ascii=False) + "\n")

    print(json.dumps({"status": "PASS", "output": str(out_path), **meta}, ensure_ascii=False, indent=2))
    return 0 if not meta["errors"] else 2


def cmd_preflight(args: argparse.Namespace) -> int:
    manifest_path = Path(args.manifest)
    meta, entries = load_manifest(manifest_path)
    source = ensure_no_reparse_ancestors(Path(args.source or meta["source"]))
    target = ensure_no_reparse_ancestors(Path(args.target or meta["target"]))
    if paths_overlap(source, target):
        raise ValueError("Source and target directories must not overlap")

    reuse_map = parse_reuse_prefixes(args.reuse_prefix)
    source_check = verify_tree_against_manifest(
        source, entries, mode="full" if args.full_hash else "incremental"
    )

    copy_files = 0
    copy_bytes = 0
    reused_files = 0
    reused_bytes = 0
    reparse_items: list[str] = []
    for rec in entries:
        if rec.get("reparse") or rec.get("type") in ("reparse", "symlink"):
            reparse_items.append(rec["path"])
            continue
        if rec.get("type") != "file":
            continue
        _, origin = resolve_archive_path(rec["path"], target, reuse_map)
        if origin == "reused":
            reused_files += 1
            reused_bytes += int(rec.get("size", 0))
        else:
            copy_files += 1
            copy_bytes += int(rec.get("size", 0))

    probe = target
    while not probe.exists() and probe.parent != probe:
        probe = probe.parent
    usage = shutil.disk_usage(probe)
    required_with_margin = int(copy_bytes * 1.15)
    space_ok = usage.free >= required_with_margin
    target_exists = target.exists()

    reuse_check = None
    if reuse_map:
        reused_entries = [
            rec for rec in entries
            if rec.get("type") == "file"
            and resolve_archive_path(rec["path"], target, reuse_map)[1] == "reused"
        ]
        reuse_check = verify_tree_against_manifest(
            target, reused_entries, mode="full" if args.full_hash else "incremental", reuse_map=reuse_map
        )

    ready = (
        source_check["status"] == "PASS"
        and space_ok
        and (not target_exists or args.allow_existing_target)
        and (reuse_check is None or reuse_check["status"] == "PASS")
    )
    report = {
        "status": "READY" if ready else "BLOCKED",
        "checked_at": utc_now_iso(),
        "manifest": str(manifest_path),
        "source": str(source),
        "target": str(target),
        "target_exists": target_exists,
        "copy_files": copy_files,
        "copy_logical_bytes": copy_bytes,
        "required_bytes_with_15pct_margin": required_with_margin,
        "target_free_bytes": usage.free,
        "space_ok": space_ok,
        "reused_files": reused_files,
        "reused_logical_bytes": reused_bytes,
        "reparse_count": len(reparse_items),
        "reparse_examples": reparse_items[:20],
        "source_check": source_check,
        "reuse_check": reuse_check,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if ready else 2


def cmd_copy(args: argparse.Namespace) -> int:
    manifest_path = Path(args.manifest)
    meta, entries = load_manifest(manifest_path)
    source = ensure_no_reparse_ancestors(Path(args.source or meta["source"]))
    target = ensure_no_reparse_ancestors(Path(args.target or meta["target"]))
    output_dir = ensure_no_reparse_ancestors(Path(args.output_dir))

    if paths_overlap(source, target):
        raise ValueError("Source and target directories must not overlap")
    if paths_overlap(output_dir, source) or paths_overlap(output_dir, target):
        raise ValueError("Output directory must be outside source and target directories")

    reuse_map = parse_reuse_prefixes(args.reuse_prefix)
    if target.exists() and not args.resume:
        raise ValueError(f"Target already exists (refusing to overwrite; pass --resume to continue safely): {target}")

    planned_copy = 0
    planned_reused = 0
    planned_skipped_reparse = 0
    copied = 0
    resumed_verified = 0
    path_map: list[dict[str, Any]] = []

    if args.execute:
        target.mkdir(parents=True, exist_ok=True)
        output_dir.mkdir(parents=True, exist_ok=True)

    for rec in entries:
        rel = norm_rel(rec["path"])
        rtype = rec.get("type")
        if rec.get("reparse") or rtype in ("reparse", "symlink"):
            planned_skipped_reparse += 1
            continue
        if rtype == "directory":
            dst_dir, origin = resolve_archive_path(rel, target, reuse_map)
            if args.execute and origin == "canonical":
                dst_dir.mkdir(parents=True, exist_ok=True)
            continue
        if rtype != "file":
            continue

        dst_file, origin = resolve_archive_path(rel, target, reuse_map)
        if origin == "reused":
            planned_reused += 1
            path_map.append({"path": rel, "origin": "reused", "physical_path": str(dst_file), "sha256": rec.get("sha256")})
            continue

        planned_copy += 1
        src_file = source / rel
        if is_reparse_or_symlink(src_file):
            raise ValueError(f"Unexpected reparse point in source file: {src_file}")

        if args.execute:
            if dst_file.exists():
                if not args.resume:
                    raise ValueError(f"Refusing to overwrite existing archive file: {dst_file}")
                st = dst_file.lstat()
                if st.st_size != rec.get("size") or (rec.get("sha256") and sha256_file(dst_file) != rec["sha256"]):
                    raise ValueError(f"Existing destination file does not match manifest: {dst_file}")
                resumed_verified += 1
            else:
                copy_file_exclusive(
                    src_file,
                    dst_file,
                    rec.get("mtime_ns"),
                    expected_size=rec.get("size"),
                    expected_sha256=rec.get("sha256"),
                )
                copied += 1
        path_map.append({"path": rel, "origin": "canonical", "physical_path": str(dst_file), "sha256": rec.get("sha256")})

    map_file = output_dir / "archive-path-map.jsonl"
    if args.execute:
        with map_file.open("w", encoding="utf-8") as fh:
            for item in path_map:
                fh.write(json.dumps(item, ensure_ascii=False) + "\n")

    result = {
        "status": "COPIED" if args.execute else "DRY_RUN",
        "executed": bool(args.execute),
        "source": str(source),
        "target": str(target),
        "output_dir": str(output_dir),
        "path_map": str(map_file) if args.execute else None,
        "planned_copy_files": planned_copy,
        "planned_reused_files": planned_reused,
        "reparse_skipped": planned_skipped_reparse,
        "copied_files": copied,
        "resumed_verified_files": resumed_verified,
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


def cmd_verify(args: argparse.Namespace) -> int:
    _, entries = load_manifest(Path(args.manifest))
    root = ensure_no_reparse_ancestors(Path(args.root))
    reuse_map = parse_reuse_prefixes(args.reuse_prefix)
    report = verify_tree_against_manifest(
        root, entries, mode=args.mode, reuse_map=reuse_map, check_extra=args.check_extra
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["status"] == "PASS" else 2


def cmd_restore(args: argparse.Namespace) -> int:
    _, entries = load_manifest(Path(args.manifest))
    archive_root = ensure_no_reparse_ancestors(Path(args.archive_root))
    working_copy = ensure_no_reparse_ancestors(Path(args.working_copy))
    output_dir = ensure_no_reparse_ancestors(Path(args.output_dir))
    reuse_map = parse_reuse_prefixes(args.reuse_prefix)

    for protected in (archive_root, *reuse_map.values()):
        if paths_overlap(working_copy, protected):
            raise ValueError(f"working_copy must be strictly outside archive root: {protected}")
        if paths_overlap(output_dir, protected):
            raise ValueError(f"output_dir must be strictly outside archive root: {protected}")
    if paths_overlap(working_copy, output_dir):
        raise ValueError("working_copy and output_dir must not overlap")
    if working_copy.exists() and any(working_copy.iterdir()):
        raise ValueError(f"working_copy must be an empty directory: {working_copy}")

    restored_files = 0
    reparse_skipped = 0
    if args.execute:
        working_copy.mkdir(parents=True, exist_ok=True)
        output_dir.mkdir(parents=True, exist_ok=True)

    for rec in entries:
        rel = norm_rel(rec["path"])
        rtype = rec.get("type")
        if rec.get("reparse") or rtype in ("reparse", "symlink"):
            reparse_skipped += 1
            continue
        if rtype == "directory":
            if args.execute and rel != ".":
                (working_copy / rel).mkdir(parents=True, exist_ok=True)
            continue
        if rtype != "file":
            continue

        src_file, _ = resolve_archive_path(rel, archive_root, reuse_map)
        dst_file = working_copy / rel
        if args.execute:
            if is_reparse_or_symlink(src_file):
                raise ValueError(f"Refusing to follow reparse point during restore: {src_file}")
            copy_file_exclusive(
                src_file,
                dst_file,
                rec.get("mtime_ns"),
                expected_size=rec.get("size"),
                expected_sha256=rec.get("sha256"),
            )
        restored_files += 1

    verify_report = None
    if args.execute:
        verify_report = verify_tree_against_manifest(
            working_copy, entries, mode="full", check_extra=True
        )
        report_file = output_dir / "restore-verify.json"
        report_file.write_text(json.dumps(verify_report, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = not args.execute or (verify_report is not None and verify_report["status"] == "PASS")
    result = {
        "status": ("RESTORE_VERIFIED" if ok else "RESTORE_FAILED") if args.execute else "DRY_RUN",
        "executed": bool(args.execute),
        "archive_root": str(archive_root),
        "working_copy": str(working_copy),
        "output_dir": str(output_dir),
        "restored_files": restored_files,
        "reparse_skipped": reparse_skipped,
        "verify": verify_report,
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if ok else 2


def cmd_release_gate(args: argparse.Namespace) -> int:
    meta, _ = load_manifest(Path(args.manifest))
    unknown_count = int(args.unknown_consumers or 0)
    accepted_risks = list(args.cto_risk_acceptance or [])
    consumers_closed = bool(args.consumers_closed) and unknown_count == 0
    checks = {
        "archive_verified": bool(args.archive_verified),
        "restore_verified": bool(args.restore_verified),
        "consumers_closed": consumers_closed,
        "unknown_consumers_zero": unknown_count == 0,
        "global_handles_verified": bool(args.global_handles_verified),
    }
    all_pass = all(checks.values())
    gate = {
        "candidate": args.candidate or meta.get("candidate", "UNKNOWN"),
        "generated_at": utc_now_iso(),
        "source": meta.get("source"),
        "target": meta.get("target"),
        "file_count": meta.get("file_count"),
        "logical_bytes": meta.get("logical_bytes"),
        "allocated_single_link": meta.get("allocated_single_link"),
        "unknown_consumer_count": unknown_count,
        "cto_accepted_residual_risks": accepted_risks,
        "checks": checks,
        "decision": "RELEASE_READY" if all_pass else "BLOCKED",
        "awaiting_final_delete_approval": bool(all_pass),
        "note": "This tool never deletes source or archive data. UNKNOWN consumers always block release. CTO approval is required before any deletion.",
    }
    if args.output:
        out = ensure_no_reparse_ancestors(Path(args.output))
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(gate, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(gate, ensure_ascii=False, indent=2))
    return 0 if all_pass else 2


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="archive_migration.py",
        description="Unified, read-only-by-default historical asset migration standard (W2.70).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_inv = sub.add_parser("inventory", help="Scan a source directory safely without following reparse points.")
    p_inv.add_argument("--source", required=True)
    p_inv.set_defaults(func=cmd_inventory)

    p_man = sub.add_parser("manifest", help="Generate a W2.70.3-compatible JSONL SHA256 manifest.")
    p_man.add_argument("--source", required=True)
    p_man.add_argument("--output", required=True)
    p_man.add_argument("--candidate")
    p_man.add_argument("--target")
    p_man.add_argument("--overwrite", action="store_true")
    p_man.set_defaults(func=cmd_manifest)

    p_pre = sub.add_parser("preflight", help="Check source consistency, free disk space, and reuse archives.")
    p_pre.add_argument("--manifest", required=True)
    p_pre.add_argument("--source")
    p_pre.add_argument("--target")
    p_pre.add_argument("--reuse-prefix", action="append", default=[])
    p_pre.add_argument("--full-hash", action="store_true")
    p_pre.add_argument("--allow-existing-target", action="store_true")
    p_pre.set_defaults(func=cmd_preflight)

    p_cp = sub.add_parser("copy", help="Copy files to D: archive (dry-run by default; pass --execute to write).")
    p_cp.add_argument("--manifest", required=True)
    p_cp.add_argument("--source")
    p_cp.add_argument("--target")
    p_cp.add_argument("--output-dir", required=True)
    p_cp.add_argument("--reuse-prefix", action="append", default=[])
    p_cp.add_argument("--resume", action="store_true")
    p_cp.add_argument("--execute", action="store_true")
    p_cp.set_defaults(func=cmd_copy)

    p_ver = sub.add_parser("verify", help="Verify a directory tree against a JSONL manifest.")
    p_ver.add_argument("--manifest", required=True)
    p_ver.add_argument("--root", required=True)
    p_ver.add_argument("--mode", choices=("incremental", "full"), default="incremental")
    p_ver.add_argument("--reuse-prefix", action="append", default=[])
    p_ver.add_argument("--check-extra", action="store_true")
    p_ver.set_defaults(func=cmd_verify)

    p_res = sub.add_parser("restore", help="Restore verified archive to an isolated empty working-copy.")
    p_res.add_argument("--manifest", required=True)
    p_res.add_argument("--archive-root", required=True)
    p_res.add_argument("--working-copy", required=True)
    p_res.add_argument("--output-dir", required=True)
    p_res.add_argument("--reuse-prefix", action="append", default=[])
    p_res.add_argument("--execute", action="store_true")
    p_res.set_defaults(func=cmd_restore)

    p_gate = sub.add_parser("release-gate", help="Generate a source-release approval gate checklist (never deletes).")
    p_gate.add_argument("--manifest", required=True)
    p_gate.add_argument("--candidate")
    p_gate.add_argument("--archive-verified", action="store_true")
    p_gate.add_argument("--restore-verified", action="store_true")
    p_gate.add_argument("--consumers-closed", action="store_true")
    p_gate.add_argument("--unknown-consumers", type=int, default=0)
    p_gate.add_argument("--cto-risk-acceptance", action="append", default=[])
    p_gate.add_argument("--global-handles-verified", action="store_true")
    p_gate.add_argument("--output")
    p_gate.set_defaults(func=cmd_release_gate)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (OSError, ValueError) as exc:
        print(json.dumps({"status": "ERROR", "error": str(exc)}, ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
