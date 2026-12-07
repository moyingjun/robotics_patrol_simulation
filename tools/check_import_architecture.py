#!/usr/bin/env python3
"""Incremental Python import architecture ratchet gate (W2.71-02).

Prevents regression by enforcing ceilings on:
- sys.path mutations across the repository (ratchet down each P2 batch)
- backend/ sys.path mutations (strictly 0)
- non-shim importlib.util.spec_from_file_location dynamic loaders
- top-level package static import cycles (strictly 0)
"""
from __future__ import annotations

import ast
from collections import defaultdict
import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[1]

MAX_SYS_PATH_MUTATIONS = 139
MAX_BACKEND_SYS_PATH = 0
MAX_NON_SHIM_DYN_LOADERS = 21


def audit_repo(repo: Path = REPO) -> dict:
    py_files = sorted(
        p for p in repo.rglob("*.py")
        if ".git" not in p.parts and "packages" not in p.parts and "__pycache__" not in p.parts
    )
    sys_path_sites = []
    non_shim_dyn = []
    pkg_graph: dict[str, set[str]] = defaultdict(set)

    def pkg_of(p: Path) -> str:
        rel = p.relative_to(repo)
        if rel.parts[0] == "modules" and len(rel.parts) >= 2:
            return f"modules.{rel.parts[1]}"
        return rel.parts[0]

    known_pkgs = {pkg_of(p) for p in py_files}

    for p in py_files:
        rel = str(p.relative_to(repo)).replace("\\", "/")
        src = p.read_text(encoding="utf-8", errors="replace")
        is_compat_shim = "W2.71-01 compatibility forwarding shim" in src
        try:
            tree = ast.parse(src, filename=rel)
        except SyntaxError:
            continue
        src_pkg = pkg_of(p)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    for kp in known_pkgs:
                        if kp != src_pkg and (alias.name == kp or alias.name.startswith(kp + ".")):
                            pkg_graph[src_pkg].add(kp)
            elif isinstance(node, ast.ImportFrom) and node.module:
                for kp in known_pkgs:
                    if kp != src_pkg and (node.module == kp or node.module.startswith(kp + ".")):
                        pkg_graph[src_pkg].add(kp)
            elif isinstance(node, ast.Call):
                fn = ast.unparse(node.func)
                if fn in ("sys.path.insert", "sys.path.append", "sys.path.extend"):
                    sys_path_sites.append({"file": rel, "line": node.lineno, "kind": fn})
                elif "spec_from_file_location" in fn and not is_compat_shim and not rel.startswith("test_"):
                    non_shim_dyn.append({"file": rel, "line": node.lineno})
            elif isinstance(node, (ast.Assign, ast.AugAssign)):
                targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                for t in targets:
                    ts = ast.unparse(t)
                    if ts == "sys.path" or ts.startswith("sys.path["):
                        sys_path_sites.append({"file": rel, "line": node.lineno, "kind": "slice_or_aug"})

    cycles = []
    visited, on_stack, stack = set(), set(), []

    def dfs(u: str) -> None:
        visited.add(u)
        on_stack.add(u)
        stack.append(u)
        for v in sorted(pkg_graph.get(u, ())):
            if v not in visited:
                dfs(v)
            elif v in on_stack:
                cycles.append(stack[stack.index(v):] + [v])
        stack.pop()
        on_stack.remove(u)

    for node in sorted(known_pkgs):
        if node not in visited:
            dfs(node)

    backend_sys_path = [s for s in sys_path_sites if s["file"].startswith("backend/")]
    ok = (
        len(sys_path_sites) <= MAX_SYS_PATH_MUTATIONS
        and len(backend_sys_path) <= MAX_BACKEND_SYS_PATH
        and len(non_shim_dyn) <= MAX_NON_SHIM_DYN_LOADERS
        and len(cycles) == 0
    )
    return {
        "status": "PASS" if ok else "FAIL",
        "sys_path_count": len(sys_path_sites),
        "max_sys_path": MAX_SYS_PATH_MUTATIONS,
        "backend_sys_path_count": len(backend_sys_path),
        "non_shim_dyn_loaders": len(non_shim_dyn),
        "max_non_shim_dyn_loaders": MAX_NON_SHIM_DYN_LOADERS,
        "static_pkg_cycles": cycles,
    }


def main() -> int:
    result = audit_repo()
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
