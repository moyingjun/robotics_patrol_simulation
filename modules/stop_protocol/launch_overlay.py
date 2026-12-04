"""Generate an isolated Jazzy navigation launch with the arbiter feeding the smoother."""

import argparse
import ast
from hashlib import sha256
from pathlib import Path


def derive(text):
    regions = []
    lines = text.splitlines(keepends=True)
    offsets = [0]
    for line in lines:
        offsets.append(offsets[-1] + len(line.encode("utf-8")))
    for node in ast.walk(ast.parse(text)):
        if not isinstance(node, ast.Call):
            continue
        keywords = {item.arg: item.value for item in node.keywords}
        package = keywords.get("package")
        if not isinstance(package, ast.Constant) or package.value != "nav2_velocity_smoother":
            continue
        remappings = keywords.get("remappings")
        if remappings is None:
            raise ValueError("velocity smoother remappings unavailable")
        matches = [item.elts[1] for item in ast.walk(remappings)
                   if isinstance(item, ast.Tuple) and len(item.elts) == 2
                   and [value.value if isinstance(value, ast.Constant) else None for value in item.elts]
                   == ["cmd_vel", "cmd_vel_nav"]]
        if len(matches) != 1:
            raise ValueError("unexpected remapping for velocity smoother")
        hit = matches[0]
        regions.append((offsets[hit.lineno - 1] + hit.col_offset,
                        offsets[hit.end_lineno - 1] + hit.end_col_offset))
    if not regions:
        raise ValueError("no velocity smoother found in upstream launch")
    source = text.encode("utf-8")
    for start, end in sorted(regions, reverse=True):
        literal = source[start:end]
        updated = literal.replace(b"cmd_vel_nav", b"cmd_vel_arbitrated")
        source = source[:start] + updated + source[end:]
    return source.decode("utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("upstream", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--expected-sha256", required=True)
    args = parser.parse_args()
    raw = args.upstream.read_bytes()
    digest = sha256(raw).hexdigest()
    if digest != args.expected_sha256.lower():
        parser.error("unexpected upstream navigation launch hash")
    derived = derive(raw.decode("utf-8"))
    header = f"# W2.66-B/C navigation overlay. Upstream navigation_launch.py SHA256 {digest}\n"
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        stream.write(header + derived)


if __name__ == "__main__":
    main()
