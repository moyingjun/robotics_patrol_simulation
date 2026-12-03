"""Read a live Gazebo JSONL sequence without consuming an unfinished record."""
import json


def seek_tail(stream):
    end = stream.seek(0, 2)
    start = max(0, end - 4096)
    stream.seek(start)
    last_newline = stream.read(end - start).rfind(b"\n")
    stream.seek(start + last_newline + 1 if last_newline >= 0 else 0)


def complete_rows(stream):
    while True:
        start = stream.tell()
        line = stream.readline()
        if not line:
            return
        if not line.endswith(b"\n"):
            stream.seek(start)
            return
        yield json.loads(line)

