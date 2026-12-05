"""A reproducible initramfs archive (newc cpio): the same files give the same bytes on every run
and every host (fixed inode numbers, owners and times; sorted), so a lock-step run that boots it
repeats exactly. macOS's cpio writes real inode numbers.

    python3 controller/mkcpio.py OUT.cpio DEST=SOURCE[:MODE] ...    (DEST like usr/bin/standstill)
"""
import os, sys

def entry(name: str, mode: int, data: bytes, ino: int) -> bytes:
    name_b = name.encode() + b"\0"
    fields = [ino, mode, 0, 0, 1, 1_767_225_600, len(data), 0, 0, 0, 0, len(name_b), 0]
    head = b"070701" + b"".join(b"%08X" % f for f in fields)
    pad = lambda n: b"\0" * (-n % 4)
    return head + name_b + pad(len(head) + len(name_b)) + data + pad(len(data))

def main() -> None:
    out, specs = sys.argv[1], sys.argv[2:]
    files = {}
    for s in specs:
        dest, src = s.split("=", 1)
        mode = 0o755
        if ":" in src:
            src, m = src.rsplit(":", 1)
            mode = int(m, 8)
        files[dest.strip("/")] = (open(src, "rb").read(), mode)
    dirs = sorted({"/".join(d.split("/")[:i]) for d in files for i in range(1, d.count("/") + 1)})
    blob, ino = b"", 1
    for d in dirs:
        blob += entry(d, 0o040755, b"", ino); ino += 1
    for name in sorted(files):
        data, mode = files[name]
        blob += entry(name, 0o100000 | mode, data, ino); ino += 1
    blob += entry("TRAILER!!!", 0, b"", 0)
    open(out, "wb").write(blob)

if __name__ == "__main__":
    main()
