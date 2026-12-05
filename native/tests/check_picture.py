"""Single-picture replay with synthetic cells. No recordings or third-party packages required."""
import subprocess
import sys
import tempfile
from pathlib import Path


def pack(bits, count):
    # Inverse of the wire order. Bit strings can be identical across layouts
    # even though the split between sign and magnitude pairs moves.
    bits = bits.ljust(4 * count, "0")
    assert len(bits) == 4 * count
    return bytes(sum(int(bits[2 * i + j % 2 + (j // 2) * 2 * count]) << j
                     for j in range(4)) for i in range(count))


def unit(y, c):
    # Luma code 6 and a six-bit group, chroma code 4. All coefficients
    # fit in the shortest layout. Give the two halves different signs.
    luma = "000110110" + "0" * 12
    chroma = "00100" + "0" * 5
    return (b"".join(pack(luma + sign + "101001" * 9, y) for sign in "01")
            + b"".join(pack(chroma + sign + "01101" * 4, c) for sign in "10"))


def check(replay, file):
    def run(data, *args):
        file.write_bytes(data)
        return subprocess.check_output([replay, *args, str(file)])

    legacy = run(unit(22, 9).ljust(334180, b"\0"), "--from-bits")

    def tile(rgb, width, x, y, lines):
        return b"".join(rgb[p:p + 64] for p in
                        (4 * (i * width + x) for i in range(y, y + lines)))

    expected = tile(legacy, 960, 0, 0, 8)
    blank = tile(legacy, 960, 16, 0, 8)
    assert expected != blank

    for mode, w, h, y, c in [("720p60", 960, 720, 20, 8), ("540p90", 720, 540, 23, 10),
                              ("540p60", 720, 540, 22, 9)]:
        args = ("--picture", mode)
        block = unit(y, c)
        cols, rows = w // 16, (h + 7) // 8
        data = bytearray(rows * cols * len(block))
        for index in (cols, rows * cols - 1):
            data[index * len(block):(index + 1) * len(block)] = block
        rgb = run(data, *args)
        assert len(rgb) == w * h * 4
        assert tile(rgb, w, 0, 0, 8) == blank
        for x, row in [(0, 1), (w - 16, rows - 1)]:
            lines = min(8, h - 8 * row)
            actual = tile(rgb, w, x, 8 * row, lines)
            assert max(abs(a - b) for a, b in zip(actual, expected)) <= 1
        assert run(block[:-3], *args) == run(block[:-3].ljust(len(data), b"\0"), *args)
        for invalid in (b"", data + b"\0"):
            file.write_bytes(invalid)
            assert subprocess.run([replay, *args, str(file)], capture_output=True).returncode == 2

    # Chroma code 6 uses bits 36 and 37 in the 40-bit block.
    def wide_chroma(tail):
        cb = pack("00110" + "0" * 31 + tail, 10)
        return run(bytes(46) + cb + bytes(10), "--picture", "540p90")

    assert wide_chroma("00") != wide_chroma("11")

    # Luma code 6, group width 7 and CFIELD 1. The last magnitude is at bit 88.
    def wide_luma(tail):
        y = pack("0001101110001".ljust(88, "0") + tail, 23)
        return run(y + bytes(43), "--picture", "540p90")

    assert wide_luma("0") != wide_luma("1")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        check(sys.argv[1], Path(directory) / "frame.cells")
