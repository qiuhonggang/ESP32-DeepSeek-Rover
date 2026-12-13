"""Test decimal rollover and README synchronization without editing the checkout."""
from pathlib import Path
from tempfile import TemporaryDirectory
import runpy

root = Path(__file__).resolve().parents[1]
version = runpy.run_path(str(root / "cmake/bump_version.py"))
for old, new in (("1.2.0", "1.2.1"), ("1.2.9", "1.3.0"), ("1.9.9", "2.0.0"), ("9.9.9", "10.0.0")):
    assert version["next_version"](old) == new

for invalid in ("1.1.22", "1.10.0", "1.2.3-diag", "1.0", "01.2.3"):
    try:
        version["next_version"](invalid)
    except ValueError:
        continue
    raise AssertionError(invalid)

with TemporaryDirectory() as temporary:
    test = Path(temporary)
    for name in ("CMakeLists.txt", "README.md"):
        (test / name).write_bytes((root / name).read_bytes())
    for _ in range(100):
        new = version["bump"](test)
        assert f'set(PROJECT_VER "{new}")' in (test / "CMakeLists.txt").read_text()
        assert f"**固件 {new}。**" in (test / "README.md").read_text(encoding="utf-8")
    before = (test / "CMakeLists.txt").read_bytes()
    (test / "README.md").write_text("out of sync")
    try:
        version["bump"](test)
    except ValueError:
        assert (test / "CMakeLists.txt").read_bytes() == before
    else:
        raise AssertionError("version advanced despite a mismatched heading")
print("PASS decimal rollover, 100 release increments, invalid versions and README mismatch")
