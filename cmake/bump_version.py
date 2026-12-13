"""Advance the firmware version once per release, independent of build count."""
from pathlib import Path
import re


def next_version(version: str) -> str:
    if not re.fullmatch(r"(0|[1-9][0-9]*)\.[0-9]\.[0-9]", version):
        raise ValueError(f"Invalid firmware version {version!r}")
    major, minor, patch = map(int, version.split("."))
    carry, patch = divmod(patch + 1, 10)
    carry, minor = divmod(minor + carry, 10)
    return f"{major + carry}.{minor}.{patch}"


def bump(root: Path) -> str:
    cmake, readme = root / "CMakeLists.txt", root / "README.md"
    config = cmake.read_text(encoding="utf-8")
    docs = readme.read_text(encoding="utf-8")
    # Only the base version is incremented. CMake adds -diag to diagnostic builds.
    match = re.search(r'^set\(PROJECT_VER "([0-9.]+)"\)$', config, re.M)
    if not match or docs.count(f"**固件 {match[1]}。**") != 1:
        raise ValueError("Check that CMakeLists.txt and the README firmware heading agree")
    old = match[1]
    new = next_version(old)
    cmake.write_text(config[:match.start(1)] + new + config[match.end(1):], encoding="utf-8")
    readme.write_text(docs.replace(f"**固件 {old}。**", f"**固件 {new}。**"), encoding="utf-8")
    return new


if __name__ == "__main__":
    print(bump(Path(__file__).resolve().parents[1]))
