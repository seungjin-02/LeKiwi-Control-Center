"""Verify all browser assets and package modules are present in the wheel."""

from pathlib import Path
import zipfile

root = Path(__file__).resolve().parents[1]
packages = list((root / "dist").glob("*.whl"))
if len(packages) != 1:
    raise SystemExit(f"Expected one wheel, found {len(packages)}")
package = root / "src" / "lekiwi_control_center"
expected = {
    f"lekiwi_control_center/{p.relative_to(package).as_posix()}"
    for p in package.rglob("*")
    if p.is_file() and p.suffix in {".py", ".html", ".js", ".css", ".json", ".bin", ".svg"}
}
with zipfile.ZipFile(packages[0]) as wheel:
    assert wheel.testzip() is None, "Wheel ZIP integrity failure"
    missing = expected.difference(wheel.namelist())
    assert not missing, f"Missing package files: {sorted(missing)}"
    for item in expected:
        relative = item.split("/", 1)[1]
        assert wheel.read(item) == (package / relative).read_bytes(), f"Changed file: {item}"
print(f"Verified {len(expected)} packaged source and UI files")
