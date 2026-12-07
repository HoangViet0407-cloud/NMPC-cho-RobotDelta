"""Build/check the simulation-only folder and ZIP (Python 3.9+, standard library).

Run from any directory: python tools/package_simulation.py [--check]
Edit original sources, not simulation/RobotDelta_Simulation (generated copy).
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "simulation" / "RobotDelta_Simulation"
ARCHIVE = DEST.parent / "RobotDelta_Simulation.zip"
TEMPLATES = ROOT / "tools" / "simulation_bundle"
MANIFEST = "MANIFEST.json"
EXTENSIONS = {
    "cad": {".step", ".xml"}, "models": {".slx", ".m"},
    "params": {".m"}, "lib": {".m"}, "nmpc": {".m"},
    "tools": {".m"}, "experiments": {".m"},
}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def payload():
    names = subprocess.check_output(
        ["git", "ls-files", "-z"], cwd=ROOT).decode("utf-8").split("\0")
    files = {}
    for name in sorted(filter(None, names)):
        path = Path(name)
        part = path.parts[0]
        if part not in EXTENSIONS or path.suffix.lower() not in EXTENSIONS[part]:
            continue
        if part == "tools" and len(path.parts) != 2:
            continue
        data = (ROOT / path).read_bytes()
        if path.suffix.lower() in {".m", ".xml"}:
            data = data.replace(b"\r\n", b"\n")
        files[path.as_posix()] = data
    for path in sorted(TEMPLATES.iterdir()):
        if path.is_file():
            files[path.name] = path.read_bytes().replace(b"\r\n", b"\n")
    required = ["START_HERE.m", "BUILD_NMPC.m", "README.md",
                "models/RobotDelta_Sim.slx", "models/RobotDelta_NMPC.slx",
                "models/import/RobotDelta_DataFile.m", "cad/solidworks/Khung.STEP",
                "nmpc/rd_nmpc_assert_config.m", "params/RobotDelta_JointTravel.m"]
    assert all(name in files for name in required), "Missing required source"
    assert len([n for n in files if n.lower().endswith(".step")]) == 12
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true",
                        help="Check generated folder/ZIP against current sources")
    args = parser.parse_args()
    files = payload()
    manifest = {
        "format": 1,
        "description": "Simulation sources and CAD only; rebuild NMPC on recipient computer.",
        "tested_environment": {
            "matlab": "R2025b", "os": "Windows x64", "casadi": "3.7.2",
            "acados_commit": "f186f2a5c044efe4231d9d91404bc6d03d0ffb08",
        },
        "files": {name: {"bytes": len(data), "sha256": digest(data)}
                  for name, data in sorted(files.items())},
    }
    files[MANIFEST] = (json.dumps(manifest, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    if args.check:
        assert DEST.is_dir() and ARCHIVE.is_file(), "Run packager first"
        actual = {p.relative_to(DEST).as_posix() for p in DEST.rglob("*") if p.is_file()}
        assert actual == set(files), "Bundle has missing/extra files (possibly local/cache data)"
        for name, data in files.items():
            assert (DEST / name).read_bytes() == data, f"Stale bundle source: {name}"
        with zipfile.ZipFile(ARCHIVE) as z:
            expected = {DEST.name + "/" + n for n in files}
            assert set(z.namelist()) == expected and len(z.namelist()) == len(expected)
            assert z.testzip() is None, "Damaged ZIP"
            for name, data in files.items():
                assert z.read(DEST.name + "/" + name) == data, f"Stale ZIP: {name}"
        print(f"PASS: folder and ZIP match {len(files)} files; no runtime/private directories.")
        return

    # Refuse to overwrite a copy that someone has run or edited manually.
    if DEST.exists():
        assert DEST.resolve().parent == (ROOT / "simulation").resolve()
        assert (DEST / MANIFEST).is_file(), "Destination is not a generated bundle"
        old = json.loads((DEST / MANIFEST).read_text(encoding="utf-8"))["files"]
        actual = {p.relative_to(DEST).as_posix() for p in DEST.rglob("*") if p.is_file()}
        assert actual == set(old) | {MANIFEST}, "Extra/missing files: use a clean generated folder"
        for name, info in old.items():
            p = DEST / name
            assert p.resolve().is_relative_to(DEST.resolve()) and not p.is_symlink()
            assert digest(p.read_bytes()) == info["sha256"], f"Edited generated file: {name}"
        for name in set(old) - set(files):
            (DEST / name).unlink()
    DEST.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():
        p = DEST / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
    # Fixed timestamps/order make repeated ZIPs reproducible; no absolute machine paths.
    with zipfile.ZipFile(ARCHIVE, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for name, data in sorted(files.items()):
            info = zipfile.ZipInfo(DEST.name + "/" + name, (2026, 11, 14, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o100644 << 16
            z.writestr(info, data)
    print(f"Created {DEST}: {len(files)} files, {sum(map(len, files.values())) / 1e6:.2f} MB")
    print(f"ZIP: {ARCHIVE} ({ARCHIVE.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
