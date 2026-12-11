"""Export the current campus perception and brake setup alongside the pinned school driver."""

import argparse
import hashlib
import json
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE_COMMIT = "fc761259081135bd57e7d9a478f6314f5b9544c2"
BASE_DRIVER_SHA = "4e0cb0b8b7263f70e2eccd90855bc1f521d046ef32ddc1406d792f92b28cd95c"
PACKAGE = "campus_school_corrected"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def export(school_adapter, output):
    driver = (school_adapter / "campus_latest.py").read_bytes().replace(b"\r\n", b"\n")
    if digest(driver) != BASE_DRIVER_SHA:
        raise ValueError("Expected the school's verified fc76125 driving adapter")

    # Only change module binding, registration and provenance. Camera checks,
    # low-level decisions and the warning-to-brake action remain the tested driver.
    source = driver.decode().replace("from release.", "from .")
    source = source.replace("campus_latest_rule", "campus_corrected_rule")
    source = source.replace("class CampusLatestRule(", "class CampusCorrectedRule(")
    source = source.replace(
        f'RELEASE_COMMIT = "{BASE_COMMIT}"',
        f'SOURCE_INFO = {{"school_base_commit": "{BASE_COMMIT}", '
        f'"school_base_adapter_sha256": "{BASE_DRIVER_SHA}",\n'
        '    "sources_sha256": {name: sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()\n'
        '                       for name in ("campus_forecast.py", "campus_detector.py", "bus_brakes.py")}}',
    )
    source = source.replace('"release_commit": RELEASE_COMMIT', "**SOURCE_INFO")

    inputs = {
        "campus_forecast.py": ROOT / "campus_vla/perception/campus_forecast.py",
        "campus_detector.py": ROOT / "campus_vla/perception/campus_detector.py",
        "bus_brakes.py": ROOT / "campus_vla/sim/bus_brakes.py",
    }
    files = {name: path.read_bytes() for name, path in inputs.items()}
    files["controller.py"] = source.encode()
    files["yolo.py"] = b"from campus_vla.perception.yolo import Detection as Detection\n"
    files["__init__.py"] = (
        b"from .bus_brakes import configure_bus_brakes as configure_bus_brakes\n"
        b"from .controller import CampusCorrectedRule as CampusCorrectedRule\n"
    )
    output.mkdir(parents=True, exist_ok=True)
    target = output / PACKAGE
    if target.exists():
        raise FileExistsError(f"Use a fresh destination or move the existing export: {target}")
    with tempfile.TemporaryDirectory(dir=output) as temporary:
        staging = Path(temporary) / PACKAGE
        staging.mkdir()
        for name, contents in files.items():
            (staging / name).write_bytes(contents)
        manifest = {
            "adapter": "campus_corrected_rule",
            "school_base_commit": BASE_COMMIT,
            "school_base_adapter_sha256": BASE_DRIVER_SHA,
            "sha256": {name: digest(data) for name, data in files.items()},
            "sha256_lf": {name: digest(data.replace(b"\r\n", b"\n")) for name, data in files.items()},
        }
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        staging.rename(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--school-adapter", type=Path, required=True, help="Directory containing campus_latest.py")
    parser.add_argument("--output", type=Path, required=True, help="Parent of the new campus_school_corrected package")
    args = parser.parse_args()
    print(export(args.school_adapter, args.output))
