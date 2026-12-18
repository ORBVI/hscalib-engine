"""Exercise the CLI's accepted result and every documented failure exit code."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import tempfile


def check_cli(binary, fixture):
    data = json.loads(Path(fixture).read_text())
    with tempfile.TemporaryDirectory(prefix="orbvi_cli_") as temporary:
        root = Path(temporary)

        def run(name, manifest, expected, output=None):
            path = root / (name + ".json")
            path.write_text(json.dumps(manifest, allow_nan=False))
            destination = output or root / name
            completed = subprocess.run([str(binary), "--input", str(path), "--output", str(destination)],
                                       capture_output=True, text=True, timeout=120)
            assert completed.returncode == expected, (name, completed.returncode, completed.stdout, completed.stderr)
            reports = list(destination.glob("*/report.json")) if destination.is_dir() else []
            if expected != 7:
                assert len(reports) == 1, (name, reports)
                report = json.loads(reports[0].read_text(), parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
                assert report["exit_code"] == expected
                assert bool(report["passed"]) == (expected == 0)
                outputs = list(reports[0].parent.glob("cam*_livo2.yaml"))
                assert len(outputs) == (4 if expected == 0 else 0)
                return report, reports[0].parent
            return None, None

        run("input_failure", {}, 2)
        camera = copy.deepcopy(data)
        camera.setdefault("solver", {})["max_board_reproj_rms_px"] = 0.01
        run("camera_failure", camera, 3)
        lidar = copy.deepcopy(data)
        lidar["scenes"][0]["lidar_centers"] = lidar["scenes"][0]["lidar_centers"][:3]
        run("lidar_failure", lidar, 4)
        solver = copy.deepcopy(data)
        solver.setdefault("solver", {})["max_iterations"] = 1
        run("solver_failure", solver, 5)
        rejected, _ = run("quality_failure", data, 6)
        assert any(m["name"] == "leave_one_out_rotation_deg" and not m["passed"] for m in rejected["metrics"])
        blocked_output = root / "not_a_directory"
        blocked_output.write_text("existing file")
        run("output_failure", data, 7, blocked_output)
        accepted = copy.deepcopy(data)
        # Explicit test-only tolerance accommodates the measured legacy hole board.
        # The production default remains 0.1 degrees.
        accepted.setdefault("thresholds", {})["max_leave_one_out_rotation_deg"] = 0.11
        result, directory = run("accepted", accepted, 0)
        actual, expected = result["T_cam0_lidar"], data["expected_T_cam0_lidar"]
        trace = sum(actual[r][c] * expected[r][c] for r in range(3) for c in range(3))
        rotation = math.degrees(math.acos(min(1.0, max(-1.0, (trace - 1) / 2))))
        translation = math.sqrt(sum((actual[r][3] - expected[r][3]) ** 2 for r in range(3)))
        assert rotation < 0.01 and translation < 0.0005, (rotation, translation)
        assert result["stage"] == "joint_calibration"
        assert len(result["cameras"]) == 4 and len(result["leave_one_out"]) == 12
        sentinel = directory / "preserved.txt"
        sentinel.write_text("previous run")
        completed = subprocess.run([str(binary), "--input", str(root / "accepted.json"),
                                    "--output", str(root / "accepted")], capture_output=True, text=True, timeout=120)
        assert completed.returncode == 0 and sentinel.read_text() == "previous run"
        assert len(list((root / "accepted").glob("*/report.json"))) == 2
        print(f"CLI: exits 0,2,3,4,5,6,7 verified; reference {rotation:.8g} deg / {translation*1000:.8g} mm; repeated runs isolated")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--fixture", type=Path, required=True)
    options = parser.parse_args()
    check_cli(options.binary.resolve(), options.fixture.resolve())
