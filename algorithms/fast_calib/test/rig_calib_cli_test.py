"""Exercise the CLI's accepted result and every documented failure exit code.

The fixture's own "thresholds" are removed: every run that wants the quality gate asks for it.
"""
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

        def run(name, manifest, expected, output=None, gated=True):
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
                if gated:
                    assert report["quality_gate"] == "applied" and bool(report["passed"]) == (expected == 0)
                else:
                    assert report["quality_gate"] == "not_requested" and "passed" not in report
                    assert all(m["gated"] == 0 and "threshold" not in m for m in report["metrics"])
                outputs = list(reports[0].parent.glob("cam*_livo2.yaml"))
                assert len(outputs) == (4 if expected == 0 else 0)
                return report, reports[0].parent
            return None, None

        data.pop("thresholds", None)
        data.pop("T_imu_lidar", None)
        gate = copy.deepcopy(data)
        gate["thresholds"] = {}  # the engine's default limits
        run("input_failure", {"thresholds": {}}, 2)
        camera = copy.deepcopy(gate)
        camera.setdefault("solver", {})["max_board_reproj_rms_px"] = 0.01
        run("camera_failure", camera, 3)
        lidar = copy.deepcopy(gate)
        lidar["scenes"][0]["lidar_centers"] = lidar["scenes"][0]["lidar_centers"][:3]
        run("lidar_failure", lidar, 4)
        solver = copy.deepcopy(gate)
        solver.setdefault("solver", {})["max_iterations"] = 1
        run("solver_failure", solver, 5)
        rejected, _ = run("quality_failure", gate, 6)
        assert any(m["name"] == "leave_one_out_rotation_deg" and not m["passed"] for m in rejected["metrics"])
        # The same data without a requested gate: solved, metrics reported, the caller judges.
        ungated, _ = run("no_quality_gate", data, 0, gated=False)
        assert "T_cam0_imu" not in ungated and "T_imu_lidar" not in ungated
        with_imu = copy.deepcopy(data)
        with_imu["T_imu_lidar"] = [[1, 0, 0, -0.011], [0, 1, 0, -0.02329], [0, 0, 1, 0.04412], [0, 0, 0, 1]]
        imu, _ = run("imu", with_imu, 0, gated=False)
        lidar_imu = [row[3] for row in with_imu["T_imu_lidar"][:3]]
        expected_imu = [imu["T_cam0_lidar"][r][3] - sum(imu["T_cam0_lidar"][r][c] * lidar_imu[c] for c in range(3))
                        for r in range(3)]
        assert all(abs(imu["T_cam0_imu"][r][3] - expected_imu[r]) < 1e-12 for r in range(3))
        blocked_output = root / "not_a_directory"
        blocked_output.write_text("existing file")
        run("output_failure", gate, 7, blocked_output)
        accepted = copy.deepcopy(gate)
        # Explicit test-only tolerance accommodates the measured legacy hole board.
        # The production default remains 0.1 degrees.
        accepted["thresholds"]["max_leave_one_out_rotation_deg"] = 0.11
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
        print(f"CLI: exits 0,2,3,4,5,6,7 verified, ungated and IMU runs; reference {rotation:.8g} deg / {translation*1000:.8g} mm; repeated runs isolated")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--fixture", type=Path, required=True)
    options = parser.parse_args()
    check_cli(options.binary.resolve(), options.fixture.resolve())
