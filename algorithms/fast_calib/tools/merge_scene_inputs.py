"""Combine per-run scene.json files; reject duplicate scenes and mixed rigs/settings."""
import argparse
import copy
import json
from pathlib import Path


def merge(paths):
    output = None
    names = set()
    for path in map(Path, paths):
        data = json.loads(path.read_text())
        config = Path(data["camera_config_path"])
        data["camera_config_path"] = str((path.parent / config).resolve() if not config.is_absolute() else config.resolve())
        for scene in data["scenes"]:
            for observation in scene["observations"]:
                if "image" in observation:
                    image = Path(observation["image"])
                    observation["image"] = str((path.parent / image).resolve() if not image.is_absolute() else image.resolve())
        if output is None:
            output = copy.deepcopy(data)
            output["scenes"] = []
        for key in ("camera_config_path", "max_incidence_deg", "board", "solver", "thresholds", "T_imu_lidar"):
            if data.get(key) != output.get(key):
                raise ValueError(f"{path}: inconsistent {key}")
        for scene in data["scenes"]:
            if not scene.get("name") or scene["name"] in names:
                raise ValueError(f"{path}: empty or duplicate scene name {scene.get('name')}")
            names.add(scene["name"])
            output["scenes"].append(scene)
    if output is None:
        raise ValueError("no scene inputs")
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    result = merge(args.inputs)
    with Path(args.output).open("x") as destination:
        json.dump(result, destination, indent=2, allow_nan=False)
    print(f"Wrote {len(result['scenes'])} scenes to {args.output}")
