# hscalib-engine

Offline calibration job engine for ORBVI 4VL / 4V Lite devices. It is the single shared source
of the Python package `hscalib_core`, used by:

- **ORBVI Studio** (`native/orbvi-calibration/engine`, git submodule), wrapped by Studio's own
  `studio_calibration` service for macOS, Windows and Linux desktop builds;
- **factory calibration stations**, wrapped by an internal station service (web UI, archiving,
  operator login) that also pins this repository as a git submodule.

Neither consumer may carry a modified copy: change the engine here, then bump the submodule in
each consumer.

## Contents

| Path | Purpose |
| --- | --- |
| `hscalib_core/jobs.py`, `store.py`, `worker.py`, `adapters.py`, `progress.py` | Job creation with frozen input/tool snapshots (SHA-256), SQLite queue, isolated worker processes, result collection and quality gates |
| `native_sdk.py`, `native_task.py`, `device.py`, `preview.py`, `guidance.py`, `samples.py` | Station A: SDK bridge (ctypes) capture, live preview, checkerboard coverage guidance, sample selection, TSCM solve |
| `station_b.py`, `b_positions.py` | Station B: per-stop FAST feature extraction and joint camera–LiDAR solve |
| `vins*.py` | Four-direction stereo–IMU (VINS) capture, ROS1 bag export and Kalibr solve |
| `installation.py`, `camera_export.py`, `products.py` | Device packages, SDK installation with read-back, 4VL / 4V Lite product profiles |
| `scripts/fast_native.py` | ROS-free FAST-Calib2 adapter (standard library only) |
| `scripts/fast_container.py`, `scripts/kalibr_container.py`, `docker_tools.py` | Offline Docker fallbacks for FAST and Kalibr |
| `scripts/inspect_mcap_crc.py` | Read-only MCAP CRC diagnosis used after a recording read error |

The native SDK bridge (`libhscalib_sdk_bridge`), FAST-Calib2, TSCM and Kalibr binaries are not
part of this repository; tool paths come from the consumer's tools configuration.

## Usage

Python 3.10+, no runtime dependencies. Put the repository root on `PYTHONPATH`:

```bash
PYTHONPATH=/path/to/hscalib-engine python3 -m hscalib_core worker --data /path/to/data
```

Relative `scripts/...` paths in tool configurations resolve against the consumer's tools file,
so consumers reference them as `<submodule>/scripts/...`.

## Development

```bash
python3 -m pip install pytest
python3 tools/check_public.py   # this repository is public: no internal hosts, addresses or credentials
python3 -m pytest -q
```

Factory-station defaults stay strict (`FailOnLoss`, 5 Hz unlimited station A sampling); desktop
callers pass their own limits per job.

## License

[MPL-2.0](LICENSE)
