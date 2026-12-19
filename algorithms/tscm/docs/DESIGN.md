# TSCM clean-room implementation: design, sources and validation

Status: implementation of 2026-12-18, replacing the earlier `algorithms/tscm/` snapshot.

## 1. Why a reimplementation

The earlier snapshot of TSCM_Calib combined ORBVI code with third-party code (camera model,
corner detector, multi-camera calibration and the program's `main`) whose public upstream
repository carries no license, so it could not be redistributed. This directory replaces that
code with an implementation written from the published method, keeping ORBVI's own files and
every interface that ORBVI products depend on.

## 2. Clean-room procedure

* **Not read**: the third-party files of the earlier snapshot and of its public upstream
  (`DetectCorner/*`, `TS.cpp/.h`, `multi_calib.*`, `main.cpp`, `EpipolarRectify/*`,
  `stitch_pic.cpp`, `cout_style.h`), nor the mixed `README*` and `CMakeLists.txt`, nor ORBVI
  patches against those files. File names were only listed.
* **Kept and read** (ORBVI authorship checked with `git log --format=%an`, and a mechanical
  count of non-trivial lines shared with any version of the third-party files):
  `calibration_options.*` (1 shared line of 144, an `#include`), `calibration_transform.*`,
  `calibration_solver.*` (3 of 159), `tests/test_calibration_options.cpp`,
  `tests/test_calibration_solver.cpp`, `tests/test_headless_build.sh`. The transform-contract
  part of `tests/test_multi_calib_pose.cpp` was kept; its use of the third-party classes was
  replaced.
* **Interface only**: `monocular_calibration.cpp` is ORBVI-committed but 111 of its 123
  non-trivial lines also occur in the third-party `main.cpp` (it was moved out of it), so only
  its declared interface was looked at, and it was deleted.
* **Black-box observation** of the earlier program (built and run, never read) fixed the
  behaviour that must not change: command line exit codes and messages, the stdout completion
  line, output directory creation, the corner layout and pixel convention of the detector
  (section 5.2), and result comparisons (section 10).
* **Consumers** (ORBVI code) defined the remaining interfaces: the SDK calls
  `tscm::Calibrate`, `ValidateResult`, `CalibrationYaml`, `CalibrationReport` and builds
  `$<TARGET_OBJECTS:tscm_calibration_core>`; the hscalib bridge compiles
  `DetectCorner/findCorner.cpp` and `DetectCorner/chessboard.cpp` and calls
  `findCorner(gray, 4)`, reading `found.chessboard[i]` (a `rows x cols` matrix of `uint16_t`
  indices) and `found.corners.p[index].x/.y`; FAST-Calib2's ORBVI header
  `include/orbvi/ts_camera.h` documents the meaning of the nine intrinsic values
  `[fx, fy, cx, cy, xi, lambda, alpha, b, c]`, b and c being skew terms.

## 3. Sources per module

| Module | File | Sources |
| --- | --- | --- |
| Camera model | `triple_sphere_camera.hpp` | OmniVidar §3.1 eq. (1)–(5) projection, (6)–(8) valid region, (9)–(13) unprojection; skew terms b, c from the ORBVI result contract |
| Corner detection | `DetectCorner/chessboard.cpp`, `checkerboard_detector.hpp` | OpenCV documentation of `cv::findChessboardCornersSB` and its flags; Duda & Frese, *Accurate Detection and Localization of Checkerboard Corners for Calibration*, BMVC 2018; corner order from black-box observation |
| Detector compatibility | `DetectCorner/findCorner.{h,cpp}` | call sites in the hscalib bridge (`board_detection.cpp`) |
| Intrinsic initialisation | `camera_calibration.cpp` `InitializeIntrinsics` | Mei & Rives, *Single View Point Omnidirectional Camera Calibration from Planar Grids*, ICRA 2007 (OmniVidar ref. [27]), §IV initialisation from line images with unit mirror parameter |
| Pose initialisation | `EstimateBoardPose` | Hartley & Zisserman, *Multiple View Geometry*, 2nd ed., §4.1 DLT and §4.4 normalisation, applied to unit bearing vectors (b × Hq = 0); used instead of UPnP (OmniVidar ref. [20]) because a planar DLT on bearings needs no perspective division and accepts points behind the image plane |
| Monocular optimisation | `CalibrateMonocular` | OmniVidar eq. (15) (Huber-robust reprojection error over intrinsics and per-image SE(3)); Ceres Solver documentation (`AutoDiffCostFunction`, `HuberLoss`, `AngleAxisRotatePoint`, bounds, `DENSE_SCHUR`) |
| Rig calibration | `CalibrateRig` | eq. (15) extended to T_camera_rig · T_rig_board (standard rig bundle adjustment); initialisation by chaining adjacent cameras through shared frames |
| Results, CLI | `calibration_solver.cpp`, `tscm_main.cpp` | ORBVI code and contracts (kept), black-box CLI behaviour |
| Synthetic data | `tests/synthetic_scene.*`, `tools/tscm_synthesize.cpp` | written for this work; rig and lens values in the range of ORBVI's station A calibration results |

## 4. Camera model

Projection of a point P = (X, Y, Z) with d1 = |P|, z2 = Z + ξ d1, d2 = |(X, Y, z2)|,
z3 = z2 + λ d2, d3 = |(X, Y, z3)| and k = α / (1 − α):

    ζ = z3 + k d3,   m = (X, Y) / ζ,   u = fx mx + b my + cx,   v = c mx + fy my + cy.

This is (1)–(5) with optional skew; calibration keeps b = c = 0 as in the paper (the earlier
program also reported b = c = 0 on every dataset tried).

**Valid region.** The two sphere shifts are bijections of the sphere for |ξ|, |λ| < 1, so the
only restriction is the final unified step: the implementation accepts z3 > −w1 d3 with
w1 = min(k, 1/k) (eq. (8)). The paper's closed form (6)–(7), z > −w2 d1, treats ξ + λ as one
shift and is slightly conservative: for a station A lens the exact valid half-angle is
121.96°, eq. (6)–(7) gives 120.00° (other test lenses: 156.10° vs 151.57°, 109.84° vs
105.81°). `InPaperValidRegion` implements the printed form for reference.

**Unprojection.** Eq. (9)–(13) with ζ = k = α / (1 − α). Equation (14) as printed uses
(1 − α)/α when α > 0.5; that does not invert (1)–(5) (26.5° round-trip error for α = 0.59 in
`tests/test_triple_sphere_camera.cpp`) and is not used.

**Jacobians.** Ceres automatic differentiation (`ceres::Jet`) of the templated `Project`.

Measured (`test_triple_sphere_camera`): over 72 000 directions per lens across the whole valid
field of view of four lenses (α 0.42–0.71, with and without skew), project → unproject angle
error ≤ 2.6e-8 rad (the resolution of `acos` near 1) and re-projection error ≤ 9.2e-8 px;
directions 1e-6 rad inside the boundary project and 1e-6 rad outside are rejected, and on the
boundary z3/d3 = −w1 to 1e-6; Jet derivatives match central differences to 2.9e-7 relative.

## 5. Corner detection

### 5.1 Options considered

The paper does not name a detector. Candidates were (a) OpenCV `findChessboardCornersSB`
(Apache-2.0), (b) a new implementation of Geiger et al. 2012 from the paper, (c) another
permissive library. (a) was measured against the earlier detector (run as a black box through
ORBVI's own `hscalib::DetectBoard` wrapper) on real station A images and on rendered fisheye
images with exact ground truth; (b) was not implemented because (a) already detects more
boards than the earlier detector on the real data with equal or better corner accuracy, and a
second detector of ~1 000 lines would be ORBVI code to maintain without a measured benefit.
OpenCV's classic `findChessboardCorners` was not pursued: it needs straight square edges.

**Real station A images** (recording 2026-09-15 21:03:07, 1 000 synchronized sets × 4 cameras,
1280 × 1080 JPEG, 11 × 8 board):

| Detector (per image) | boards found | agreement with earlier detector where both found | median time |
| --- | --- | --- | --- |
| earlier detector (bridge call `findCorner(gray, 4)`) | 493 | – | 165 ms |
| SB, flags 0 | 379 | median 0.08 px | 121 ms |
| SB, NORMALIZE + EXHAUSTIVE | 1 078 | median 0.11 px, p95 0.45 px | 176 ms |
| SB, NORMALIZE + EXHAUSTIVE + ACCURACY | 1 049 | median 0.12 px, p95 0.42 px | 416 ms |
| **default**: as above + blur ≤ 3 px + grid check (section 5.3; C++ OpenCV 4.14) | 516 | – | ≈ 450 ms |

(Python OpenCV 4.13, 8 processes; the earlier detector's solver step accepts a few more boards
than its bridge call: 609 in its own report.) Mean offset between SB and earlier corners is
(0.025, 0.019) px, so both use OpenCV's pixel convention (origin at the centre of the top-left
pixel).

**Rendered images with ground truth** (`tscm_synthesize`, 600 images per set, station A rig,
JPEG q95, 0.6 px blur, noise σ 2 grey levels; boards fully visible within 100° incidence).
"Gross" counts boards with any corner more than 5 px from the truth (wrong order or a
misplaced corner); the error columns cover the other boards. Upright set: in-plane roll within
±30°, as on the station; any-roll set: roll uniform in ±180°.

| Detector | upright: found / 268 | gross | median | p95 | any roll: found / 265 | gross | median | p95 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| earlier detector | 260 | 0 | 0.057 | 0.408 | 257 | 130 | 0.085 | 0.689 |
| SB flags 0 | 265 | 0 | 0.082 | 0.309 | 258 | 1 | 0.077 | 0.326 |
| SB N+E | 266 | 1 | 0.082 | 0.283 | 256 | 1 | 0.072 | 0.287 |
| SB N+E + cornerSubPix 5×5 | 266 | 1 | 0.074 | 0.174 | 256 | 1 | 0.065 | 0.159 |
| SB N+E+ACCURACY | 263 | 1 | 0.058 | 0.198 | 258 | 2 | 0.054 | 0.203 |
| **default: N+E+ACCURACY, blur ≤ 3 px, grid check** | **256** | **0** | **0.058** | **0.193** | **250** | **0** | **0.053** | **0.199** |

Errors in px. Single-process time per 1280 × 1080 image on an Apple M-series laptop: earlier
detector ≈ 165 ms, SB flags 0 ≈ 120 ms, N+E ≈ 180–290 ms, default ≈ 420–500 ms.

The earlier detector crashed (process abort) on 6 of the 600 upright-board images, and for
boards rotated more than about 90° in their plane it returned the corners rotated by 180° in
130 of 257 detections, i.e. its corner order follows the image, not the board.

### 5.2 Corner order and coordinates

Kept from the earlier detector (black-box): row-major `corners[r * columns + c]`, `columns`
corners per row; column direction u and row direction v with u.x·v.y − u.y·v.x > 0 in image
coordinates (x right, y down); pixel origin at the centre of the top-left pixel.

Not kept: which of the two corners that satisfy this becomes corner 0. The earlier detector
chooses it from the image (corner 0 towards the top left of the image), so the same physical
corner can get different indices in different cameras or frames when the board appears
rotated (section 5.1). This implementation chooses it from the board: the square enclosed by
corners (0,0), (0,1), (1,0), (1,1) is light. With one odd and one even corner count (enforced
by the option checks) the square colours fix the order uniquely, so the same physical corner
gets the same index in every camera, which the joint calibration needs.
`CanonicalizeCheckerboard` applies the rule to the SB output (handedness from the signed area
of the outer corners, colour parity summed over all squares).

On real station A data the two orders coincide on one recording (492 of 493 detections of
21:03:07) and are rotated by 180° on another (650 of the 651 images of the 4V Lite job in
section 10.3 where both found the board), where the board shows its dark corner square
at the image's top left. Calibration results do not depend on this choice (section 10.3);
consumers that read the absolute corner order see the difference (section 11).

### 5.3 Blur rejection and flags

On real data the per-view reprojection error of SB boards correlates with
`cv::estimateChessboardSharpness` (mean black-to-white edge width; correlation 0.48–0.64 per
camera). The boards the earlier detector found have median width 1.9–2.5 px, the extra SB
boards 4.1–5.9 px: the earlier detector implicitly ignored motion-blurred boards. OpenCV
documents that this width "should be below ~3.0 pixels" for calibration; boards above 3.0 px
are rejected (`DetectorOptions::max_sharpness_px`).

Monocular calibration on the same 1 000 real sets (mean reprojection error, px, per camera
front / right / rear / left; boards kept):

| Detection | front | right | rear | left |
| --- | --- | --- | --- | --- |
| SB N+E, no blur limit | 0.251 (311) | 0.236 (290) | 0.218 (275) | 0.276 (203) |
| … on the frames the earlier detector also found | 0.172 | 0.167 | 0.165 | 0.221 |
| SB N+E+ACCURACY, no blur limit | 0.243 (311) | 0.222 (275) | 0.209 (272) | 0.261 (191) |
| SB N+E + cornerSubPix 5×5 | 0.537 | 0.595 | 0.589 | 0.675 |
| SB N+E, blur ≤ 3.0 px | 0.180 (161) | 0.183 (134) | 0.167 (152) | 0.244 (90) |
| **SB N+E+ACCURACY, blur ≤ 3.0 px (default)** | **0.168 (156)** | **0.176 (129)** | **0.165 (149)** | **0.229 (82)** |

`cornerSubPix`, although better on rendered images, is much worse on the real lenses and was
dropped. The default is NORMALIZE + EXHAUSTIVE + ACCURACY with the 3.0 px blur limit.

**Grid check.** With ACCURACY, SB occasionally places an outer-row corner of a strongly
distorted board 3–12 px off (1 of 265 in the any-roll set above). `GridIrregularity` measures
each corner's distance from the prediction of its row and column neighbours (midpoint for inner
corners, cubic extrapolation for end corners) in units of the corner spacing of those
neighbours. (An earlier version divided an end corner's deviation by its distance to its own
neighbour, which grows with the displacement: an end corner moved outward along its row by 1.5
spacings measured 0.6 and passed. Changing it rejects no additional board on the 399-set job of
section 10.3, and its result is unchanged.) Accepted boards measure: median 0.05 and
maximum 0.44 on rendered images, median 0.10 and maximum 0.69 on the 516 real boards of the
1 000 sets above (smaller, blurrier boards); the displaced boards measure 0.95 and 1.23.
Boards above 0.8 are rejected (`DetectorOptions::max_irregularity`). On the real data the
check rejects no board; the remaining few-pixel outliers are bounded by the Huber loss.

### 5.4 Compatibility entry point

`DetectCorner/findCorner.{h,cpp}` and `DetectCorner/chessboard.cpp` keep the file names and the
call used by the hscalib bridge: `findCorner(gray, sigma)` returns `corners.p` and
`chessboard`; for the configured pattern (default 11 × 8, `SetFindCornerPattern`) it returns
one `rows × cols` index matrix in the TSCM order. When the full board is not accepted it looks
for a visible part (SB with `CALIB_CB_LARGER` from a 4 × 3 seed) and reports that part's size
(longer side as columns) so callers still distinguish "wrong size" from "no board"; a full
board rejected as blurred is reported as no board. `sigma` is ignored. The new detector cannot
report several boards in one image. hscalib's `board_detection.cpp` compiles unchanged against
it; linking needs OpenCV `calib3d` (see section 11).

## 6. Initialisation

**Intrinsics** (Mei & Rives 2007, the paper's ref. [27]). With the principal point at the
image centre ((w − 1)/2, (h − 1)/2), ξ = λ = 0 and α = 0.5 the Triple Sphere model is the
unified model with mirror parameter 1, whose lifted image point (u, v, f/2 − ρ²/(2f)) lies on
the plane through the centre that contains a straight 3D line. Each board row and column gives
the linear system n_x u + n_y v + (n_z f)/2 − (n_z/f) ρ²/2 = 0, solved by SVD, and f =
√((n_z f)/(n_z/f)); lines through the centre (n_z ≈ 0) and poor conic fits are skipped. As in
Mei & Rives the candidate is chosen by how well it explains whole views: 19 quantiles of the
line estimates are scored by the median reprojection error of up to 15 views after pose
estimation.

**Poses.** Corners are unprojected to unit bearings (eq. (9)–(13)); the plane-to-bearing
homography H ∝ [r1 r2 t] follows from b × (H q) = 0 by DLT with Hartley normalisation of the
board coordinates; the scale comes from |r1| = |r2| = 1, the sign from b · Hq > 0, and R is
the nearest rotation (SVD). A six-parameter Ceres refinement (Huber 1 px) follows. Unlike a
perspective PnP this needs no division by z and accepts corners beyond 90° incidence.

## 7. Monocular optimisation (equation (15))

Parameters: seven intrinsics (fx, fy, cx, cy, ξ, λ, α; b = c = 0) and one angle-axis pose per
view. Residual: π(T_n x_k, i) − u_nk for every corner, Huber loss with δ = 1 px, automatic
derivatives, `DENSE_SCHUR`, bounds fx, fy ∈ [0.05, 10]·max(w, h), cx, cy inside the image,
ξ, λ ∈ [−0.95, 0.95], α ∈ [0.02, 0.98]. After each solve, views whose mean reprojection error
exceeds max(3 × median, 1 px) are dropped and the problem is solved again (at most 3 rounds).
A projection outside the valid region makes Ceres reject that step.

**Reported error.** Mean Euclidean pixel distance over all corners of the kept views, per
camera; the overall value is the mean over all corners of all cameras. This reproduces how the
earlier report combined per-camera values (its overall value equals the corner-weighted mean
of its camera values, e.g. 0.991566 from 1.39503/1.79429/0.2032/0.293272 with 179/130/154/79
boards).

## 8. Rig calibration

The caller gives the cameras, the pairs of cameras that see the board in common frames and the
reference camera, which defines the rig (`--cameras`, `--pairs`, `--reference`; nothing about a
product is built in). Every given pair must share a frame after the monocular stage, and the
pairs must connect every camera to the reference. Starting from the monocular results, each
further camera (in index order, repeated until all are placed) is initialised from a camera
already placed: the partner in the first listed pair that joins it to a placed camera with
common frames, else the placed camera with which it shares the most frames. Every frame both
observed gives a candidate T_b_rig = T_b_board · T_board_a · T_a_rig, and the candidate with the
smallest median reprojection error over all shared frames is kept. For the four-camera ring
listed front–right, right–rear, rear–left, left–front with reference front this is the
previous camera of the ring, as in the earlier fixed four-camera version, and a 399-set
station A job gives the same detections, common observations and errors, with intrinsics within
2·10⁻⁹ and extrinsics within 2·10⁻⁶° / 10⁻¹² mm of it (run-to-run floating-point differences
of the multi-threaded solve are of that size). Each frame's board pose T_rig_board starts from
the camera that fits it best. The joint problem then optimises every camera's intrinsics,
T_camera_rig of every camera except the reference and every T_rig_board with the residual of
eq. (15) through T_camera_rig · T_rig_board, with the same loss, bounds and view rejection as
section 7. Frames seen by only one camera stay in the problem (they constrain that camera's
intrinsics). Reported `detections` are the views used in the final joint solve and
`common_observations` the frames used by both cameras of each given pair.

## 9. Validation with known truth

### 9.1 What can be compared

f, ξ, λ and α of the Triple Sphere model are close to interchangeable: to first order only
ξ + λ enters, and several combinations give projection functions that differ by far less than
the corner noise. In the synthetic tests the solver converges to the noise floor (reported error
equal to the injected noise) while, for example, ξ and λ of one camera differ from the truth
by +0.143 and −0.143, and fx by up to 80 px in a larger run; the
parameter differences do not shrink with more images (160 → 600 boards), the function
differences and extrinsics do. Acceptance is therefore stated on quantities that are
identifiable:

* **model difference**: the largest pixel distance between the projection of the true and the
  estimated camera, over directions up to a stated incidence angle (`ModelDifferencePx`);
* principal point cx, cy;
* **rotation** of T_camera_rig (angle of R_true⁻¹ R_est) and **camera centre** distance;
* reported reprojection error against the injected noise.

Parameter differences are printed but not tested.

### 9.2 Tolerances and results

| Test | data | tolerance | measured |
| --- | --- | --- | --- |
| `synthetic_calibration` (corner level), four cameras | 160 rig poses, corner noise σ 0.3 px, 8 views corrupted by 3–15 px | cx, cy < 0.5 px; model < 0.35 px to 100°; rotation < 0.05°; centre < 0.5 mm; camera error < 0.45 px; overall 0.30–0.45 px | model ≤ 0.18 px; rotation ≤ 0.022°; centre ≤ 0.14 mm; overall 0.373 px (expected 0.376 for σ 0.3) |
| same, two cameras 90° apart | 120 poses | same | model ≤ 0.15 px; rotation ≤ 0.033°; centre ≤ 0.16 mm; overall 0.372 px |
| same, three cameras 120° apart, reference camera 1 | 120 poses; truth expressed in camera 1's frame | same | model ≤ 0.27 px; rotation ≤ 0.022°; centre ≤ 0.21 mm; overall 0.373 px |
| same, six cameras 60° apart | 200 poses | same | model ≤ 0.17 px; rotation ≤ 0.013°; centre ≤ 0.20 mm; overall 0.375 px |
| `cli_end_to_end` (image level) | 60 rendered sets, four cameras; 45 sets, three cameras with reference `cam1` | model < 0.5 px to 100°; rotation < 0.1°; centre < 1 mm | passes (≈ 25 s) |
| CLI, rendered any-roll set | 150 sets, roll ±180° | same as above | error 0.066 px; model ≤ 0.152 px; rotation ≤ 0.032°; centre ≤ 0.37 mm |
| CLI, rendered upright set | 150 sets, roll ±30° | same as above | error 0.066 px; model ≤ 0.150 px; rotation ≤ 0.017°; centre ≤ 0.55 mm |
| `tscm_synthesize verify`, seeds 1–8 | 40 rendered sets each (sparse: 11–26 views per camera, 4–13 shared views between neighbours) | model < 0.5 px to 100°; rotation < 0.1°; centre < 1 mm | all 8 within; model ≤ 0.451 px, rotation ≤ 0.070°, centre ≤ 0.90 mm |

The two-, three- and six-camera rigs (`synthetic::RingRig`) put the cameras on a 134 mm circle
with intrinsics taken in turn from the station A rig and a few degrees of mounting error. The
scenes use only the raw output of `std::mt19937` (specified by the C++ standard; no
`std::*_distribution`) with one draw per statement, so GCC, Clang and MSVC generate the same scene:
when two draws shared one expression, GCC drew them in the other order and Linux saw other
scenes. The tolerances hold for these fixed scenes, not for every seed: over 30 seeds the largest
extrinsic rotation error stayed below 0.05° for 29 of 30 four-camera scenes and 28 of 30
three-camera scenes (worst 0.052° and 0.069°). Relative errors between two cameras do not depend
on the reference camera (identical to 10⁻⁴° with reference 0, 1 or 2). In the
rows below, model differences are in px for the four station A cameras. Rendered corners lie within 100°
incidence (`kMaxBoardIncidenceDeg`), so models are compared up to 100°: beyond it the model is
extrapolated, and fits of equal quality differ there. On the seed sweep above, comparing to
110° puts one of 8 seeds over 0.5 px (0.563 px); an earlier 40-set dataset gave 0.447 px to 100°
and 0.713 px to 110° for one camera with a reprojection error of 0.07 px, like the others.
Scenes are rendered with portable random numbers (`Uniform01`, `Normal` in
`tests/synthetic_scene.hpp`), so a seed gives the same images with every standard library.
The rendered sets use the noise of section 5.1; rendered corners are blurred and JPEG-compressed, so the reprojection error
(≈ 0.07 px) is the detector's error, not an injected value.

The earlier program, run as a black box on the same rendered sets, does not recover the truth:
its monocular stage stops with `NO_CONVERGENCE` at 1–4 px, its reported mean error is
3.5–4.0 px, and its result differs from the truth by 4.9–16 px (model, to 100°), up to 1.48°
and up to 35 mm. Its corner order on rotated boards (section 5.1) contributes on the any-roll
set; on the upright set (no order problem) the differences are still 7–9.5 px, 0.88° and
26 mm, so the difference is in its solver, not only its detector.

## 10. Comparison with the earlier program on station A data

Two recordings of station A (front / right / rear / left fisheye, 1280 × 1080, 11 × 8 board,
50 mm squares): 2026-09-15 21:03:07 (first 1 000 of 2 180 sets) and 2026-09-15 20:55:52 (all
1 021 sets). "Archive" is the production result stored with the 21:03:07 recording (the earlier
program with ORBVI's patches, as run in production); "earlier rerun" is that program built from
the snapshot and run here as a black box (unpatched, and with ORBVI's six patches).

### 10.1 Recording 21:03:07

| Run | boards f / r / rear / l | pairs f-r / r-rear / rear-l / l-f | error f / r / rear / l (px) | mean | wall time | peak memory |
| --- | --- | --- | --- | --- | --- | --- |
| archive | 193 / 147 / 172 / 97 | 77 / 36 / 40 / 34 | 0.181 / 0.187 / 0.183 / 0.232 | 0.191 | – | – |
| earlier rerun, unpatched | 179 / 130 / 154 / 79 | – | 1.395 / 1.794 / 0.203 / 0.293 | 0.992 | 308 s | 0.77 GB |
| earlier rerun, patched | 193 / 147 / 173 / 100 | – | 0.788 / 0.960 / 0.197 / 0.256 | 0.576 | 235–300 s | – |
| **this implementation** | 156 / 130 / 149 / 82 | 62 / 23 / 31 / 23 | 0.171 / 0.180 / 0.166 / 0.233 | 0.182 | 208 s | 1.8 GB |

Difference to the archive (model to 90° incidence / to 110°, rotation, camera centre):

| Camera | model ≤ 90° | model ≤ 110° | rotation | centre |
| --- | --- | --- | --- | --- |
| front | 0.32 px | 0.39 px | – (rig frame) | – |
| right | 0.22 px | 0.46 px | 0.037° | 0.35 mm |
| rear | 0.41 px | 0.97 px | 0.017° | 0.27 mm |
| left | 0.52 px | 1.26 px | 0.079° | 0.30 mm |

**Explanation of the differences.**

* *The earlier program does not reproduce its own archive.* Rerun on the same images it
  reports 0.58–0.99 px and differs from the archive by up to 5.7 px (model), 0.49° and 15 mm;
  the archive was produced by a build that could not be reconstructed here (the snapshot plus
  the published patches does not reproduce it). The archive, not the rerun, is the reference.
* *Fewer boards*: the blur limit (section 5.3) drops motion-blurred boards that the earlier
  detector partly accepted; the remaining boards give lower errors on three of four cameras.
  The left camera's error (0.233 vs 0.232 px) is limited by its board placements.
* *Model differences grow towards the edge of the field*: few boards are observed beyond 90°,
  so all solutions extrapolate there; within the observed field the two agree to 0.2–0.5 px,
  i.e. about two times the corner noise. Focal length differs by +0.8 / +3.2 / +10.2 / +10.9
  px and ξ by ≤ 0.0064 with compensating λ and α (section 9.1).
* *Extrinsics agree within 0.08° and 0.35 mm.*

### 10.2 Recording 20:55:52 and repeatability

| Run | boards f / r / rear / l | pairs f-r / r-rear / rear-l / l-f | error f / r / rear / l (px) | mean |
| --- | --- | --- | --- | --- |
| earlier rerun, patched | 331 / 124 / 60 / 123 | 89 / 5 / 8 / 107 | 0.48 / 1.59 / 5.96 / 0.55 | – |
| this implementation | 322 / 122 / 47 / 109 | 87 / 1 / 2 / 93 | 0.166 / 0.137 / 0.200 / 0.261 | 0.180 |

(Run before the grid check of section 5.3 was added; on the 4 000 images of 21:03:07 the check
changed no detection.) In this recording the rear camera shares only 1–2 frames with its
neighbours. The earlier
rerun's result differs from its own 21:03:07 result by 37° and 1.8 m for the rear camera. This
implementation's two results differ by model 0.33 / 0.87 / 1.11 / 0.78 px (to 90°), rotation
0 / 0.083 / 0.169 / 0.064° and camera centre 0 / 0.32 / 1.36 / 0.80 mm; the largest values
are the weakly connected rear camera. The archive README reports, for the production program
across the same two recordings, 0.55 / 1.24 / 1.08 mm and 0.064 / 0.124 / 0.015°, which is
of the same size.

### 10.3 4V Lite station A job (2026-12-02)

A production station A job of a 4V Lite unit: 399 selected image sets (1280 × 1088, 11 × 8
board, 50 mm), solved in production by the earlier program through the SDK. The production
result is the baseline here; it is a solver result, not ground truth. Extrinsics compared as
T_rig_camera (camera pose in the front camera frame, mm).

| Run | boards f / r / rear / l | error f / r / rear / l (px) | mean |
| --- | --- | --- | --- |
| production (earlier program, device) | 206 / 178 / 161 / 170 | 0.146 / 0.205 / 0.151 / 0.175 | 0.169 |
| earlier program rerun here (all ORBVI patches) | 206 / 178 / 161 / 170 | 3.226 / 2.916 / 0.282 / 1.525 | 2.082 |
| new solver on the earlier detector's corners | 199 / 171 / 157 / 165 | 0.135 / 0.195 / 0.154 / 0.177 | 0.164 |
| this implementation without blur limit and grid check | 205 / 182 / 168 / 180 | 0.111 / 0.111 / 0.113 / 0.112 | 0.112 |
| **this implementation** | 196 / 171 / 160 / 164 | 0.108 / 0.108 / 0.110 / 0.108 | 0.109 |

Difference to the production result (model to 90° incidence; extrinsic rotation and camera
centre for right / rear / left):

| Run | model f / r / rear / l (px) | rotation (°) | centre (mm) |
| --- | --- | --- | --- |
| new solver on the earlier detector's corners | 0.10 / 0.19 / 0.15 / 0.21 | 0.019 / 0.008 / 0.009 | 0.58 / 0.45 / 0.45 |
| **this implementation** | 0.22 / 0.22 / 0.10 / 0.44 | 0.025 / 0.023 / 0.048 | 1.12 / 0.51 / 0.55 |
| earlier program rerun here | – | 0.42 / 0.47 / 0.17 | 51 / 16 / 52 |

Focal lengths differ by −2.2 to +1.5 px, ξ by ≤ 0.003, principal points by ≤ 0.33 px.

**Where the differences come from.**

* *Solver*: given the earlier detector's corners (the bridge call, run here as a black box;
  45 of 1 596 images crashed it and were skipped), the new solver reproduces the production
  errors to 0.01 px and its geometry to 0.21 px, 0.02° and 0.6 mm.
* *Detector*: with SB corners the error drops to 0.108 px on every camera; the corners of
  both detectors agree to median 0.07 px (p95 0.33 px) where both found the board, and the
  remaining geometric difference (up to 0.44 px for the left lens, 1.1 mm for the right camera
  centre) follows from these corner differences. The blur limit and grid check change the
  board counts by 4–9 % and the geometry by less than the detector change itself.
* *Corner order*: the earlier detector numbers the corners of this board from the opposite
  corner (section 5.2); the new solver gives the same result with either numbering, as the
  first comparison row shows.
* *Earlier program rerun*: it detects exactly the production boards but its solver diverges
  here (2.08 px, up to 52 mm), as on the recordings of sections 10.1–10.2: a build of the
  earlier code on another platform does not reproduce its device results.

The station A rule (0.25 px per camera) is met by all runs except the earlier program's rerun.

### 10.4 Acceptance rule

`hscalib`'s station A rule (`DEFAULT_A_RULE`, at most 0.25 px per camera) is met on 21:03:07
(largest camera 0.233 px, left). On 20:55:52 the left camera reports 0.261 px and would fail
it; the production result of the earlier program for that recording was not available for
comparison, and the earlier rerun fails the rule on all four cameras. Without the blur limit
the 21:03:07 front and left cameras failed it too (0.256, 0.284 px). On the 4V Lite job of
section 10.3 every camera reports 0.108–0.110 px.

## 11. Effect on ORBVI consumers

**SDK (`sdk-calibration`).** No source change: `tscm::Calibrate(CalibrationOptions)`, the result
types, `ValidateResult`, `CalibrationYaml` and `CalibrationReport` keep their signatures and
formats, and the object library `tscm_calibration_core` keeps its name (its source list
changed; it now also needs OpenCV `calib3d` and Ceres, which the SDK already links). Needed:
update `ORBVI_SDK_TSCM_REVISION` to the new commit, stop applying hscalib's
`patches/tscm-*.patch` (they patch files that no longer exist), and keep the three component
tests it compiles (`tests/test_calibration_solver.cpp`, `test_calibration_options.cpp`,
`test_multi_calib_pose.cpp`; the last one was rewritten but keeps its name and transform
checks). A new overload `Calibrate(options, log)` takes a log callback; the old one writes
nothing.

**hscalib bridge (`native/board_detection.cpp`).** Compiles unchanged. Needed: add `calib3d` to
`find_package(OpenCV COMPONENTS …)` (otherwise unresolved `findChessboardCornersSB`). Behaviour:
`sigma` is ignored; corner 0 follows the board colours instead of the image (section 5.2),
so on boards seen with the dark corner square at the top left the corner list is reversed and
the guidance feature `rotation_deg` (reported, not used in any decision) shifts by 180°;
blurred or irregular boards are reported as no board instead of being returned; several boards in one image are not reported (`MultipleBoards` no longer occurs);
detection takes about 2.5 times longer per image.

**Results.** On station A data the new results agree with the production archive to
0.2–0.5 px in the observed field, 0.08° and 0.35 mm (section 10.1); stored calibrations need not
be redone. Reprojection errors reported by the new program are on fewer, sharper boards and
are not directly comparable with values reported by the earlier program.

**Resources.** One calibration of 1 000 sets takes 208–236 s and 1.8–2.2 GB of memory on
a 16-thread laptop, against 235–308 s and 0.77 GB for the earlier program; detection runs on at
most 8 threads (`DetectionWorkerCount`). The memory is mostly OpenCV's detection buffers.

## 12. Not verified

* Windows build: the vcpkg manifest and CI job exist; it was not built locally. Linux (Ubuntu
  24.04, OpenCV 4.6) was built and tested in a container.
* Boards seen almost edge-on (known limitation, not fixed). In one rendered view near the edge
  of the field, part of the board appears as slivers a few pixels wide. SB placed one corner
  there 7.1 px off, with neighbours 1–3 px off; OpenCV 4.6 and 4.13 give the same result. The
  error varies smoothly across neighbouring corners, so the grid check reads 0.41 and does not
  reject the board. Rejecting boards on the disagreement between SB and a 7 × 7 `cornerSubPix`
  refinement was tried. It finds such boards on rendered images (bad boards 1.0–3.1 px, good
  boards ≤ 1.5 px). On the 399-set station A job, though, the disagreement has a median of
  0.82 px, and a 1.5 px gate would drop 95 of 735 boards, so it is not used. In a calibration such
  a corner is bounded by the Huber loss. The portable scenes of `test_checkerboard_detector`
  do not contain such a view.
* Device and production runs (the SDK on the station computer, the hscalib bridge end to end).
* Further recordings and other stations; only two station A recordings were available.
* A Geiger-style detector (option (b)) was not implemented, so it is not compared.
* Memory: the cause of the peak above the detection buffers was not fully analysed.

## 13. Build, dependencies and licence

C++17, CMake ≥ 3.16, OpenCV ≥ 4.5 (core, imgproc, imgcodecs, calib3d), Ceres Solver ≥ 2.0,
Eigen 3; no ROS, no Docker. See `README.md` for macOS, Linux and Windows commands and
`../UPSTREAM.md` for licences. The code in this directory is MPL-2.0.
