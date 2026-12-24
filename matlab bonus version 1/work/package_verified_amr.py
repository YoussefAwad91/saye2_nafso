from pathlib import Path
import csv
import shutil
import zipfile
import re


workspace = Path(__file__).resolve().parents[1]
bundle = workspace / "outputs" / "AMR_Local"
run = max((bundle / "runs").glob("*/matched_baseline.mat"), key=lambda p: p.stat().st_mtime).parent
project = run / "MATLAB_AMR"
evidence = project / "evidence"
logs = {}
for stage, name, marker in [
    ("baseline", "baseline.log", "Reproduced corrected baseline."),
    ("select", "select_resumed.log", "Selected trial "),
    ("regression", "regression_resumed.log", "All 31 regression groups and both integrated viewers passed."),
    ("portable", "portable.log", "Standalone numerical verification passed."),
    ("viewers", "viewers_final.log", "Final exported figures and both playback checks passed."),
]:
    content = (run / name).read_text(encoding="utf-8", errors="replace")
    assert marker in content, f"Missing verification for {stage}"
    logs[stage] = content
    shutil.copyfile(run / name, evidence / name)
for task in (1, 2):
    for kind in ("performance", "measurements", "playback_3d"):
        assert (evidence / f"task{task}_{kind}.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
for count, phase in [(10,1),(9,2),(5,3),(7,4)]:
    assert f"All {count} Phase {phase} test groups passed." in logs["regression"]
with (evidence / "speed_trials.csv").open(newline="") as f:
    rows = list(csv.DictReader(f))
chosen, = [r for r in rows if r["Selected"] == "1" and r["Robustness"] == "Passed"]
baseline = rows[0]
assert all((evidence / ("trial_" + r["Trial"] + "_metrics.mat")).is_file() for r in rows)
assert (evidence / "original_phase45.zip").read_bytes() == (bundle / "Phase45.zip").read_bytes()
assert (project / "Phase5_Report.md").is_file()
report = (project / "Phase5_Report.md").read_text(encoding="utf-8").split("\n## Speed trials")[0]
report += "\n## Speed trials\n\nTimes below are interpolated rear-axle crossings of x = 10 m. The stop times are listed separately in the CSV.\n\n"
report += "| Trial | Cruise / avoidance (m/s) | Task 1 (s) | Task 2 (s) | Combined (s) | Minimum gap (cm) | Nominal | Robustness |\n|---|---|---:|---:|---:|---:|---|---|\n"
for r in rows:
    passed = "Passed" if r["NominalPass"] == "1" else r["Reasons"]
    report += f"| {r['Trial']} | {float(r['Cruise_mps']):.2f} / {float(r['Avoidance_mps']):.2f} | {float(r['Task1_s']):.4f} | {float(r['Task2_s']):.4f} | {float(r['Combined_s']):.4f} | {100*float(r['Clearance_m']):.3f} | {passed} | {r['Robustness']} |\n"
report += f"\nWith the selected setting, Task 2 lane-keeping RMSE changed from {1000*float(baseline['Lane2_RMSE_m']):.3f} to {1000*float(chosen['Lane2_RMSE_m']):.3f} mm. Peak yaw rate changed from {float(baseline['PeakYaw2']):.4f} to {float(chosen['PeakYaw2']):.4f} rad/s. Position RMSE changed from {1000*float(baseline['XY2_RMSE_m']):.3f} to {1000*float(chosen['XY2_RMSE_m']):.3f} mm. The configured minimum gap was 5 cm.\n"
report += """
## Source and scoring audit

The assignment specifies 40 cm lanes, 10 m tracks, rear-wheel drive, camera-based lane detection and sensor-triggered lane changes. The MATLAB simulation is the optional component described in §5.7 of the course brief. The official physical tape-penalty rule in §7.2 does not explicitly exempt divider contacts. The package therefore preserves the raw event count as well as the count outside authorized maneuvers.

The supplied ROS2 snapshot contains 85 files and matches its supplied ZIP byte for byte. It has no Git metadata for a working-tree status check. The 64-file MATLAB handoff also matches its supplied ZIP. Wheel radius (35 mm), track (160 mm), wheel width (20 mm) and chassis dimensions (200 × 120 × 50 mm) agree with the ROS2 robot description. The MATLAB model shifts the drive axle rearward by 80 mm and preserves the chassis-relative sensor mounts. Its contact evaluator uses a 10 ms step.

In `simulateLaneTask.m`, the plant pose and world feed simulated sensors. The camera and range measurements feed `detectLanes.m` and `detectObstacle.m`. The estimator in `updateOdometry.m` starts at local [0,0,0] and integrates encoder speed and IMU heading. The controllers receive these estimates and detections. In `updateTask2Mission.m`, a detected obstacle and a sufficiently confident adjacent lane authorize a change. Clearance of the obstacle and odometric travel rearm the detector. The controllers receive no obstacle coordinates or evaluator output.

`evaluateRun.m` times the first forward rear-axle crossing by interpolation. Its clearance uses the full planar footprint. `scoreTask2.m` reconstructs authorization from detected requests and active maneuver intervals. It checks the right-lane footprint at crossing and at rest. The 3D playback and the two evidence figures use recorded samples. The localization overlay places truth and estimate in the same start-relative frame.

The speed trials change only the cruise and avoidance speed settings. The Phase 3 controller test uses the configured speed in its analytical yaw expectation. Phase 4 checks a 5 cm clearance floor. The viewer test compares the complete non-playback outputs of each run with recording on and off, verifies overlay coordinates against detections and the estimator trace, and checks controls and transforms.

## Evidence

The `evidence` folder holds the baseline, selection, regression and portability transcripts, speed comparison, full trial traces and six current figures. The root-level Phase 1–4.5 logs and images include historical handoff material. `original_phase45.zip` inside `evidence` preserves the unmodified handoff.
"""
audit = re.sub(r"<[^>]+>", "", logs["regression"])
matches = re.findall(r"Maneuver starts at axle x ([\d.]+) and ([\d.]+) m, ranges ([\d.]+) and ([\d.]+) m", audit)
assert len(matches) >= 2
nominal, moved = matches[-2:]
report += f"""
## Checks that distinguish sensor-driven behavior

| Test on selected settings | Measured behavior |
|---|---|
| Nominal obstacles | Changes requested at axle x = {nominal[0]} and {nominal[1]} m, at sensor ranges {nominal[2]} and {nominal[3]} m. |
| Obstacles moved by +0.35 and −0.35 m | Requests moved to x = {moved[0]} and {moved[1]} m, at sensor ranges {moved[2]} and {moved[3]} m. |
"""
for test, pattern in [
    ("Clear road",r"PASS  (No-obstacle course finished in [^\r\n]+)"),
    ("Unavailable adjacent lane",r"PASS  (Blocked adjacent lane stopped at [^\r\n]+)"),
]:
    observed = re.findall(pattern, audit)[-1]
    report += f"| {test} | {observed}. |\n"
report += "\nThe standalone check ran in a second local MATLAB R2024b desktop. It reset the MATLAB path, inspected dependencies and reproduced the complete saved numeric outputs of both tasks from a temporary copy.\n"
report += "\nAfter separating the two divider-count labels for readability, both viewers were verified again from an isolated copy of the final source. The transcript is in `evidence/viewers_final.log`.\n"
(project / "Phase5_Report.md").write_text(report, encoding="utf-8")
readme = project / "README.md"
text = readme.read_text(encoding="utf-8")
intro = """## Run the selected Phase 5 simulation

Open this folder in local MATLAB. Run `animateTask1` for lane following or `animateTask2` for sensor-triggered obstacle avoidance. Each command prints metrics, plots measurements and opens an interactive replay. Use `a=runTask1();` or `b=runTask2();` for numeric results.

The current verification is in `Phase5_Report.md`. Open `evidence/speed_trials.csv` for the speed comparison and `evidence/regression_resumed.log` for the 31 test groups and both viewers. Earlier phase notes below describe the handoff configuration.
"""
if intro not in text:
    readme.write_text(text.replace("# MATLAB AMR\n", "# MATLAB AMR\n\n" + intro, 1), encoding="utf-8")
dest = workspace / "outputs" / "MATLAB_AMR_Final.zip"
launcher = workspace / "outputs" / "AMR_Local_Phase5.zip"
with zipfile.ZipFile(launcher,"w",zipfile.ZIP_DEFLATED) as archive:
    for file in sorted(bundle.iterdir()):
        if file.is_file() and file.suffix in {".m",".cmd",".txt",".zip"}:
            archive.write(file,file.name)
    for file in sorted((bundle / "updates").glob("*.m")):
        archive.write(file,file.relative_to(bundle))
with zipfile.ZipFile(launcher) as archive:
    assert archive.testzip() is None
    assert archive.read("runLocalPhase5.m") == (bundle/"runLocalPhase5.m").read_bytes()
shutil.copyfile(launcher,evidence/"AMR_Local_Phase5.zip")
with zipfile.ZipFile(dest, "w", zipfile.ZIP_DEFLATED) as archive:
    for path in sorted(project.rglob("*")):
        if path.is_file() and path.suffix.lower() not in {".asv", ".m~"}:
            archive.write(path, path.relative_to(run))
with zipfile.ZipFile(dest) as archive:
    assert archive.testzip() is None
    assert archive.read("MATLAB_AMR/evidence/speed_trials.csv") == (evidence / "speed_trials.csv").read_bytes()
    print(dest, len(archive.namelist()), "files,", dest.stat().st_size, "bytes")
shutil.copyfile(dest,run / dest.name)
