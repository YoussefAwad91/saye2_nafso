# Saye2 Nafso | Interactive MATLAB demo

Use the **MATLAB desktop**. The tested release is R2024b Update 4 on Windows. The demo requires base MATLAB with graphics. All simulator files, reference data, meshes and visual textures are included. You can run it offline. No ROS nodes, Gazebo, external rendering tools or installation steps are needed.

## Start here

1. Extract the entire ZIP. In MATLAB set **Current Folder** to the folder that contains both launch files and this guide. If another copy was loaded earlier, use a fresh MATLAB session.
2. In the **Command Window**, run either command. Each one starts its own task and computes a complete drive. Wait for **Paused**, then press **Play**.

```matlab
launchTask1GUI
```

```matlab
launchTask2GUI
```

**Task 1** follows its lane to the finish. **Task 2** starts on the right. In the default successful run it changes left to pass the right-hand obstacle, then right to pass the left-hand obstacle. To show this quickly, seek to about 13 s and 29 s. The buttons beside the title switch to the other independent window or open it. Each window retains its own recording and configuration.

## Compare settings

The starting selection is **Five-state EKF**, **Normal**, seed **21**, using the original plain-floor sensor simulation and traction model. The reconstructed corridor is displayed in both tasks.

- **Pause** before editing. Pick **Five-state EKF** or **Wheel-only**, select **Clean**, **Normal**, **New noise** or **Harsh**, and enter a nonnegative whole-number seed. Keep the seed unchanged when comparing algorithms. The supplied full-resolution camera noise grids cover seeds 21 through 25.
- **Active** describes the displayed recording. **Pending changes** means the controls describe the next run. **Apply & Restart** calculates a fresh simulation and leaves it paused at zero. **Run** with pending changes calculates the new drive and starts playback. During calculation MATLAB may briefly stop accepting input. New noise takes longer because it processes the camera images.
- **Play / Pause** resumes the same recording if the settings have stayed the same. **Restart** rewinds that recording without recalculating it. Move the slider to seek, or choose a playback speed from 0.25x to 4x. The displayed clock always uses the original simulation timestamps.
- The **camera selector** provides third-person rear, fixed corridor, robot mounted, elevated 3D, course and localization, and robot inspection. Use the minus and plus buttons to zoom. **Full screen** enlarges the active view. **Exit full** or Escape returns to the dashboard.
- **Expand** opens the large technical map. **Original plots** opens the unchanged original MATLAB viewer with the CAD inspection, range rays, recorded RGB camera and technical plots on a separate playback timeline.

## Read the results

The upper-right summary displays the result of the entire recorded run, even before playback reaches the finish. A run may be incomplete. The GUI preserves the simulator's outcome. Hover over that summary for the reported reason. For detailed metrics, store a window handle at launch and read its current recording.

```matlab
f = launchTask2GUI;
r = getappdata(f,'Run');
disp(r.metrics)
```

After applying another configuration, repeat the last two lines. Clear the local copy with `clear r` when you no longer need it. One captured run can hold over 1 GB of camera data. Close unused windows on machines with limited memory.

The right-hand RGB view always comes from the original simulated sensor. The rendered robot-mounted view is a separate presentation camera. The compact map uses simulation metres, x forward and positive y to the left. It shows the full truth and estimated paths, with position markers at the displayed time. The estimator has no marker until its first sample. Red crosses on the VL53L0X plot mark missing or nonfinite returns at the baseline. These marks do not indicate a measured zero distance.

## Course and model

The scene uses the recorded ground truth and wheel angles. The original sensor streams, estimation, controller and mission execute before replay. The white shell, wiring, ribbon, switch, tread and corridor architecture are visual approximations from the photographs. The floor and wall materials use perspective-corrected samples from the supplied photographs. Cosmetic details do not change collision geometry.

Task 1 uses its original two boundaries at y = -0.20 and +0.20 m. The 3D scene extends the empty lane on the left with one scenery-only line at +0.60 m. The map and RGB data retain the original single-lane definition. Task 2 uses all three original boundaries at -0.40, 0 and +0.40 m. Its two boxes are centred at (4, -0.20) and (8, +0.20) m. Nothing is moved to match a concept image.

## Original version and verification

The unchanged underlying project references [ahmed at 45129818e6532128f070200d9ea9789b6f00ed6e](https://github.com/YoussefAwad91/saye2_nafso/tree/45129818e6532128f070200d9ea9789b6f00ed6e). The original `runTask1`, `runTask2`, `animateTask1` and `animateTask2` still work with their original signatures. The original README and earlier reports are preserved. The independent GUI extension uses `runRos2Task` with capture enabled, matching the original animation entry points.

See [verification results](presentation/Verification.md), [configuration comparisons](presentation/Regression.csv) and [file inventory](presentation/Changes.txt). The two MP4 files in **presentation** show the original default drives at 2x playback speed. The numerical comparisons address MATLAB before and after the viewer addition. They do not establish physical identity with Gazebo or hardware.

