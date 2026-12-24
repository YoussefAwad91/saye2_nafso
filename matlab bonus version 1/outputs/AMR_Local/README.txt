AMR Phase 5 | Local Windows MATLAB

Extract the entire ZIP into a writable folder. In your signed-in local MATLAB
desktop, set Current Folder to the extracted folder and run startInDesktop.
The desktop route runs all four stages within the already signed-in session.
If a previous desktop run stopped after matching the baseline, resumeMatchedRun
continues selection and regression. Open a fresh local MATLAB desktop and run
verifyMatchedCopy to repeat the isolated-copy test after regression.
RUN_LOCAL.cmd is a separate command-line entry point for installations with
working batch startup. Both routes use the project archive in this package.

Each execution creates its own runs subfolder. The Windows launcher starts
four separate MATLAB processes, in order, with a log for each. A startup
failure stops the launcher before project code or tuning can run.

1. Extract and run the unmodified Phase 4.5 source. Check both finish times,
   obstacle clearance, tracking, final footprint and contacts against the
   archived results. The historical R2024a log stays in the original archive.
2. Run the nominal 0.30/0.22 m/s speed trial. Only a passing first trial permits
   the 0.30/0.25 trial. Screen the fastest eligible setting on offset, moved-box,
   empty-road and blocked-lane cases. Fall back to the next eligible setting
   if needed. The archive and the source in Downloads are never overwritten.
3. Run all 31 phase groups and both enhanced viewer checks on the selected
   configuration. The tests compare recorded and unrecorded runs exactly,
   verify the camera overlay and estimated path, and export figures.
4. Copy the project to a temporary directory and rerun both tasks on a clean
   MATLAB path. The final package is created after this check succeeds.

After success, open runs/<run>/MATLAB_AMR_Final.zip. It contains the runnable
project, reports, speed comparison, logs, figures, and original baseline.
On failure, open the last stage's log in the run folder. No final verified
archive is produced on failure. The launcher selects R2024a first if present,
then R2024b, R2025b or R2025a. Every run records the actual release used.

Inside the final MATLAB_AMR folder:
  animateTask1             complete Task 1 demo
  animateTask2             complete Task 2 demo
  a = runTask1();          numeric Task 1 results
  b = runTask2();          numeric Task 2 results
  runPhase1Tests; runPhase2Tests; runPhase3Tests; runPhase4Tests;
  runVisualizationTests;

The simulation uses ideal encoders, IMU and wheel actuation. Clearance is
sampled every 0.01 s. Six rolling-element divider events are expected in
two authorized lane changes. Hardware performance is assessed separately.
