> Historical record from the incoming project. For current commands and changes see [README.md](README.md).

# MATLAB-only change inventory

Compared the final upgraded project to the extracted Nada baseline at `matlabBonus/saye2_nafso-nada/saye2_nafso-nada/matlab bonus version 1`. The original project remains untouched.

## Original MATLAB files changed in the final project
- `robotGeometry.m`

## Original MATLAB files preserved byte-for-byte
- `amrConfig.m`
- `animateTask1.m`
- `animateTask2.m`
- `avoidanceReference.m`
- `buildLaneScene3D.m`
- `cameraCalibration.m`
- `cameraRays.m`
- `detectLanes.m`
- `detectObstacle.m`
- `evaluateRun.m`
- `exportPhase2Examples.m`
- `exportWorlds.m`
- `forwardDrive.m`
- `inverseDrive.m`
- `laneControlFault.m`
- `lanePlaybackViewer.m`
- `localizationErrors.m`
- `makeWorld.m`
- `phase5Checks.m`
- `plotRunEvidence.m`
- `plotTask1.m`
- `plotTask2.m`
- `plotWorld.m`
- `quinticBlend.m`
- `rayBoxDistance.m`
- `renderCamera.m`
- `runPhase1Tests.m`
- `runPhase2Tests.m`
- `runPhase3Tests.m`
- `runPhase4Tests.m`
- `runTask1.m`
- `runTask2.m`
- `runVisualizationTests.m`
- `sampleSensors.m`
- `scoreTask1.m`
- `scoreTask2.m`
- `sensorBoxBounds.m`
- `sensorRotation.m`
- `simulateEncoders.m`
- `simulateImu.m`
- `simulateLaneTask.m`
- `simulateRange.m`
- `stepDrive.m`
- `task1Controller.m`
- `task1TruthInLocalFrame.m`
- `task2Controller.m`
- `updateOdometry.m`
- `updateTask2Mission.m`
- `wrapYaw.m`

## MATLAB files added to implement and verify ROS2 equivalence
- `+rosamr/DriveCommands.m`
- `+rosamr/HarshTransport.m`
- `+rosamr/LaneController.m`
- `+rosamr/Localization.m`
- `+rosamr/Mission.m`
- `+rosamr/PictureErrors.m`
- `+rosamr/PlanarFilter.m`
- `+rosamr/Plant.m`
- `+rosamr/PythonRandom.m`
- `+rosamr/RoadFrame.m`
- `+rosamr/SensorNoise.m`
- `+rosamr/TurnTrim.m`
- `+rosamr/cameraSetup.m`
- `+rosamr/config.m`
- `+rosamr/detectLanes.m`
- `+rosamr/harshModel.m`
- `+rosamr/legacyGeometry.m`
- `+rosamr/motionErrors.m`
- `+rosamr/rawRange.m`
- `+rosamr/renderCamera.m`
- `+rosamr/rollingProperties.m`
- `+rosamr/rollingStep.m`
- `+rosamr/roundEven.m`
- `+rosamr/run.m`
- `+rosamr/score.m`
- `+rosamr/trajectory.m`
- `animateRos2Task.m`
- `collectRos2Results.m`
- `runRos2Matrix.m`
- `runRos2Task.m`
- `showRos2Run.m`
- `validation/corridorDiagnosis.m`
- `validation/testControl.m`
- `validation/testLocalization.m`
- `validation/testNoise.m`
- `validation/testPlantSensors.m`
- `validation/testRollingPlant.m`
- `validation/testTransport.m`
- `verifyRos2Ports.m`

The actual files are included in their normal locations, not only listed here. The ROS2 implementation was built mostly as a new MATLAB package (`+rosamr`) and new entry points rather than overwriting Nada’s legacy algorithms. `reference` contains static data/meshes only. All paths used at runtime remain intact.
