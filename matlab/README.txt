ECE 4115 - RFID Localization and Tracking

TEAM AND CONTRIBUTIONS
Complete these fields before submission:
  Team member(s): [Names]
  Individual contributions: [Name: specific responsibilities]

SOFTWARE REQUIREMENTS
MATLAB and Simulink R2026b. The submitted SLX was saved in R2026b Update 1.
No additional toolboxes, Python installation, or external packages are required.
Use Normal simulation mode; the model uses interpreted Level-2 MATLAB
S-functions with runtime MATLAB objects. Fast Restart and operating-point
restoration are not supported.

FILES AND INITIALIZATION
Set MATLAB's Current Folder to this folder (the folder containing main.m).
The included MATLAB project is optional; no project creation is required.
Keep +controls/, simulink/, models/, and scenarios/ with the supplied scripts.

Top-level model: models/rfid_tracking.slx
Initialization command, entered in MATLAB's Command Window:
  main();

This configures the default straight trajectory and baseline controller and
opens the saved model. It does not run the simulation. main adds the required
search paths, so no separate setup command is needed. The SLX is the source of
truth; initialization does not rebuild, save, or close it.

RUN ONE CASE IN THE GUI
1. Run main() as above, or initialize a specific case, for example:
     main(generateAssignmentScenario('turning'),'controllerMode',1);
2. Click Run in the Simulink model window. Let the simulation reach its stop
   time (20 simulated seconds for each supplied scenario).
3. After completion, use these commands to view results:
     plotResults(trackingLog);
     trackingLog.printStats();
     metrics=trackingLog.stats();

The logging subsystem creates trackingLog in MATLAB's base Workspace after
each run. A later run replaces that Workspace variable; retain a reference
under another name if desired. plotResults opens six separate figures:
trajectories, localization error/uncertainty, RSSI, valid reads, speed, turn rate.

To run from the Command Window instead of pressing the GUI Run button:
  main(generateAssignmentScenario('straight'),'controllerMode',1);
  sim('rfid_tracking');

SCENARIOS AND CONTROLLERS
generateAssignmentScenario.m defines the following reproducible trajectories:
  straight         Straight eastward motion from (2,2) to (5,2) m.
  turning          A smooth quarter-circle turn.
  abrupt_maneuver   Eastward motion followed by a northward turn at t=10 s.

All three use dt=0.1 s, duration=20 s, initial tag position (2,2) m and initial
reader position (0,0) m in a 10 x 10 m workspace. Tag speed is 0.15 m/s for
straight and 0.3 m/s for turning and abrupt_maneuver. These
numerical choices implement the assignment's three required path categories.

controllerMode selects:
  0  Fixed reader: uncontrolled/localization reference case.
  1  Baseline: proportional heading-and-speed pursuit.
  2  Final: PID standoff control with filtered derivative, bounded integral,
     conditional integration, and uncertainty/read-validity speed scaling.
main uses finalControllerConfig() by default when mode 2 is selected:
  main(generateAssignmentScenario('turning'),'controllerMode',2);
An explicitly supplied controllerConfig overrides that preset. The PID preset
came from feature/final-controller, commit 8d31213: Kv=1, Ki=0.2, Kd=0.1,
Kw=2, derivativeTau=0.3 s, integralLimit=10. The repository does not document
a tuning procedure for these values. The saved model layout is unchanged.

OPTIONAL INTERACTIVE INTERFACE
  demoRFID
This opens the feature branch's interactive controls and result plots. It
supports exactly three selections: fixed reader, baseline proportional, final PID.

Initialize each new scenario/controller with main before pressing Run. To
change parameters, supply options to main; for example:
  sensor=controls.RFIDConfig('rssiStdDev',4);
  main(generateAssignmentScenario('turning'),'controllerMode',1,...
       'sensorConfig',sensor,'particles',500,'seed',42);

The generated trajectories are passed in memory. External CSV input is also
supported, for example:
  main('scenarios/assignment/straight.csv','controllerMode',1);
CSV columns: time,x,y,vx,vy, with optional event. Time must start at zero and
have uniform positive spacing. Units are seconds, metres, and metres/second.

RUN IMPLEMENTED CASES AND COMPARE RESULTS
From this folder, enter:
  [results,logs]=runAssignmentCases();
  results

This initializes and runs nine nominal combinations (each of straight,
turning and abrupt_maneuver with all three modes), then two
robustness cases on abrupt_maneuver with the final PID preset:
  increased_rssi_noise: RSSI standard deviation 4 dB instead of 2 dB.
  increased_dropout: dropout probability 0.20 instead of 0.05.
Each run uses seed 42 for sensing and seed 43 for the particle filter.

results contains the metrics and requirement-compliance columns. logs retains
the separate case loggers. Nominal field names are:
  straight_fixed, straight_baseline, straight_final
  turning_fixed, turning_baseline, turning_final
  abrupt_maneuver_fixed, abrupt_maneuver_baseline, abrupt_maneuver_final
Robustness fields are increased_rssi_noise and increased_dropout.
To reproduce figures and inspect metrics for a particular case:
  plotResults(logs.turning_baseline);
  logs.turning_baseline.printStats();
  metrics=logs.turning_baseline.stats();
final_assignment_metrics.csv is a retained feature-branch results snapshot,
not regenerated results for the merged scenario definitions and requirements.
Use the returned results table for results from the current implementation.

Reported metrics include position RMSE/maximum error, valid-read time
percentage, mean/maximum RMS position spread, reader-tag separation, actuator
limit usage, and recovery episodes. Recovery details are in metrics.recoveryEvents.
An incomplete recovery is not a success; NaN denotes an unavailable recovery
time. Compliance targets are declared in initControls.m and are design choices,
not numerical thresholds prescribed by the assignment.
The availability target is 95% minus two nominal sampling standard deviations:
100*(0.95-2*sqrt(0.95*0.05/200)), approximately 91.92%. This assumes 200
independent nominal read opportunities (20 s at 10 Hz). The same target is used
for robustness cases; it is not lowered to match their increased dropout.

SAVING RESULTS (OPTIONAL)
Runs and plotting do not automatically write data or figures to disk. Use
MATLAB's figure Save/Export tools, or explicitly export data when desired:
  trackingLog.exportCSV('tracking.csv');
  save('results.mat','results','logs');
  writetable(results,'comparison.csv');

RUN ROBUSTNESS CASES ONLY
The two non-nominal sensor configurations have explicit source files:
  increasedRSSINoiseConfig.m: RSSI sigma=4 dB (nominal: 2 dB).
  increasedDropoutConfig.m: random dropout=20% (nominal: 5%).
All other sensor settings remain nominal. Both cases use the nominal abrupt
maneuver trajectory, final PID preset, and seed 42, so only one sensor setting
changes per case. These are the same robustness cases included by
runAssignmentCases; no new trajectories are generated.

To run just these two cases:
  runExtraCases
Outputs remain in the Workspace:
  extraResults: two-row metrics table.
  extraLogs: DataLoggers named increased_rssi_noise and increased_dropout.
  extraConfigs: the complete configuration used for each run.
  extraTrajectory: the shared nominal abrupt-maneuver trajectory.
For example:
  plotResults(extraLogs.increased_rssi_noise);
  extraLogs.increased_dropout.printStats();
Compare against logs.abrupt_maneuver_final from the nominal batch.

To initialize one robustness case for GUI Run:
  main(generateAssignmentScenario('abrupt_maneuver'),'controllerMode',2,...
       'sensorConfig',increasedRSSINoiseConfig());
Optional explicit saving:
  save('extraCases.mat','extraResults','extraLogs','extraConfigs','extraTrajectory');
Nothing is saved or plotted automatically, and the SLX is not modified on disk.

IMPLEMENTATION REFERENCE
main.m / initControls.m: model initialization, configuration and requirements.
generateAssignmentScenario.m: trajectory definitions.
+controls/RFIDConfig.m: RFID assumptions and impairments.
+controls/ParticleFilterEstimator.m: constant-velocity particle filter.
+controls/ControllerConfig.m and Controller.m: controller settings and laws.
+controls/ReaderPlant.m: reader unicycle kinematics.
+controls/DataLogger.m: recorded samples and required metrics.
simulink/trackingBlock.m: runtime interfaces for the model's six subsystems.
plotResults.m: presentation figures. runAssignmentCases.m: batch comparison.

True tag state is used for sensing and evaluation, not estimator/controller
feedback. Position uncertainty is RMS particle spread, not a guaranteed error
bound. Reader commands are speed (m/s) and turn rate (rad/s).
