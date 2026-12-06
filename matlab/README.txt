ECE 4115 - RFID Localization and Tracking

TEAM AND CONTRIBUTIONS
  Iesu Agapito: particle filter selection/implementation, RFID measurement
    modeling, scenario coding, and core MATLAB/Simulink simulation framework.
  Kevin Lozoya: baseline/final PID controller design, controller tuning,
    Simulink control integration, and nominal/robustness testing.
  Luis Islas: hardware selection and BOM compatibility verification,
    datasheet organization, and measurable requirements.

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
An explicitly supplied controllerConfig overrides that preset. Its values are
Kv=1, Ki=0.2, Kd=0.1, Kw=2, derivativeTau=0.3 s, integralLimit=10.

OPTIONAL INTERACTIVE INTERFACE
  demoRFID
This opens interactive controls and result plots. It
supports exactly three selections: fixed reader, baseline proportional, final PID.
The statistics panel and trackingLog.printStats() share a complete summary:
RMSE/maximum error, valid-read percentage, mean/maximum uncertainty and separation,
speed/turn-command limit-reach counts and time usage (s and %), actual reader
limit-violation sample count, recovery counts, completed mean/maximum recovery
times, censored assessments, and recovery-target compliance. Accuracy-maintained
episodes are a subset of confirmed recoveries, not additional episodes. Limit
reach counts match the Events panel: entering saturation or changing its sign.
The right-hand results area is scrollable so statistics, events, and plots fit.
After each completed demo run, the scrollable Events panel below the statistics
shows events in timestep order: recovery episode starts with their reasons,
confirmed accuracy recovery, and speed/turn-command saturation reached/released.
Separate read-restoration messages are omitted. These are offline events; recovery
messages appear at confirmation time and include the earlier accuracy-return
time. Saturation is reaching a command limit, not a physical limit violation.
Only saturation transitions (or a saturated command's sign change) are listed,
rather than repeating a message at every saturated timestep. The demo does not
automatically print events in the Command Window. For an existing log, manual printing:
  trackingLog.printEvents();
printStats() is summary-only; individual episodes remain in the Events panel
or printEvents(). printStats(3) explicitly selects the recovery target in seconds.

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
Compliance targets are declared in initControls.m and are design choices,
not numerical thresholds prescribed by the assignment.

RECOVERY DEFINITION (OFFLINE GROUND-TRUTH EVALUATION)
An episode is an explicit scenario event or a burst of consecutive invalid
scheduled RFID reads. For dropout, recovery is timed from the next valid read;
for the instantaneous maneuver, it is timed from the event timestamp.
Recovery occurs at the start of the first interval during which sampled
position error remains <=0.5 m for 1 s. recoveredAt is that interval's start;
confirmedAt is when the full 1 s has been observed. The hold time confirms
recovery but is not added to recoveryTime. Ground truth is used only by the
logger for evaluation, never by the estimator/controller.

Missing reads, including later dropout bursts, do not reset the accuracy hold.
If accuracy stays within the band throughout the disturbance and confirmation
interval, recoveryTime=0 and accuracyMaintained=true. Each dropout burst is
still logged separately; overlapping recovery observation windows are allowed.
A new explicit scenario disturbance interrupts the preceding assessment.

Use trackingLog.recoveryStats() for individual event details, or:
  recovery=trackingLog.recoverySummary(3);
The 3 s target is met when all episodes are confirmed within the target and
none are censored. A confirmed recovery longer than 3 s is a failure. An
unfinished episode is counted as UnrecoveredEvents only when sufficient data
exist to rule out recovery by the target, including the confirmation hold
(3+1 s after disturbance end). Shorter/interrupted observations and outages
still ongoing at simulation end count as CensoredEvents, not automatic failures
or successes. RecoveryMet is 'no' for established failures, 'incomplete' if
only censored assessments prevent a conclusion, 'yes' for all confirmed within
target, or 'n/a' if there are no events.

When simulation ends, pending episodes receive a final accuracy check. The
Events panel reports the last position error as within/outside the 0.5 m band,
or reports that no estimate exists, along with the observed portion of the hold
interval where applicable. Statistics list these endpoint assessments separately.
Being within the band at the last sample does not establish the full 1 s hold
or a recovery-time pass. Previously interrupted episodes are not reassessed
using later data after a new explicit disturbance.

Both case tables include RecoveredEvents, UnrecoveredEvents, CensoredEvents,
and MaintainedEvents (a subset of RecoveredEvents). MaxRecoveryTime includes
confirmed recoveries only; NaN means none were confirmed. Saved historical
metrics use the older read-validity-based definition and must be recalculated.
Existing DataLogger instances retain the raw samples, so recoveryStats(),
recoverySummary(3), and printStats() can be called without rerunning simulation.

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

To reproduce six robustness runs (both settings on all three paths), enter:
  paths={'straight','turning','abrupt_maneuver'};
  robustnessLogs=struct();
  for k=1:numel(paths)
      trajectory=generateAssignmentScenario(paths{k});
      main(trajectory,'controllerMode',2,...
           'sensorConfig',increasedRSSINoiseConfig());
      sim('rfid_tracking');
      robustnessLogs.([paths{k} '_noise'])=trackingLog;
      main(trajectory,'controllerMode',2,...
           'sensorConfig',increasedDropoutConfig());
      sim('rfid_tracking');
      robustnessLogs.([paths{k} '_dropout'])=trackingLog;
  end
  robustnessLogs.straight_noise.printStats();
  plotResults(robustnessLogs.straight_noise);
Use the corresponding logs.<path>_final from the nominal batch for comparison.
All these runs retain the same controller, trajectory, and random seeds; only
the selected sensor impairment changes. These commands do not save results.

Optional explicit saving:
  save('extraCases.mat','extraResults','extraLogs','extraConfigs','extraTrajectory');
Nothing is saved or plotted automatically, and the SLX is not modified on disk.

MODELS AND KEY PARAMETERS
Coordinates are planar world-frame metres; headings/bearings are radians.
Tag state is [x,y,vx,vy]. Reader state is [x,y,heading,speed,turnRate].
The reader uses unicycle kinematics with speed limited to 2 m/s and turn
rate limited to +/-1.5 rad/s. Reader pose is assumed known exactly.

Nominal RFID settings: reference RSSI -40 dBm at 1 m, path-loss exponent 2,
RSSI Gaussian noise sigma=2 dB, bearing Gaussian noise sigma=0.1 rad,
maximum range 10 m, minimum received power -80 dBm, update rate 10 Hz,
and independent random dropout probability 0.05. Reads are also invalid
outside range or below the power threshold. Bearing is simulated directly
from geometry plus angular noise; a hardware phase-processing chain is not
implemented. See +controls/RFIDSensor.m and RFIDConfig.m.

The estimator uses 500 particles with constant-velocity prediction and
independent Gaussian acceleration samples of sigma=0.5 m/s^2 per axis.
For state order [x,y,vx,vy], the implied process covariance is
Q=0.25*G*G', where G=[dt^2/2,0;0,dt^2/2;dt,0;0,dt]. The Gaussian
measurement likelihood uses R=diag([2^2,0.1^2]) in dB^2 and rad^2 under
nominal settings, with wrapped bearing residuals. It uses the configured
noise levels when a robustness setting changes.

Initialization waits for the first valid read, samples position from its
RSSI-derived range and bearing, and samples independent zero-mean velocities
with sigma=1 m/s. Positions are limited by the sampled range (10 m maximum);
inside the 1 m reference distance, positions are sampled over a disk.
There is no separate Gaussian initial-position covariance: the sampled cloud
defines it. Missing reads cause prediction only. Systematic resampling occurs
when effective sample size falls below half the particle count. Reported
position uncertainty is weighted RMS particle spread in metres.

Baseline gains: Kv=0.5, Kw=2. Final PID gains are listed above; its desired
reader-tag separation is 2 m and uncertainty scale is 1 m. Both controllers
reduce speed for heading misalignment. The final controller additionally
reduces speed with uncertainty and stops forward motion during invalid reads.
Anti-windup clamps the integral to +/-10 and accepts integral updates only
when sufficiently aligned and the candidate output is unsaturated or the
error would drive it back toward the permitted speed interval.

Declared numerical targets: position RMSE <=0.5 m, valid-read time >=91.92%,
and recovery time <=3 s using the definition above. The returned results
table reports compliance; robustness cases retain these same targets.
Hardware selections/BOM and the presentation's reported results are in
ACS_RFID_Localization_PPT.pptx in the parent folder. The simulated sensor
parameters above are explicit assumptions, not measured hardware calibration.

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
