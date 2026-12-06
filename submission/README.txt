ECE 4115 - RFID Localization and Tracking

Team
  Iesu Agapito: particle filter, RFID measurement model, scenarios, and core
    MATLAB/Simulink framework.
  Kevin Lozoya: baseline/final controller design and tuning, control
    integration, and nominal/robustness testing.
  Luis Islas: hardware selection, BOM compatibility, datasheets, and
    measurable requirements.

Requirements
  MATLAB and Simulink R2026b (model saved in R2026b Update 1).
  No other toolboxes or external packages are required.
  Use Normal simulation mode. Fast Restart and operating-point restoration
  are not supported by the Level-2 MATLAB S-functions.

Getting started
  In a fresh MATLAB session, set Current Folder to this folder, containing
  main.m. Optionally open ACSL_RFID.prj. Enter in the Command Window:

    main();

  This initializes the straight path with the baseline controller and opens
  models/rfid_tracking.slx. Click Run in Simulink, or enter:

    sim('rfid_tracking');

  The saved SLX is the model definition. main does not rebuild or save it.
  On completion, the logging subsystem puts trackingLog in the base Workspace:

    trackingLog.printStats();
    plotResults(trackingLog);

  plotResults opens six figures: trajectories, error/uncertainty, RSSI,
  read validity, reader speed, and turn rate. For an interactive interface:

    demoRFID

  Its Events panel shows recovery and command-limit transitions in time order.
  Open detailed plots uses the same plotResults function.

Scenarios and controller selection
  Call main before each new scenario/controller combination. Paths are:
    straight          Eastward from (2,2) to (5,2) m, speed 0.15 m/s.
    turning           Quarter-circle path, speed 0.3 m/s.
    abrupt_maneuver    East then north, turning at t=10 s, speed 0.3 m/s.

  All have dt=0.1 s, duration=20 s, tag start (2,2) m, and reader start
  (0,0) m with heading 0 rad. Workspace: 10 x 10 m. These numerical values
  are team design choices for the assignment's three trajectory categories.

  controllerMode:
    0   Fixed reader (localization reference).
    1   Baseline proportional pursuit.
    2   Final PID standoff controller.

  Example:
    main(generateAssignmentScenario('turning'),'controllerMode',2);
    sim('rfid_tracking');

  generateAssignmentScenario returns the trajectory in memory. CSV input
  is also supported, including the three supplied equivalents:
    main('scenarios/assignment/straight.csv','controllerMode',1);

  CSV columns: time,x,y,vx,vy, with optional event. Time starts at zero
  and has uniform positive spacing. Units: s, m, m/s.

Run all nominal cases
    [results,logs]=runAssignmentCases();
    results

  Runs all nine nominal combinations: three paths x three controller modes.
  It also runs two robustness cases on the abrupt path using final PID.
  Sensor seed is 42; particle-filter seed is 43 for every case.

  Nominal logger fields:
    straight_fixed, straight_baseline, straight_final
    turning_fixed, turning_baseline, turning_final
    abrupt_maneuver_fixed, abrupt_maneuver_baseline, abrupt_maneuver_final
  Robustness fields: increased_rssi_noise, increased_dropout.

  To inspect a case:
    logs.turning_final.printStats();
    plotResults(logs.turning_final);
    metrics=logs.turning_final.stats();
    recovery=logs.turning_final.recoverySummary(3);

  The results table contains metrics and compliance. printStats includes
  units, mean/maximum uncertainty and separation, recovery counts/times,
  command-limit reach counts, time at limits, and physical-limit violations.
  recoveryStats() returns individual episodes; printEvents() prints events.

Robustness cases
  increasedRSSINoiseConfig.m: RSSI sigma 4 dB instead of 2 dB.
  increasedDropoutConfig.m: random dropout 20% instead of 5%.
  All other sensor parameters remain nominal. To run only these two on the
  abrupt path with final PID:

    runExtraCases

  Outputs: extraResults, extraLogs, extraConfigs, extraTrajectory.
    extraLogs.increased_dropout.printStats();
    plotResults(extraLogs.increased_rssi_noise);

  To run both settings on all three paths (six robustness runs):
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

  Compare each against the corresponding nominal final-controller logger.
  Runs use the same paths, controller, and seeds with one impairment changed.

Parameters and models
  initControls.m sets timing, particle count, seeds, workspace, and targets.
  RFID and controller settings can be supplied as name/value options to main:
    main(generateAssignmentScenario('straight'),'controllerMode',2,...
         'sensorConfig',increasedDropoutConfig(),'particles',500,'seed',42);

  State: tag [x,y,vx,vy]; reader [x,y,heading,speed,turnRate]. Positions are
  world-frame metres and angles are radians. ReaderPlant uses unicycle
  kinematics. Reader pose is assumed known exactly. Command limits are
  speed 2 m/s and turn rate +/-1.5 rad/s.

  Nominal RFIDConfig: reference RSSI -40 dBm at 1 m, path-loss exponent 2,
  RSSI noise sigma 2 dB, bearing noise sigma 0.1 rad, range 10 m,
  minimum received power -80 dBm, update rate 10 Hz, random dropout 5%.
  Independent Gaussian noise is added to RSSI and geometric bearing.
  Reads are invalid outside range, below minimum power, or on random dropout.
  Bearing is simulated directly; hardware phase processing is not modeled.

  ParticleFilterEstimator: 500 particles with constant-velocity prediction.
  Independent acceleration noise has sigma 0.5 m/s^2 per axis each step.
  For state order [x,y,vx,vy], Q=0.25*G*G', with
    G=[dt^2/2,0;0,dt^2/2;dt,0;0,dt].
  The Gaussian likelihood uses RSSI/bearing variances from the sensor config
  (nominal R=diag([2^2,0.1^2]) in dB^2 and rad^2), wrapping bearing errors.
  Initialization waits for the first valid read, samples position from its
  RSSI range and bearing, and samples velocities with mean 0, sigma 1 m/s.
  Sampled ranges are capped at 10 m; within the 1 m reference distance,
  samples are distributed over a disk. The cloud defines initial position
  covariance; there is no separate Gaussian initial-position covariance.
  Invalid reads cause prediction only. Systematic resampling occurs below
  effective sample size N/2. Position uncertainty is weighted RMS particle
  spread in metres; it is not a guaranteed position-error bound.

  Baseline: Kv=0.5, Kw=2. Final preset in finalControllerConfig.m:
  Kv=1, Ki=0.2, Kd=0.1, Kw=2, desired separation 2 m, derivative filter
  time constant 0.3 s, integral bound +/-10, uncertainty scale 1 m.
  Both reduce forward speed when misaligned. Final PID also scales speed
  with uncertainty and stops forward motion during invalid reads.
  Anti-windup: bound the integral and integrate only when sufficiently
  aligned and either unsaturated or driving the output back toward its limits.

  Six Simulink subsystems are connected by simulink/trackingBlock.m:
  scenario supplies true motion; plant updates reader pose; sensor generates
  impaired measurements; estimator tracks the tag; controller uses the
  estimate to command the reader; logger records signals and evaluates them.
  Ground truth reaches sensing/evaluation, not estimator/controller feedback.

Metrics and recovery
  Team targets: RMSE <=0.5 m, valid-read time >=91.92%, recovery <=3 s.
  These numerical thresholds are not prescribed by the assignment.
  Availability threshold = 100*(0.95-2*sqrt(0.95*0.05/200)), using 200
  independent nominal read opportunities. Robustness uses the same targets.

  A recovery episode is an explicit scenario event or consecutive invalid
  scheduled reads. Recovery starts from the maneuver timestamp, or from
  the next valid read after a dropout. It is the time to the start of the
  first interval with true position error <=0.5 m for 1 s. The 1 s hold
  confirms recovery but is not added to recovery time. This is offline
  evaluation using ground truth; the estimator never sees its actual error.
  Accuracy maintained throughout an episode and hold counts as recovery 0 s.
  Later dropouts do not reset the hold; a new explicit event interrupts it.

  Incomplete episodes receive a final error check at simulation end, but a
  partial hold does not count as confirmed recovery. Sufficient observation
  (3+1 s after disturbance end) without timely recovery establishes failure;
  shorter/interrupted observations or ongoing outages remain censored.
  RecoveryMet is yes/no/incomplete/n/a. Mean/max recovery times use confirmed
  episodes only; NaN means none confirmed. MaintainedEvents is a subset of
  RecoveredEvents. Episodes can have overlapping observation windows.

  Limit reaches count transitions into command saturation (or sign changes
  while saturated). Time at limits is reported in seconds and percent.
  Saturation is distinct from an actual reader-state limit violation.

Saving
  Nothing saves automatically. trackingLog is replaced by each run; the batch
  commands retain separate loggers. Use MATLAB figure Save/Export, or:
    save('results.mat','results','logs');
    writetable(results,'comparison.csv');
    trackingLog.exportCSV('tracking.csv');
  Call setupControls before loading saved logger objects in a fresh session.

Submission documents
  This folder contains the code, model, scenarios, and project metadata.
  Add the final presentation PDF and design summary with hardware BOM,
  datasheet references, and final requirement-compliance table before handing
  it in. Those documents are not included in this code package.
