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
  No additional toolboxes required.

Top-level SimuLink model path:
  models/rfid_tracking.slx

Quickstart
  Set MATLAB's Current Folder to this folder and enter:

    demoRFID

  Select a trajectory and controller, then click RUN SIMULATION. The demo
  starts with the straight path and final PID controller. On the top left, select a trajectory
  and controller, and press run simulation on the bottom left to run the case through the SimuLink model.
  Repeat for the 9 nominal cases.
  For the robustness cases, use the bottom left to change the configuration. The configuration options are:
    -Nominal conditions
    -Increased dropout
    -Increased RSSI noise

  Use Open detailed
  plots for separate figures, or scroll to Events for recovery and command
  limit transitions. Each completed run puts trackingLog in the Workspace. 

Run one case from the Command Window
  main() initializes models/rfid_tracking.slx with the straight path and
  baseline controller. Click Run in Simulink or enter sim('rfid_tracking').
  For a different case:

    path = generateAssignmentScenario('turning');
    main(path,'controllerMode',2);
    sim('rfid_tracking');

  generateAssignmentScenario accepts 'straight', 'turning', and
  'abrupt_maneuver'. Controller modes are 0 for fixed reader, 1 for baseline
  proportional pursuit, and 2 for final PID. main also accepts a CSV path:

    main('scenarios/assignment/straight.csv','controllerMode',1);

  CSV columns are time,x,y,vx,vy with an optional event column. Start time
  at zero and use uniform positive spacing. Units are seconds, metres,
  and metres per second.

Run the assignment cases
    [results,logs] = runAssignmentCases();
    disp(results)

  This runs all nine nominal combinations of path and controller, plus
  both robustness settings on the abrupt path with final PID. The results
  table includes metrics and requirement checks. Find each nominal log by
  combining the path name and controller suffix (_fixed, _baseline, _final),
  for example logs.turning_final.

  runExtraCases runs just the two abrupt-path robustness cases. It leaves
  extraResults, extraLogs, extraConfigs, and extraTrajectory in the Workspace.
  Both batches name their robustness logs increased_rssi_noise and
  increased_dropout.

  increasedRSSINoiseConfig() raises RSSI noise from 2 to 4 dB. The
  increasedDropoutConfig() preset raises dropout from 5% to 20%. Pass either
  to main with 'sensorConfig' to run it on any path. For example:

    main(generateAssignmentScenario('straight'),'controllerMode',2,...
         'sensorConfig',increasedDropoutConfig());
    sim('rfid_tracking');

  To reproduce all six robustness runs in the demo, select Final PID,
  click a robustness preset, then select the desired trajectory before
  running. Repeat for each of the three paths under both presets. The
  preset button selects the abrupt path, so choose the trajectory last.

View and save results
  Use trackingLog for the latest run or select a logger from the batch:

    logger = logs.turning_final;
    plotResults(logger);
    logger.printStats();
    metrics = logger.stats();
    logger.printEvents();
    episodes = logger.recoveryStats();
    recovery = logger.recoverySummary(3);

  plotResults opens separate trajectory, error/uncertainty, RSSI, validity,
  speed, and turn rate figures. printStats displays metrics with units.
  stats returns the numbers for analysis. printEvents displays recovery and
  limit events in time order. recoveryStats returns individual episodes, and
  recoverySummary(3) checks them against the 3 s target.

  Recovery is measured offline from the scenario event or first valid read
  after dropout until position error returns within 0.5 m for a full second.
  The one second verifies the return and is excluded from recovery time.
  Runs with too little observation to judge an episode report it as censored.

  Call setupControls before loading saved logger objects in a fresh session.
  For custom runs, main accepts 'particles', 'seed', 'sensorConfig', and
  'controllerConfig'. finalControllerConfig() returns the final PID preset.
  initControls.m contains the run defaults and numerical targets.
