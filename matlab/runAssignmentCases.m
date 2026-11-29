
function [results,logs] = runAssignmentCases()
% Assignment analyses:
% 3 trajectories x 4 controllers + 2 non-nominal PID cases.

setupControls();

cases = {'straight','turning','abrupt_maneuver'};

modes = {'fixed','baseline','quality_p','final'};

rows = cell(0,16);
logs = struct();

% Nominal trajectory testing
for i = 1:numel(cases)

    for mode = 0:3

        name = [cases{i} '_' modes{mode+1}];
        sensor = controls.RFIDConfig();

        if mode == 3
            controllerConfig = finalControllerConfig();
        else
            controllerConfig = controls.ControllerConfig();
        end

        config = main( ...
            generateAssignmentScenario(cases{i}), ...
            'controllerMode', mode, ...
            'sensorConfig', sensor, ...
            'controllerConfig', controllerConfig);

        sim('rfid_tracking');

        logger = evalin('base','trackingLog');
        logs.(name) = logger;

        rows(end+1,:) = summaryRow( ...
            name,logger,config.requirements);

    end
end

% Non-nominal testing using final PID controller
for condition = {'increased_rssi_noise','increased_dropout'}

    name = condition{1};
    sensor = controls.RFIDConfig();

    if strcmp(name,'increased_rssi_noise')
        sensor.rssiStdDev = 4;
    else
        sensor.dropoutProbability = 0.2;
    end

    config = main( ...
        generateAssignmentScenario('abrupt_maneuver'), ...
        'controllerMode', 3, ...
        'sensorConfig', sensor, ...
        'controllerConfig', finalControllerConfig());

    sim('rfid_tracking');

    logger = evalin('base','trackingLog');
    logs.(name) = logger;

    rows(end+1,:) = summaryRow( ...
        name,logger,config.requirements);

end

names = {
    'Case', ...
    'PositionRMSE', ...
    'MaxError', ...
    'ValidTimePercent', ...
    'MeanUncertainty', ...
    'MaxUncertainty', ...
    'MeanSeparation', ...
    'MaxSeparation', ...
    'SpeedLimitTimePercent', ...
    'TurnLimitTimePercent', ...
    'MaxRecoveryTime', ...
    'AccuracyMet', ...
    'AvailabilityMet', ...
    'ActuatorLimitsMet', ...
    'RecoveryMet', ...
    'UnrecoveredEvents'
};

results = cell2table(rows,'VariableNames',names);

end

function row = summaryRow(name,logger,requirements)

s = logger.stats();

recovery = [];
incomplete = 0;

for i = 1:numel(s.recoveryEvents)

    event = s.recoveryEvents{i};

    if strcmp(event.status,'recovered')
        recovery(end+1) = event.recoveryTime;
    else
        incomplete = incomplete + 1;
    end

end

maxRecovery = NaN;

if ~isempty(recovery)
    maxRecovery = max(recovery);
end

recoveryMet = "n/a";

if ~isempty(s.recoveryEvents)

    recoveryMet = "no";

    if incomplete == 0 && ...
            maxRecovery <= requirements.recoveryTime

        recoveryMet = "yes";

    end
end

limitsMet = all(cellfun(@(e) ...
    abs(e.reader.velocity) <= logger.maxVelocity+1e-9 && ...
    abs(e.reader.turnSpeed) <= logger.maxTurnRate+1e-9, ...
    logger.entries));

row = {
    name, ...
    s.positionRMSE, ...
    s.maxError, ...
    s.validTimeRate, ...
    s.meanPositionUncertainty, ...
    s.maxPositionUncertainty, ...
    s.meanTrackingDistance, ...
    s.maxTrackingDistance, ...
    s.speedLimitUsage, ...
    s.turnRateLimitUsage, ...
    maxRecovery, ...
    s.positionRMSE <= requirements.positionRMSE, ...
    s.validTimeRate >= requirements.validTimeRate, ...
    limitsMet, ...
    recoveryMet, ...
    incomplete
};

end
