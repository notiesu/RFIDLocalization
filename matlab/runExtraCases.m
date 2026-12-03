% Run two sensor robustness cases on the nominal abrupt path with final PID.
setupControls();
extraTrajectory=generateAssignmentScenario('abrupt_maneuver');
extraCaseNames={'increased_rssi_noise','increased_dropout'};
extraSensorConfigs={increasedRSSINoiseConfig(),increasedDropoutConfig()};
extraLogs=struct(); extraConfigs=struct();
extraRows=cell(numel(extraCaseNames),12);
for caseIndex=1:numel(extraCaseNames)
    caseName=extraCaseNames{caseIndex};
    extraConfigs.(caseName)=main(extraTrajectory,'controllerMode',2,...
        'controllerConfig',finalControllerConfig(),...
        'sensorConfig',extraSensorConfigs{caseIndex},'seed',42);
    sim('rfid_tracking');
    caseLog=evalin('base','trackingLog');
    extraLogs.(caseName)=caseLog;
    caseStats=caseLog.stats();
    % Summarize completed recoveries without hiding unsuccessful events.
    maxRecovery=NaN; unrecovered=0;
    for eventIndex=1:numel(caseStats.recoveryEvents)
        recovery=caseStats.recoveryEvents{eventIndex};
        if strcmp(recovery.status,'recovered')
            if isnan(maxRecovery), maxRecovery=recovery.recoveryTime;
            else, maxRecovery=max(maxRecovery,recovery.recoveryTime); end
        else
            unrecovered=unrecovered+1;
        end
    end
    extraRows(caseIndex,:)={caseName,caseStats.positionRMSE,caseStats.maxError,...
        caseStats.validTimeRate,caseStats.meanPositionUncertainty,caseStats.maxPositionUncertainty,...
        caseStats.meanTrackingDistance,caseStats.maxTrackingDistance,caseStats.speedLimitUsage,...
        caseStats.turnRateLimitUsage,maxRecovery,unrecovered};
end
extraResults=cell2table(extraRows,'VariableNames',{'Case','PositionRMSE','MaxError',...
    'ValidTimePercent','MeanUncertainty','MaxUncertainty','MeanSeparation','MaxSeparation',...
    'SpeedLimitTimePercent','TurnLimitTimePercent','MaxRecoveryTime','UnrecoveredEvents'});
