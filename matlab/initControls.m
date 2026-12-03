function [config,scenario]=initControls(scenarioFile,varargin)
% Configuration shared by all six Simulink subsystems.
setupControls();
if nargin<1, scenarioFile=generateAssignmentScenario('straight'); end
p=inputParser; addParameter(p,'particles',500); addParameter(p,'seed',42);
addParameter(p,'sensorConfig',controls.RFIDConfig()); addParameter(p,'controllerConfig',controls.ControllerConfig());
addParameter(p,'controllerMode',1); parse(p,varargin{:}); config=p.Results;
if config.controllerMode==2&&ismember('controllerConfig',p.UsingDefaults)
    config.controllerConfig=finalControllerConfig();
end
if istable(scenarioFile)
    scenario=controls.ScenarioGenerator.fromTable(scenarioFile);
else
    scenario=controls.ScenarioGenerator.loadCSV(scenarioFile);
end
config.dt=scenario.dt;
config.stopTime=(numel(scenario.states)-1)*scenario.dt; config.workspace=[0 10 0 10];
scenario.workspace=config.workspace;
config.sensorConfig.validate();
assert(ismember(config.controllerMode,[0 1 2]),'controls:Config','Select 0 (fixed), 1 (baseline P), or 2 (final PID).');
assert(config.sensorConfig.updateRate*config.dt<=1+1e-12,'controls:Timing','dt must be <=1/updateRate.');
assert(isscalar(config.particles)&&config.particles>=2&&fix(config.particles)==config.particles,'controls:Config','Invalid particle count.');
% Provisional design targets, not assignment-specified numerical thresholds.
% Availability benchmark: nominal 95% success, 20 s at 10 Hz (200 reads).
% Keep this benchmark fixed when evaluating increased-dropout robustness cases.
nominalAvailability=0.95; nominalReadCount=200;
availabilityTarget=100*(nominalAvailability-2*sqrt(...
    nominalAvailability*(1-nominalAvailability)/nominalReadCount));
config.requirements=struct('positionRMSE',0.5,'validTimeRate',availabilityTarget,'recoveryTime',3);
end
