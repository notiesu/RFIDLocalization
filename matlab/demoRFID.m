
function demoRFID()
% Interactive RFID localization and tracking dashboard.
% ECE 4115 - Automatic Control Systems Laboratory.

setupControls();

%% Create interface

fig = uifigure( ...
    'Name','RFID Localization and Tracking', ...
    'Position',[50 50 1250 800], ...
    'Color',[0.96 0.97 0.98]);

layout = uigridlayout(fig,[1 2]);
layout.ColumnWidth = {320,'1x'};

%% Left panel: simulation parameters

panel = uipanel(layout,'Title','Simulation Parameters');

p = uigridlayout(panel,[24 2]);
p.ColumnWidth = {'1x',115};
p.RowHeight = repmat({25},1,24);
p.RowSpacing = 5;
p.Scrollable = 'on';

uilabel(p,'Text','Trajectory');
scenario = uidropdown(p, ...
    'Items',{'Straight','Turning','Abrupt maneuver'}, ...
    'ItemsData',{'straight','turning','abrupt_maneuver'});

uilabel(p,'Text','Controller');
mode = uidropdown(p, ...
    'Items',{'Fixed reader','Baseline P','Quality-aware P', ...
             'PI','Final PID'}, ...
    'ItemsData',[0 1 2 4 3], ...
    'Value',3, ...
    'ValueChangedFcn',@controllerChanged);

kp = numericField(p,'Kv',1,[0 Inf]);
ki = numericField(p,'Ki',0.2,[0 Inf]);
kd = numericField(p,'Kd',0.1,[0 Inf]);
kw = numericField(p,'Angular gain',2,[0 Inf]);

distance = numericField(p,'Desired distance (m)',2,[0 Inf]);
maxSpeed = numericField(p,'Max speed (m/s)',2,[0 Inf]);
maxTurn = numericField(p,'Max turn (rad/s)',1.5,[0 Inf]);

noise = numericField(p,'RSSI noise (dB)',2,[0 Inf]);
bearing = numericField(p,'Bearing noise (rad)',0.1,[0 Inf]);
dropout = numericField(p,'Dropout (%)',5,[0 100]);
range = numericField(p,'RFID range (m)',10,[0.01 Inf]);
pathLoss = numericField(p,'Path-loss exponent',2,[0.01 Inf]);

particles = numericField(p,'Particle count',500,[2 Inf]);
seed = numericField(p,'Random seed',42,[0 4294967295]);

%% Preset buttons

b = uibutton(p,'Text','Nominal conditions', ...
    'ButtonPushedFcn',@(~,~) setPreset(1));
b.Layout.Column = [1 2];

b = uibutton(p,'Text','Increased RSSI noise', ...
    'ButtonPushedFcn',@(~,~) setPreset(2));
b.Layout.Column = [1 2];

b = uibutton(p,'Text','Increased dropout', ...
    'ButtonPushedFcn',@(~,~) setPreset(3));
b.Layout.Column = [1 2];

b = uibutton(p,'Text','Reset all parameters', ...
    'ButtonPushedFcn',@resetDefaults);
b.Layout.Column = [1 2];

runButton = uibutton(p, ...
    'Text','RUN SIMULATION', ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.10 0.40 0.65], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@runSimulation);
runButton.Layout.Column = [1 2];

detailButton = uibutton(p, ...
    'Text','Open detailed plots', ...
    'Enable','off', ...
    'ButtonPushedFcn',@showDetails);
detailButton.Layout.Column = [1 2];

status = uilabel(p,'Text','Ready');
status.Layout.Column = [1 2];

%% Right panel: results

right = uigridlayout(layout,[4 2]);
right.RowHeight = {35,90,'1x','1x'};
right.ColumnWidth = {'1x','1x'};

heading = uilabel(right, ...
    'Text','RFID Tracking Performance', ...
    'FontSize',22, ...
    'FontWeight','bold');
heading.Layout.Column = [1 2];

metrics = uitextarea(right, ...
    'Editable','off', ...
    'FontName','Monospaced', ...
    'FontSize',13, ...
    'Value',{'Run a simulation to display results.'});
metrics.Layout.Column = [1 2];

ax1 = uiaxes(right);
title(ax1,'Tag and Reader Trajectories');

ax2 = uiaxes(right);
title(ax2,'Localization Error');

ax3 = uiaxes(right);
title(ax3,'Reader-to-Tag Separation');

ax4 = uiaxes(right);
title(ax4,'Reader Velocity');

lastLog = [];

%% Controller selection callback

    function controllerChanged(~,~)

        switch mode.Value

            case {0,1,2}
                kp.Value = 0.5;
                ki.Value = 0;
                kd.Value = 0;

            case 4
                kp.Value = 0.5;
                ki.Value = 0.2;
                kd.Value = 0;

            case 3
                kp.Value = 1;
                ki.Value = 0.2;
                kd.Value = 0.1;

        end
    end

%% Measurement presets

    function setPreset(condition)

        noise.Value = 2;
        dropout.Value = 5;
        bearing.Value = 0.1;

        switch condition

            case 2
                noise.Value = 4;
                scenario.Value = 'abrupt_maneuver';

            case 3
                dropout.Value = 20;
                scenario.Value = 'abrupt_maneuver';

        end

        status.Text = 'Preset loaded. Ready to run.';
    end

%% Reset all settings

    function resetDefaults(~,~)

        scenario.Value = 'straight';
        mode.Value = 3;

        kp.Value = 1;
        ki.Value = 0.2;
        kd.Value = 0.1;
        kw.Value = 2;

        distance.Value = 2;
        maxSpeed.Value = 2;
        maxTurn.Value = 1.5;

        noise.Value = 2;
        bearing.Value = 0.1;
        dropout.Value = 5;
        range.Value = 10;
        pathLoss.Value = 2;

        particles.Value = 500;
        seed.Value = 42;

        status.Text = 'Defaults restored.';

    end

%% Execute simulation

    function runSimulation(~,~)

        runButton.Enable = 'off';
        detailButton.Enable = 'off';
        lastLog = [];
        metrics.Value = {'Running new simulation...'};
        status.Text = 'Running simulation...';
        drawnow;

        try

            controllerMode = mode.Value;

            % PI uses the PID implementation with Kd = 0.
            derivativeGain = kd.Value;

            if controllerMode == 4
                controllerMode = 3;
                derivativeGain = 0;
            end

            controller = controls.ControllerConfig( ...
                'Kv',kp.Value, ...
                'Ki',ki.Value, ...
                'Kd',derivativeGain, ...
                'Kw',kw.Value, ...
                'desiredDistance',distance.Value, ...
                'maxVelocity',maxSpeed.Value, ...
                'maxTurnRate',maxTurn.Value);

            sensor = controls.RFIDConfig( ...
                'rssiStdDev',noise.Value, ...
                'bearingStdDev',bearing.Value, ...
                'dropoutProbability',dropout.Value/100, ...
                'maxRange',range.Value, ...
                'pathLossExponent',pathLoss.Value);

            config = main( ...
                generateAssignmentScenario(scenario.Value), ...
                'controllerMode',controllerMode, ...
                'controllerConfig',controller, ...
                'sensorConfig',sensor, ...
                'particles',round(particles.Value), ...
                'seed',round(seed.Value));

            sim('rfid_tracking');

            logger = evalin('base','trackingLog');

            updatePlots(logger,config);
            updateMetrics(logger);

            lastLog = logger;
            detailButton.Enable = 'on';
            status.Text = 'Simulation completed.';

        catch ME

            status.Text = 'Simulation failed.';
            metrics.Value = {'Simulation failed. No new results.'};

            uialert(fig,ME.message,'Simulation Error');

        end

        runButton.Enable = 'on';

    end

%% Extract and display simulation data

    function updatePlots(logger,config)

        n = numel(logger.entries);

        t = zeros(n,1);
        truth = zeros(n,2);
        estimate = nan(n,2);
        reader = zeros(n,2);
        err = nan(n,1);
        uncertainty = nan(n,1);
        separation = zeros(n,1);
        velocity = zeros(n,1);

        for i = 1:n

            e = logger.entries{i};

            t(i) = e.time;

            truth(i,:) = [e.trueTag.position.x, ...
                          e.trueTag.position.y];

            reader(i,:) = [e.reader.position.x, ...
                           e.reader.position.y];

            if ~isempty(e.estimatedTag)

                estimate(i,:) = ...
                    [e.estimatedTag.position.x, ...
                     e.estimatedTag.position.y];

            end

            [err(i),separation(i)] = ...
                controls.DataLogger.errors(e);

            uncertainty(i) = e.uncertainty;
            velocity(i) = e.reader.velocity;

        end

        % Trajectories

        cla(ax1);

        plot(ax1,truth(:,1),truth(:,2), ...
            'LineWidth',2);

        hold(ax1,'on');

        plot(ax1,estimate(:,1),estimate(:,2), ...
            '--','LineWidth',1.5);

        plot(ax1,reader(:,1),reader(:,2), ...
            'LineWidth',2);

        hold(ax1,'off');

        legend(ax1,{'True tag','Estimated tag','Reader'}, ...
            'Location','best');

        axis(ax1,'equal');
        xlim(ax1,[0 10]);
        ylim(ax1,[0 10]);
        grid(ax1,'on');

        title(ax1,'Tag and Reader Trajectories');
        xlabel(ax1,'X position (m)');
        ylabel(ax1,'Y position (m)');

        % Localization error

        cla(ax2);

        plot(ax2,t,err,'LineWidth',1.5);
        hold(ax2,'on');

        plot(ax2,t,uncertainty,'--','LineWidth',1.2);

        hold(ax2,'off');

        legend(ax2,{'Position error','Uncertainty'}, ...
            'Location','best');

        grid(ax2,'on');
        title(ax2,'Localization Error');
        xlabel(ax2,'Time (s)');
        ylabel(ax2,'Distance (m)');

        % Separation

        cla(ax3);

        plot(ax3,t,separation,'LineWidth',1.5);

        yline(ax3,config.controllerConfig.desiredDistance, ...
            '--','Desired distance');

        grid(ax3,'on');
        title(ax3,'Reader-to-Tag Separation');
        xlabel(ax3,'Time (s)');
        ylabel(ax3,'Distance (m)');

        % Reader velocity

        cla(ax4);

        plot(ax4,t,velocity,'LineWidth',1.5);

        yline(ax4,config.controllerConfig.maxVelocity, ...
            '--','Speed limit');

        grid(ax4,'on');
        title(ax4,'Reader Velocity');
        xlabel(ax4,'Time (s)');
        ylabel(ax4,'Velocity (m/s)');

    end

%% Display numerical performance

    function updateMetrics(logger)

        s = logger.stats();

        violations = sum(cellfun(@(e) ...
            abs(e.reader.velocity) > logger.maxVelocity+1e-9 || ...
            abs(e.reader.turnSpeed) > logger.maxTurnRate+1e-9, ...
            logger.entries));

        metrics.Value = {
            sprintf('Position RMSE: %.4f m     Max error: %.4f m', ...
                s.positionRMSE,s.maxError)

            sprintf('Mean separation: %.4f m   Availability: %.1f%%', ...
                s.meanTrackingDistance,s.validTimeRate)

            sprintf('Mean uncertainty: %.4f m  Limit violation samples: %d', ...
                s.meanPositionUncertainty,violations)
        };

    end

%% Detailed plots

    function showDetails(~,~)

        if ~isempty(lastLog)
            plotResults(lastLog);
        end

    end

end

%% Numeric field helper

function field = numericField(parent,label,value,limits)

uilabel(parent,'Text',label);

field = uieditfield(parent,'numeric', ...
    'Value',value, ...
    'Limits',limits);

end
