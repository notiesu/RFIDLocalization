function figureHandles=plotResults(logger)
% One figure per assignment plot; use MATLAB's figure tools to save or export.
n=numel(logger.entries); assert(n>0,'controls:Empty','No simulation data.');
time=zeros(n,1); truth=zeros(n,2); estimate=nan(n,2); reader=zeros(n,2);
error=nan(n,1); uncertainty=nan(n,1); rssi=nan(n,1); available=logger.availability();
velocity=zeros(n,2); turn=zeros(n,2);
for i=1:n
    e=logger.entries{i}; time(i)=e.time;
    truth(i,:)=[e.trueTag.position.x e.trueTag.position.y]; reader(i,:)=[e.reader.position.x e.reader.position.y];
    if ~isempty(e.estimatedTag), estimate(i,:)=[e.estimatedTag.position.x e.estimatedTag.position.y]; end
    [error(i),~]=controls.DataLogger.errors(e); uncertainty(i)=e.uncertainty;
    if e.measurementDue&&e.measurement.isValid, rssi(i)=e.measurement.Pr; end
    velocity(i,:)=[e.reader.velocity e.command.velocity]; turn(i,:)=[e.reader.turnSpeed e.command.turnRate];
end
names={'trajectories','localization','rssi','valid_reads','speed','turn_rate'};
titles={'Tag and reader trajectories','Localization quality','Valid RSSI measurements',...
    'Valid RFID reads','Reader speed','Reader turn rate'};
figureHandles=gobjects(numel(names),1);
for i=1:numel(names)
    figureHandles(i)=figure('Name',titles{i},'NumberTitle','off','Color','white',...
        'WindowStyle','normal','Units','pixels','Position',[100 100 800 800]);
    switch names{i}
        case 'trajectories'
            plot(truth(:,1),truth(:,2),estimate(:,1),estimate(:,2),reader(:,1),reader(:,2));
            legend('True tag','Estimate','Reader');
            axis equal; xlabel('x (m)'); ylabel('y (m)');
            points=[truth;estimate;reader];
            xBounds=paddedLimits(points(:,1)); yBounds=paddedLimits(points(:,2));
            halfRange=max(diff(xBounds),diff(yBounds))/2;
            xlim(mean(xBounds)+[-halfRange halfRange]);
            ylim(mean(yBounds)+[-halfRange halfRange]);
        case 'localization'
            plot(time,[error uncertainty]); legend('Position error','Estimated RMS spread');
            xlabel('Time (s)'); ylabel('Distance (m)');
            ylim(paddedLimits([error;uncertainty]));
        case 'rssi'
            plot(time,rssi,'.'); xlabel('Time (s)'); ylabel('RSSI (dBm)');
            ylim(paddedLimits(rssi));
        case 'valid_reads'
            stairs(time,double(available)); ylim([-0.1 1.1]); yticks([0 1]);
            yticklabels({'Invalid','Valid'}); xlabel('Time (s)'); ylabel('Latest scheduled RFID read');
        case 'speed'
            plot(time,velocity); yline(logger.maxVelocity,':'); legend('Reader','Command','Limit');
            xlabel('Time (s)'); ylabel('Speed (m/s)');
            ylim(paddedLimits([velocity(:);logger.maxVelocity]));
        case 'turn_rate'
            plot(time,turn); yline(logger.maxTurnRate,':'); yline(-logger.maxTurnRate,':');
            legend('Reader','Command','Upper limit','Lower limit');
            xlabel('Time (s)'); ylabel('Turn rate (rad/s)');
            ylim(paddedLimits([turn(:);logger.maxTurnRate;-logger.maxTurnRate]));
    end
    if ~strcmp(names{i},'trajectories'), xlim(paddedLimits(time)); end
    grid on; title(titles{i});
    set(gca,'FontSize',12,'Color','white','XColor','black','YColor','black','ZColor','black',...
        'Units','normalized','Position',[0.16 0.16 0.78 0.78]);
    pbaspect([1 1 1]);
    set(findall(figureHandles(i),'Type','text'),'Color','black');
    set(findall(figureHandles(i),'Type','legend'),'TextColor','black','Color','white','EdgeColor','black');
end
end

function limits=paddedLimits(values)
% Ignore unavailable samples and retain a useful range for constant signals.
values=values(isfinite(values));
if isempty(values), limits=[0 1]; return; end
lower=min(values); upper=max(values);
padding=0.1*max(upper-lower,0.1);
limits=[lower-padding upper+padding];
end
