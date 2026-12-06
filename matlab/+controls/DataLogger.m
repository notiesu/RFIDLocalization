classdef DataLogger < handle
    properties
        entries={}
        maxVelocity
        maxTurnRate
        recoveryThreshold=0.5
        recoveryHoldTime=1
    end
    methods
        function obj=DataLogger(config)
            obj.maxVelocity=config.maxVelocity; obj.maxTurnRate=config.maxTurnRate;
        end
        function log(obj,entry)
            assert(isfinite(entry.time)&&(isempty(obj.entries)||entry.time>obj.entries{end}.time),...
                'controls:Time','Log times must increase.');
            obj.entries{end+1}=entry;
        end
        function values=availability(obj)
            values=false(numel(obj.entries),1); available=false;
            for i=1:numel(obj.entries)
                e=obj.entries{i}; if e.measurementDue, available=e.measurement.isValid; end
                values(i)=available;
            end
        end
        function events=recoveryStats(obj)
            events={}; dropoutStart=NaN;
            time=zeros(numel(obj.entries),1); error=nan(size(time));
            for i=1:numel(obj.entries)
                e=obj.entries{i};
                time(i)=e.time; [error(i),~]=controls.DataLogger.errors(e);
                if ~isempty(e.event), events{end+1}=struct('event',e.event,'start',e.time,'end',e.time); end %#ok<AGROW>
                if e.measurementDue
                    if ~e.measurement.isValid&&isnan(dropoutStart), dropoutStart=e.time;
                    elseif e.measurement.isValid&&~isnan(dropoutStart)
                        events{end+1}=struct('event','dropout','start',dropoutStart,'end',e.time); dropoutStart=NaN; %#ok<AGROW>
                    end
                end
            end
            if ~isnan(dropoutStart), events{end+1}=struct('event','dropout','start',dropoutStart,'end',NaN); end
            if isempty(events), return; end
            starts=cellfun(@(e)e.start,events); [~,order]=sort(starts); events=events(order);
            % Further missing packets do not interrupt accuracy-based recovery.
            % A new explicit scenario disturbance does end the observation window.
            explicitStarts=cellfun(@(e)e.start,events(~cellfun(@(e)strcmp(e.event,'dropout'),events)));
            finalError=error(end);
            if ~isfinite(finalError)
                finalAssessment='no_estimate';
            elseif finalError<=obj.recoveryThreshold
                finalAssessment='within_band';
            else
                finalAssessment='outside_band';
            end
            for j=1:numel(events)
                event=events{j}; event.recoveryTime=NaN; event.recoveredAt=NaN; event.status='not_recovered';
                event.confirmedAt=NaN; event.accuracyMaintained=false;
                event.finalAssessment=''; event.finalError=NaN; event.holdObserved=NaN;
                event.observationEnd=time(end);
                if isnan(event.end)
                    event.status='ongoing'; event.finalAssessment=finalAssessment;
                    event.finalError=finalError; events{j}=event; continue;
                end
                future=explicitStarts(explicitStarts>event.start);
                nextEvent=Inf; if ~isempty(future), nextEvent=min(future); end
                if nextEvent<=time(end)
                    event.status='interrupted';
                    observed=time(time<nextEvent);
                    if isempty(observed), event.observationEnd=event.start;
                    else, event.observationEnd=observed(end); end
                end
                during=time>=event.start&time<=event.end;
                maintained=all(isfinite(error(during))&error(during)<=obj.recoveryThreshold);
                streakStart=NaN;
                for i=1:numel(obj.entries)
                    if time(i)<event.end, continue; end
                    if time(i)>=nextEvent, break; end
                    if isfinite(error(i))&&error(i)<=obj.recoveryThreshold
                        if isnan(streakStart), streakStart=time(i); end
                        if time(i)-streakStart+1e-12>=obj.recoveryHoldTime
                            event.recoveryTime=streakStart-event.end;
                            event.recoveredAt=streakStart; event.confirmedAt=time(i);
                            event.accuracyMaintained=maintained&&abs(streakStart-event.end)<=1e-12;
                            event.status='recovered'; break;
                        end
                    else, streakStart=NaN;
                    end
                end
                if ~strcmp(event.status,'recovered')&&nextEvent>time(end)
                    event.finalAssessment=finalAssessment; event.finalError=finalError;
                    event.holdObserved=0;
                    if isfinite(streakStart), event.holdObserved=time(end)-streakStart; end
                end
                events{j}=event;
            end
        end
        function summary=recoverySummary(obj,timeLimit)
            % A short/censored observation cannot establish a target failure.
            controls.Utils.positive(timeLimit,'recovery time limit',true);
            events=obj.recoveryStats(); times=[];
            summary=struct('meanRecoveryTime',NaN,'maxRecoveryTime',NaN,...
                'totalEvents',numel(events),'recoveredEvents',0,'maintainedEvents',0,...
                'unrecoveredEvents',0,'censoredEvents',0,'finalWithinBandEvents',0,...
                'finalOutsideBandEvents',0,'finalUnknownEvents',0,'recoveryMet',"n/a");
            for i=1:numel(events)
                event=events{i};
                summary.finalWithinBandEvents=summary.finalWithinBandEvents+strcmp(event.finalAssessment,'within_band');
                summary.finalOutsideBandEvents=summary.finalOutsideBandEvents+strcmp(event.finalAssessment,'outside_band');
                summary.finalUnknownEvents=summary.finalUnknownEvents+strcmp(event.finalAssessment,'no_estimate');
                if strcmp(event.status,'recovered')
                    times(end+1)=event.recoveryTime; %#ok<AGROW>
                    summary.recoveredEvents=summary.recoveredEvents+1;
                    summary.maintainedEvents=summary.maintainedEvents+double(event.accuracyMaintained);
                elseif isfinite(event.end)&&...
                        event.observationEnd-event.end+1e-12>=timeLimit+obj.recoveryHoldTime
                    summary.unrecoveredEvents=summary.unrecoveredEvents+1;
                else
                    summary.censoredEvents=summary.censoredEvents+1;
                end
            end
            if ~isempty(times), summary.meanRecoveryTime=mean(times); summary.maxRecoveryTime=max(times); end
            if isempty(events), return; end
            if any(times>timeLimit+1e-12)||summary.unrecoveredEvents>0
                summary.recoveryMet="no";
            elseif summary.censoredEvents>0
                summary.recoveryMet="incomplete";
            else
                summary.recoveryMet="yes";
            end
        end
        function s=stats(obj)
            n=numel(obj.entries); time=zeros(n,1); error=nan(n,1); uncertainty=nan(n,1); separation=zeros(n,1);
            speed=false(n,1); turn=false(n,1); violations=false(n,1);
            hits=[0 0]; previous=false(1,2); previousSign=zeros(1,2);
            for i=1:n
                e=obj.entries{i}; time(i)=e.time; uncertainty(i)=e.uncertainty;
                [error(i),separation(i)]=controls.DataLogger.errors(e);
                speed(i)=obj.maxVelocity>0&&abs(e.command.velocity)>=obj.maxVelocity-1e-9;
                turn(i)=obj.maxTurnRate>0&&abs(e.command.turnRate)>=obj.maxTurnRate-1e-9;
                active=[speed(i) turn(i)]; values=[e.command.velocity e.command.turnRate];
                hits=hits+double(active&(~previous|sign(values)~=previousSign));
                previous=active; previousSign=sign(values);
                violations(i)=abs(e.reader.velocity)>obj.maxVelocity+1e-9||...
                    abs(e.reader.turnSpeed)>obj.maxTurnRate+1e-9;
            end
            dt=zeros(n,1); if n>1, dt=[diff(time);0]; end
            duration=sum(dt); available=obj.availability(); known=isfinite(uncertainty); errors=error(isfinite(error));
            s=struct('samples',n,'duration',duration,'positionRMSE',NaN,'maxError',NaN,...
                'validTimeRate',NaN,'meanPositionUncertainty',NaN,'maxPositionUncertainty',NaN,...
                'meanTrackingDistance',NaN,'maxTrackingDistance',NaN,'speedLimitUsage',NaN,'turnRateLimitUsage',NaN);
            s.speedLimitHits=hits(1); s.turnRateLimitHits=hits(2);
            s.speedLimitTime=sum(dt(speed)); s.turnRateLimitTime=sum(dt(turn));
            s.actuatorViolationSamples=sum(violations);
            if ~isempty(errors), s.positionRMSE=sqrt(mean(errors.^2)); s.maxError=max(errors); end
            if n>0, s.meanTrackingDistance=mean(separation); s.maxTrackingDistance=max(separation); end
            if any(known), s.maxPositionUncertainty=max(uncertainty(known)); end
            if sum(dt(known))>0, s.meanPositionUncertainty=sum(dt(known).*uncertainty(known))/sum(dt(known)); end
            if duration>0
                s.validTimeRate=100*sum(dt(available))/duration;
                if obj.maxVelocity>0, s.speedLimitUsage=100*sum(dt(speed))/duration; end
                if obj.maxTurnRate>0, s.turnRateLimitUsage=100*sum(dt(turn))/duration; end
            end
            s.recoveryEvents=obj.recoveryStats();
        end
        function exportCSV(obj,file)
            names={'time','true_x','true_y','est_x','est_y','reader_x','reader_y','heading','velocity','turnSpeed',...
                'rssi','valid','bearing','measurement_due','rfid_available','estimation_error','position_uncertainty',...
                'tracking_distance','command_velocity','command_turnRate','event'};
            rows=cell(numel(obj.entries),numel(names)); available=obj.availability();
            for i=1:numel(obj.entries)
                e=obj.entries{i}; estimate=[NaN NaN];
                if ~isempty(e.estimatedTag), estimate=[e.estimatedTag.position.x e.estimatedTag.position.y]; end
                [error,distance]=controls.DataLogger.errors(e);
                rows(i,:)=[num2cell([e.time e.trueTag.position.x e.trueTag.position.y estimate e.reader.position.x ...
                    e.reader.position.y e.reader.heading e.reader.velocity e.reader.turnSpeed e.measurement.Pr ...
                    double(e.measurement.isValid) e.measurement.bearing double(e.measurementDue) double(available(i)) ...
                    error e.uncertainty distance e.command.velocity e.command.turnRate]) {e.event}];
            end
            writecell([names;rows],file);
        end
        function messages=eventMessages(obj)
            % Offline chronological events; saturation is not a limit violation.
            rows=cell(0,2); previous=false(1,2); previousSign=zeros(1,2);
            limits=[obj.maxVelocity obj.maxTurnRate];
            names={'Speed-command limit','Turn-rate-command limit'};
            units={'m/s','rad/s'};
            for i=1:numel(obj.entries)
                e=obj.entries{i}; values=[e.command.velocity e.command.turnRate];
                active=limits>0&abs(values)>=limits-1e-9;
                for channel=1:2
                    if active(channel)&&(~previous(channel)||sign(values(channel))~=previousSign(channel))
                        rows(end+1,:)={e.time,sprintf('%s reached: %.3f %s (magnitude limit %.3f %s).',...
                            names{channel},values(channel),units{channel},limits(channel),units{channel})}; %#ok<AGROW>
                    elseif previous(channel)&&~active(channel)
                        rows(end+1,:)={e.time,sprintf('%s released: command %.3f %s.',...
                            names{channel},values(channel),units{channel})}; %#ok<AGROW>
                    end
                end
                previous=active; previousSign=sign(values);
            end
            recovery=obj.recoveryStats();
            for i=1:numel(recovery)
                event=recovery{i};
                if strcmp(event.event,'dropout')
                    reason='RFID dropout';
                else
                    reason=strrep(event.event,'_',' ');
                end
                message=sprintf('Recovery episode %d started - reason: %s.',i,reason);
                rows(end+1,:)={event.start,message}; %#ok<AGROW>
                if strcmp(event.status,'recovered')
                    if event.accuracyMaintained
                        message=sprintf('Accuracy maintained (episode %d): recovery 0 s; confirmed over %.3f s.',...
                            i,obj.recoveryHoldTime);
                    else
                        message=sprintf('Accuracy recovery confirmed (episode %d): returned at %.3f s; recovery time %.3f s.',...
                            i,event.recoveredAt,event.recoveryTime);
                    end
                    rows(end+1,:)={event.confirmedAt,message}; %#ok<AGROW>
                elseif ~isempty(event.finalAssessment)
                    switch event.finalAssessment
                        case 'within_band'
                            message=sprintf('Final recovery check (episode %d): error %.3f m, within %.3f m accuracy band.',...
                                i,event.finalError,obj.recoveryThreshold);
                        case 'outside_band'
                            message=sprintf('Final recovery check (episode %d): error %.3f m, outside %.3f m accuracy band.',...
                                i,event.finalError,obj.recoveryThreshold);
                        otherwise
                            message=sprintf('Final recovery check (episode %d): no position estimate available.',i);
                    end
                    if isfinite(event.holdObserved)
                        message=[message sprintf(' Hold observed: %.3f of %.3f s.',event.holdObserved,obj.recoveryHoldTime)]; %#ok<AGROW>
                    elseif strcmp(event.status,'ongoing')
                        message=[message ' RFID outage still ongoing.']; %#ok<AGROW>
                    end
                    rows(end+1,:)={event.observationEnd,message}; %#ok<AGROW>
                else
                    rows(end+1,:)={event.observationEnd,sprintf(...
                        'Recovery assessment ended (episode %d): %s; no confirmed recovery time.',i,event.status)}; %#ok<AGROW>
                end
            end
            if isempty(rows), messages={'No events.'}; return; end
            [~,order]=sort(cell2mat(rows(:,1))); times=cellfun(@(e)e.time,obj.entries);
            messages=cell(numel(order),1);
            for j=1:numel(order)
                i=order(j);
                step=find(times<=rows{i,1}+1e-12,1,'last')-1;
                messages{j}=sprintf('[step %3d | t=%7.3f s] %s',step,rows{i,1},rows{i,2});
            end
        end
        function printEvents(obj)
            messages=obj.eventMessages();
            fprintf('\nRecovery and command-limit events (offline, timestep order):\n');
            fprintf('%s\n',messages{:});
        end
        function messages=statsMessages(obj,recoveryTimeLimit)
            if nargin<2, recoveryTimeLimit=3; end
            s=obj.stats();
            recovery=obj.recoverySummary(recoveryTimeLimit);
            meanRecovery='N/A'; maxRecovery='N/A';
            if isfinite(recovery.meanRecoveryTime), meanRecovery=sprintf('%.3f s',recovery.meanRecoveryTime); end
            if isfinite(recovery.maxRecoveryTime), maxRecovery=sprintf('%.3f s',recovery.maxRecoveryTime); end
            messages={
                sprintf('Samples: %d | Duration: %.3f s',s.samples,s.duration)
                sprintf('Position RMSE: %.4f m | Maximum error: %.4f m',s.positionRMSE,s.maxError)
                sprintf('Valid RFID time: %.1f%%',s.validTimeRate)
                sprintf('Position uncertainty mean/max: %.4f / %.4f m',s.meanPositionUncertainty,s.maxPositionUncertainty)
                sprintf('Reader-tag separation mean/max: %.4f / %.4f m',s.meanTrackingDistance,s.maxTrackingDistance)
                sprintf('Speed-command limit: %.3f m/s | Reaches: %d | Time: %.3f s (%.1f%%)',...
                    obj.maxVelocity,s.speedLimitHits,s.speedLimitTime,s.speedLimitUsage)
                sprintf('Turn-command limit: +/-%.3f rad/s | Reaches: %d | Time: %.3f s (%.1f%%)',...
                    obj.maxTurnRate,s.turnRateLimitHits,s.turnRateLimitTime,s.turnRateLimitUsage)
                sprintf('Actual reader limit-violation samples: %d',s.actuatorViolationSamples)
                sprintf('Recovery episodes: %d | Confirmed recovered: %d | Accuracy maintained: %d',...
                    recovery.totalEvents,recovery.recoveredEvents,recovery.maintainedEvents)
                sprintf('Completed recovery time mean/max: %s / %s',meanRecovery,maxRecovery)
                sprintf('Unrecovered with sufficient observation: %d | Censored/incomplete: %d',...
                    recovery.unrecoveredEvents,recovery.censoredEvents)
                sprintf('Pending episodes at final check: within band %d | Outside band %d | No estimate %d',...
                    recovery.finalWithinBandEvents,recovery.finalOutsideBandEvents,recovery.finalUnknownEvents)
                sprintf('Recovery requirement <=%.3f s: %s',recoveryTimeLimit,recovery.recoveryMet)
            };
        end
        function printStats(obj,recoveryTimeLimit)
            if nargin<2, recoveryTimeLimit=3; end
            messages=obj.statsMessages(recoveryTimeLimit);
            fprintf('%s\n',messages{:});
        end
    end
    methods (Static)
        function entry=entry(time,truth,estimate,reader,measurement,command,due,uncertainty,event)
            entry=struct('time',time,'trueTag',truth,'estimatedTag',estimate,'reader',reader,...
                'measurement',measurement,'command',command,'measurementDue',due,'uncertainty',uncertainty,'event',event);
        end
        function [error,distance]=errors(e)
            error=NaN;
            if ~isempty(e.estimatedTag), error=hypot(e.trueTag.position.x-e.estimatedTag.position.x,e.trueTag.position.y-e.estimatedTag.position.y); end
            distance=hypot(e.trueTag.position.x-e.reader.position.x,e.trueTag.position.y-e.reader.position.y);
        end
    end
end
