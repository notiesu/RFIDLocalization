
classdef Controller < handle
    properties
        config

        % PID internal states
        integralError = 0
        previousError = NaN
        filteredDerivative = 0
    end

    methods
        function obj = Controller(config)
            obj.config = config;
        end

        function command = compute(obj, estimate, reader, ...
                uncertainty, available, mode, dt)

            % Preserve the baseline-only compute(estimate,reader) interface.
            if nargin < 4, uncertainty = 0; end
            if nargin < 5, available = true; end
            if nargin < 6, mode = 1; end
            if nargin < 7
                dt = 0.1;
            end

            % Mode 0: Fixed reader
            % Mode 1: Baseline proportional pursuit
            % Mode 2: Quality-aware proportional standoff
            % Mode 3: Quality-aware PID standoff

            command = controls.Utils.command();

            if isempty(estimate) || mode == 0
                return;
            end

            c = obj.config;

            % Relative position
            dx = estimate.position.x - reader.position.x;
            dy = estimate.position.y - reader.position.y;
            distance = hypot(dx, dy);

            if distance <= 1e-12
                return;
            end

            % Angular proportional controller
            headingError = controls.Utils.wrapAngle( ...
                atan2(dy, dx) - reader.heading);

            turnRate = max(-c.maxTurnRate, ...
                min(c.maxTurnRate, c.Kw * headingError));

            headingGain = max(0, cos(headingError));

            % Mode 1: Original proportional pursuit
            if mode == 1
                velocity = min(c.maxVelocity, ...
                    c.Kv * distance) * headingGain;

            % Mode 2: Original quality-aware controller
            elseif mode == 2

                target = max(0, distance - c.desiredDistance);

                if ~available || ~isfinite(uncertainty)
                    gain = 0;
                else
                    gain = 1 / ...
                        (1 + uncertainty / c.uncertaintyScale);
                end

                velocity = min(c.maxVelocity, ...
                    c.Kv * target) * headingGain * gain;

            % Mode 3: New PID controller
            elseif mode == 3

                distanceError = distance - c.desiredDistance;

                % Pause PID during invalid measurements
                if ~available || ~isfinite(uncertainty)
                    obj.previousError = NaN;
                    obj.filteredDerivative = 0;

                    command = controls.Utils.command(turnRate, 0);
                    return;
                end

                qualityGain = 1 / ...
                    (1 + uncertainty / c.uncertaintyScale);

                % Filtered derivative
                if isnan(obj.previousError)
                    rawDerivative = 0;
                else
                    rawDerivative = ...
                        (distanceError - obj.previousError) / dt;
                end

                alpha = c.derivativeTau / ...
                    (c.derivativeTau + dt);

                obj.filteredDerivative = ...
                    alpha * obj.filteredDerivative + ...
                    (1 - alpha) * rawDerivative;

                % Candidate integral
                candidateIntegral = obj.integralError + ...
                    distanceError * dt;

                candidateIntegral = max(-c.integralLimit, ...
                    min(c.integralLimit, candidateIntegral));

                % Candidate PID output
                candidatePID = ...
                    c.Kv * distanceError + ...
                    c.Ki * candidateIntegral + ...
                    c.Kd * obj.filteredDerivative;

                % Conditional integration / anti-windup
                if headingGain > 0.2
                    if (candidatePID >= 0 && ...
                            candidatePID <= c.maxVelocity) || ...
                       (candidatePID > c.maxVelocity && ...
                            distanceError < 0) || ...
                       (candidatePID < 0 && distanceError > 0)

                        obj.integralError = candidateIntegral;
                    end
                end

                % Final PID output
                pidOutput = ...
                    c.Kv * distanceError + ...
                    c.Ki * obj.integralError + ...
                    c.Kd * obj.filteredDerivative;

                % Saturation and quality scaling
                velocity = max(0, min(c.maxVelocity, pidOutput));
                velocity = velocity * headingGain * qualityGain;

                obj.previousError = distanceError;

            else
                error('controls:Controller', ...
                    'Invalid controller mode.');
            end

            command = controls.Utils.command(turnRate, velocity);
        end
    end
end
