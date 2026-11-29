classdef ControllerConfig
    properties
        Kv = 0.5
        Kw = 2
        maxVelocity = 2
        maxTurnRate = 1.5
        desiredDistance = 2
        uncertaintyScale = 1

        % PID Parameters
        Ki = 0.05
        Kd = 0.1
        derivativeTau = 0.3
        integralLimit = 10
    end

    methods
        function obj = ControllerConfig(varargin)
            assert(mod(numel(varargin),2)==0, ...
                'controls:Options','Use name/value pairs.');

            for i = 1:2:numel(varargin)
                name = char(varargin{i});
                assert(isprop(obj,name), ...
                    'controls:Options','Unknown controller option.');
                obj.(name) = varargin{i+1};
            end

            % Original parameter validation
            for name = {'Kv','Kw','maxVelocity', ...
                    'maxTurnRate','desiredDistance'}
                controls.Utils.positive(obj.(name{1}),name{1},true);
            end

            controls.Utils.positive(obj.uncertaintyScale, ...
                'uncertaintyScale');

            % New PID parameter validation
            controls.Utils.positive(obj.Ki,'Ki',true);
            controls.Utils.positive(obj.Kd,'Kd',true);
            controls.Utils.positive(obj.derivativeTau,'derivativeTau',false);
            controls.Utils.positive(obj.integralLimit,'integralLimit',false);
        end
    end
end