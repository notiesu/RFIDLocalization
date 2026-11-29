classdef Controller < handle
    properties
        config
    end
    methods
        function obj=Controller(config), obj.config=config; end
        function command=compute(obj,estimate,reader)
            % Baseline proportional heading-and-speed pursuit.
            command=controls.Utils.command();
            if isempty(estimate), return; end
            dx=estimate.position.x-reader.position.x; dy=estimate.position.y-reader.position.y;
            distance=hypot(dx,dy); if distance<=1e-12, return; end
            c=obj.config; error=controls.Utils.wrapAngle(atan2(dy,dx)-reader.heading);
            turnRate=max(-c.maxTurnRate,min(c.maxTurnRate,c.Kw*error));
            velocity=min(c.maxVelocity,c.Kv*distance)*max(0,cos(error));
            command=controls.Utils.command(turnRate,velocity);
        end
    end
end
