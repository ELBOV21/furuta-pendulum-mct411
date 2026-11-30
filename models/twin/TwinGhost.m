classdef TwinGhost < handle
    %TwinGhost The model's prediction of the rig, run beside the measurements (FP-83).
    %   ghost = TwinGhost() makes a ghost of the plant model (furutaDynamics,
    %   with the rig's parameters, furutaParams). ghost.advance(rows) takes
    %   new telemetry rows (RigLink.Columns) and runs the model forward one
    %   step per frame, driven by the voltage the board put on the motor
    %   (uMotor), from the state it was last synchronised to. Each frame it
    %   compares the model's angles with the measured ones: that difference is
    %   the prediction error, how far the model drifts from the rig in the
    %   time since the last resync.
    %
    %   The ghost resynchronises itself to the board's state estimate (xHat)
    %   every Horizon seconds (default 0.2 s), so the error shows the model's
    %   accuracy over one horizon and does not grow without end. resync()
    %   does it at once (the console's RESYNC button).
    %
    %   Lost frames are filled in: the model runs the missing steps with the
    %   last voltage, so it stays on the board's clock.

    properties
        Horizon (1,1) double {mustBePositive} = 0.2    % s between resyncs
    end

    properties (SetAccess = private)
        State (4,1) double = [0; pi; 0; 0]   % [theta0; theta1; dtheta0; dtheta1] of the model
        Step (1,1) double = NaN              % the board step State belongs to
        SyncedStep (1,1) double = NaN        % the step of the last resync
        Error (1,2) double = [0 0]           % model minus measured, [arm, pendulum] (rad), newest frame
        PeakError (1,2) double = [0 0]       % the largest |Error| since the last resync
        LastHorizonPeak (1,2) double = [NaN NaN]   % PeakError of the horizon that just ended
        Resyncs (1,1) double = 0
    end

    properties (Access = private)
        P
        Ts
        Columns
        Pending (1,1) logical = true        % resync on the next frame
        LastU (1,1) double = 0              % the voltage of the last frame: held until the next
    end

    methods
        function ghost = TwinGhost(opts)
            arguments
                opts.Horizon (1,1) double {mustBePositive} = 0.2
                opts.Params (1,1) struct = furutaParams()
            end
            ghost.P = opts.Params;
            ghost.Ts = ghost.P.Ts;
            ghost.Horizon = opts.Horizon;
            ghost.Columns = RigLink.Columns;
        end

        function resync(ghost)
            % take the measured state again on the next frame
            ghost.Pending = true;
        end

        function advance(ghost, rows)
            % run the model through the telemetry rows newer than the ghost's step
            if isempty(rows)
                return
            end
            c = ghost.Columns;
            step = rows(:, c == "step");
            xHat = rows(:, ismember(c, ["xHat1", "xHat2", "xHat3", "xHat4"]));
            measured = rows(:, ismember(c, ["theta0", "theta1"]));
            u = rows(:, c == "uMotor");
            fresh = find(isnan(ghost.Step) | step > ghost.Step);
            for k = fresh'
                if ghost.Pending || isnan(ghost.Step) || step(k) - ghost.Step > 1/ghost.Ts
                    ghost.sync(xHat(k, :)', step(k));        % first frame, asked, or a gap over 1 s
                    ghost.LastU = u(k);
                    continue
                end
                for s = ghost.Step + 1:step(k)
                    ghost.State = rk4(ghost.State, ghost.LastU, ghost.P, ghost.Ts);
                end
                ghost.LastU = u(k);
                ghost.Step = step(k);
                ghost.Error = [ghost.State(1) - measured(k, 1), angdiff(measured(k, 2), ghost.State(2))];
                ghost.PeakError = max(ghost.PeakError, abs(ghost.Error));
                if (step(k) - ghost.SyncedStep)*ghost.Ts >= ghost.Horizon - ghost.Ts/2
                    ghost.LastHorizonPeak = ghost.PeakError;
                    ghost.sync(xHat(k, :)', step(k));
                end
            end
        end

        function [theta0, theta1] = angles(ghost)
            theta0 = ghost.State(1);
            theta1 = ghost.State(2);
        end
    end

    methods (Access = private)
        function sync(ghost, x, step)
            ghost.State = x;
            ghost.Step = step;
            ghost.SyncedStep = step;
            ghost.Error = [0 0];
            ghost.PeakError = [0 0];
            ghost.Pending = false;
            ghost.Resyncs = ghost.Resyncs + 1;
        end
    end
end

function x = rk4(x, u, P, h)
% one fixed step of the plant model, the voltage held over it
k1 = furutaDynamics(x, u, P);
k2 = furutaDynamics(x + h/2*k1, u, P);
k3 = furutaDynamics(x + h/2*k2, u, P);
k4 = furutaDynamics(x + h*k3, u, P);
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

function d = angdiff(a, b)
% b - a, wrapped to [-pi, pi]
d = mod(b - a + pi, 2*pi) - pi;
end
