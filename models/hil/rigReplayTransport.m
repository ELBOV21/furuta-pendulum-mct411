function transport = rigReplayTransport(file, opts)
%rigReplayTransport A saved rig run, played back as if the board were sending it (FP-81).
%   transport = rigReplayTransport(file) gives the transport of RigLink:
%   read() returns the telemetry frames that are due by the wall clock,
%   packed exactly as the board packs them (rigTelemetryPack), so the
%   console and everything behind RigLink run on recorded data. write()
%   accepts the commands and ignores them. At the end of the run it stops
%   sending (the console then shows NO DATA).
%   file is a run saved by saveHardwareRun (a name in data/ or a path).
%   rigReplayTransport(file, Speed=2) plays twice as fast; Start=40 begins 40 s into the run.
%   Use: rigConsole(Replay="2026-11-28_pid_swingUp_run1.mat").

arguments
    file (1,1) string
    opts.Speed (1,1) double {mustBePositive} = 1
    opts.Start (1,1) double {mustBeNonnegative} = 0
end
if ~isfile(file)
    file = fullfile(currentProject().RootFolder, "data", file);
end
run = load(file).run;
n = numel(run.t);
P = furutaParams();
law = double(run.controlLaw);
% flags as the board sends them: link ok, MOTOR/ENABLE on while the controller is not Idle
active = run.mode ~= double(ControlMode.Idle);
flags = 1 + 4*active + 8*active + 32*double(run.saturated == 1) + 64*double(run.gateOpen == 1);
frames = cell(n, 1);
for k = 1:n
    frames{k} = rigTelemetryPack(k, k, [run.theta0(k) run.theta1(k)], run.xHat(k, :), ...
        [run.uRequest(k) run.u(k) run.uMotor(k)], [run.mode(k) max(run.trip(k), 0) flags(k) law], ...
        [run.gapUs(k) run.failedReads run.overruns 0], 0);
end
state.started = tic;
state.sent = min(n - 1, round(opts.Start/P.Ts));
state.from = state.sent;
holder = containers.Map("state", state);       % a handle, so read() can keep its place
transport = struct("write", @(~) [], "read", @() due(), "close", @() []);

    function bytes = due()
        s = holder("state");
        upTo = min(n, s.from + floor(toc(s.started)*opts.Speed/P.Ts));
        bytes = [frames{s.sent + 1:upTo}];
        if isempty(bytes), bytes = uint8.empty(1, 0); end
        s.sent = upTo;
        holder("state") = s;
    end
end
