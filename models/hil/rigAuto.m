function out = rigAuto(action, varargin)
%rigAuto Run the hands-free tests of docs/test-protocol.md on the rig through RigLink.
%   rigAuto("connect")                    open the link, check it, all off
%   rigAuto("catch", law)                 swing up and get it balancing (Stabilize for 2 s)
%   rigAuto("hold", seconds)              record a hold, save as "hold"
%   rigAuto("step")                       record a 0 -> 20 -> 0 deg arm target step, save as "step"
%   rigAuto("swingUps", n)                record n swing-ups (fall made by ENABLE off 1 s), save as "swingUp"
%   rigAuto("off")                        all off;  rigAuto("close") all off and close the link
%   Every wait stops everything at once on a trip, SafeStop, |arm| > 110 deg or a quiet link.
%
%   The link runs without its timers: rigAuto reads it and sends the heartbeat itself in every
%   wait (pump), so the steps also work from inside a timer callback (rigAutoRun). Between
%   steps nobody sends commands, so the board switches itself off unless the next step follows
%   at once: a sequence of steps belongs in one rigAutoRun call.
%   Someone must be at the rig with a hand near the 12 V switch (docs/rig-checklist.md).
%   Used for the hands-free session of 2026-11-28 (FP-89). The link object is the global L.
global L %#ok<GVMIS> one link per MATLAB session, shared by the steps
switch action
    case "connect"
        if ~isempty(L) && isvalid(L), delete(L); end
        L = RigLink(rigHardware().port, Timers=false);   % rigAuto pumps the link itself (pump)
        keepFor(1.5);
        h = L.health();
        x = L.Latest;
        assert(h.frames > 200 && h.lost == 0 && h.bad == 0, "link not healthy: %d frames, %d lost, %d bad", h.frames, h.lost, h.bad);
        assert(x.mode == 0 && x.trip == 0, "board not idle: mode %d trip %d", x.mode, x.trip);
        out = sprintf("link ok: %d frames, 0 lost, 0 bad | mode Idle, trip 0 | pendulum %.0f deg, arm %.0f deg", ...
            h.frames, rad2deg(x.theta1), rad2deg(x.theta0));
    case "catch"
        L.Law = varargin{1};
        L.MaxVoltage = 11;
        L.Theta0RefDeg = 0;
        L.Motor = true; L.SwingUp = true; L.Enable = true;
        L.sendCommand();
        t0 = tic;
        waitFor(@() L.Latest.mode == 2, 25, "no catch within 25 s");
        caughtAt = toc(t0);
        stable = tic;
        while toc(stable) < 2
            check();
            if L.Latest.mode ~= 2, stable = tic; end
            pause(0.05);
        end
        out = sprintf("%s: caught after %.1f s, balancing", string(L.Law), caughtAt);
    case "hold"
        L.startRecording();
        keepFor(varargin{1});
        out = saveRun("hold", sprintf("hands-free hold, %g s, MAX VOLTAGE 11 V (rigAuto)", varargin{1}));
    case "step"
        L.startRecording();
        keepFor(3);
        L.Theta0RefDeg = 20; L.sendCommand();
        keepFor(10);
        L.Theta0RefDeg = 0; L.sendCommand();
        keepFor(10);
        out = saveRun("step", "arm target 0 -> 20 -> 0 deg, 10 s each, MAX VOLTAGE 11 V (rigAuto)");
    case "swingUps"
        n = varargin{1};
        L.startRecording();
        caught = 0;
        for k = 1:n
            if L.Latest.mode == 2
                keepFor(3);
                L.Enable = false; L.sendCommand();          % let it fall
                keepFor(1);
                L.Enable = true; L.sendCommand();
            end
            try
                waitFor(@() L.Latest.mode == 2, 20, "");
                caught = caught + 1;
            catch err
                if err.identifier == "rigAuto:safety", rethrow(err); end
            end
        end
        keepFor(2);
        out = saveRun("swingUp", sprintf("hands-free: %d swing-ups, each fall made by ENABLE off for 1 s after 3 s of balance (rigAuto)", n)) ...
            + sprintf(" | %d of %d caught within 20 s", caught, n);
    case "off"
        L.stopMotor(); L.Motor = false; L.sendCommand();
        out = "all off";
    case "close"
        L.stopMotor(); pause(0.3); delete(L); L = [];
        out = "closed";
end
end

function keepFor(seconds)
t0 = tic;
while toc(t0) < seconds
    check();
    pause(0.02);
end
end

function pump()
% read the telemetry, and send the heartbeat every 0.1 s (the link runs without timers here)
global L %#ok<GVMIS> the link shared by the steps
persistent lastSend
if isempty(lastSend) || toc(lastSend) >= 0.1
    L.sendCommand();
    lastSend = tic;
end
L.poll();
end

function waitFor(condition, timeout, message)
t0 = tic;
while ~condition()
    check();
    if toc(t0) > timeout
        error("rigAuto:timeout", "%s", message);
    end
    pause(0.02);
end
end

function check()
global L %#ok<GVMIS> the link shared by the steps
pump();
h = L.health();
x = L.Latest;
problem = "";
if isempty(x), return, end
if h.age > 0.4, problem = sprintf("no telemetry for %.1f s", h.age); end
if x.trip ~= 0, problem = sprintf("trip %d", x.trip); end
if x.mode == 3, problem = "SafeStop"; end
if abs(rad2deg(x.theta0)) > 110, problem = sprintf("arm at %.0f deg", rad2deg(x.theta0)); end
if problem ~= ""
    L.stopMotor(); L.Motor = false; L.sendCommand();
    if L.Recording, L.stopRecording(); end
    error("rigAuto:safety", "STOPPED (all off): %s", problem);
end
end

function out = saveRun(test, note)
global L %#ok<GVMIS> the link shared by the steps
run = L.stopRecording();
L.sendCommand();
file = saveHardwareRun(test, note, Run=run);
L.sendCommand();
[~, name] = fileparts(file);
out = sprintf("saved %s (%.0f s, %d frames lost)", name, run.t(end), run.link.lostFrames);
end
