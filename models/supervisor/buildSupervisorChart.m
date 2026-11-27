function buildSupervisorChart()
%buildSupervisorChart Put the Stateflow mode chart in FurutaController/Supervisor (FP-66).
%   buildSupervisorChart() replaces the block inside
%   models/supervisor/FurutaController.slx/Supervisor (the placeholder MATLAB
%   Function "Decide" of FP-45, or an earlier ModeLogic chart) with the
%   Stateflow chart "ModeLogic", wires it to the same ports and saves the
%   model. Run it again after editing this file; the chart is built from
%   here so that its logic can be reviewed as text.
%
%   The chart (inputs xHat, enable, swingUp; parameters P, R; output mode):
%
%     Idle ----[enable]----> Enabled ----[|theta0| > P.theta0Limit]----> SafeStop
%       ^                       |                                            |
%       +-------[~enable]-------+----------------[~enable]-------------------+
%
%     inside Enabled:
%       Waiting --[capture]--> Stabilize --[|theta1| > R.fallTheta1]--> SwingUp or Waiting
%       Waiting --[swingUp]--> SwingUp --[capture]--> Stabilize
%       SwingUp --[~swingUp]--> Waiting
%       SwingUp, Stabilize --[arm heading past its limit]--> Recover
%       Recover --[arm back in the middle and still]--> SwingUp or Waiting
%
%   capture: |theta1| <= R.captureTheta1, the arm within R.captureTheta0 and
%   slower than R.captureDtheta0, and the pendulum slower than
%   R.captureDtheta1, or moving toward upright and slower than
%   R.captureDtheta1Toward.
%   Recover (FP-66): the arm would stop past R.recoverTheta0 if braked now at
%   R.recoverBrake. recoverLaw then brakes it and brings it back to the
%   middle, so the swing-up tries again before the safety trip of the
%   hardware (120 deg) has to cut the motor.
%   SafeStop latches: only disabling leaves it. The outer transitions of
%   Enabled are checked before the inner ones, so disabling and the arm
%   limit win over everything else. The default transitions take the same
%   decisions, so the first step is already in the right mode (a run that
%   starts enabled near upright starts in Stabilize).
%
%   It also adds the voltage path of Recover (addRecoverPath, once).
%   tSupervisor tests every transition (table in docs/supervisor.md);
%   tFurutaController checks the modes in the harness.

mdl = "FurutaController";
sub = mdl + "/Supervisor";
name = "ModeLogic";
load_system(mdl);

% Remove the current logic block and its lines, keep its place.
old = find_system(sub, SearchDepth=1, Name="Decide");
if isempty(old)
    old = find_system(sub, SearchDepth=1, Name=name);
end
pos = get_param(old{1}, "Position");
lines = get_param(old{1}, "LineHandles");
delete_line([lines.Inport(lines.Inport > 0), lines.Outport(lines.Outport > 0)]);
delete_block(old{1});

block = sub + "/" + name;
add_block("sflib/Chart", block, Position=pos);
chart = find(sfroot, "-isa", "Stateflow.Chart", Path=char(block));
chart.ActionLanguage = "MATLAB";
chart.Description = "Supervisor mode logic (FP-66). Built by models/supervisor/buildSupervisorChart.m: edit that file, not the chart.";
% The chart's own initial transition is replaced by the decision below.
delete(chart.find("-isa", "Stateflow.Transition"));

% Data: inputs in the port order of the subsystem, then parameters and output.
addData(chart, "xHat", "Input", 1);
addData(chart, "enable", "Input", 2);
addData(chart, "swingUp", "Input", 3);
addData(chart, "P", "Parameter");
addData(chart, "R", "Parameter");
mode = addData(chart, "mode", "Output", 1);
mode.DataType = "Enum: ControlMode";
mode.Props.InitialValue = "ControlMode.Idle";

% Guards as chart functions, so every transition reads the same rule.
addFunction(chart, "c = inCapture(x)", [30 420 160 50], [
    "function c = inCapture(x)"
    "% Where the balance law can take over from the swing-up."
    "towardUpright = x(2)*x(4) < 0;   % gravity brakes a pendulum moving toward upright (FP-64)"
    "slowEnough = abs(x(4)) <= R.captureDtheta1 || (towardUpright && abs(x(4)) <= R.captureDtheta1Toward);"
    "armReady = abs(x(1)) <= R.captureTheta0 && abs(x(3)) <= R.captureDtheta0;   % near the middle, slow (FP-66)"
    "c = abs(x(2)) <= R.captureTheta1 && slowEnough && armReady;"
    ]);
addFunction(chart, "f = headingPastLimit(x)", [600 420 180 50], [
    "function f = headingPastLimit(x)"
    "% Where the arm would stop if braked now: past R.recoverTheta0, recover."
    "stopsAt = x(1) + x(3)*abs(x(3))/(2*R.recoverBrake);"
    "f = abs(x(1)) > R.recoverTheta0 || abs(stopsAt) > R.recoverTheta0;"
    ]);
addFunction(chart, "f = armCentred(x)", [600 490 180 50], [
    "function f = armCentred(x)"
    "% Back in the middle and nearly still: the swing-up can start again."
    "f = abs(x(1)) <= R.recoverDoneTheta0 && abs(x(3)) <= R.recoverDoneDtheta0;"
    ]);
addFunction(chart, "f = pastArmLimit(x)", [220 420 160 50], [
    "function f = pastArmLimit(x)"
    "% The arm is past its soft limit: stop the motor until the operator disables."
    "f = abs(x(1)) > P.theta0Limit;"
    ]);
addFunction(chart, "f = fallen(x)", [410 420 160 50], [
    "function f = fallen(x)"
    "% Once balancing, give up only past this angle, whatever the speed (FP-74 hysteresis)."
    "f = abs(x(2)) > R.fallTheta1;"
    ]);

% Top level: Idle, Enabled, SafeStop.
idle = addState(chart, "Idle", "mode = ControlMode.Idle;", [30 140 110 60]);
enabled = addState(chart, "Enabled", "", [200 40 460 360]);
safe = addState(chart, "SafeStop", "mode = ControlMode.SafeStop;", [720 160 120 60]);

% Inside Enabled.
waiting = addState(enabled, "Waiting", "mode = ControlMode.Idle;", [290 90 110 60]);
swing = addState(enabled, "SwingUp", "mode = ControlMode.SwingUp;", [290 280 110 60]);
stab = addState(enabled, "Stabilize", "mode = ControlMode.Stabilize;", [500 120 120 60]);
recover = addState(enabled, "Recover", "mode = ControlMode.Recover;", [500 300 120 60]);

% First step: decide at once (a run may start enabled, near upright).
start = addJunction(chart, [100 60]);
addTransition(chart, [], start, "", [100 20]);
addTransition(chart, start, safe, "[enable && pastArmLimit(xHat)]", [], 1);
addTransition(chart, start, enabled, "[enable]", [], 2);
addTransition(chart, start, idle, "", [], 3);

addTransition(chart, idle, safe, "[enable && pastArmLimit(xHat)]", [], 1);
addTransition(chart, idle, enabled, "[enable]", [], 2);
addTransition(chart, enabled, idle, "[~enable]", [], 1);   % outer transitions: checked first
addTransition(chart, enabled, safe, "[pastArmLimit(xHat)]", [], 2);
addTransition(chart, safe, idle, "[~enable]", [], 1);      % SafeStop latches until disabled

% Entering Enabled: straight to the mode the state asks for.
entry = addJunction(enabled, [345 62]);
addTransition(enabled, [], entry, "", [310 55]);
addTransition(enabled, entry, stab, "[inCapture(xHat)]", [], 1);
addTransition(enabled, entry, swing, "[swingUp]", [], 2);
addTransition(enabled, entry, waiting, "", [], 3);

addTransition(enabled, waiting, stab, "[inCapture(xHat)]", [], 1);
down = addTransition(enabled, waiting, swing, "[swingUp]", [], 2);
addTransition(enabled, swing, recover, "[headingPastLimit(xHat)]", [], 1);
addTransition(enabled, swing, stab, "[inCapture(xHat)]", [], 2);
up = addTransition(enabled, swing, waiting, "[~swingUp]", [], 3);
% Two straight arrows side by side: a curved one bulged out of Enabled,
% which Stateflow reads as leaving and re-entering it.
down.SourceOClock = 5; down.DestinationOClock = 1;
up.SourceOClock = 11; up.DestinationOClock = 7;
addTransition(enabled, stab, recover, "[headingPastLimit(xHat)]", [], 1);
fell = addJunction(enabled, [440 230]);
addTransition(enabled, stab, fell, "[fallen(xHat)]", [], 2);
addTransition(enabled, fell, swing, "[swingUp]", [], 1);    % try again by itself
addTransition(enabled, fell, waiting, "", [], 2);
back = addJunction(enabled, [440 370]);
addTransition(enabled, recover, back, "[armCentred(xHat)]", [], 1);
addTransition(enabled, back, swing, "[swingUp]", [], 1);    % and try again
addTransition(enabled, back, waiting, "", [], 2);

% Wire it as the Decide block was.
add_line(sub, "xHat/1", name + "/1", autorouting="smart");
add_line(sub, "Operator/1", name + "/2", autorouting="smart");   % <enable>
add_line(sub, "Operator/2", name + "/3", autorouting="smart");   % <swingUp>
add_line(sub, name + "/1", "mode/1", autorouting="smart");
addRecoverPath(mdl);
addArmTrim(mdl);
save_system(mdl);
fprintf("Supervisor chart %s built and %s saved.\n", block, mdl);
end

function addRecoverPath(mdl)
%addRecoverPath The voltage path of the Recover mode, added once (FP-66):
%   SwingUp/Recover (recoverLaw) -> SwingUp output uRecover -> SafetyGate input
%   uRecover -> port 4 of ByMode, selected by ControlMode.Recover; the Gate lets it through.
ws = get_param(mdl, "ModelWorkspace");
if ~contains(ws.MATLABCode, "swingUpGains")
    ws.MATLABCode = char(string(ws.MATLABCode) + newline + "G = swingUpGains();          % knobs of the Recover mode (recoverLaw)");
    ws.reload;
end
swing = mdl + "/SwingUp";
if isempty(find_system(swing, SearchDepth=1, Name="Recover"))
    add_block("simulink/User-Defined Functions/MATLAB Function", swing + "/Recover", Position=[300 160 400 200]);
    fn = find(sfroot, "-isa", "Stateflow.EMChart", Path=char(swing + "/Recover"));
    fn.Script = strjoin([
        "function u = recover(xHat, G, P)"
        "% Brake the arm and bring it back to the middle (models/controllers/recoverLaw.m)."
        "u = recoverLaw(xHat, G, P);"
        ], newline);
    for p = ["G", "P"]
        fn.find("-isa", "Stateflow.Data", Name=p).Scope = "Parameter";
    end
    add_block("simulink/Sinks/Out1", swing + "/uRecover", Position=[460 173 490 187]);
    add_line(swing, "xHat/1", "Recover/1", autorouting="smart");
    add_line(swing, "Recover/1", "uRecover/1", autorouting="smart");
end
gate = mdl + "/SafetyGate";
if isempty(find_system(gate, SearchDepth=1, Name="uRecover"))
    add_block("simulink/Sources/In1", gate + "/uRecover", Port="6", Position=[20 300 50 314]);
    add_line(mdl, "SwingUp/2", "SafetyGate/6", autorouting="smart");
    sw = gate + "/ByMode";
    lines = get_param(sw, "LineHandles");
    delete_line(lines.Inport(5));                                    % the default port moves from 5 to 6
    set_param(sw, Inputs="4", DataPortIndices= ...
        "{[ControlMode.Idle, ControlMode.SafeStop], ControlMode.SwingUp, ControlMode.Stabilize, ControlMode.Recover}");
    add_line(gate, "uRecover/1", "ByMode/5", autorouting="smart");
    add_line(gate, "OffUnknownMode/1", "ByMode/6", autorouting="smart");
end
fn = find(sfroot, "-isa", "Stateflow.EMChart", Path=char(gate + "/Gate"));
fn.Script = replace(fn.Script, ...
    "driving = mode == ControlMode.SwingUp || mode == ControlMode.Stabilize;", ...
    "driving = mode == ControlMode.SwingUp || mode == ControlMode.Stabilize || mode == ControlMode.Recover;");
end

function addArmTrim(mdl)
%addArmTrim The slow arm integral after the law switch of BalanceLaws, added once (FP-66):
%   ByLaw -> ArmTrim (+ T.Ki0*int(theta0 - theta0Ref), not for the PID) -> uBalance.
ws = get_param(mdl, "ModelWorkspace");
if ~contains(ws.MATLABCode, "armTrimGains")
    ws.MATLABCode = char(string(ws.MATLABCode) + newline + "T = armTrimGains();          % slow arm integral of the LQR and pole placement");
    ws.reload;
end
laws = mdl + "/BalanceLaws";
if ~isempty(find_system(laws, SearchDepth=1, Name="ArmTrim"))
    return
end
lines = get_param(laws + "/uBalance", "LineHandles");
delete_line(lines.Inport(1));
add_block("simulink/User-Defined Functions/MATLAB Function", laws + "/ArmTrim", Position=[560 90 680 170]);
fn = find(sfroot, "-isa", "Stateflow.EMChart", Path=char(laws + "/ArmTrim"));
fn.Script = strjoin([
    "function u = armTrim(uLaw, xHat, law, theta0Ref, T, P)"
    "% Add a slow integral of the arm angle to the state-feedback laws (params/armTrimGains.m):"
    "% it finds the pendulum zero error of each power-up, which otherwise parks the arm off the middle."
    "persistent integral"
    "if isempty(integral)"
    "    integral = 0;"
    "end"
    "if law == ControlLaw.Pid || abs(xHat(2)) > T.resetTheta1"
    "    integral = 0;                % the PID has its own; held at 0 while not balancing"
    "else"
    "    integral = min(max(integral + T.Ki0*(xHat(1) - theta0Ref)*P.Ts, -T.iLimit), T.iLimit);"
    "end"
    "u = uLaw + integral;"
    "end"
    ], newline);
for p = ["T", "P"]
    fn.find("-isa", "Stateflow.Data", Name=p).Scope = "Parameter";
end
add_line(laws, "ByLaw/1", "ArmTrim/1", autorouting="smart");
add_line(laws, "xHat/1", "ArmTrim/2", autorouting="smart");
add_line(laws, "Select/1", "ArmTrim/3", autorouting="smart");   % <law>
add_line(laws, "Select/2", "ArmTrim/4", autorouting="smart");   % <theta0Ref>
add_line(laws, "ArmTrim/1", "uBalance/1", autorouting="smart");
end

function d = addData(chart, name, scope, port)
d = Stateflow.Data(chart);
d.Name = name;
d.Scope = scope;
if nargin > 3
    d.Port = port;
end
end

function f = addFunction(parent, label, position, code)
f = Stateflow.EMFunction(parent);
f.LabelString = label;
f.Position = position;
f.Script = strjoin(code, newline);
end

function s = addState(parent, name, entryAction, position)
s = Stateflow.State(parent);
s.Name = name;
if entryAction ~= ""
    s.LabelString = name + newline + "entry: " + entryAction;
end
s.Position = position;
end

function j = addJunction(parent, center)
j = Stateflow.Junction(parent);
j.Position.Center = center;
j.Position.Radius = 7;
end

function t = addTransition(parent, from, to, label, sourceEnd, order)
t = Stateflow.Transition(parent);
if isempty(from)
    t.SourceEndPoint = sourceEnd;     % default transition
else
    t.Source = from;
end
t.Destination = to;
t.LabelString = label;
if nargin > 5
    t.ExecutionOrder = order;
end
end
