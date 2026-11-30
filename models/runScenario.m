function out = runScenario(scenario, opts)
%runScenario Run one closed-loop scenario in the simulation harness and return the logs.
%   out = runScenario(scenario) runs models/FurutaSimHarness.slx (the
%   controller FurutaController driving a plant) and returns the logged
%   signals. Scenarios:
%     "hanging"      start hanging at rest, swing-up off: nothing should move
%     "disturbance"  the standard disturbance of docs/requirements.md: start
%                    balancing with the pendulum pushed R.disturbanceTheta1
%                    (5 deg) off upright
%     "swingUp"      start hanging at rest with the swing-up allowed
%
%   Name-value options:
%     Law           ControlLaw used to balance (default ControlLaw.Lqr)
%     Plant         "analytic" (default) or "simscape"
%     StopTime      s, default per scenario (3, 5 and 10 s)
%     x0            start state [theta0; theta1; dtheta0; dtheta1], instead
%                   of the scenario's
%     Quantisation  encoder counts on the angles (default true)
%     Driver        supply limit and driver loss on the voltage (default true)
%     StickSlip     arm breakaway and running friction (default true). Only
%                   the analytic plant has it; the Simscape plant is viscous.
%     Backlash      gearbox play between the motor and the arm, P.backlash,
%                   with the arm encoder on the motor side as on the rig
%                   (default false; analytic plant only, FP-62)
%     Gains         struct of gains for the selected law, set as the variable
%                   G in its model workspace for this run (default: the law
%                   model's own, from params/). Lets a design script try
%                   gains without editing the model.
%     CaptureRegion [theta1 (rad), dtheta1 (rad/s)] where the supervisor
%                   hands over to the balance law, instead of the one in
%                   controlRequirements. Lets a study find what a law can
%                   catch without the supervisor giving up first (FP-65).
%     ControllerP   parameter struct for FurutaController only (default: its
%                   own furutaParams()), for example another velocity filter
%                   cutoff (FP-72)
%     Observer      struct of the state observer (params/observerGains.m, or
%                   observerDesignGains), with enabled = 1 to use it (FP-108)
%     SwingUpGains  struct of swing-up knobs (params/swingUpGains.m), set as
%                   G in SwingUpController and FurutaController (the Recover
%                   knobs) for this run only (FP-64, FP-66)
%     Requirements  struct of controlRequirements fields to change for this
%                   run, for example struct(captureTheta0=pi) (FP-66)
%     Theta1Offset  rad, zero error added to the pendulum reading (default 0):
%                   the rig reads about -1 deg when truly upright (FP-62)
%     Push          table of outside pushes on the plant, one row each:
%                   [start (s), duration (s), arm torque (N*m), pendulum
%                   torque (N*m)] (pushTorque; analytic plant only, FP-67)
%     PlantP        parameter struct for the plant only (default: the plant's
%                   own furutaParams()). The controller keeps its own, so the
%                   plant can differ from the model the law was designed on,
%                   for example 30 times the pendulum friction.
%
%   out has the controller signals at its sample time P.Ts (t, mode, xHat,
%   u, uRequest, saturated, gateOpen), the plant state (tPlant, x) and the
%   settings of the run (settings). Angles in rad, voltages in V.
%
%   Example: compare a law with and without the sensor and driver effects
%     real  = runScenario("disturbance", Law=ControlLaw.PolePlacement);
%     ideal = runScenario("disturbance", Law=ControlLaw.PolePlacement, ...
%                         Quantisation=false, Driver=false, StickSlip=false);

arguments
    scenario (1,1) string {mustBeMember(scenario, ["hanging", "disturbance", "swingUp"])}
    opts.Law (1,1) ControlLaw = ControlLaw.Lqr
    opts.Plant (1,1) string {mustBeMember(opts.Plant, ["analytic", "simscape"])} = "analytic"
    opts.StopTime (1,1) double {mustBePositive} = defaultStopTime(scenario)
    opts.x0 (4,1) double = defaultStart(scenario)
    opts.Quantisation (1,1) logical = true
    opts.Driver (1,1) logical = true
    opts.StickSlip (1,1) logical = true
    opts.Backlash (1,1) logical = false
    opts.Gains struct = struct([])
    opts.PlantP struct = struct([])
    opts.CaptureRegion double = []
    opts.ControllerP struct = struct([])
    opts.Observer struct = struct([])
    opts.Theta1Offset (1,1) double = 0
    opts.SwingUpGains struct = struct([])
    opts.Requirements struct = struct([])
    opts.Push (:,4) double = zeros(1, 4)
end

harness = "FurutaSimHarness";
plantModel = "FurutaPlantAnalytic";
if opts.Plant == "simscape"
    plantModel = "FurutaPlantSimscape";
end
load_system(harness);

commands = struct(enable=true, swingUp=scenario == "swingUp", law=opts.Law, theta0Ref=0);
effects = struct(quantisation=opts.Quantisation, driver=opts.Driver, theta1Offset=opts.Theta1Offset);

in = Simulink.SimulationInput(harness);
in = setBlockParameter(in, harness + "/Plant", "ModelName", plantModel);
in = setVariable(in, "commands", commands, Workspace=harness);
in = setVariable(in, "effects", effects, Workspace=harness);
in = setVariable(in, "x0", opts.x0, Workspace=plantModel);
if plantModel == "FurutaPlantAnalytic"
    in = setVariable(in, "stickSlip", double(opts.StickSlip), Workspace=plantModel);
    in = setVariable(in, "backlash", double(opts.Backlash), Workspace=plantModel);
    in = setVariable(in, "push", opts.Push, Workspace=plantModel);
elseif any(opts.Push(:, 2) > 0)
    error("runScenario:pushNeedsAnalytic", "Push needs the analytic plant.");
end
if ~isempty(opts.PlantP)
    in = setVariable(in, "P", opts.PlantP, Workspace=plantModel);
end
if ~isempty(opts.Gains)
    in = setVariable(in, "G", opts.Gains, Workspace=string(opts.Law) + "Controller");
end
if ~isempty(opts.SwingUpGains)
    in = setVariable(in, "G", opts.SwingUpGains, Workspace="SwingUpController");
    in = setVariable(in, "G", opts.SwingUpGains, Workspace="FurutaController");   % the Recover knobs
end
if ~isempty(opts.ControllerP)
    in = setVariable(in, "P", opts.ControllerP, Workspace="FurutaController");
end
if ~isempty(opts.Observer)
    in = setVariable(in, "E", opts.Observer, Workspace="FurutaController");
end
if ~isempty(opts.CaptureRegion) || ~isempty(opts.Requirements)
    R = controlRequirements();
    if ~isempty(opts.CaptureRegion)
        R.captureTheta1 = opts.CaptureRegion(1);
        R.captureDtheta1 = opts.CaptureRegion(2);
        if numel(opts.CaptureRegion) >= 3
            R.captureDtheta0 = opts.CaptureRegion(3);   % arm speed limit of the hand-over (FP-64)
        end
    end
    for name = string(fieldnames(opts.Requirements))'
        R.(name) = opts.Requirements.(name);
    end
    in = setVariable(in, "R", R, Workspace="FurutaController");
end
in = setModelParameter(in, StopTime=string(opts.StopTime));

% Mechanics Explorer cannot animate a referenced Simscape model; that is expected here
warningState = warning("off", "sm:sli:visualization:ModelRefNotSupported");
restoreWarning = onCleanup(@() warning(warningState));
result = sim(in);

port = @(name) str2double(get_param(harness + "/" + name, "Port"));
status = result.yout{port("status")}.Values;
out.t = status.mode.Time;
out.mode = squeeze(status.mode.Data);
out.xHat = rows(status.xHat.Data, 4);
out.uRequest = squeeze(status.uRequest.Data);
out.saturated = squeeze(status.saturated.Data);
out.gateOpen = squeeze(status.gateOpen.Data);
u = result.yout{port("u")}.Values;
out.u = interp1(u.Time, u.Data(:), out.t, "previous");
x = result.yout{port("x")}.Values;
out.tPlant = x.Time;
out.x = rows(x.Data, 4);
out.settings = struct(scenario=scenario, law=opts.Law, plant=opts.Plant, x0=opts.x0, ...
    stopTime=opts.StopTime, quantisation=opts.Quantisation, driver=opts.Driver, ...
    stickSlip=opts.StickSlip && opts.Plant == "analytic", backlash=opts.Backlash && opts.Plant == "analytic", ...
    gains=opts.Gains, push=opts.Push);
end

function T = defaultStopTime(scenario)
T = 3;
if scenario == "disturbance"
    T = 5;
elseif scenario == "swingUp"
    T = 10;
end
end

function x0 = defaultStart(scenario)
x0 = [0; pi; 0; 0];
if scenario == "disturbance"
    R = controlRequirements();
    x0 = [0; R.disturbanceTheta1; 0; 0];
end
end

function d = rows(data, n)
% Logged vectors arrive as n-by-1-by-T or T-by-n: return T-by-n.
d = squeeze(data);
if size(d, 2) ~= n
    d = d.';
end
end
