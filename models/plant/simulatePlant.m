function out = simulatePlant(model, x0, u, T, opts)
%simulatePlant Run a plant model open loop from x0 with input u(t).
%   out = simulatePlant(model, x0, u, T) simulates the plant model (for
%   example "FurutaPlantAnalytic" or "FurutaPlantSimscape") for T seconds
%   from the state x0 = [theta0; theta1; dtheta0; dtheta1], with the motor
%   voltage u(t) given as a function handle. Returns out.t (s, column) and
%   out.x (one row per time, columns as in x0) on a uniform time grid, so
%   two plants can be compared sample by sample.
%
%   Name-value options:
%     P           parameter struct used instead of the model's own
%                 furutaParams(), for example with a friction set to zero
%     StickSlip   arm stick-slip friction on (true) or off (false, default)
%                 in models that have it (FurutaPlantAnalytic). The
%                 Simscape plant is viscous only, so compare at false.
%     SampleTime  time step of the returned grid (s), default 1e-3
%
%   The model file is not changed: x0, P and stickSlip are set for this run
%   only with Simulink.SimulationInput.

arguments
    model (1,1) string
    x0 (4,1) double
    u (1,1) function_handle
    T (1,1) double {mustBePositive}
    opts.P struct = struct([])
    opts.StickSlip (1,1) logical = false
    opts.SampleTime (1,1) double {mustBePositive} = 1e-3
end

load_system(model);
ws = get_param(model, "ModelWorkspace");
in = Simulink.SimulationInput(model);
in = setVariable(in, "x0", x0, Workspace=model);
if ~isempty(opts.P)
    in = setVariable(in, "P", opts.P, Workspace=model);
end
if hasVariable(ws, "stickSlip")
    in = setVariable(in, "stickSlip", double(opts.StickSlip), Workspace=model);
end

t = (0:opts.SampleTime:T)';
uSamples = arrayfun(u, t);
input = Simulink.SimulationData.Dataset;
input = input.addElement(timeseries(uSamples, t), "u");
in = setExternalInput(in, input);
in = setModelParameter(in, StopTime=string(T), MaxStep=string(opts.SampleTime));

result = sim(in);
x = result.yout{1}.Values;
data = squeeze(x.Data);
if size(data, 2) ~= 4
    data = data.';
end
out.t = t;
out.x = interp1(x.Time, data, t);
end
