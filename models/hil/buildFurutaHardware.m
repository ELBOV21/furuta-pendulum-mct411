function buildFurutaHardware()
%buildFurutaHardware Create models/hil/FurutaHardware.slx, the hardware harness (FP-71).
%   The same FurutaController as the simulation harness, between the rig's
%   IO: the C drivers of models/hil/src read the arm encoder (ESP32 pulse
%   counter) and the MT6701, and the motor gets a PWM duty and a direction.
%     Sensors     counts to radians: theta0 with the encoder sign, theta1
%                 from the pendulum raw angle with "hanging at start" = pi,
%                 wrapped to (-pi, pi] as the conventions require
%     Commands    Enable, SwingUp, Law, Theta0RefDeg: constants to tune in
%                 Monitor & Tune (Enable starts at 0)
%     CONTROL PANEL  dashboard switches, radio buttons, knob and slider bound
%                 to those constants and to Actuator/MotorEnable and
%                 MaxVoltage, plus mode and trip lamps and angle gauges (FP-66)
%     Actuator    volts to PWM duty and DIR pin, through the inverse of the
%                 measured driver map; MotorEnable = 0 forces the output to 0
%   Settings come from params/furutaParams.m and params/rigHardware.m; run
%   this again after changing them. Start the rig with the pendulum hanging
%   still: its zero is taken at the first sample.

H = rigHardware();
model = "FurutaHardware";
folder = fileparts(mfilename("fullpath"));
if bdIsLoaded(model), close_system(model, 0); end
file = fullfile(folder, model + ".slx");
if isfile(file), delete(file); end

% the controller models are built into this harness, so they must use the
% same board (toolchain); in the simulation harness they run on the PC as before
for referenced = ["FurutaController", "PidController", "PolePlacementController", "LqrController", "SwingUpController"]
    load_system(referenced);
    if get_param(referenced, "HardwareBoard") ~= H.board
        set_param(referenced, HardwareBoard=H.board);
        save_system(referenced);
    end
end

new_system(model);
set_param(model, HardwareBoard=H.board);
set_param(model, SolverType="Fixed-step", Solver="FixedStepDiscrete", FixedStep="Ts", ...
    StopTime="inf", EnableMultiTasking="off", DataDictionary="FurutaInterface.sldd");
set_param(model, ReturnWorkspaceOutputs="off");   % no "out" variable in External mode
% The COM port as a dropdown choice ("Manually Select", e.g. COM3). With
% "Manually Specify" and a bare number the External mode connection read the
% "3" as the name of the symbols file and failed (FP-71, 2026-11-19).
cs = getActiveConfigSet(model);
target = get_param(cs, "CoderTargetData");
for connection = ["AppDownload", "ExternalMode", "ConnectedIO"]
    for source = connection + ["_port_source", "_port_source1"]
        if isfield(target.HostBoardConnection, source)
            target.HostBoardConnection.(source) = 'Manually Select';
        end
    end
    target.HostBoardConnection.(connection + "_COMPort_select") = char(H.port);
end
set_param(cs, "CoderTargetData", target);
% The controller models compile their parameters (P, R, G) as tunable values,
% so a changed value alone does not make a build rebuild them: run
% prepareRigBuild before Monitor & Tune (FP-62).
ws = get_param(model, "ModelWorkspace");
ws.DataSource = "MATLAB Code";
ws.MATLABCode = sprintf(['P = furutaParams();    %% physical values, signs, driver map\n' ...
    'H = rigHardware();     %% pins and build settings\n' ...
    'io = H.io;             %% the numeric part, for the MATLAB Function blocks\n' ...
    'Ts = P.Ts;             %% controller sample time\n']);
ws.reload;
load_system("arduinolib");
set_param(0, CurrentSystem=model);   % hardware blocks check pins against the current system's board
b = @(name) model + "/" + name;

%% Sensors
s = b("Sensors");
add_block("simulink/Ports & Subsystems/Subsystem", s, Position=[40 80 200 160], BackgroundColor="gray");
delete_line(s, "In1/1", "Out1/1");
delete_block(s + "/In1");
set_param(s + "/Out1", Name="sensors", Position=[760 93 790 107]);
add_block("simulink/Sinks/Out1", s + "/failedReads", Position=[760 193 790 207]);
add_block("simulink/Sinks/Out1", s + "/peakGapUs", Position=[760 243 790 257]);
add_block("simulink/Sinks/Out1", s + "/overruns", Position=[760 293 790 307]);
add_block("simulink/Sinks/Out1", s + "/gapUs", Position=[760 343 790 357]);
fcn(s + "/Drivers", [80 60 260 260], [
    "function [armCounts, pendulumRaw, failedReads, peakGapUs, overruns, gapUs] = drivers(io)"
    "% Reads both sensors once per step: the arm encoder through the ESP32"
    "% pulse counter, the MT6701 over I2C with a bounded wait. Counts failed"
    "% reads and implausible jumps, and the longest gap between steps"
    "% (an overrun shows as a gap above Ts). Counts the overruns: steps that"
    "% started more than io.overrunGapUs after the previous one, from the third"
    "% step (the first steps include the sensors' set-up). gapUs is this step's"
    "% gap, logged so the true sample times can be rebuilt. Outputs 0 in"
    "% simulation on the PC."
    "persistent lastRaw failed peak late steps"
    "if isempty(lastRaw)"
    "    lastRaw = int32(-1);"
    "    failed = int32(0);"
    "    peak = int32(0);"
    "    late = int32(0);"
    "    steps = int32(0);"
    "end"
    "armCounts = int32(0);"
    "pendulumRaw = int32(0);"
    "ok = int32(1);"
    "readUs = int32(0);"
    "gap = int32(0);"
    "if coder.target('Rtw')"
    "    src = coder.const(@feval, 'hilSourceFolder');   % found at code-generation time"
    "    coder.updateBuildInfo('addSourceFiles', 'pcnt_encoder.c', src);"
    "    coder.updateBuildInfo('addSourceFiles', 'mt6701_i2c.c', src);"
    "    coder.updateBuildInfo('addIncludePaths', src);"
    "    coder.cinclude('pcnt_encoder.h');"
    "    coder.cinclude('mt6701_i2c.h');"
    "    gap = coder.ceval('stepGapUs');"
    "    armCounts = coder.ceval('pcntEncoderRead', int32(io.pcntUnit), int32(io.encoderPinA), int32(io.encoderPinB), int32(io.encoderGlitchNs));"
    "    pendulumRaw = coder.ceval('mt6701Read', int32(io.sdaPin), int32(io.sclPin), int32(io.i2cHz), int32(io.i2cTimeoutMs), coder.wref(ok), coder.wref(readUs));"
    "end"
    "if ok == 0"
    "    failed = failed + 1;"
    "elseif lastRaw >= 0 && abs(mod(pendulumRaw - lastRaw + 8192, int32(16384)) - 8192) > io.glitchCounts"
    "    failed = failed + 1;   % a jump no pendulum can make in one step"
    "end"
    "if ok ~= 0"
    "    lastRaw = pendulumRaw;"
    "end"
    "steps = min(steps + 1, int32(10));"
    "if steps > 2"
    "    peak = max(peak, gap);"
    "    if gap > io.overrunGapUs"
    "        late = late + 1;"
    "    end"
    "end"
    "failedReads = failed;"
    "peakGapUs = peak;"
    "overruns = late;"
    "gapUs = gap;"
    "end"], "io", "int32");
fcn(s + "/ToRadians", [380 60 560 140], [
    "function [theta0, theta1] = toRadians(armCounts, pendulumRaw, P)"
    "% The pendulum hangs still when the board starts: that first reading is"
    "% theta1 = pi (countsToAngles)."
    "persistent hanging"
    "if isempty(hanging)"
    "    hanging = double(pendulumRaw);"
    "end"
    "[theta0, theta1] = countsToAngles(armCounts, pendulumRaw, hanging, P);"
    "end"], "P");
add_block("simulink/Math Operations/Gain", s + "/ToSeconds", Gain="1e-6", OutDataTypeStr="double", ...
    Position=[540 165 590 195]);   % the measured step gap, so the estimate divides by the real interval (FP-107)
add_block("simulink/Signal Routing/Bus Creator", s + "/Pack", Position=[640 60 645 180], Inputs="3", ...
    OutDataTypeStr="Bus: SensorBus", NonVirtualBus="on");
add_line(s, "Drivers/1", "ToRadians/1", autorouting="smart");
add_line(s, "Drivers/2", "ToRadians/2", autorouting="smart");
set_param(add_line(s, "ToRadians/1", "Pack/1", autorouting="smart"), Name="theta0");
set_param(add_line(s, "ToRadians/2", "Pack/2", autorouting="smart"), Name="theta1");
add_line(s, "Pack/1", "sensors/1", autorouting="smart");
set_param(add_line(s, "Drivers/3", "failedReads/1", autorouting="smart"), Name="failedReads");
set_param(add_line(s, "Drivers/4", "peakGapUs/1", autorouting="smart"), Name="peakGapUs");
set_param(add_line(s, "Drivers/5", "overruns/1", autorouting="smart"), Name="overruns");
set_param(add_line(s, "Drivers/6", "gapUs/1", autorouting="smart"), Name="gapUs");
add_line(s, "Drivers/6", "ToSeconds/1", autorouting="smart");
set_param(add_line(s, "ToSeconds/1", "Pack/3", autorouting="smart"), Name="dt");

%% Commands
c = b("Commands");
add_block("simulink/Ports & Subsystems/Subsystem", c, Position=[40 220 200 300], BackgroundColor="gray");
delete_line(c, "In1/1", "Out1/1");
delete_block(c + "/In1");
set_param(c + "/Out1", Name="commands", Position=[480 113 510 127]);
values = ["Enable", "false", "boolean"; "SwingUp", "false", "boolean"; ...
    "Law", "ControlLaw.Lqr", "Enum: ControlLaw"; "Theta0RefDeg", "0", "double"];
signal = ["enable", "swingUp", "law", "theta0Ref"];
add_block("simulink/Signal Routing/Bus Creator", c + "/Pack", Position=[360 40 365 200], Inputs="4", ...
    OutDataTypeStr="Bus: CommandBus", NonVirtualBus="on");
for k = 1:4
    add_block("simulink/Sources/Constant", c + "/" + values(k, 1), Position=[60 30 + 45*k 180 55 + 45*k], ...
        Value=values(k, 2), OutDataTypeStr=values(k, 3), SampleTime="Ts");
end
for k = 1:3
    set_param(add_line(c, values(k, 1) + "/1", "Pack/" + k, autorouting="smart"), Name=signal(k));
end
% the arm target is set in degrees on the panel; the controller takes radians
add_block("simulink/Math Operations/Gain", c + "/ToRadians", Gain="pi/180", Position=[230 205 270 225]);
add_line(c, "Theta0RefDeg/1", "ToRadians/1", autorouting="smart");
set_param(add_line(c, "ToRadians/1", "Pack/4", autorouting="smart"), Name="theta0Ref");
add_line(c, "Pack/1", "commands/1", autorouting="smart");

%% Controller: the same model the simulation harness runs
add_block("simulink/Ports & Subsystems/Model", b("Controller"), ModelName="FurutaController", ...
    Position=[300 80 480 220]);

%% Actuator
a = b("Actuator");
add_block("simulink/Ports & Subsystems/Subsystem", a, Position=[580 90 740 150], BackgroundColor="gray");
delete_line(a, "In1/1", "Out1/1");
set_param(a + "/In1", Name="u", Position=[30 63 60 77]);
set_param(a + "/Out1", Name="uMotor", Position=[760 213 790 227]);
add_block("simulink/Sources/In1", a + "/status", Position=[30 163 60 177]);
add_block("simulink/Sources/In1", a + "/failedReads", Position=[30 213 60 227]);
add_block("simulink/Sinks/Out1", a + "/trip", Position=[760 263 790 277]);
add_block("simulink/Signal Routing/Bus Selector", a + "/State", Position=[100 160 105 180], OutputSignals="xHat");
add_block("simulink/Sources/Constant", a + "/MotorEnable", Position=[40 290 120 310], Value="0", ...
    SampleTime="Ts");
add_block("simulink/Sources/Constant", a + "/MaxVoltage", Position=[40 250 120 270], ...
    Value=string(H.io.maxVoltageStart), SampleTime="Ts");   % V, tune it in Monitor & Tune
% The software trip, independent of the controller (safetyTrip, FP-74)
fcn(a + "/Trip", [180 160 360 300], [
    "function [uMotor, tripCode] = trip(u, xHat, failedReads, maxVoltage, motorEnable, io, Ts)"
    "% Clamps u to +-maxVoltage and cuts it if the arm goes too far or stays too"
    "% fast, a sensor read fails or the voltage stays pinned. It re-arms by itself"
    "% once safe (arm back and still, controller idle) except after a sensor fault;"
    "% MotorEnable = 0 always cuts and clears (safetyTrip)."
    "persistent state"
    "if isempty(state)"
    "    state = safetyTrip();"
    "end"
    "[uMotor, state] = safetyTrip(u, xHat(1), xHat(3), double(failedReads), maxVoltage, motorEnable, state, io, Ts);"
    "tripCode = state.code;"
    "end"], ["io", "Ts"]);
add_line(a, "u/1", "Trip/1", autorouting="smart");
add_line(a, "status/1", "State/1", autorouting="smart");
add_line(a, "State/1", "Trip/2", autorouting="smart");
add_line(a, "failedReads/1", "Trip/3", autorouting="smart");
add_line(a, "MaxVoltage/1", "Trip/4", autorouting="smart");
add_line(a, "MotorEnable/1", "Trip/5", autorouting="smart");
set_param(add_line(a, "Trip/1", "uMotor/1", autorouting="smart"), Name="uMotor");
set_param(add_line(a, "Trip/2", "trip/1", autorouting="smart"), Name="tripCode");
fcn(a + "/VoltsToPwm", [460 50 600 150], [
    "function [pwmByte, dirPin] = toPwm(u, motorEnable, P)"
    "% Inverse driver map; MotorEnable = 0 forces the output to 0 (voltsToPwm)."
    "[pwmByte, dirPin] = voltsToPwm(u, motorEnable, P);"
    "end"], "P", "uint8");
add_line(a, "Trip/1", "VoltsToPwm/1", autorouting="smart");
add_line(a, "MotorEnable/1", "VoltsToPwm/2", autorouting="smart");
add_block("arduinolib/PWM", a + "/PWM_to_MD10C", Position=[680 50 760 90]);
setPin(a + "/PWM_to_MD10C", H.io.pwmPin);
setPwmFrequency(a + "/PWM_to_MD10C", H.io.pwmFrequency);
add_block("arduinolib/Digital Output", a + "/DIR_to_MD10C", Position=[680 120 760 160]);
setPin(a + "/DIR_to_MD10C", H.io.dirPin);
set_param(add_line(a, "VoltsToPwm/1", "PWM_to_MD10C/1", autorouting="smart"), Name="pwmByte");
set_param(add_line(a, "VoltsToPwm/2", "DIR_to_MD10C/1", autorouting="smart"), Name="dirPin");

%% Wiring and logging
set_param(add_line(model, "Sensors/1", "Controller/1", autorouting="smart"), Name="sensors");
set_param(add_line(model, "Commands/1", "Controller/2", autorouting="smart"), Name="commands");
set_param(add_line(model, "Controller/1", "Actuator/1", autorouting="smart"), Name="u");
set_param(add_line(model, "Controller/2", "Actuator/2", autorouting="smart"), Name="status");
add_line(model, "Sensors/2", "Actuator/3", autorouting="smart");
logLine(model, "Actuator", 1, "uMotor");   % what reached the driver: clamped, 0 when tripped (FP-74)
logLine(model, "Actuator", 2, "trip");
logLine(model, "Controller", 1, "u");
logLine(model, "Controller", 2, "status");
logLine(model, "Sensors", 1, "sensors");
logLine(model, "Sensors", 5, "gapUs");   % every step: the true sample times (FP-72)

%% Health and angles on Displays, slowed to statsTs for the serial link
add_block("simulink/Signal Routing/Bus Selector", b("Angles"), Position=[300 300 305 340], OutputSignals="theta0,theta1");
add_line(model, "Sensors/1", "Angles/1", autorouting="smart");
add_block("simulink/Signal Routing/Bus Selector", b("Mode"), Position=[580 230 585 250], OutputSignals="mode");
add_line(model, "Controller/2", "Mode/1", autorouting="smart");
show = {"Angles/1", "theta0_deg", "180/pi"; "Angles/2", "theta1_deg", "180/pi"; ...
    "Sensors/2", "failedReads", ""; "Sensors/3", "peakGapUs", ""; "Sensors/4", "overruns", ""; "Mode/1", "mode", ""; "Actuator/2", "trip", ""};
for k = 1:size(show, 1)
    y = 300 + 60*(k - 1);
    hold = b(show{k, 2} + "Hold");
    add_block("simulink/Discrete/Zero-Order Hold", hold, SampleTime="io.statsTs", Position=[700 y 730 y + 30]);
    source = show{k, 1};
    if show{k, 3} ~= ""
        gain = b(show{k, 2} + "Gain");
        add_block("simulink/Math Operations/Gain", gain, Gain=show{k, 3}, Position=[620 y 660 y + 30]);
        add_line(model, source, show{k, 2} + "Gain/1", autorouting="smart");
        source = show{k, 2} + "Gain/1";
    end
    add_line(model, source, show{k, 2} + "Hold/1", autorouting="smart");
    add_block("simulink/Sinks/Display", b(show{k, 2}), Position=[780 y 880 y + 30]);
    add_line(model, show{k, 2} + "Hold/1", show{k, 2} + "/1", autorouting="smart");
end

addControlPanel(model, H);

note = Simulink.Annotation(model + "/about");
note.Text = sprintf(['FurutaHardware: hardware harness of the Furuta pendulum (owner: role A, FP-71)\n' ...
    'FurutaController (the same model as in FurutaSimHarness) between the rig''s IO: encoder and MT6701 drivers in models/hil/src.\n' ...
    'Start with the pendulum hanging still (its zero is taken at the first sample) and the arm in the middle of its travel.\n' ...
    'Operate it from the CONTROL PANEL above in Monitor & Tune: MOTOR off forces the motor output to 0; ENABLE off keeps the controller Idle; SWING-UP lets it swing the pendulum up.\n' ...
    'MAX VOLTAGE clamps the motor voltage. The trip cuts it and re-arms by itself once the arm is still and the request gentle (MOTOR off always cuts): TRIP 1 arm angle, 2 arm speed, 3 sensor read, 4 voltage pinned (safetyTrip).\n' ...
    'Built by models/hil/buildFurutaHardware.m from params/furutaParams.m and params/rigHardware.m.']);
note.Position = [20 -110 760 -30];
note.HorizontalAlignment = "left";
save_system(model, file);
fprintf("Saved %s\n", file);
end

function addControlPanel(model, H)
%addControlPanel Dashboard blocks to run the rig with clicks in Monitor & Tune (FP-66).
%   Switches, radio buttons, a knob and a slider are bound to the Value of the
%   Constant blocks in Commands and Actuator, so a click tunes them as typing
%   did; the lamp, displays and gauges show the held (statsTs) signals.
top = -470;                                     % above the "about" note
add_block("built-in/Area", model + "/CONTROL PANEL", Position=[20 top 1060 -120], ...
    BackgroundColor="[0.93, 0.95, 0.98]", FontSize="14");

% operator controls, left to right in the order of a run
row = top + 50;
control(model, "MOTOR", "Toggle Switch", "Actuator/MotorEnable", [40 row 120 row + 80]);
control(model, "ENABLE", "Toggle Switch", "Commands/Enable", [150 row 230 row + 80]);
control(model, "SWING-UP", "Toggle Switch", "Commands/SwingUp", [260 row 340 row + 80]);
law = control(model, "LAW", "Radio Button", "Commands/Law", [380 row 540 row + 90]);
set_param(law, UseEnumeratedDataType="on", EnumeratedDataType="ControlLaw", ButtonGroupName="Balance law");
knob = control(model, "MAX VOLTAGE (V)", "Knob", "Actuator/MaxVoltage", [580 row 680 row + 90]);
set_param(knob, Limits=[0 1 11]);
slider = control(model, "ARM TARGET (deg)", "Slider", "Commands/Theta0RefDeg", [720 row + 20 1000 row + 70]);
set_param(slider, Limits=[-45 15 45]);

% what the rig is doing
row = top + 170;
monitor(model, "MODE", "Display", "modeHold", [40 row 200 row + 40]);
modeLamp = monitor(model, "MODE COLOUR", "Lamp", "modeHold", [220 row 260 row + 40]);
set_param(modeLamp, StateColors=struct(Value={0, 1, 2, 3, 4}, ...
    Color={[0.6 0.6 0.6], [1 0.6 0], [0 0.75 0], [0.9 0 0], [0.2 0.4 1]}));   % Idle, SwingUp, Stabilize, SafeStop, Recover
monitor(model, "TRIP", "Display", "tripHold", [300 row 380 row + 40]);
tripLamp = monitor(model, "TRIP LAMP", "Lamp", "tripHold", [400 row 440 row + 40]);
set_param(tripLamp, StateColors=struct(Value={0, 1, 2, 3, 4}, ...
    Color={[0 0.75 0], [0.9 0 0], [0.9 0 0], [0.9 0 0], [0.9 0 0]}));        % green: armed; red: tripped
limit = rad2deg(H.io.tripArmLimit);
arm = monitor(model, "ARM (deg)", "Gauge", "theta0_degHold", [600 row 760 row + 150]);
set_param(arm, Limits=[-180 30 180], ScaleColors=struct(Min={-180, limit}, Max={-limit, 180}, Color={[0.9 0 0], [0.9 0 0]}));
pendulum = monitor(model, "PENDULUM (deg)", "Gauge", "theta1_degHold", [820 row 980 row + 150]);
set_param(pendulum, Limits=[-180 30 180], ScaleColors=struct(Min=-12, Max=12, Color=[0 0.75 0]));   % capture region
end

function block = control(model, name, type, target, position)
%control A dashboard control bound to the Value of a Constant block.
block = model + "/" + name;
add_block("simulink_hmi_blocks/" + type, block, Position=position);
binding = Simulink.HMI.ParamSourceInfo;
binding.BlockPath = Simulink.BlockPath(char(model + "/" + target));
binding.ParamName = 'Value';
set_param(block, Binding=binding);
showName(block);
end

function showName(block)
% the block name ("MOTOR") under the block instead of the binding ("MotorEnable:Value")
set_param(block, LabelPosition="Hide", ShowName="on");
end

function block = monitor(model, name, type, source, position)
%monitor A dashboard display bound to output 1 of a block of the model.
block = model + "/" + name;
add_block("simulink_hmi_blocks/" + type, block, Position=position);
binding = Simulink.HMI.SignalSpecification;
binding.BlockPath = Simulink.BlockPath(char(model + "/" + source));
binding.OutputPortIndex = 1;
set_param(block, Binding=binding);
showName(block);
end

function fcn(path, position, lines, parameters, outputType, nonTunable)
arguments
    path
    position
    lines
    parameters (1,:) string = string.empty
    outputType (1,1) string = ""
    nonTunable (1,:) string = string.empty
end
add_block("simulink/User-Defined Functions/MATLAB Function", path, Position=position);
chart = find(sfroot, "-isa", "Stateflow.EMChart", "Path", char(path));
chart.Script = join(lines, newline);
for p = parameters
    d = find(chart, "-isa", "Stateflow.Data", "Name", p);
    d.Scope = "Parameter";
    if any(p == nonTunable)
        d.Tunable = false;
    end
end
if outputType ~= ""
    outputs = find(chart, "-isa", "Stateflow.Data", "Scope", "Output");
    for k = 1:numel(outputs)
        outputs(k).DataType = outputType;
    end
end
end

function logLine(model, block, port, name)
handles = get_param(model + "/" + block, "PortHandles");
set_param(handles.Outport(port), DataLogging="on", DataLoggingNameMode="Custom", DataLoggingName=name);
end

function setPin(blockPath, pin)
parameters = string(fieldnames(get_param(blockPath, "DialogParameters")));
pinParameter = parameters(contains(lower(parameters), "pin"));
set_param(blockPath, pinParameter(1), string(pin));
end

function setPwmFrequency(blockPath, frequency)
try
    options = get_param(blockPath, "ObjectParameters").frequencyType.Enum;
    custom = options(~contains(lower(string(options)), "default"));
    if ~isempty(custom)
        set_param(blockPath, frequencyType=custom{1}, desiredFrequency=string(frequency));
    end
catch err
    warning("buildFurutaHardware:pwm", "PWM frequency left at its default: %s", err.message);
end
end
