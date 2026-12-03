function buildFurutaHardware()
%buildFurutaHardware Create models/hil/FurutaHardware.slx, the hardware harness (FP-71, FP-80).
%   The same FurutaController as the simulation harness, between the rig's
%   IO: the C drivers of models/hil/src read the arm encoder (ESP32 pulse
%   counter) and the MT6701, and the motor gets a PWM duty and a direction.
%   It runs on the board by itself (Hardware tab: Build, Deploy & Start, or
%   rigBuild); the PC talks to it over the USB serial port with the rig
%   console (rigConsole, RigLink), not External mode (FP-80).
%     Sensors     counts to radians: theta0 with the encoder sign, theta1
%                 from the pendulum raw angle with "hanging at start" = pi,
%                 wrapped to (-pi, pi] as the conventions require
%     Link In     the command frames from the PC (rigCommandParse) and the
%                 heartbeat rule (rigLinkWatchdog): MOTOR, ENABLE, SWING-UP,
%                 law, MAX VOLTAGE and arm target; all off until the PC has
%                 sent "off", and off again if no command comes for 0.5 s
%     Actuator    the safety trip, then volts to PWM duty and DIR pin through
%                 the inverse of the measured driver map; MOTOR off forces 0
%     Link Out    one telemetry frame per step to the PC (rigTelemetryPack)
%   The diagram is laid out Sense -> Decide -> Act, with the link below.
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
set_param(model, ReturnWorkspaceOutputs="off");
% Runs on its own: no External mode (FP-80). The COM port is the dropdown
% choice ("Manually Select", e.g. COM3) for the download.
cs = getActiveConfigSet(model);
set_param(cs, ExtMode="off");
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
% The build folder and the current folder are set when the model loads (rigSession).
set_param(model, PostLoadFcn='rigSession("setup");');
ws = get_param(model, "ModelWorkspace");
ws.DataSource = "MATLAB Code";
ws.MATLABCode = sprintf(['P = furutaParams();    %% physical values, signs, driver map\n' ...
    'H = rigHardware();     %% pins and build settings\n' ...
    'io = H.io;             %% the numeric part, for the MATLAB Function blocks\n' ...
    'Ts = P.Ts;             %% controller sample time\n' ...
    'baud = rigLinkFormat().baud;   %% USB serial link to the rig console (FP-80)\n']);
ws.reload;
load_system("arduinolib");
set_param(0, CurrentSystem=model);   % hardware blocks check pins against the current system's board
b = @(name) model + "/" + name;
ioColour = "[1.0, 0.88, 0.70]";   % the blocks that talk to the rig's hardware (FP-66)

%% Sensors
s = b("Sensors");
add_block("simulink/Ports & Subsystems/Subsystem", s, Position=[60 90 240 210], BackgroundColor=ioColour);
delete_line(s, "In1/1", "Out1/1");
delete_block(s + "/In1");
add_block("simulink/Sources/In1", s + "/uMotorPrevious", Position=[540 218 570 232]);   % for the observer (FP-108)
set_param(s + "/Out1", Name="sensors", Position=[760 93 790 107]);
add_block("simulink/Sinks/Out1", s + "/failedReads", Position=[760 193 790 207]);
add_block("simulink/Sinks/Out1", s + "/peakGapUs", Position=[760 243 790 257]);
add_block("simulink/Sinks/Out1", s + "/overruns", Position=[760 293 790 307]);
add_block("simulink/Sinks/Out1", s + "/gapUs", Position=[760 343 790 357]);
add_block("simulink/Sinks/Out1", s + "/readRetries", Position=[760 393 790 407]);
fcn(s + "/Drivers", [80 60 260 260], [
    "function [armCounts, pendulumRaw, failedReads, peakGapUs, overruns, gapUs, readRetries] = drivers(io)"
    "% Reads both sensors once per step: the arm encoder through the ESP32"
    "% pulse counter, the MT6701 over I2C with a bounded wait. Counts failed"
    "% reads and implausible jumps, and the longest gap between steps"
    "% (an overrun shows as a gap above Ts). Counts the overruns: steps that"
    "% started more than io.overrunGapUs after the previous one, from the third"
    "% step (the first steps include the sensors' set-up). gapUs is this step's"
    "% gap, logged so the true sample times can be rebuilt. Outputs 0 in"
    "% simulation on the PC."
    "persistent pendulum failed peak late steps again"
    "if isempty(pendulum)"
    "    pendulum = pendulumReading();"
    "    failed = int32(0);"
    "    peak = int32(0);"
    "    late = int32(0);"
    "    again = int32(0);"
    "    steps = int32(0);"
    "end"
    "armCounts = int32(0);"
    "pendulumRaw = int32(0);"
    "ok = int32(1);"
    "readUs = int32(0);"
    "retries = int32(0);"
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
    "    pendulumRaw = coder.ceval('mt6701Read', int32(io.sdaPin), int32(io.sclPin), int32(io.i2cHz), int32(io.i2cTimeoutMs), coder.wref(ok), coder.wref(readUs), coder.wref(retries));"
    "end"
    "% a missed read (failed, or an impossible jump) keeps the last good angle (pendulumReading)"
    "[pendulumRaw, missed, pendulum] = pendulumReading(pendulumRaw, ok, pendulum, io.glitchCounts);"
    "failed = failed + int32(missed);"
    "again = again + retries;        % reads made again in the same step (mt6701Read)"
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
    "readRetries = again;"
    "end"], "io", "int32");
fcn(s + "/ToRadians", [380 60 560 140], [
    "function [theta0, theta1] = toRadians(armCounts, pendulumRaw, P)"
    "% The pendulum hangs still when the board starts: that first reading is"
    "% theta1 = pi (countsToAngles). No good reading yet (-1): hanging."
    "persistent hanging"
    "if isempty(hanging)"
    "    hanging = -1;"
    "end"
    "if hanging < 0 && pendulumRaw >= 0"
    "    hanging = double(pendulumRaw);"
    "end"
    "if pendulumRaw < 0"
    "    pendulumRaw = cast(0, 'like', pendulumRaw);"
    "    [theta0, theta1] = countsToAngles(armCounts, pendulumRaw, 0, P);"
    "    return"
    "end"
    "[theta0, theta1] = countsToAngles(armCounts, pendulumRaw, hanging, P);"
    "end"], "P");
add_block("simulink/Math Operations/Gain", s + "/ToSeconds", Gain="1e-6", OutDataTypeStr="double", ...
    Position=[540 165 590 195]);   % the measured step gap, so the estimate divides by the real interval (FP-107)
add_block("simulink/Signal Routing/Bus Creator", s + "/Pack", Position=[640 60 645 220], Inputs="4", ...
    OutDataTypeStr="Bus: SensorBus", NonVirtualBus="on");
add_line(s, "Drivers/1", "ToRadians/1", autorouting="smart");
add_line(s, "Drivers/2", "ToRadians/2", autorouting="smart");
set_param(add_line(s, "ToRadians/1", "Pack/1", autorouting="smart"), Name="theta0");
set_param(add_line(s, "ToRadians/2", "Pack/2", autorouting="smart"), Name="theta1");
add_line(s, "Pack/1", "sensors/1", autorouting="smart");
set_param(add_line(s, "Drivers/3", "failedReads/1", autorouting="smart"), Name="failedReads");
set_param(add_line(s, "Drivers/4", "peakGapUs/1", autorouting="smart"), Name="peakGapUs");
add_block("simulink/Sinks/Terminator", b("peakGapUsEnd"), Position=[260 196 280 214], ShowName="off");   % the PC computes it from gapUs
set_param(add_line(s, "Drivers/5", "overruns/1", autorouting="smart"), Name="overruns");
set_param(add_line(s, "Drivers/6", "gapUs/1", autorouting="smart"), Name="gapUs");
set_param(add_line(s, "Drivers/7", "readRetries/1", autorouting="smart"), Name="readRetries");
add_line(s, "Drivers/6", "ToSeconds/1", autorouting="smart");
set_param(add_line(s, "ToSeconds/1", "Pack/3", autorouting="smart"), Name="dt");
set_param(add_line(s, "uMotorPrevious/1", "Pack/4", autorouting="smart"), Name="uMotor");

%% Link In: the commands from the PC, with the heartbeat rule (FP-80)
c = b("Link In");
add_block("simulink/Ports & Subsystems/Subsystem", c, Position=[60 270 240 370], BackgroundColor=ioColour);
delete_line(c, "In1/1", "Out1/1");
delete_block(c + "/In1");
set_param(c + "/Out1", Name="commands", Position=[560 63 590 77]);
outs = ["motorEnable", "maxVoltage", "linkFlags", "cmdSeq"];
for k = 1:numel(outs)
    add_block("simulink/Sinks/Out1", c + "/" + outs(k), Position=[560 103 + 40*k 590 117 + 40*k]);
end
fcn(c + "/Receive", [80 40 300 300], [
    "function [enable, swingUp, law, theta0Ref, motorEnable, maxVoltage, linkFlags, cmdSeq] = receive(Ts, baud)"
    "% Reads the bytes the PC sent this step, decodes the command frames"
    "% (rigCommandParse) and applies the heartbeat rule (rigLinkWatchdog):"
    "% everything off until the PC has sent off, and off again, latched, after"
    "% 0.5 s without a command. Nothing arrives in simulation on the PC."
    "persistent parser watchdog"
    "if isempty(parser)"
    "    parser = rigCommandParserState();"
    "    watchdog = rigLinkWatchdogState();"
    "end"
    "bytes = zeros(1, 64, 'uint8');"
    "count = int32(0);"
    "if coder.target('Rtw')"
    "    src = coder.const(@feval, 'hilSourceFolder');"
    "    coder.updateBuildInfo('addSourceFiles', 'rig_link.c', src);"
    "    coder.updateBuildInfo('addIncludePaths', src);"
    "    coder.cinclude('rig_link.h');"
    "    count = coder.ceval('rigLinkRead', coder.wref(bytes), int32(64), int32(baud));"
    "end"
    "[command, received, parser] = rigCommandParse(bytes, double(count), parser);"
    "[applied, status, watchdog] = rigLinkWatchdog(command, received, watchdog, Ts);"
    "enable = applied.enable;"
    "swingUp = applied.swingUp;"
    "law = ControlLaw(double(applied.law));"
    "theta0Ref = applied.theta0Ref;"
    "motorEnable = applied.motor;"
    "maxVoltage = applied.maxVoltage;"
    "linkFlags = uint8(status.linkOk) + 2*uint8(status.latched);"
    "cmdSeq = status.cmdSeq;"
    "end"], ["Ts", "baud"], "", ["Ts", "baud"]);
setOutputTypes(c + "/Receive", ["boolean", "boolean", "Enum: ControlLaw", "double", "double", "double", "uint8", "uint8"]);
add_block("simulink/Signal Routing/Bus Creator", c + "/Pack", Position=[420 40 425 200], Inputs="4", ...
    OutDataTypeStr="Bus: CommandBus", NonVirtualBus="on");
names = ["enable", "swingUp", "law", "theta0Ref"];
for k = 1:4
    set_param(add_line(c, "Receive/" + k, "Pack/" + k, autorouting="smart"), Name=names(k));
end
add_line(c, "Pack/1", "commands/1", autorouting="smart");
for k = 1:numel(outs)
    set_param(add_line(c, "Receive/" + (4 + k), outs(k) + "/1", autorouting="smart"), Name=outs(k));
end

%% Controller: the same model the simulation harness runs
add_block("simulink/Ports & Subsystems/Model", b("Controller"), ModelName="FurutaController", ...
    Position=[400 110 580 330], BackgroundColor="lightBlue");

%% Actuator
a = b("Actuator");
add_block("simulink/Ports & Subsystems/Subsystem", a, Position=[760 90 940 170], BackgroundColor=ioColour);
delete_line(a, "In1/1", "Out1/1");
set_param(a + "/In1", Name="u", Position=[30 63 60 77]);
set_param(a + "/Out1", Name="uMotor", Position=[760 213 790 227]);
add_block("simulink/Sources/In1", a + "/status", Position=[30 163 60 177]);
add_block("simulink/Sources/In1", a + "/failedReads", Position=[30 213 60 227]);
add_block("simulink/Sinks/Out1", a + "/trip", Position=[760 263 790 277]);
add_block("simulink/Signal Routing/Bus Selector", a + "/State", Position=[100 160 105 180], OutputSignals="xHat");
add_block("simulink/Sources/In1", a + "/maxVoltage", Position=[30 253 60 267]);   % from the PC (Link In)
add_block("simulink/Sources/In1", a + "/MotorEnable", Position=[30 293 60 307]);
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
add_line(a, "maxVoltage/1", "Trip/4", autorouting="smart");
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

%% Link Out: one telemetry frame per step to the PC (FP-80)
o = b("Link Out");
add_block("simulink/Ports & Subsystems/Subsystem", o, Position=[820 250 980 380], BackgroundColor=ioColour);
delete_line(o, "In1/1", "Out1/1");
delete_block(o + "/Out1");
inputs = ["sensors", "status", "u", "uMotor", "trip", "gapUs", "failedReads", "overruns", ...
    "motorEnable", "commands", "linkFlags", "cmdSeq", "readRetries"];
set_param(o + "/In1", Name=inputs(1), Position=[30 43 60 57]);
for k = 2:numel(inputs)
    add_block("simulink/Sources/In1", o + "/" + inputs(k), Position=[30 43 + 40*(k - 1) 60 57 + 40*(k - 1)]);
end
fcn(o + "/Send", [180 30 420 500], [
    "function send(sensors, status, u, uMotor, trip, gapUs, failedReads, overruns, motorEnable, commands, linkFlags, cmdSeq, readRetries, baud)"
    "% Packs this step's telemetry frame (rigTelemetryPack) and hands it to the"
    "% serial driver, which sends it in the background; a frame that does not"
    "% fit the transmit buffer is dropped whole (the PC sees the gap)."
    "persistent seq step"
    "if isempty(seq)"
    "    seq = 0;"
    "    step = 0;"
    "end"
    "seq = mod(seq + 1, 65536);"
    "step = step + 1;"
    "flags = double(linkFlags) + 4*double(motorEnable ~= 0) + 8*double(commands.enable) + ..."
    "    16*double(commands.swingUp) + 32*double(status.saturated) + 64*double(status.gateOpen);"
    "frame = rigTelemetryPack(seq, step, [sensors.theta0 sensors.theta1], status.xHat, ..."
    "    [status.uRequest u uMotor], [double(status.mode) double(trip) flags double(commands.law)], ..."
    "    [double(gapUs) double(failedReads) double(overruns) double(readRetries)], double(cmdSeq));"
    "if coder.target('Rtw')"
    "    src = coder.const(@feval, 'hilSourceFolder');"
    "    coder.updateBuildInfo('addSourceFiles', 'rig_link.c', src);"
    "    coder.updateBuildInfo('addIncludePaths', src);"
    "    coder.cinclude('rig_link.h');"
    "    coder.ceval('rigLinkWrite', coder.rref(frame), int32(numel(frame)), int32(baud));"
    "end"
    "end"], "baud", "", "baud");
for k = 1:numel(inputs)
    add_line(o, inputs(k) + "/1", "Send/" + k, autorouting="smart");
end

%% Taps: Goto tags where a signal is made, From blocks where it is used,
% so no line crosses the diagram (FP-66). The main flow is wired.
taps = ["Sensors/1", "sensors", "[260 94 330 110]"; "Sensors/2", "failedReads", "[260 118 330 134]"; ...
    "Sensors/4", "overruns", "[260 142 330 158]"; "Sensors/5", "gapUs", "[260 166 330 182]"; ...
    "Sensors/6", "readRetries", "[260 190 330 206]"; ...
    "Link In/1", "commands", "[260 290 330 306]"; "Link In/2", "motorEnable", "[260 314 330 330]"; ...
    "Link In/3", "maxVoltage", "[260 338 330 354]"; "Link In/4", "linkFlags", "[260 362 330 378]"; ...
    "Link In/5", "cmdSeq", "[260 386 330 402]"; ...
    "Controller/1", "u", "[595 276 650 292]"; "Controller/2", "status", "[595 300 650 316]"; ...
    "Actuator/1", "uMotor", "[950 118 995 134]"; "Actuator/2", "trip", "[950 142 995 158]"];
for k = 1:size(taps, 1)
    add_block("simulink/Signal Routing/Goto", b(taps(k, 2) + "Tap"), GotoTag=taps(k, 2), ...
        TagVisibility="local", Position=eval(taps(k, 3)), ShowName="off");
    add_line(model, taps(k, 1), taps(k, 2) + "Tap/1", autorouting="smart");
end

%% Wiring
add_line(model, "Sensors/3", "peakGapUsEnd/1", autorouting="smart");
set_param(add_line(model, "Sensors/1", "Controller/1", autorouting="smart"), Name="sensors");
set_param(add_line(model, "Link In/1", "Controller/2", autorouting="smart"), Name="commands");
set_param(add_line(model, "Controller/1", "Actuator/1", autorouting="smart"), Name="u");
set_param(add_line(model, "Controller/2", "Actuator/2", autorouting="smart"), Name="status");
% the voltage the trip let through one step ago, for the observer (FP-108)
add_block("simulink/Discrete/Unit Delay", b("uMotorPrevious"), Position=[120 222 150 248], ...
    SampleTime="P.Ts", InitialCondition="0", ShowName="off");
addFrom(model, "uMotor", "uMotorPrevious/1", [40 227 100 243]);
add_line(model, "uMotorPrevious/1", "Sensors/1", autorouting="smart");
addFrom(model, "failedReads", "Actuator/3", [680 149 740 165]);
addFrom(model, "maxVoltage", "Actuator/4", [680 173 740 189]);
addFrom(model, "motorEnable", "Actuator/5", [680 197 740 213]);
for k = 1:numel(inputs)
    y = 250 + round(130*(k - 0.5)/numel(inputs));   % next to input k of Link Out
    addFrom(model, inputs(k), "Link Out/" + k, [690 y - 5 760 y + 5]);
end

%% Sense -> Decide -> Act, and the link: the areas behind the blocks
areas = {"SENSE: sensors and the PC's commands", [30 40 345 420], ioColour; ...
    "DECIDE: FurutaController (as in simulation)", [360 40 655 420], "[0.85, 0.92, 1.0]"; ...
    "ACT: safety trip and motor driver", [670 40 1005 220], ioColour; ...
    "LINK: telemetry to the PC (rigConsole)", [670 235 1005 420], "[0.86, 0.95, 0.86]"};
for k = 1:size(areas, 1)
    add_block("built-in/Area", b(areas{k, 1}), Position=areas{k, 2}, BackgroundColor=areas{k, 3});
end

note = Simulink.Annotation(model + "/about");
% one-line title; how to operate it is in the header of this file
note.Text = "Hardware harness: FurutaController on the ESP32, run by itself; operated from rigConsole over USB serial";
note.Position = [20 -100 760 -70];
note.HorizontalAlignment = "left";
save_system(model, file);
fprintf("Saved %s\n", file);
end

function addFrom(model, tag, destination, position)
%addFrom A From block reading the Goto tag, wired to destination ("Block/port").
name = tag + "To" + extractBefore(destination, "/");
add_block("simulink/Signal Routing/From", model + "/" + name, GotoTag=tag, Position=position, ShowName="off");
add_line(model, name + "/1", destination, autorouting="smart");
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

function setOutputTypes(path, types)
%setOutputTypes Data types of the outputs of a MATLAB Function block, in port order.
chart = find(sfroot, "-isa", "Stateflow.EMChart", "Path", char(path));
outputs = find(chart, "-isa", "Stateflow.Data", "Scope", "Output");
[~, order] = sort(arrayfun(@(d) d.Port, outputs));
outputs = outputs(order);
for k = 1:numel(outputs)
    outputs(k).DataType = char(types(k));
end
end
