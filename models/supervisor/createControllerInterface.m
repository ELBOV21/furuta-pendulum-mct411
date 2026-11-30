function createControllerInterface()
%createControllerInterface Build FurutaInterface.sldd: the buses of the controller interface.
%   createControllerInterface() (re)creates models/supervisor/FurutaInterface.sldd
%   with the three buses that FurutaController exchanges with a harness. The
%   dictionary is generated: change the buses here, run this function, and
%   commit both files. Every model that uses the buses links the dictionary.
%
%   SensorBus   harness -> controller: the measured angles
%     theta0       rad   arm angle, not wrapped
%     theta1       rad   pendulum angle, zero upright, wrapped to (-pi, pi]
%     dt           s     time since the previous sample: measured on the rig,
%                        whose steps are not exactly P.Ts apart (FP-107); P.Ts
%                        in simulation
%     uMotor       V     voltage on the motor since the previous sample, after
%                        every limit and trip (for the observer, FP-108)
%   CommandBus  harness or dashboard -> controller: what the operator wants
%     enable       -     operator permission; false turns the motor off
%     swingUp      -     allow the swing-up; false only catches near upright
%     law          -     ControlLaw used to balance
%     theta0Ref    rad   arm angle to hold while balancing
%   StatusBus   controller -> harness, logs and dashboard
%     mode         -     ControlMode chosen by the supervisor
%     xHat         rad, rad/s  estimated state [theta0; theta1; dtheta0; dtheta1]
%     uRequest     V     voltage the active law asks for, before the limits
%     saturated    -     uRequest was beyond the voltage limit
%     gateOpen     -     the safety gate lets the voltage through
%   The voltage u (V) leaves the controller on its own port, not in a bus,
%   because it is the one signal the hardware acts on.

file = fullfile(fileparts(mfilename("fullpath")), "FurutaInterface.sldd");
Simulink.data.dictionary.closeAll("FurutaInterface.sldd", "-discard");
if isfile(file)
    delete(file);
end
dictionary = Simulink.data.dictionary.create(file);
section = getSection(dictionary, "Design Data");

addEntry(section, "SensorBus", makeBus("Measured angles and motor voltage, harness to controller", { ...
    "theta0",   "double", 1, "rad", "Arm angle, not wrapped"
    "theta1",   "double", 1, "rad", "Pendulum angle, zero upright, wrapped to (-pi, pi]"
    "dt",       "double", 1, "s",   "Time since the previous sample: measured on the rig, P.Ts in simulation"
    "uMotor",   "double", 1, "V",   "Voltage on the motor since the previous sample, after every limit"}));
addEntry(section, "CommandBus", makeBus("Operator commands to the controller", { ...
    "enable",    "boolean",          1, "", "Operator permission; false turns the motor off"
    "swingUp",   "boolean",          1, "", "Allow the swing-up; false only catches near upright"
    "law",       "Enum: ControlLaw", 1, "", "Balance law used in Stabilize"
    "theta0Ref", "double",           1, "rad", "Arm angle to hold while balancing"}));
addEntry(section, "StatusBus", makeBus("Controller status for logs and the dashboard", { ...
    "mode",      "Enum: ControlMode", 1, "",  "Mode chosen by the supervisor"
    "xHat",      "double",            4, "",  "Estimated state [theta0; theta1; dtheta0; dtheta1], rad and rad/s"
    "uRequest",  "double",            1, "V", "Voltage the active law asks for, before the limits"
    "saturated", "boolean",           1, "",  "uRequest was beyond the voltage limit"
    "gateOpen",  "boolean",           1, "",  "The safety gate lets the voltage through"}));
saveChanges(dictionary);
close(dictionary);
end

function bus = makeBus(description, elements)
bus = Simulink.Bus;
bus.Description = description;
for k = 1:size(elements, 1)
    e = Simulink.BusElement;
    e.Name = elements{k, 1};
    e.DataType = elements{k, 2};
    e.Dimensions = elements{k, 3};
    e.Unit = elements{k, 4};
    e.Description = elements{k, 5};
    bus.Elements(k) = e;
end
end
