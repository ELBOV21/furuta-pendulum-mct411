function rigBuild()
%rigBuild Build FurutaHardware and load it onto the board, ready for the rig console (FP-80).
%   rigBuild() runs prepareRigBuild (build folder, fresh controller models
%   from params/), then builds the model and loads it onto the ESP32, which
%   starts it at once. The board starts with MOTOR, ENABLE and SWING-UP off
%   and waits for the rig console (rigConsole) to send commands.
%   Close the rig console first: the download needs the COM port.
%   Takes 3 to 10 minutes (longer when every controller model is rebuilt).

model = 'FurutaHardware';
prepareRigBuild();
for name = ["FurutaController", "LqrController", "PidController", "PolePlacementController", "SwingUpController"]
    load_system(name);                % the build expects the referenced models loaded
end
load_system(model);
set_param(0, CurrentSystem=model);    % the pin checks use the current system's board
started = tic;
slbuild(model);
fprintf("rigBuild: built and loaded in %.0f s. Open the console: rigConsole\n", toc(started));
end
