function rigBuild(opts)
%rigBuild Build FurutaHardware and load it onto the board, ready for the rig console (FP-80).
%   rigBuild() runs prepareRigBuild (build folder, fresh controller models
%   with the rig's values, gainSet "rig"), then builds the model and loads
%   it onto the ESP32, which starts it at once. The board starts with MOTOR,
%   ENABLE and SWING-UP off and waits for the rig console (rigConsole).
%   Afterwards gainSet goes back to "design" and the controller models are
%   reloaded with it, so simulations in this session use the design again.
%   Close the rig console first: the download needs the COM port.
%   rigBuild(Observer=true) builds the state observer in for the balance laws
%   (observerStep, FP-108); the default build uses the filtered velocities.
%   Takes 3 to 10 minutes (longer when every controller model is rebuilt).

arguments
    opts.Observer (1,1) logical = false
end
model = 'FurutaHardware';
controllers = ["FurutaController", "LqrController", "PidController", "PolePlacementController", "SwingUpController"];
restore = onCleanup(@() backToDesign(controllers));
observerChoice(opts.Observer);
prepareRigBuild();
for name = controllers
    load_system(name);                % the build expects the referenced models loaded
end
load_system(model);
set_param(0, CurrentSystem=model);    % the pin checks use the current system's board
started = tic;
slbuild(model);
fprintf("rigBuild: built and loaded in %.0f s, with the rig's values. Open the console: rigConsole\n", toc(started));
end

function backToDesign(controllers)
gainSet("design");
observerChoice(false);
for name = controllers
    if bdIsLoaded(name)
        ws = get_param(name, "ModelWorkspace");
        ws.reload;
        set_param(name, Dirty="off");   % reloading values is not an edit
    end
end
end
