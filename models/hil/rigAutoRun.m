function rigAutoRun(steps)
%rigAutoRun Run a list of rigAuto steps from a one-shot timer, logging progress to a file.
%   rigAutoRun({{"connect"}, {"catch", ControlLaw.Lqr}, {"hold", 35}, {"step"}, ...}) returns at
%   once; the steps (see rigAuto) run one after another from a one-shot timer, in MATLAB's
%   event loop, so the call that starts them does not stay busy for minutes (long evaluations
%   with the link's work going on crashed MATLAB's live execution engine, 2026-11-28).
%   {"pause", s} switches ENABLE and SWING-UP off for s seconds (the pendulum falls).
%   Progress goes to tempdir/rigAuto.log, one line per step. A step that fails (safety stop,
%   timeout) ends the list and switches the rig off.
%   Example, the 2026-11-28 session for one law (about 3.5 min):
%     rigAutoRun({{"connect"}, {"catch", ControlLaw.Lqr}, {"hold", 35}, {"step"}, {"step"}, ...
%         {"step"}, {"swingUps", 12}})
logFile = fullfile(tempdir, "rigAuto.log");
fid = fopen(logFile, "a"); fprintf(fid, "%s START %d steps\n", string(datetime("now", Format="HH:mm:ss")), numel(steps)); fclose(fid);
t = timer(StartDelay=0.2, TimerFcn=@(tm, ~) runAll(tm, steps, logFile), Name="rigAutoRun");
start(t);
end

function runAll(tm, steps, logFile)
for k = 1:numel(steps)
    s = steps{k};
    try
        if s{1} == "pause"
            global L %#ok<GVMIS,TLEV> the link of rigAuto
            L.Enable = false; L.SwingUp = false; L.sendCommand();
            t0 = tic; while toc(t0) < s{2}, pause(0.05); end
            msg = sprintf("paused %g s (ENABLE off)", s{2});
        else
            msg = rigAuto(s{:});
        end
        note(logFile, sprintf("step %d/%d %s: %s", k, numel(steps), s{1}, msg));
    catch err
        note(logFile, sprintf("step %d/%d %s FAILED: %s", k, numel(steps), s{1}, err.message));
        try
            rigAuto("off");
        catch
        end
        break
    end
end
note(logFile, "END");
delete(tm);
end

function note(logFile, message)
fid = fopen(logFile, "a");
fprintf(fid, "%s %s\n", string(datetime("now", Format="HH:mm:ss")), message);
fclose(fid);
end
