function fig = rigConsole(port)
%rigConsole The window to run the rig: switches, live plots, recording, over the USB serial link (FP-80).
%   rigConsole() opens the console for rigHardware().port; rigConsole("COM4")
%   for another port. Build and load the board first with rigBuild (close
%   the console before building: the download needs the port).
%
%   CONNECT opens the link. The switches always start OFF. Every change is
%   sent at once, and the console repeats the command every 0.1 s: that is
%   the board's heartbeat. If the board hears nothing for 0.5 s (cable out,
%   MATLAB frozen or closed) it switches MOTOR, ENABLE and SWING-UP off by
%   itself and keeps them off until it receives them off; the console then
%   switches its own controls off too and says so. STOP switches all three
%   off at once. Keep a hand on the 12 V switch: it is still the emergency
%   stop.
%
%   RECORD starts a run; pressing it again asks for a test name and a note
%   and saves the run into data/ (saveHardwareRun), where loadHardwareRun
%   and swingUpAttempts read it.

arguments
    port (1,1) string = rigHardware().port
end

fig = uifigure(Name="Rig console", Position=[100 100 1100 640]);
layout = uigridlayout(fig, [1 2], ColumnWidth={300, '1x'});

%% left: connection and controls
left = uigridlayout(layout, [16 2], RowHeight=repmat({28}, 1, 16), ColumnWidth={110, '1x'});
uilabel(left, Text="Port");
portField = uieditfield(left, Value=port);
connectButton = uibutton(left, Text="CONNECT", ButtonPushedFcn=@(~, ~) toggleConnection());
connectButton.Layout.Column = [1 2];
stopButton = uibutton(left, Text="STOP", FontSize=22, FontWeight="bold", FontColor="white", ...
    BackgroundColor=[0.85 0 0], ButtonPushedFcn=@(~, ~) stopAll());
stopButton.Layout.Row = [4 5];
stopButton.Layout.Column = [1 2];
motor = labelledSwitch(left, "MOTOR", 6);
enable = labelledSwitch(left, "ENABLE", 7);
swing = labelledSwitch(left, "SWING-UP", 8);
label(left, "LAW", 9);
law = uidropdown(left, Items=["PID", "Pole placement", "LQR"], ItemsData={ControlLaw.Pid, ControlLaw.PolePlacement, ControlLaw.Lqr}, ...
    Value=ControlLaw.Lqr, ValueChangedFcn=@(~, ~) send());
law.Layout.Row = 9;
law.Layout.Column = 2;
label(left, "MAX VOLTAGE (V)", 10);
voltage = uispinner(left, Limits=[0 rigLinkFormat().maxVoltageLimit], Step=0.5, Value=rigHardware().io.maxVoltageStart, ...
    ValueChangedFcn=@(~, ~) send());
voltage.Layout.Row = 10;
voltage.Layout.Column = 2;
label(left, "ARM TARGET (deg)", 11);
target = uispinner(left, Limits=rigLinkFormat().theta0RefLimitDeg*[-1 1], Step=5, Value=0, ValueChangedFcn=@(~, ~) send());
target.Layout.Row = 11;
target.Layout.Column = 2;
label(left, "TEST NAME", 13);
testName = uieditfield(left, Value="swingUp");
testName.Layout.Row = 13;
testName.Layout.Column = 2;
label(left, "NOTE", 14);
note = uieditfield(left, Value="");
note.Layout.Row = 14;
note.Layout.Column = 2;
recordButton = uibutton(left, "state", Text="RECORD", ValueChangedFcn=@(~, ~) toggleRecording());
recordButton.Layout.Row = 15;
recordButton.Layout.Column = [1 2];

%% right: what the rig is doing
right = uigridlayout(layout, [4 1], RowHeight={64, 28, '1x', '1x'});
status = uilabel(right, Text="Not connected", FontSize=18, FontWeight="bold", WordWrap="on");
health = uilabel(right, Text="", FontName="Consolas");
axTheta = uiaxes(right);
title(axTheta, "Angles (deg): pendulum from upright, arm");
pendulumLine = line(axTheta, NaN, NaN, Color=[0 0.45 0.74], LineWidth=1.2, DisplayName="pendulum");
armLine = line(axTheta, NaN, NaN, Color=[0.85 0.33 0.1], DisplayName="arm");
legend(axTheta, Location="northwest");
ylim(axTheta, [-45 45]);
grid(axTheta, "on");
axVolts = uiaxes(right);
title(axVolts, "Voltage (V): to the motor");
voltsLine = line(axVolts, NaN, NaN, Color=[0.3 0.3 0.3]);
ylim(axVolts, [-12 12]);
grid(axVolts, "on");
xlabel(axVolts, "s");
% Drawing is what costs: with 5 redraws a second of 500 points the window took 80 % of a core
% and starved the link (2026-11-27). Fixed limits, no mouse interaction, 2 redraws a second.
for ax = [axTheta, axVolts]
    xlim(ax, [-10 0]);
    ax.XLimMode = "manual";
    ax.YLimMode = "manual";
    ax.Toolbar.Visible = "off";
    disableDefaultInteractivity(ax);
end

link = RigLink.empty;
linkLostAt = NaT;                             % when the board last switched off on a lost link
refresher = timer(ExecutionMode="fixedSpacing", Period=0.5, BusyMode="drop", TimerFcn=@(~, ~) refresh());
fig.CloseRequestFcn = @(~, ~) closeConsole();
setControls(false);

    function label(parent, text, row, bold)
        if nargin < 4
            bold = false;
        end
        l = uilabel(parent, Text=text);
        l.Layout.Row = row;
        if bold
            l.FontWeight = "bold";
        end
    end

    function s = labelledSwitch(parent, name, row)
        label(parent, name, row, true);
        s = uiswitch(parent, Items=["Off", "On"], Value="Off", ValueChangedFcn=@(~, ~) send());
        s.Layout.Row = row;
        s.Layout.Column = 2;
    end

    function toggleConnection()
        if isempty(link)
            try
                link = RigLink(portField.Value);
            catch err
                uialert(fig, err.message, "Could not open " + portField.Value);
                link = RigLink.empty;
                return
            end
            motor.Value = "Off";
            enable.Value = "Off";
            swing.Value = "Off";
            send();
            connectButton.Text = "DISCONNECT";
            setControls(true);
            start(refresher);
        else
            stop(refresher);
            if recordButton.Value
                recordButton.Value = false;
                toggleRecording();
            end
            delete(link);                       % sends all off, closes the port
            link = RigLink.empty;
            connectButton.Text = "CONNECT";
            status.Text = "Not connected";
            setControls(false);
        end
    end

    function send()
        if isempty(link)
            return
        end
        link.Motor = motor.Value == "On";
        link.Enable = enable.Value == "On";
        link.SwingUp = swing.Value == "On";
        link.Law = law.Value;
        link.MaxVoltage = voltage.Value;
        link.Theta0RefDeg = target.Value;
        link.sendCommand();
    end

    function stopAll()
        motor.Value = "Off";
        enable.Value = "Off";
        swing.Value = "Off";
        if ~isempty(link)
            link.stopMotor();
        end
    end

    function toggleRecording()
        if isempty(link)
            recordButton.Value = false;
            return
        end
        if recordButton.Value
            link.startRecording();
            recordButton.Text = "STOP RECORDING AND SAVE";
            recordButton.BackgroundColor = [1 0.8 0.8];
        else
            run = link.stopRecording();
            recordButton.Text = "RECORD";
            recordButton.BackgroundColor = [0.96 0.96 0.96];
            if numel(run.t) < 2
                return
            end
            try
                link.sendCommand();               % a heartbeat on each side of the save,
                file = saveHardwareRun(testName.Value, note.Value, Run=run);
                link.sendCommand();               % which blocks MATLAB's timers
                [~, name] = fileparts(file);
                status.Text = "Saved " + name + sprintf(" (%.0f s, %d frames lost)", run.t(end), run.link.lostFrames);
            catch err
                uialert(fig, err.message, "Could not save the run");
            end
        end
    end

    function refresh()
        if isempty(link) || ~isvalid(fig)
            return
        end
        h = link.health();
        rows = link.recent(10);
        if h.age > 1 || isempty(rows)
            setText(status, "NO DATA from the board for " + sprintf("%.0f s", h.age) + ...
                ": is it built and loaded (rigBuild), and the port right? The board switches the motor off by itself.", [0.85 0 0]);
        else
            last = rows(end, :);
            col = @(name) last(RigLink.Columns == name);
            modeName = string(ControlMode(col("mode")));
            text = "Mode: " + modeName + "   Trip: " + col("trip");
            colour = [0 0 0];
            if h.latched && (string(motor.Value) == "On" || string(enable.Value) == "On")   % Value is char
                motor.Value = "Off";                  % the board switched off: show it, and arm it again
                enable.Value = "Off";
                swing.Value = "Off";
                send();
                linkLostAt = datetime("now");
            end
            if seconds(datetime("now") - linkLostAt) < 15   % keep the warning up long enough to read
                text = "The link was lost, so the board switched MOTOR, ENABLE and SWING-UP off. Switch them on again to continue.";
                colour = [0.85 0 0];
            elseif col("trip") ~= 0
                colour = [0.85 0 0];
            end
            setText(status, text, colour);
            plotted = rows(mod(rows(:, 2), 10) == 0, :);  % every 10th step (20 Hz): the plots stay cheap
            if isempty(plotted)
                plotted = rows(end, :);
            end
            t = (plotted(:, 2) - rows(end, 2))*furutaParams().Ts;
            theta1 = rad2deg(wrapToPi(plotted(:, 4)));
            set(pendulumLine, XData=t, YData=theta1);
            set(armLine, XData=t, YData=rad2deg(plotted(:, 3)));
            set(voltsLine, XData=t, YData=plotted(:, RigLink.Columns == "uMotor"));
        end
        setText(health, sprintf("frames %d   lost %d   bad %d   %s", h.frames, h.lost, h.bad, ...
            string(repmat("RECORDING", 1, link.Recording))), [0 0 0]);
    end

    function setText(box, text, colour)
        % only when it changes: every property set redraws the window
        if box.Text ~= text
            box.Text = text;
        end
        if ~isequal(box.FontColor, colour)
            box.FontColor = colour;
        end
    end

    function setControls(on)
        state = matlab.lang.OnOffSwitchState(on);
        controls = {stopButton, motor, enable, swing, law, voltage, target, recordButton};
        for k = 1:numel(controls)
            controls{k}.Enable = state;
        end
        portField.Editable = ~on;
    end

    function closeConsole()
        try
            stop(refresher);
            delete(refresher);
        catch
        end
        if ~isempty(link)
            delete(link);                       % sends all off first
        end
        delete(fig);
    end
end
