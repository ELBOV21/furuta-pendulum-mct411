function fig = rigConsole(port, opts)
%rigConsole The window to run the rig: switches, live plots, recording, over the USB serial link (FP-80).
%   rigConsole() opens the console for rigHardware().port; rigConsole("COM4")
%   for another port. Build and load the board first with rigBuild (close
%   the console before building: the download needs the port).
%
%   CONNECT opens the link. The switches always start OFF. Every change is
%   sent at once, and the console repeats the command every 0.1 s: that is
%   the board's heartbeat. While MATLAB is held up (drawing can stall it up
%   to about 1 s), the bridge process repeats MATLAB's last command for up to
%   1 s (rigBridge.ps1, FP-83). If the board hears nothing for 0.5 s (cable
%   out, bridge gone, or MATLAB frozen or closed for over 1 s) it switches
%   MOTOR, ENABLE and SWING-UP off by itself and keeps them off until it
%   receives them off; the console then switches its own controls off too
%   and says so. STOP switches all three off at once. Keep a hand on the
%   12 V switch: it is still the emergency stop.
%
%   RECORD starts a run; pressing it again saves it into data/ under the
%   TEST NAME with the NOTE (saveHardwareRun), where loadHardwareRun and
%   swingUpAttempts read it.
%
%   The display: a status bar (mode, trip with its meaning, link health,
%   clocks), and the last 10 s of the pendulum (with the capture band), the
%   arm (with its target) and the motor voltage (with MAX VOLTAGE), against
%   the time since CONNECT.
%
%   On the right the 3D twin (FurutaTwin, FP-82/83) follows the rig 10 times
%   a second. Its ghost (cyan lines) is the plant model (TwinGhost) run from
%   the board's state with the voltage the board applies; it resyncs to the
%   rig every HORIZON seconds (or on RESYNC), and the line under it gives
%   how far the model drifted from the rig over the last horizon. The line
%   below it counts MATLAB's stalls over 0.4 s since CONNECT: the bridge
%   holds the heartbeat for 1 s, so over 0.7 s it turns orange. VIEW = Off
%   stops the 3D drawing (the plots stay) if it does. VIEW starts Off on the
%   rig (the 3D drawing is what stalls MATLAB most) and on in a replay.
%   rigConsole(Replay="2026-11-28_pid_swingUp_run1.mat") plays a saved run
%   through the console instead of the board (FP-81): the switches are sent
%   nowhere. ReplayStart=40 begins 40 s into the run.

arguments
    port (1,1) string = rigHardware().port
    opts.Replay (1,1) string = ""
    opts.ReplayStart (1,1) double = 0
end

fig = uifigure(Name="Rig console", Position=[60 100 1460 660]);
layout = uigridlayout(fig, [1 3], ColumnWidth={300, '1x', 380});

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
C = consoleColours();
right = uigridlayout(layout, [5 1], RowHeight={44, 22, '1x', '1x', '1x'}, RowSpacing=6);
bar = uigridlayout(right, [1 4], ColumnWidth={'1.2x', '1.6x', '1x', '1.6x'}, Padding=0, ColumnSpacing=6);
modeBadge = badge(bar, "NOT CONNECTED", C.idle);
tripBadge = badge(bar, "TRIP -", C.idle);
linkBadge = badge(bar, "LINK -", C.idle);
clock = uilabel(bar, Text="", FontName="Consolas", FontSize=13, HorizontalAlignment="right");
status = uilabel(right, Text="", FontSize=13, WordWrap="on");
axPendulum = timeAxes(right, "Pendulum from upright (deg)", [-30 30]);
previous = gainSet("rig");                     % the board runs the rig's capture region (params/rigGains.m)
capture = rad2deg(controlRequirements().captureTheta1);
gainSet(previous);
patch(axPendulum, [-1e6 1e6 1e6 -1e6], capture*[-1 -1 1 1], C.band, EdgeColor="none", ...
    FaceAlpha=0.25, DisplayName="capture region");
yline(axPendulum, 0, Color=C.grid, HandleVisibility="off");
pendulumLine = line(axPendulum, NaN, NaN, Color=C.pendulum, LineWidth=1.4, DisplayName="pendulum");
downText = text(axPendulum, 0, 0, "", Units="normalized", Position=[0.5 0.5], HorizontalAlignment="center", ...
    FontSize=14, FontWeight="bold", Color=C.muted);
axArm = timeAxes(right, "Arm (deg)", [-90 90]);
targetLine = line(axArm, NaN, NaN, Color=C.target, LineStyle="--", LineWidth=1.2, DisplayName="target");
armLine = line(axArm, NaN, NaN, Color=C.arm, LineWidth=1.4, DisplayName="arm");
axVolts = timeAxes(right, "Motor voltage (V)", [-12 12]);
limitLines = [line(axVolts, NaN, NaN, Color=C.limit, LineStyle=":", LineWidth=1.2), ...
    line(axVolts, NaN, NaN, Color=C.limit, LineStyle=":", LineWidth=1.2)];
voltsLine = line(axVolts, NaN, NaN, Color=C.volts, LineWidth=1);
xlabel(axVolts, "time since CONNECT (s)");
% the legends in the titles, as coloured words: legend objects were the costliest part of
% each redraw (2026-11-28 profile)
title(axPendulum, sprintf("Pendulum from upright (deg):  %s pendulum  %s capture region", ...
    texColour(C.pendulum), texColour(C.band)), FontWeight="normal", FontSize=12);
title(axArm, sprintf("Arm (deg):  %s arm  %s- - target", texColour(C.arm), texColour(C.target)), ...
    FontWeight="normal", FontSize=12);
title(axVolts, sprintf("Motor voltage (V, 50 ms average):  %s voltage  %s\\cdot\\cdot\\cdot MAX VOLTAGE", ...
    texColour(C.volts), texColour(C.limit)), FontWeight="normal", FontSize=12);
%% far right: the 3D twin and its model ghost (FP-83)
side = uigridlayout(layout, [4 1], RowHeight={'1x', 40, 22, 28}, RowSpacing=4, Padding=[0 10 10 10]);
twinAxes = uiaxes(side);
twin = FurutaTwin(twinAxes);
ghostTwin = FurutaTwin(twinAxes, Ghost=true);
title(twinAxes, "Twin: solid = rig, cyan lines = model", FontWeight="normal", FontSize=12);
twinAxes.Toolbar.Visible = "off";               % drag to turn the view
ghost = TwinGhost();
errorLabel = uilabel(side, Text="model error: -", FontName="Consolas", FontSize=12, WordWrap="on", FontColor=C.muted);
lagLabel = uilabel(side, Text="", FontName="Consolas", FontSize=11, FontColor=C.muted);
ghostRow = uigridlayout(side, [1 4], ColumnWidth={'1x', 80, 60, 70}, Padding=0, ColumnSpacing=6);
% the 3D view costs MATLAB time, and MATLAB keeps the heartbeat: if the heartbeat line warns,
% "Off" stops the twin and leaves the plots (FP-83)
% Off on the rig to begin with: drawing the twin 10 times a second held MATLAB up to 1 s at
% times in replay tests (2026-11-28), and a heartbeat gap over 0.5 s stops the motor
startView = "Off";
if opts.Replay ~= ""
    startView = "Twin + model";
end
view_ = uidropdown(ghostRow, Items=["Twin + model", "Twin only", "Off"], Value=startView, ...
    ValueChangedFcn=@(~, ~) setView());
uilabel(ghostRow, Text="HORIZON (s)", HorizontalAlignment="right");
horizon = uispinner(ghostRow, Limits=[0.05 2], Step=0.05, Value=ghost.Horizon, ...
    ValueChangedFcn=@(~, ~) setHorizon());
uibutton(ghostRow, Text="RESYNC", ButtonPushedFcn=@(~, ~) ghost.resync());
twinTimer = timer(ExecutionMode="fixedSpacing", Period=0.1, BusyMode="drop", TimerFcn=@(~, ~) refreshTwin());
twinLag = NaN;                                  % s from the newest frame's arrival to the twin showing it
fig.UserData = struct(twin=twin, ghostTwin=ghostTwin, ghost=ghost, lag=@currentLag, ...
    link=@currentLink);                         % for the tests: nested, so they see the live values

startStep = NaN;                                % the board's step count when the link opened
connectedAt = NaT;
recordedSince = NaT;
replay = opts.Replay ~= "";
if replay
    portField.Value = "REPLAY";
end

link = RigLink.empty;
linkLostAt = NaT;                             % when the board last switched off on a lost link
% 4 redraws a second: the bridge keeps the heartbeat through MATLAB's stalls up to 1 s (FP-83)
refresher = timer(ExecutionMode="fixedSpacing", Period=0.25, BusyMode="drop", TimerFcn=@(~, ~) refresh());
fig.CloseRequestFcn = @(~, ~) closeConsole();
setControls(false);
setView();                                      % the twin as VIEW starts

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
                if replay
                    link = RigLink(rigReplayTransport(opts.Replay, Start=opts.ReplayStart));
                else
                    link = RigLink(portField.Value);
                end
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
            startStep = NaN;
            connectedAt = datetime("now");
            setControls(true);
            ghost.resync();
            start(refresher);
            if view_.Value ~= "Off"
                start(twinTimer);
            end
        else
            stop(refresher);
            stop(twinTimer);
            if recordButton.Value
                recordButton.Value = false;
                toggleRecording();
            end
            delete(link);                       % sends all off, closes the port
            link = RigLink.empty;
            connectButton.Text = "CONNECT";
            setBadge(modeBadge, "NOT CONNECTED", C.idle);
            setBadge(tripBadge, "TRIP -", C.idle);
            setBadge(linkBadge, "LINK -", C.idle);
            setText(clock, "", C.muted);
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
            recordedSince = datetime("now");
            recordButton.Text = "STOP RECORDING AND SAVE";
            recordButton.BackgroundColor = [1 0.8 0.8];
        else
            run = link.stopRecording();
            recordedSince = NaT;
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
                setText(status, "Saved " + name + sprintf(" (%.0f s, %d frames lost)", run.t(end), run.link.lostFrames), C.good);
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
        setText(clock, clockText(), C.muted);
        setText(errorLabel, ghostText(), C.muted);
        % MATLAB's stalls since CONNECT, by when they began, leaving out the connect itself (the
        % board is off then). The bridge keeps the heartbeat for 1 s of them; over 0.7 s comes close
        late = h.gapLog(h.gapLog(:, 1) - h.gapLog(:, 2) > 3, 2);
        beat = C.muted;
        if any(late > 0.7)
            beat = C.warn;
        end
        setText(lagLabel, sprintf("twin lag %.2f s | stalls > 0.4 s: %d, max %.2f s", ...
            twinLag, numel(late), max([late; 0])), beat);
        if h.age > 1 || isempty(rows)
            setBadge(linkBadge, "LINK LOST", C.bad);
            setText(status, "No data from the board for " + sprintf("%.0f s", min(h.age, 999)) + ...
                ": is it built and loaded (rigBuild), and the port right? The board switches the motor off by itself.", C.bad);
            return
        end
        last = rows(end, :);
        col = @(name) last(RigLink.Columns == name);
        if isnan(startStep)
            startStep = rows(1, 2);
        end
        % status bar
        mode = ControlMode(col("mode"));
        setBadge(modeBadge, upper(string(mode)), C.mode.(string(mode)));
        trip = col("trip");
        if trip == 0
            setBadge(tripBadge, "NO TRIP", C.good);
        else
            setBadge(tripBadge, "TRIP " + trip + ": " + tripMeaning(trip), C.bad);
        end
        if h.lost == 0 && h.bad == 0
            setBadge(linkBadge, "LINK OK", C.good);
        else
            setBadge(linkBadge, sprintf("LINK %d lost %d bad", h.lost, h.bad), C.warn);
        end
        reads = col("failedReads");
        newReads = mod(reads - rows(1, RigLink.Columns == "failedReads"), 65536);   % in the last 10 s
        message = sprintf("frames %d   sensor reads: %d missed (%d in the last 10 s), %d repeated", h.frames, reads, newReads, col("readRetries"));
        colour = C.muted;
        if newReads > 0
            colour = C.warn;
        end
        if replay
            message = "REPLAY of " + opts.Replay + " (the switches are sent nowhere). " + message;
        end
        if h.latched && (string(motor.Value) == "On" || string(enable.Value) == "On")   % Value is char
            motor.Value = "Off";                  % the board switched off: show it, and arm it again
            enable.Value = "Off";
            swing.Value = "Off";
            send();
            linkLostAt = datetime("now");
        end
        if seconds(datetime("now") - linkLostAt) < 15   % keep the warning up long enough to read
            message = "The link was lost, so the board switched MOTOR, ENABLE and SWING-UP off. Switch them on again to continue.";
            colour = C.bad;
        end
        if ~startsWith(status.Text, "Saved ") || seconds(datetime("now") - connectedAt) < 1 || isequal(colour, C.bad)
            setText(status, message, colour);
        end
        % plots: every 10th step (20 Hz), the last 10 s, time since CONNECT
        pick = mod(rows(:, 2), 10) == 0;
        pick(end) = true;                        % always the newest one
        plotted = rows(pick, :);
        Ts = furutaParams().Ts;
        t = (plotted(:, 2) - startStep)*Ts;
        now_ = (last(2) - startStep)*Ts;
        window = [max(0, now_ - 10), max(10, now_)];
        theta1 = rad2deg(wrapToPi(plotted(:, 4)));
        shown = theta1;
        shown(abs(shown) > 45) = NaN;            % hanging or falling: off this scale
        set(pendulumLine, XData=t, YData=shown);
        if abs(theta1(end)) > 45
            downText.String = sprintf("pendulum down (%.0f%s)", theta1(end), char(176));
        else
            downText.String = "";
        end
        set(armLine, XData=t, YData=rad2deg(plotted(:, 3)));
        set(targetLine, XData=window, YData=link.Theta0RefDeg*[1 1]);
        % the 50 ms average: sampled at 20 Hz, the rig's 11 Hz chatter would alias into noise
        volts = movmean(rows(:, RigLink.Columns == "uMotor"), 10);
        set(voltsLine, XData=t, YData=volts(pick));
        limit = min(link.MaxVoltage, furutaParams().uLimit);
        set(limitLines(1), XData=window, YData=[limit limit]);
        set(limitLines(2), XData=window, YData=-[limit limit]);
        for scrolled = [axPendulum, axArm, axVolts]
            scrolled.XLim = window;
        end
    end

    function refreshTwin()
        % 10 times a second: the twin to the newest frame, the ghost through the new frames
        if isempty(link) || ~isvalid(fig)
            return
        end
        rows = link.recent(0.5);
        if isempty(rows)
            return
        end
        last = rows(end, :);
        twin.update(last(3), last(4));
        if view_.Value == "Twin + model"
            ghost.advance(rows);
            [g0, g1] = ghost.angles();
            ghostTwin.update(g0, g1);
        end
        twinLag = seconds(datetime("now") - link.LastFrameTime);
    end

    function lag = currentLag()
        lag = twinLag;
    end

    function l = currentLink()
        l = link;
    end

    function setView()
        ghostTwin.setVisible(view_.Value == "Twin + model");
        ghost.resync();
        if view_.Value == "Off"
            stop(twinTimer);
            twinAxes.Visible = "off";
            twin.setVisible(false);
        else
            twinAxes.Visible = "on";
            twin.setVisible(true);
            if ~isempty(link) && twinTimer.Running == "off"
                start(twinTimer);
            end
        end
    end

    function setHorizon()
        ghost.Horizon = horizon.Value;
        ghost.resync();
    end

    function text_ = ghostText()
        % the model's drift over the last horizon, as the peak angle errors
        if view_.Value ~= "Twin + model"
            text_ = "model ghost off";
            return
        end
        e = rad2deg(ghost.LastHorizonPeak);
        if any(isnan(e))
            text_ = "model error: waiting for the first horizon";
        else
            text_ = sprintf("model error over the last %.2f s: pendulum %.1f%s, arm %.1f%s", ...
                ghost.Horizon, e(2), char(176), e(1), char(176));
        end
    end

    function text_ = clockText()
        text_ = "connected " + mmss(datetime("now") - connectedAt);
        if ~isnat(recordedSince)
            text_ = text_ + "   REC " + mmss(datetime("now") - recordedSince);
        end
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

    function b = badge(parent, text, colour)
        b = uilabel(parent, Text=text, FontSize=14, FontWeight="bold", HorizontalAlignment="center", ...
            FontColor="white", BackgroundColor=colour);
    end

    function setBadge(b, text, colour)
        if b.Text ~= text
            b.Text = text;
        end
        if ~isequal(b.BackgroundColor, colour)
            b.BackgroundColor = colour;
        end
    end

    function made = timeAxes(parent, name, limits)
        made = uiaxes(parent);
        title(made, name, FontWeight="normal", FontSize=12);
        hold(made, "on");
        grid(made, "on");
        made.GridColor = C.grid;
        made.YLim = limits;
        made.XLim = [0 10];
        % drawing is what costs: fixed limits, no mouse interaction, 2 redraws a second (2026-11-27)
        made.XLimMode = "manual";
        made.YLimMode = "manual";
        made.Toolbar.Visible = "off";
        disableDefaultInteractivity(made);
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
            stop([refresher, twinTimer]);
            delete([refresher, twinTimer]);
        catch
        end
        if ~isempty(link)
            delete(link);                       % sends all off first
        end
        delete(fig);
    end
end

function C = consoleColours()
% one palette for the console: status colours and plot colours
C.text = [0.15 0.15 0.15];
C.muted = [0.58 0.58 0.58];   % mid grey: readable in the light and the dark theme
C.good = [0.13 0.55 0.13];
C.warn = [0.85 0.55 0.0];
C.bad = [0.80 0.10 0.10];
C.idle = [0.55 0.55 0.55];
C.mode = struct(Idle=[0.55 0.55 0.55], SwingUp=[0.90 0.55 0.10], Stabilize=[0.13 0.55 0.13], ...
    SafeStop=[0.80 0.10 0.10], Recover=[0.20 0.40 0.85]);
C.pendulum = [0.00 0.45 0.74];
C.arm = [0.85 0.33 0.10];
C.target = [0.30 0.30 0.30];
C.volts = [0.49 0.18 0.56];
C.limit = [0.80 0.10 0.10];
C.band = [0.30 0.75 0.30];   % drawn with alpha: readable in the light and the dark theme
C.grid = [0.80 0.80 0.80];
end

function t = texColour(rgb)
% a TeX colour switch for titles
t = sprintf("\\color[rgb]{%.2f,%.2f,%.2f}", rgb);
end

function text = tripMeaning(code)
% the safety trip's reasons (models/hil/safetyTrip.m)
switch code
    case 1, text = "arm past 120" + char(176);
    case 2, text = "arm too fast";
    case 3, text = "missed sensor reads";
    case 4, text = "voltage pinned";
    otherwise, text = "code " + code;
end
end

function text = mmss(d)
s = max(0, seconds(d));
text = sprintf("%02d:%02d", floor(s/60), floor(mod(s, 60)));
end
