classdef RigLink < handle
    %RigLink The PC end of the rig's serial link: commands out, telemetry in, runs recorded (FP-80).
    %   link = RigLink("COM3") opens the board's USB serial port, sends a
    %   command every 0.1 s (the heartbeat, rigLinkFormat) and reads the
    %   telemetry frames every 20 ms. Set the controls, then they go out with
    %   the next command:
    %     link.Motor = true; link.Enable = true; link.SwingUp = false;
    %     link.Law = ControlLaw.PolePlacement; link.MaxVoltage = 11; link.Theta0RefDeg = 0;
    %   link.stopMotor() switches MOTOR, ENABLE and SWING-UP off and sends it
    %   at once. link.startRecording(), run = link.stopRecording() give a run
    %   in the format of saveHardwareRun (save it with saveHardwareRun(test,
    %   note, Run=run)). link.Latest is the newest frame, link.recent(10) the
    %   last 10 s. delete(link) switches the motor off and closes the port.
    %
    %   The controls start off, whatever the last session did. If the link
    %   drops for 0.5 s the board switches MOTOR, ENABLE and SWING-UP off and
    %   keeps them off until it receives a command with MOTOR and ENABLE off
    %   (rigLinkWatchdog); Latched in the telemetry shows that.
    %
    %   RigLink(transport) with a struct of function handles write(bytes) and
    %   bytes = read() replaces the port, for tests; then call poll() and
    %   sendCommand() yourself (Timers=false).

    properties
        Motor (1,1) logical = false
        Enable (1,1) logical = false
        SwingUp (1,1) logical = false
        Law (1,1) ControlLaw = ControlLaw.Lqr
        MaxVoltage (1,1) double = 4
        Theta0RefDeg (1,1) double = 0
    end

    properties (SetAccess = private)
        Port string = ""
        Frames double = zeros(0, 22)      % one row per frame: see Columns
        Latest struct = struct([])         % the newest frame, fields as Columns
        FramesReceived (1,1) double = 0
        BadFrames (1,1) double = 0         % CRC failures or other types
        LostFrames (1,1) double = 0        % gaps in the board's frame counter
        CommandsSent (1,1) double = 0
        LastFrameTime datetime = NaT
        Recording (1,1) logical = false
        GitCommit string = ""              % asked once when the link opens (see the constructor)
        GitDirty (1,1) logical = false
    end

    properties (Constant)
        TelemetryColumns = ["seq", "step", "theta0", "theta1", "xHat1", "xHat2", "xHat3", "xHat4", ...
            "uRequest", "u", "uMotor", "mode", "trip", "flags", "law", "gapUs", "failedReads", "overruns", "cmdSeq", "readRetries"]
        % the telemetry, plus the arm target and MAX VOLTAGE the board was applying (those of
        % command cmdSeq, looked up on the PC: the board does not send them), for the protocol (FP-87)
        Columns = [RigLink.TelemetryColumns, "theta0RefDeg", "maxVoltage"]
        KeepSeconds = 60                   % frames kept when not recording (12000, inside the 20000 rows)
    end

    properties (Access = private)
        Transport
        Rest uint8 = uint8.empty(1, 0)
        Seq (1,1) double = 0
        CommandOfSeq (256,2) double = zeros(256, 2)   % [arm target (deg), MAX VOLTAGE (V)] sent with each command number
        RecordStart (1,1) double = NaN     % row of Frames where recording started
        RxTimer
        TxTimer
        Used (1,1) double = 0              % rows of Frames in use
        LastSend uint64 = uint64.empty     % tic of the last command sent
        MaxGap (1,1) double = 0            % s, the longest time between two commands (the heartbeat)
        LongGaps (1,1) double = 0          % gaps over 0.4 s: near the board's 0.5 s watchdog
        Opened uint64 = uint64.empty       % tic of the connect
        GapLog (:,2) double = zeros(0, 2)  % [s since connect, gap (s)] of each gap over 0.4 s
    end

    methods
        function link = RigLink(port, opts)
            arguments
                port = rigHardware().port
                opts.Timers (1,1) logical = true
            end
            F = rigLinkFormat();
            if isstruct(port)
                link.Transport = port;
                link.Port = "test";
            else
                link.Port = string(port);
                link.Transport = openPort(link.Port, F.baud);
            end
            link.Frames = zeros(20000, numel(RigLink.Columns));
            % git once, now, while the motor is off: each call blocks MATLAB about 0.27 s, and
            % saving a run with two of them (0.74 s) stopped the heartbeat long enough for the
            % board to switch off while balancing (2026-11-28)
            root = currentProject().RootFolder;
            [~, commit] = system("git -C """ + root + """ rev-parse --short HEAD");
            [~, changes] = system("git -C """ + root + """ status --porcelain --untracked-files=no");
            link.GitCommit = strtrim(string(commit));
            link.GitDirty = strtrim(changes) ~= "";
            link.sendCommand();                % "off" first: arms the board's watchdog
            link.Opened = tic;
            if opts.Timers
                link.RxTimer = timer(ExecutionMode="fixedSpacing", Period=0.05, BusyMode="drop", ...
                    TimerFcn=@(~, ~) link.poll(), Name="RigLink rx");
                link.TxTimer = timer(ExecutionMode="fixedRate", Period=F.commandPeriod, BusyMode="drop", ...
                    TimerFcn=@(~, ~) link.sendCommand(), Name="RigLink tx");
                start(link.RxTimer);
                start(link.TxTimer);
            end
        end

        function delete(link)
            try
                link.stopMotor();
            catch
            end
            for t = [link.RxTimer, link.TxTimer]
                if ~isempty(t) && isvalid(t)
                    stop(t);
                    delete(t);
                end
            end
            if isstruct(link.Transport) && isfield(link.Transport, "close")
                link.Transport.close();
            end
        end

        function sendCommand(link)
            % The current controls, as one command frame.
            link.Seq = mod(link.Seq + 1, 256);
            link.CommandOfSeq(link.Seq + 1, :) = [link.Theta0RefDeg, link.MaxVoltage];
            frame = rigCommandPack(link.Seq, link.Motor, link.Enable, link.SwingUp, link.Law, ...
                link.MaxVoltage, link.Theta0RefDeg);
            link.Transport.write(frame);
            link.CommandsSent = link.CommandsSent + 1;
            if ~isempty(link.LastSend)                % how well MATLAB keeps the heartbeat (FP-83)
                gap = toc(link.LastSend);
                link.MaxGap = max(link.MaxGap, gap);
                if gap > 0.4
                    link.LongGaps = link.LongGaps + 1;
                    link.GapLog(end + 1, :) = [toc(link.Opened), gap];
                end
            end
            link.LastSend = tic;
        end

        function stopMotor(link)
            link.Motor = false;
            link.Enable = false;
            link.SwingUp = false;
            link.sendCommand();
        end

        function n = poll(link)
            % Read what arrived, decode it, append it. Returns the number of new frames.
            bytes = link.Transport.read();
            [rows, link.Rest, bad] = rigTelemetryParse([link.Rest, uint8(bytes(:)')]);
            link.BadFrames = link.BadFrames + bad;
            n = size(rows, 1);
            if n == 0
                return
            end
            if link.Used > 0
                gaps = mod(diff([link.Frames(link.Used, 1); rows(:, 1)]), 65536) - 1;
            else
                gaps = mod(diff(rows(:, 1)), 65536) - 1;
            end
            link.LostFrames = link.LostFrames + sum(max(gaps, 0));
            rows = [rows, link.CommandOfSeq(rows(:, RigLink.TelemetryColumns == "cmdSeq") + 1, :)];
            link.append(rows);
            link.FramesReceived = link.FramesReceived + n;
            link.LastFrameTime = datetime("now");
            link.Latest = cell2struct(num2cell(rows(end, :)), cellstr(RigLink.Columns), 2);
        end

        function startRecording(link)
            link.RecordStart = link.Used + 1;
            link.Recording = true;
        end

        function run = stopRecording(link)
            % The frames since startRecording, as a run (saveHardwareRun's format).
            link.Recording = false;
            rows = link.Frames(link.RecordStart:link.Used, :);
            link.RecordStart = NaN;
            run = RigLink.toRun(rows, link.Port);
            run.gitCommit = link.GitCommit;
            run.gitDirty = link.GitDirty;
            run.link = struct("framesReceived", size(rows, 1), "lostFrames", ...
                sum(max(mod(diff(rows(:, 1)), 65536) - 1, 0)), "badFrames", link.BadFrames);
        end

        function rows = recent(link, seconds)
            % The frames of the last `seconds` (by the board's step count), one row each.
            if link.Used == 0
                rows = zeros(0, numel(RigLink.Columns));
                return
            end
            Ts = furutaParams().Ts;
            steps = link.Frames(1:link.Used, 2);
            rows = link.Frames(find(steps >= steps(end) - seconds/Ts, 1):link.Used, :);
        end

        function s = health(link)
            % Link statistics and the board's state, for the console.
            s = struct("frames", link.FramesReceived, "bad", link.BadFrames, "lost", link.LostFrames, ...
                "age", seconds(datetime("now") - link.LastFrameTime), "linkOk", false, "latched", true, ...
                "acknowledged", false, "maxGap", link.MaxGap, "longGaps", link.LongGaps, "gapLog", link.GapLog);
            if ~isempty(link.Latest)
                f = link.Latest.flags;
                s.linkOk = bitand(f, 1) ~= 0;
                s.latched = bitand(f, 2) ~= 0;
                s.acknowledged = link.Latest.cmdSeq ~= 0;
            end
        end
    end

    methods (Access = private)
        function append(link, rows)
            n = size(rows, 1);
            if link.Used + n > size(link.Frames, 1)
                if link.Recording
                    link.Frames = [link.Frames; zeros(max(n, 20000), size(link.Frames, 2))];   % grow
                else
                    keep = round(RigLink.KeepSeconds/furutaParams().Ts);           % drop the oldest
                    first = max(1, link.Used - keep + 1);
                    link.Frames(1:link.Used - first + 1, :) = link.Frames(first:link.Used, :);
                    link.Used = link.Used - first + 1;
                    if link.Used + n > size(link.Frames, 1)
                        link.Frames = [link.Frames; zeros(n, size(link.Frames, 2))];
                    end
                end
            end
            link.Frames(link.Used + 1:link.Used + n, :) = rows;
            link.Used = link.Used + n;
        end
    end

    methods (Static)
        function run = toRun(rows, source)
            % Frames (rows of RigLink.Columns) as a run in saveHardwareRun's format.
            arguments
                rows double
                source (1,1) string = "rig link"
            end
            col = @(name) rows(:, RigLink.Columns == name);
            Ts = furutaParams().Ts;
            step = col("step");
            run.t = (step - step(1))*Ts;
            run.Ts = Ts;
            run.theta0 = col("theta0");
            run.theta1 = col("theta1");
            run.xHat = rows(:, startsWith(RigLink.Columns, "xHat"));
            run.u = col("u");
            run.uRequest = col("uRequest");
            run.mode = col("mode");
            flags = col("flags");
            run.saturated = double(bitand(flags, 32) ~= 0);
            run.gateOpen = double(bitand(flags, 64) ~= 0);
            run.gapUs = col("gapUs");
            run.uMotor = col("uMotor");
            run.trip = col("trip");
            run.theta0Ref = deg2rad(col("theta0RefDeg"));   % the arm target applied at each step
            run.maxVoltage = col("maxVoltage");             % the MAX VOLTAGE applied at each step
            failed = col("failedReads");
            late = col("overruns");
            run.failedReads = failed(end);
            run.missedReads = failed;                       % the board's missed-read count at each step (FP-74)
            run.readRetries = col("readRetries");           % reads made again in the same step, counted the same way
            run.linkOk = bitand(flags, 1) ~= 0;             % the board heard a command in the last 0.5 s
            run.linkLatched = bitand(flags, 2) ~= 0;        % switched off on a lost link, until MOTOR and ENABLE are off
            run.motorOn = bitand(flags, 4) ~= 0;            % the MOTOR and ENABLE switches the board applied
            run.enableOn = bitand(flags, 8) ~= 0;
            gaps = run.gapUs(min(3, end):end);
            run.peakGapUs = max([gaps; 0]);
            run.overruns = late(end);
            law = col("law");
            law = law(ismember(law, [1 2 3]));
            run.controlLaw = ControlLaw.Lqr;
            if ~isempty(law)
                run.controlLaw = ControlLaw(mode(law));   % the law used most
            end
            run.source = source;
        end
    end
end

function transport = openPort(port, baud)
% The board's serial port lives in a helper process, rigBridge.ps1, which copies the bytes to
% and from MATLAB over TCP on the loopback (FP-80). Inside MATLAB there is only tcpclient
% (base MATLAB). The helper ends, freeing the port, as soon as this connection closes.
% History: MATLAB's serialport left MATLAB stuck in the serial driver (2026-11-27); .NET
% System.IO.Ports inside MATLAB, read from timers, crashed MATLAB twice (access violations,
% 2026-11-28); the same .NET code in its own process ran 10 min with no frame lost or bad.
bridgePort = 47001;
script = fullfile(fileparts(mfilename("fullpath")), "rigBridge.ps1");
logFile = fullfile(tempdir, "rigBridge.log");
system(sprintf(['start "" /min powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden ' ...
    '-File "%s" -Port %s -Baud %d -BridgePort %d -Log "%s"'], script, port, baud, bridgePort, logFile));
started = tic;
t = [];
while isempty(t)
    try
        t = tcpclient("127.0.0.1", bridgePort, Timeout=1, ConnectTimeout=1);
    catch
        if toc(started) > 8
            error("RigLink:noBridge", "Could not reach rigBridge in 8 s. Is %s free (console closed, " + ...
                "no build running)? The helper's log: %s", port, logFile);
        end
        pause(0.2);
    end
end
started = tic;
while t.NumBytesAvailable == 0
    if toc(started) > 4
        clear t
        error("RigLink:noData", "rigBridge is running but the board sends nothing: is the board loaded " + ...
            "(rigBuild) and powered? The helper's log: %s", logFile);
    end
    pause(0.1);
end
transport = struct("write", @(b) write(t, uint8(b)), "read", @() readAvailable(t), ...
    "close", @() closeBridge(t));
end

function bytes = readAvailable(t)
n = t.NumBytesAvailable;
if n <= 0
    bytes = uint8.empty(1, 0);
    return
end
bytes = reshape(read(t, n, "uint8"), 1, []);
end

function closeBridge(t)
% closing the connection makes the helper close the port and end
delete(t);
end
