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
        Frames double = zeros(0, 19)      % one row per frame: see Columns
        Latest struct = struct([])         % the newest frame, fields as Columns
        FramesReceived (1,1) double = 0
        BadFrames (1,1) double = 0         % CRC failures or other types
        LostFrames (1,1) double = 0        % gaps in the board's frame counter
        CommandsSent (1,1) double = 0
        LastFrameTime datetime = NaT
        Recording (1,1) logical = false
    end

    properties (Constant)
        TelemetryColumns = ["seq", "step", "theta0", "theta1", "xHat1", "xHat2", "xHat3", "xHat4", ...
            "uRequest", "u", "uMotor", "mode", "trip", "flags", "law", "gapUs", "failedReads", "overruns", "cmdSeq"]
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
            link.sendCommand();                % "off" first: arms the board's watchdog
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
                "acknowledged", false);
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
% The board's serial port through .NET System.IO.Ports.SerialPort, not MATLAB's serialport:
% on 2026-11-27 the first serialport session left MATLAB stuck in the serial driver (not even
% taskkill ended it), while .NET read 117971 frames in 10 min with none lost or bad
% (rigLinkProbe.ps1). DTR and RTS stay low: on ESP32 boards they drive the reset and boot pins.
NET.addAssembly("System");
sp = System.IO.Ports.SerialPort(char(port), baud, System.IO.Ports.Parity.None, 8, System.IO.Ports.StopBits.One);
sp.DtrEnable = false;
sp.RtsEnable = false;
sp.ReadTimeout = 50;
sp.WriteTimeout = 50;
sp.ReadBufferSize = 1048576;
sp.Open();
sp.DiscardInBuffer();
transport = struct("write", @(b) sp.Write(uint8(b), 0, numel(b)), "read", @() readAvailable(sp), ...
    "close", @() closePort(sp));
end

function bytes = readAvailable(sp)
n = sp.BytesToRead;
if n <= 0
    bytes = uint8.empty(1, 0);
    return
end
buffer = NET.createArray("System.Byte", n);
got = sp.Read(buffer, 0, n);
bytes = uint8(buffer);
bytes = reshape(bytes(1:got), 1, []);
end

function closePort(sp)
if sp.IsOpen
    sp.Close();
end
sp.Dispose();
end
