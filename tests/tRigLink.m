classdef tRigLink < matlab.unittest.TestCase
    %tRigLink The rig's serial link: frames, parsers, the heartbeat watchdog, and the PC session (FP-80).
    %   The board's functions (rigCommandParse, rigLinkWatchdog,
    %   rigTelemetryPack) are run here as a simulated board, so RigLink can be
    %   tested end to end without the rig.

    properties
        Ts
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.Ts = furutaParams().Ts;
        end
    end

    %% Frames and parsers
    methods (Test)
        function recordsMissedReadsAndTheLinkAtEachStep(testCase)
            % a recorded run says when a read was missed and when the link was lost, not only how many (FP-74)
            c = RigLink.Columns;
            rows = zeros(6, numel(c));
            rows(:, c == "step") = (101:106)';
            rows(:, c == "law") = 3;
            rows(:, c == "failedReads") = [4 4 5 6 6 6]';
            rows(:, c == "flags") = [13 13 13 12 2 1]';      % link, latched, MOTOR and ENABLE: bits 1, 2, 4, 8
            run = RigLink.toRun(rows);
            testCase.verifyEqual(run.missedReads, [4 4 5 6 6 6]');
            testCase.verifyEqual(run.failedReads, 6);
            testCase.verifyEqual(run.linkOk, logical([1 1 1 0 0 1]'));
            testCase.verifyEqual(run.linkLatched, logical([0 0 0 0 1 0]'));
            testCase.verifyEqual(run.motorOn, logical([1 1 1 1 0 0]'));
            testCase.verifyEqual(run.enableOn, logical([1 1 1 1 0 0]'));
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            run.gitCommit = "test";
            run.gitDirty = false;
            file = saveHardwareRun("steplog", "", Run=run, Folder=folder);
            out = loadHardwareRun(file, Window=[0.005 1]);
            testCase.verifyEqual(out.hardware.missedReads, [4 5 6 6 6]');
            testCase.verifyEqual(out.hardware.linkOk, logical([1 1 0 0 1]'));
        end

        function crcCheckValue(testCase)
            testCase.verifyEqual(rigCrc16(uint8('123456789')), uint16(hex2dec("29B1")));
        end

        function crcOfRowsMatchesTheBoardsCrc(testCase)
            % the PC's table-driven, vectorised CRC gives the board's bit-by-bit one
            rng(80);
            B = uint8(randi([0 255], 50, 54));
            expected = arrayfun(@(k) rigCrc16(B(k, :)), (1:50)');
            testCase.verifyEqual(rigCrc16Rows(B), expected);
        end

        function decodingIsFastEnough(testCase)
            % 2 s of telemetry (400 frames) must decode in well under 2 s, or the console starves MATLAB
            f = rigTelemetryPack(1, 1, [0 0], zeros(1, 4), [0 0 0], [0 0 0 0], [0 0 0 0], 0);
            stream = repmat(f, 1, 400);
            started = tic;
            frames = rigTelemetryParse(stream);
            testCase.verifySize(frames, [400 numel(RigLink.TelemetryColumns)]);
            testCase.verifyLessThan(toc(started), 0.2);
        end

        function frameSizes(testCase)
            F = rigLinkFormat();
            testCase.verifyNumElements(rigTelemetryPack(0, 0, [0 0], zeros(1, 4), [0 0 0], [0 0 0 0], [0 0 0 0], 0), F.telemetryBytes);
            testCase.verifyNumElements(rigCommandPack(0, false, false, false, 3, 0, 0), F.commandBytes);
        end

        function telemetryRoundTrip(testCase)
            f = rigTelemetryPack(65535, 123456, [0.25 -3.1], [0.25 -3.1 1.5 -7], [9.5 -10 4], [4 2 127 2], [6400 7 9000 321], 200);
            T = rigTelemetryParse(f);
            testCase.verifySize(T, [1 numel(RigLink.TelemetryColumns)]);
            col = @(names) T(arrayfun(@(n) find(RigLink.Columns == n), names));
            testCase.verifyEqual(col(["seq" "step" "mode" "trip" "flags" "law" "gapUs" "failedReads" "overruns" "cmdSeq" "readRetries"]), ...
                [65535 123456 4 2 127 2 6400 7 9000 200 321]);
            testCase.verifyEqual(col(["theta0" "theta1" "xHat1" "xHat2" "xHat3" "xHat4" "uRequest" "u" "uMotor"]), ...
                double(single([0.25 -3.1 0.25 -3.1 1.5 -7 9.5 -10 4])));
        end

        function telemetryReaderResyncsAndKeepsPartialFrames(testCase)
            f = @(k) rigTelemetryPack(k, k, [0 0], zeros(1, 4), [0 0 0], [0 0 0 0], [0 0 0 0], 0);
            bad = f(2);
            bad(20) = bitxor(bad(20), uint8(1));          % one flipped bit
            stream = [uint8([7 165 165 90 1]), f(1), bad, f(3), f(4)];
            [T1, rest, nBad] = rigTelemetryParse(stream(1:100));
            [T2, rest] = rigTelemetryParse([rest, stream(101:end)]);
            testCase.verifyEqual([T1(:, 1); T2(:, 1)]', [1 3 4]);
            testCase.verifyEqual(nBad, 1);
            testCase.verifyEmpty(rest);
        end

        function commandRoundTripAcrossSteps(testCase)
            c = rigCommandPack(77, true, true, false, ControlLaw.PolePlacement, 11, -12.5);
            stream = [uint8([0 165 90 9]), c, c];         % noise, a false sync, two frames
            s = rigCommandParserState();
            got = 0;
            for k = 1:5:numel(stream)                       % 5 bytes per step
                chunk = stream(k:min(k + 4, end));
                [cmd, received, s] = rigCommandParse([chunk, zeros(1, 5 - numel(chunk), "uint8")], numel(chunk), s);
                if received
                    got = got + 1;
                    testCase.verifyEqual([double(cmd.seq), cmd.motor, cmd.enable, cmd.swingUp, double(cmd.law), cmd.maxVoltage, cmd.theta0RefDeg], ...
                        [77 1 1 0 2 11 -12.5]);
                end
            end
            testCase.verifyEqual(got, 2);
            testCase.verifyEqual(s.badFrames, 1, "the false sync A5 5A 09 counts as one bad frame");
        end
    end

    %% The heartbeat watchdog
    methods (Test)
        function startsLatchedUntilTheOperatorSwitchesOff(testCase)
            [a, st] = testCase.watch({{true, true}, 5});      % MOTOR and ENABLE on from the start
            testCase.verifyEqual(a.motor, 0);
            testCase.verifyTrue(st.latched);
            [a, st] = testCase.watch({{false, false}, 1; {true, true}, 1});
            testCase.verifyEqual(a.motor, 1);
            testCase.verifyTrue(a.enable);
            testCase.verifyFalse(st.latched);
        end

        function lostLinkSwitchesOffAndStaysOff(testCase)
            F = rigLinkFormat();
            quiet = round(F.timeout/testCase.Ts) + 1;          % just over 0.5 s without a command
            [a, st] = testCase.watch({{false, false}, 1; {true, true}, 1; "none", quiet - 2});
            testCase.verifyEqual(a.motor, 1, "still within the timeout");
            [a, st] = testCase.watch({{false, false}, 1; {true, true}, 1; "none", quiet});
            testCase.verifyEqual(a.motor, 0);
            testCase.verifyFalse(st.linkOk);
            [a, st] = testCase.watch({{false, false}, 1; {true, true}, 1; "none", quiet; {true, true}, 20});
            testCase.verifyEqual(a.motor, 0, "back, but still asking for MOTOR on: stays off");
            testCase.verifyTrue(st.linkOk);
            testCase.verifyTrue(st.latched);
            [a, st] = testCase.watch({{false, false}, 1; {true, true}, 1; "none", quiet; {false, false}, 1; {true, true}, 1});
            testCase.verifyEqual(a.motor, 1, "switched off and on again by the operator");
            testCase.verifyFalse(st.latched);
        end

        function commandsAreClamped(testCase)
            F = rigLinkFormat();
            s = rigCommandParserState();
            w = rigLinkWatchdogState();
            [cmd, r, s] = rigCommandParse(rigCommandPack(1, false, false, false, 9, 50, 90), 16, s); %#ok<ASGLU>
            [a, ~, w] = rigLinkWatchdog(cmd, r, w, testCase.Ts); %#ok<ASGLU>
            testCase.verifyEqual(a.maxVoltage, F.maxVoltageLimit);
            testCase.verifyEqual(a.theta0Ref, deg2rad(F.theta0RefLimitDeg), AbsTol=1e-12);
            testCase.verifyEqual(a.law, uint8(3), "an unknown law keeps the previous (LQR)");
        end
    end

    %% The PC session against a simulated board
    methods (Test)
        function sessionSendsOffFirstAndReadsTelemetry(testCase)
            board = SimulatedRigBoard();
            link = RigLink(board.transport(), Timers=false);
            testCase.addTeardown(@() delete(link));
            board.step(10);
            link.poll();
            testCase.verifyEqual(link.FramesReceived, 10);
            h = link.health();
            testCase.verifyTrue(h.linkOk);
            testCase.verifyFalse(h.latched, "the first command was all off, so the board is armed");
            link.Motor = true;
            link.Enable = true;
            link.sendCommand();
            board.step(2);
            link.poll();
            testCase.verifyEqual(bitand(link.Latest.flags, 4 + 8), 12, "MOTOR and ENABLE applied");
            link.stopMotor();
            board.step(1);
            link.poll();
            testCase.verifyEqual(bitand(link.Latest.flags, 4 + 8), 0);
        end

        function sessionCountsLostAndBadFrames(testCase)
            board = SimulatedRigBoard();
            link = RigLink(board.transport(), Timers=false);
            testCase.addTeardown(@() delete(link));
            board.step(5);
            board.dropNext(3);                 % three frames never arrive
            board.step(5);
            board.corruptNext(1);              % one arrives damaged
            board.step(5);
            link.poll();
            testCase.verifyEqual(link.FramesReceived, 11);
            testCase.verifyEqual(link.LostFrames, 4);
            testCase.verifyEqual(link.BadFrames, 1);
        end

        function recordedRunLoadsLikeAHardwareRun(testCase)
            board = SimulatedRigBoard();
            link = RigLink(board.transport(), Timers=false);
            testCase.addTeardown(@() delete(link));
            board.step(5);
            link.poll();
            link.startRecording();
            board.step(400);
            link.poll();
            run = link.stopRecording();
            testCase.verifySize(run.xHat, [400 4]);
            testCase.verifyEqual(run.t(end), 399*testCase.Ts, AbsTol=1e-12);
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            file = saveHardwareRun("linktest", "simulated board", Run=run, Folder=folder);
            out = loadHardwareRun(file);
            testCase.verifyEqual(numel(out.t), 400);
            testCase.verifyEqual(out.settings.plant, "hardware");
        end
    end

    methods (Test)
        function recordedRunHasTheAppliedArmTarget(testCase)
            % the step test of docs/test-protocol.md needs the target each frame was run with
            board = SimulatedRigBoard();
            link = RigLink(board.transport(), Timers=false);
            testCase.addTeardown(@() delete(link));
            link.startRecording();
            board.step(50);
            link.Theta0RefDeg = 20;
            link.sendCommand();
            board.step(50);
            link.poll();
            run = link.stopRecording();
            testCase.verifyEqual(run.theta0Ref(1), 0);
            testCase.verifyEqual(run.theta0Ref(end), deg2rad(20), AbsTol=1e-12);
            first = find(run.theta0Ref > 0, 1);
            testCase.verifyEqual(first, 51, "the target applies from the first frame of the step after the command");
        end
    end

    methods
        function [applied, status] = watch(testCase, steps)
            % Run the watchdog over steps {{motor, enable}, n; "none", n; ...}.
            s = rigCommandParserState();
            w = rigLinkWatchdogState();
            seq = 0;
            for k = 1:size(steps, 1)
                for j = 1:steps{k, 2}
                    if isstring(steps{k, 1})
                        [cmd, r, s] = rigCommandParse(zeros(1, 16, "uint8"), 0, s);
                    else
                        seq = seq + 1;
                        c = rigCommandPack(seq, steps{k, 1}{1}, steps{k, 1}{2}, false, 3, 4, 0);
                        [cmd, r, s] = rigCommandParse(c, 16, s);
                    end
                    [applied, status, w] = rigLinkWatchdog(cmd, r, w, testCase.Ts);
                end
            end
        end
    end
end
