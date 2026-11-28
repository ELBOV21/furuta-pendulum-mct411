function result = rigBridgeHoldTest(port)
%rigBridgeHoldTest Check on the board that the bridge holds the heartbeat through a MATLAB stall (FP-83).
%   result = rigBridgeHoldTest() connects to rigHardware().port with MOTOR,
%   ENABLE and SWING-UP off the whole time, so nothing moves. MATLAB then
%   stops sending (a "stall") for 0.8 s and later for 2.5 s. The board's
%   linkOk flag (telemetry flags bit 0) shows whether it still heard a
%   heartbeat. The bridge holds it for 1 s, so the link should stay up
%   through the 0.8 s stall, and drop about 1.5 s into the 2.5 s one
%   (1 s of bridge plus the board's 0.5 s). It prints what it found.
%   Close the console first: the test needs the port.

arguments
    port (1,1) string = rigHardware().port
end
link = RigLink(port, Timers=false);
cleanup = onCleanup(@() delete(link));
link.Motor = false; link.Enable = false; link.SwingUp = false;
started = tic;
log = zeros(0, 2);                          % [s, linkOk] per frame, by when it was read
    function run(seconds, sending)
        until = toc(started) + seconds;
        nextSend = 0;
        while toc(started) < until
            if sending && toc(started) >= nextSend
                link.sendCommand();
                nextSend = toc(started) + 0.1;
            end
            if sending
                n = link.poll();
                if n > 0
                    f = link.Frames(link.FramesReceived - n + 1:link.FramesReceived, RigLink.Columns == "flags");
                    log = [log; repmat(toc(started), n, 1), double(bitand(f, 1) ~= 0)]; %#ok<AGROW>
                end
            end
            pause(0.01);
        end
    end
run(2, true);   t1 = toc(started);
run(0.8, false);                            % MATLAB "stalls": nothing sent, nothing read
run(1, true);   t2 = toc(started);          % the frames of the stall arrive now
run(2.5, false);
run(1, true);
% frames are read late after a stall; use the board's step count to place them in time
steps = link.Frames(1:link.FramesReceived, 2);
ok = bitand(link.Frames(1:link.FramesReceived, RigLink.Columns == "flags"), 1) ~= 0;
tBoard = (steps - steps(1))*furutaParams().Ts;
result.tBoard = tBoard;
result.linkOk = ok;
result.firstStall = [t1, t1 + 0.8];
result.secondStall = [t2, t2 + 2.5];
log_ = splitlines(string(fileread(fullfile(tempdir, "rigBridge.log"))));
result.bridgeLog = log_(max(1, end - 3):end);
% the link losses, by the board's clock (first frame = 0)
d = diff([true; ok; true]);
down = tBoard(d(1:end-1) == -1);
up = tBoard(min(find(d(2:end) == 1), numel(tBoard)));
result.lost = [down(:), up(:)];
fprintf("MATLAB stalls (PC clock from CONNECT): %.1f-%.1f s and %.1f-%.1f s\n", ...
    result.firstStall, result.secondStall);
fprintf("link lost (board clock): %s\n", strjoin(compose("%.2f-%.2f s", result.lost), ", "));
held = isempty(result.lost) || all(result.lost(:, 1) > result.firstStall(2) + 0.3);
dropped = any(result.lost(:, 1) > result.secondStall(1) + 1.2 & result.lost(:, 1) < result.secondStall(1) + 1.9);
fprintf("0.8 s stall held: %s | 2.5 s stall dropped after about 1.5 s: %s\n", string(held), string(dropped));
disp(result.bridgeLog)
end
