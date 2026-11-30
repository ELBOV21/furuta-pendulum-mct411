classdef SimulatedRigBoard < handle
    %SimulatedRigBoard The board's end of the rig link, in MATLAB, for testing RigLink (FP-80).
    %   It runs the same functions as the FurutaHardware blocks: rigCommandParse
    %   and rigLinkWatchdog on the bytes the PC wrote, rigTelemetryPack for the
    %   frames it sends back. The angles are a slow made-up motion.

    properties (SetAccess = private)
        ToBoard uint8 = uint8.empty(1, 0)
        ToPc uint8 = uint8.empty(1, 0)
        Steps (1,1) double = 0
        Seq (1,1) double = 0
    end

    properties (Access = private)
        Parser
        Watchdog
        Drop (1,1) double = 0
        Corrupt (1,1) double = 0
    end

    methods
        function board = SimulatedRigBoard()
            board.Parser = rigCommandParserState();
            board.Watchdog = rigLinkWatchdogState();
        end

        function t = transport(board)
            t = struct("write", @(b) board.receive(b), "read", @() board.send());
        end

        function step(board, n)
            Ts = furutaParams().Ts;
            for k = 1:n
                chunk = board.ToBoard(1:min(64, end));
                board.ToBoard(1:numel(chunk)) = [];
                [cmd, received, board.Parser] = rigCommandParse([chunk, zeros(1, 64 - numel(chunk), "uint8")], numel(chunk), board.Parser);
                [applied, status, board.Watchdog] = rigLinkWatchdog(cmd, received, board.Watchdog, Ts);
                board.Steps = board.Steps + 1;
                board.Seq = mod(board.Seq + 1, 65536);
                flags = status.linkOk + 2*status.latched + 4*applied.motor + 8*applied.enable + 16*applied.swingUp;
                theta = [0.1*sin(board.Steps*Ts), pi - 0.01*board.Steps*Ts];
                frame = rigTelemetryPack(board.Seq, board.Steps, theta, [theta 0 0], [0 0 0], ...
                    [0 0 flags double(applied.law)], [5000 0 0 0], double(status.cmdSeq));
                if board.Drop > 0
                    board.Drop = board.Drop - 1;
                    continue
                end
                if board.Corrupt > 0
                    board.Corrupt = board.Corrupt - 1;
                    frame(30) = bitxor(frame(30), uint8(255));
                end
                board.ToPc = [board.ToPc, frame];
            end
        end

        function dropNext(board, n)
            board.Drop = n;
        end

        function corruptNext(board, n)
            board.Corrupt = n;
        end
    end

    methods (Access = private)
        function receive(board, bytes)
            board.ToBoard = [board.ToBoard, uint8(bytes(:)')];
        end

        function bytes = send(board)
            bytes = board.ToPc;
            board.ToPc = uint8.empty(1, 0);
        end
    end
end
