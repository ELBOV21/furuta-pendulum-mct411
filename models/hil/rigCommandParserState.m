function state = rigCommandParserState()
%rigCommandParserState The empty state of rigCommandParse: a 64-byte buffer (4 command frames).
%#codegen
state = struct('buffer', zeros(1, 64, 'uint8'), 'used', 0, 'badFrames', 0);
end
