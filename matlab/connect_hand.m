function s = connect_hand(port)
% Open the Arduino serial connection using the same firmware command protocol.
% Example: s = connect_hand("/dev/ttyACM0");
    s = serialport(port, 9600, "Timeout", 1);
    configureTerminator(s, "LF");
    configureCallback(s, "terminator", @printLine);
    pause(2.5);
end

function printLine(s, ~)
    disp(readline(s));
end
