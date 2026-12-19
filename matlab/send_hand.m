function send_hand(s, command)
% Send a firmware command. Keep connection alive between movement commands.
    arguments
        s
        command (1,1) string
    end
    writeline(s, command);
end
