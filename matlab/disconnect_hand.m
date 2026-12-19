function disconnect_hand(s)
% Stop servo signals before releasing the connection.
    writeline(s, "stop");
    pause(0.25);
    configureCallback(s, "off");
    delete(s);
end
