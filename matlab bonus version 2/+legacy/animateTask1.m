function [fig, result, performance, evidence] = animateTask1()
%ANIMATETASK1 Run the validated Task 1 and open its interactive 3D replay.
result = legacy.runTask1(0, true);
performance = [];
evidence = [];
if nargout == 0 || nargout >= 3
    [ok, reasons] = phase5Checks(result, result.playback.config);
    disp(result.metrics);
    if ok
        fprintf('Task 1: PASS\n');
    else
        fprintf('Task 1: FAIL - %s\n', char(strjoin(reasons, ', ')));
    end
    performance = plotTask1(result);
    evidence = plotRunEvidence(result);
end
fig = lanePlaybackViewer(result);
end
