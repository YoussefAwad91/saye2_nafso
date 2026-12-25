function [fig, result, performance, evidence] = animateTask2()
%ANIMATETASK2 Run the validated Task 2 and open its interactive 3D replay.
result = legacy.runTask2(true);
performance = [];
evidence = [];
if nargout == 0 || nargout >= 3
    [ok, reasons] = phase5Checks(result, result.playback.config);
    disp(result.metrics);
    if ok
        fprintf('Task 2: PASS\n');
    else
        fprintf('Task 2: FAIL - %s\n', char(strjoin(reasons, ', ')));
    end
    performance = plotTask2(result);
    evidence = plotRunEvidence(result);
end
fig = lanePlaybackViewer(result);
end
