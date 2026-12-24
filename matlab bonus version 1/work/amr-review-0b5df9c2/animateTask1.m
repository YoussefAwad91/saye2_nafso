function [fig, result] = animateTask1()
%ANIMATETASK1 Run the validated Task 1 and open its interactive 3D replay.
result = runTask1(0, true);
fig = lanePlaybackViewer(result);
end
