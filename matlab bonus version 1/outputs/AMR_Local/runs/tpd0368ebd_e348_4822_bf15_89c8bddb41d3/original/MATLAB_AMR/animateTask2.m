function [fig, result] = animateTask2()
%ANIMATETASK2 Run the validated Task 2 and open its interactive 3D replay.
result = runTask2(true);
fig = lanePlaybackViewer(result);
end
