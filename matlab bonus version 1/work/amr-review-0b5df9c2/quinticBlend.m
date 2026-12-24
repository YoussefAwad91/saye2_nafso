function [position, slope, curvature] = quinticBlend(progress)
%QUINTICBLEND Unit quintic and its first two normalized derivatives.
u = min(1, max(0, progress));
position = u^3 * (10 + u * (-15 + 6 * u));
slope = 30 * u^2 * (1 - u)^2;
curvature = 60 * u * (1 - u) * (1 - 2 * u);
end
