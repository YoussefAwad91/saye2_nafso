function rays = cameraRays(pixels, cal)
%CAMERARAYS Axle-frame directions through [column row] pixel coordinates.
% When origin + depth * direction is evaluated, depth is optical-axis depth.
optical = [(pixels - cal.principal) / cal.focal, ones(size(pixels, 1), 1)];
rays = optical * cal.opticalToAxle';
end
