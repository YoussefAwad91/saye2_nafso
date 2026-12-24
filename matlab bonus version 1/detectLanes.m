function lanes = detectLanes(image, cal, settings)
%DETECTLANES Estimate lanes from a grayscale image, calibration and scan settings.
% Positive offset means the rear axle is left of the lane center at axle x=0.
% Positive heading error means that the lane points left of the robot heading.
validateattributes(image, {'uint8'}, {'2d', 'size', cal.imageSize});
empty = struct('available', false, 'lateralOffset', NaN, 'headingError', NaN, ...
    'confidence', 0, 'pixels', zeros(0, 2), 'ground', zeros(0, 2));
lanes = struct('current', empty, 'left', empty, 'right', empty);
height = cal.imageSize(1);
width = cal.imageSize(2);
minSeparation = max(2 * settings.minRunPixels, floor(width * settings.minSeparationFraction));
maxSeparation = width * settings.maxPairFraction;
maxRun = max(settings.minRunPixels, floor(width * settings.maxRunFraction));
widthLimits = settings.nominalWidth * settings.widthFactors;
firstRow = floor(height * settings.roiTopFraction) + 1;
dark = image <= settings.blackThreshold;
tracks = struct('pixels', {}, 'ground', {});

for row = firstRow:height
    edges = diff([false, dark(row, :), false]);
    starts = find(edges == 1);
    stops = find(edges == -1) - 1;
    runWidths = stops - starts + 1;
    centers = (starts + stops) / 2;
    centers = centers(runWidths >= settings.minRunPixels & runWidths <= maxRun);
    separations = diff(centers);
    pairs = find(separations >= minSeparation & separations <= maxSeparation);
    if isempty(pairs)
        continue
    end

    points = groundPoints(centers, row, cal);
    leftPoints = points(pairs, :);
    rightPoints = points(pairs + 1, :);
    widths = vecnorm(leftPoints - rightPoints, 2, 2);
    accepted = widths >= widthLimits(1) & widths <= widthLimits(2);
    centerPixels = (centers(pairs(accepted)) + centers(pairs(accepted) + 1)) / 2;
    centerGround = (leftPoints(accepted, :) + rightPoints(accepted, :)) / 2;
    tracks = appendScanline(tracks, row, centerPixels, centerGround, settings.maxRowGap, ...
        minSeparation / 2);
end

estimates = repmat(empty, 0, 1);
for k = 1:numel(tracks)
    points = tracks(k).ground;
    x = points(:, 1);
    if size(points, 1) < settings.minRows || max(x) - min(x) < settings.minFitSpan
        continue
    end
    y = points(:, 2);
    xMean = mean(x);
    yMean = mean(y);
    centeredX = x - xMean;
    slope = sum(centeredX .* (y - yMean)) / sum(centeredX.^2);
    intercept = yMean - slope * xMean;
    confidence = min(1, numel(x) / max(settings.minRows, height * settings.fullConfidenceFraction));
    estimates(end + 1) = struct('available', true, 'lateralOffset', -intercept, ...
        'headingError', atan(slope), 'confidence', confidence, ...
        'pixels', tracks(k).pixels, 'ground', points); %#ok<AGROW>
end

if isempty(estimates)
    return
end
crossTrack = abs([estimates.lateralOffset] .* cos([estimates.headingError]));
[distance, current] = min(crossTrack);
if distance > settings.nominalWidth / 2 + settings.currentEdgeAllowance
    return
end
lanes.current = estimates(current);
% Adjacent centers must be about one lane width away and point in a similar direction.
spacing = (lanes.current.lateralOffset - [estimates.lateralOffset]) * cos(lanes.current.headingError);
parallel = abs([estimates.headingError] - lanes.current.headingError) ...
    < settings.maxAdjacentHeadingDiff;
lanes.left = adjacentLane(estimates, spacing, parallel, widthLimits, empty);
lanes.right = adjacentLane(estimates, -spacing, parallel, widthLimits, empty);
end

function points = groundPoints(columns, row, cal)
pixels = [columns(:), repmat(row, numel(columns), 1)];
rays = cameraRays(pixels, cal);
depth = (cal.groundZ - cal.position(3)) ./ rays(:, 3);
points = cal.position(1:2) + depth .* rays(:, 1:2);
points(depth < cal.clip(1) | depth > cal.clip(2) | ~isfinite(depth) | points(:, 1) < 0, :) = NaN;
end

function tracks = appendScanline(tracks, row, centers, ground, maxGap, maxShift)
last = zeros(numel(tracks), 2);
for k = 1:numel(tracks)
    last(k, :) = tracks(k).pixels(end, :);
end
eligible = row - last(:, 2) <= maxGap;
for k = 1:numel(centers)
    distance = abs(last(:, 1) - centers(k));
    distance(~eligible) = inf;
    [nearest, track] = min(distance);
    if isempty(track) || nearest > maxShift
        tracks(end + 1) = struct('pixels', [centers(k), row], 'ground', ground(k, :)); %#ok<AGROW>
    else
        tracks(track).pixels(end + 1, :) = [centers(k), row];
        tracks(track).ground(end + 1, :) = ground(k, :);
        eligible(track) = false;
    end
end
end

function lane = adjacentLane(estimates, spacing, parallel, limits, empty)
candidates = find(parallel & spacing >= limits(1) & spacing <= limits(2));
lane = empty;
if ~isempty(candidates)
    [~, index] = min(spacing(candidates));
    lane = estimates(candidates(index));
end
end
