function boxes = sensorBoxBounds(world, cfg)
%SENSORBOXBOUNDS Lift the Phase 1 obstacle footprints to SDF box heights.
halfHeight = cfg.road.obstacleSize(3) / 2;
boxes = [world.obstacles, world.obstacleCenters(:, 3) + [-halfHeight, halfHeight]];
end
