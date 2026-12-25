function e=motionErrors(seed)
rng=rosamr.PythonRandom(seed+3001);
common=rng.gauss(0,.006); apart=rng.gauss(0,.005);
e=struct('wheelScale',[1+common+apart,1+common-apart], ...
    'gyroDrift',rng.gauss(0,.0027/60),'accelOffset',rng.gauss(0,.49), ...
    'accelDrift',rng.gauss(0,.0038/60));
end
