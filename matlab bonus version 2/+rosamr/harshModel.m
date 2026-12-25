function value=harshModel(operation,seed,stamp,side)
% Seeded scenario, source-time traction, and command latency from harsh_model.py.
switch operation
    case 'scenario'
        rng=rosamr.PythonRandom(seed+4507);
        value=struct('tof_cap_m',rng.uniform(.7,.8),'camera_fps',rng.uniform(10,15), ...
            'motor_scales',[rng.uniform(.94,1.06),rng.uniform(.94,1.06)]);
    case 'traction'
        persistent cache
        if isempty(cache), cache=containers.Map('KeyType','double','ValueType','double'); end
        key=seed+floor(stamp/2)*7919+side*104729;
        if ~isKey(cache,key)
            rng=rosamr.PythonRandom(key);
            v=1;
            if rng.random()<.3, v=rng.uniform(.85,.97); end
            cache(key)=v;
        end
        value=cache(key);
    case 'delay'
        rng=rosamr.PythonRandom(seed+stamp*15485863);
        value=rng.uniform(.1,.3);
end
end
