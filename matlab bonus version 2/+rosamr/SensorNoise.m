classdef SensorNoise < handle
    % JointState, IMU and scan callbacks. Source stamps are seconds.
    properties (Access=private)
        cfg
        seed
        noisy
        harsh
        allSensors
        gyroStd
        rng
        accelRng
        rangeRng
        bias
        errors
        previousTime
        previousAngles
        slipPrevious
        slipAngles
        imuTime
        rangeCap
    end
    methods
        function obj=SensorNoise(cfg,mode,seed)
            obj.cfg=cfg; obj.seed=seed;
            obj.noisy=~strcmp(mode,'Clean');
            obj.harsh=strcmp(mode,'Harsh');
            obj.allSensors=strcmp(mode,'New noise');
            obj.gyroStd=cfg.gyro_noise_std;
            if obj.allSensors, obj.gyroStd=.0017; end
            obj.rangeRng=rosamr.PythonRandom(seed+2017);
            obj.rangeCap=Inf;
            if obj.harsh
                scenario=rosamr.harshModel('scenario',seed);
                obj.rangeCap=scenario.tof_cap_m;
            end
            obj.reset();
        end
        function [rates,positions]=wheels(obj,t,positions,rates)
            if t<obj.previousTime-.5, obj.reset(); end
            if t-obj.previousTime<.0199 || numel(positions)~=2 || ~all(isfinite(positions))
                rates=[]; positions=[]; return
            end
            if obj.harsh
                actual=positions;
                if isempty(obj.slipPrevious)
                    obj.slipAngles=actual;
                else
                    scale=[rosamr.harshModel('traction',obj.seed,t,0),rosamr.harshModel('traction',obj.seed,t,1)];
                    obj.slipAngles=obj.slipAngles+(actual-obj.slipPrevious)./scale;
                end
                obj.slipPrevious=actual;
                positions=obj.slipAngles;
            end
            if obj.noisy
                q=2*pi/obj.cfg.encoder_cpr;
                scale=[1+obj.cfg.wheel_calibration_error,1-obj.cfg.wheel_calibration_error];
                if obj.allSensors, scale=obj.errors.wheelScale; end
                positions=rosamr.roundEven(positions.*scale/q)*q;
                if isnan(obj.previousTime)
                    rates=[];
                else
                    rates=(positions-obj.previousAngles)/(t-obj.previousTime);
                end
            end
            obj.previousTime=t; obj.previousAngles=positions;
            if isempty(rates), positions=[]; end
        end
        function measure=imu(obj,t,omega,accel)
            measure=[];
            if t<obj.imuTime-.5, obj.reset(); end
            if t<=obj.imuTime, return, end
            obj.imuTime=t;
            if ~isfinite(omega), return, end
            noisyRate=0;
            if obj.noisy, noisyRate=obj.rng.gauss(0,obj.gyroStd); end
            omega=omega+(obj.bias+noisyRate);
            if obj.allSensors
                omega=omega+obj.errors.gyroDrift*t;
                accel=accel+(obj.errors.accelOffset+obj.errors.accelDrift*t+obj.accelRng.gauss(0,.028));
            end
            measure=struct('rate',omega,'variance',max(obj.gyroStd^2,1e-8), ...
                'orientationCovariance0',-1,'accelX',accel);
        end
        function reading=scan(obj,rays,rangeMin,rangeMax)
            valid=rays(isfinite(rays) & rays>=rangeMin & rays<=rangeMax);
            distance=min([Inf,valid(:)']);
            high=rangeMax;
            if obj.harsh, high=obj.rangeCap; end
            if distance>high, distance=Inf; end
            if obj.noisy
                invalid=obj.cfg.invalid_probability;
                if obj.harsh, invalid=.15; end
                if obj.rangeRng.random()<invalid
                    distance=NaN;
                elseif isfinite(distance)
                    sd=max(obj.cfg.minimum_noise_std_m,obj.cfg.relative_noise_std*distance);
                    distance=rosamr.roundEven((distance+obj.rangeRng.gauss(0,sd))*1000)/1000;
                    distance=max(rangeMin,min(high,distance));
                end
            end
            reading=struct('distance',distance,'minRange',rangeMin,'maxRange',high);
        end
    end
    methods (Access=private)
        function reset(obj)
            obj.rng=rosamr.PythonRandom(obj.seed+1009);
            obj.accelRng=rosamr.PythonRandom(obj.seed+4001);
            obj.errors=rosamr.motionErrors(obj.seed);
            obj.bias=0;
            if obj.noisy, obj.bias=obj.rng.gauss(0,obj.cfg.gyro_bias_std); end
            obj.previousTime=NaN; obj.previousAngles=[];
            obj.slipPrevious=[]; obj.slipAngles=[]; obj.imuTime=NaN;
        end
    end
end
