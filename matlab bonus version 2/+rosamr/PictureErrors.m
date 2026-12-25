classdef PictureErrors < handle
    % The camera_noise.py / sensor_errors.py image pipeline.
    properties (Access=private)
        seed
        blur
        x
        y
        light
        noise
        lo
        hi
        hx
        hy
        core=[]
        kernel
    end
    methods
        function obj=PictureErrors(seed,width,height,blur,accelerate)
            if nargin<5, accelerate=true; end
            obj.seed=seed; obj.blur=blur;
            rng=rosamr.PythonRandom(seed+5003);
            tilt=[rng.gauss(0,pi/180),rng.gauss(0,pi/180),rng.gauss(0,pi/180)];
            f=width/2/tan(1.4/2);
            K=[f,0,(width-1)/2;0,f,(height-1)/2;0,0,1];
            R=sensorRotation([0,0,tilt(1)])*sensorRotation([tilt(2),0,0])*sensorRotation([0,tilt(3),0]);
            H=K*R/K;
            [col,row]=meshgrid(0:width-1,0:height-1);
            source=H\[col(:),row(:),ones(numel(col),1)]';
            u=reshape(rosamr.roundEven(source(1,:)./source(3,:)*32)/32,height,width);
            v=reshape(rosamr.roundEven(source(2,:)./source(3,:)*32)/32,height,width);
            x0=floor(u); y0=floor(v);
            ix=@(x,y) min(max(y,0),height-1)+1+min(max(x,0),width-1)*height;
            obj.lo=cat(3,ix(x0,y0),ix(x0+1,y0));
            obj.hi=cat(3,ix(x0,y0+1),ix(x0+1,y0+1));
            obj.hx=single(u-x0); obj.hy=single(v-y0);
            side=rng.uniform(0,2*pi);
            [obj.x,obj.y]=meshgrid(single(linspace(-1,1,width)),single(linspace(-1,1,height)));
            obj.light=1+.2*(obj.x*cos(side)+obj.y*sin(side))/sqrt(2);
            file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'assets','rng',sprintf('pcg64_%d.bin',seed));
            if width==640 && height==480 && isfile(file)
                fid=fopen(file,'r','ieee-le'); closeFile=onCleanup(@()fclose(fid)); %#ok<NASGU>
                samples=fread(fid,(height+64)*(width+64)*3,'*single');
                obj.noise=permute(reshape(samples,3,width+64,height+64),[3 2 1]);
            else
                stream=RandStream('mt19937ar','Seed',seed+7001);
                obj.noise=single(6*randn(stream,height+64,width+64,3));
            end
            obj.kernel=single(1);
            if obj.blur>0
                radius=(bitor(round(obj.blur*6+1),1)-1)/2;
                p=-radius:radius;
                kernel=single(exp(-p.^2/(2*obj.blur^2)));
                obj.kernel=kernel/sum(kernel);
            end
            jar=fullfile(fileparts(fileparts(mfilename('fullpath'))),'assets','picture-kernel.jar');
            if accelerate && usejava('jvm') && isfile(jar)
                if ~ismember(jar,javaclasspath('-dynamic')), javaaddpath(jar); end
                obj.core=javaObject('amr.PictureKernel',int32(height),int32(width), ...
                    int32(obj.lo(:)-1),int32(obj.hi(:)-1),obj.hx(:),obj.hy(:), ...
                    obj.light(:),obj.noise(:),obj.kernel(:));
            end
        end
        function out=apply(obj,picture,t)
            [h,w,~]=size(picture);
            number=floor(t/8); since=t-8*number;
            patch=zeros(0,1,'single');
            if since<=3
                rng=rosamr.PythonRandom(obj.seed+11003+number*7919);
                x=rng.uniform(-.6,.6); y=2*since/3-1; strength=rng.uniform(40,100);
                patch=strength*exp(-((obj.x-x)/.2).^2-((obj.y-y)/.25).^2);
            end
            rng=rosamr.PythonRandom(obj.seed+rosamr.roundEven(t*1000)*31);
            i=rng.below(64); j=rng.below(64);
            if ~isempty(obj.core)
                result=obj.core.apply(typecast(picture(:),'int8'),int32(i),int32(j),patch(:));
                out=reshape(typecast(result,'uint8'),h,w,3);
                return
            end
            out=zeros(size(picture),'single');
            for k=1:3
                channel=single(picture(:,:,k));
                lo=(1-obj.hx).*channel(obj.lo(:,:,1))+obj.hx.*channel(obj.lo(:,:,2));
                hi=(1-obj.hx).*channel(obj.hi(:,:,1))+obj.hx.*channel(obj.hi(:,:,2));
                out(:,:,k)=floor((1-obj.hy).*lo+obj.hy.*hi+.5);
            end
            if obj.blur>0
                kernel=obj.kernel;
                radius=(numel(kernel)-1)/2;
                rows=reflect(h,radius); columns=reflect(w,radius);
                for k=1:3
                    out(:,:,k)=rosamr.roundEven(conv2(kernel',kernel,out(rows,columns,k),'valid'));
                end
            end
            out=out.*obj.light;
            if ~isempty(patch), out=out+patch; end
            out=out+obj.noise(i+(1:h),j+(1:w),:);
            out=uint8(rosamr.roundEven(max(out,0)));
        end
    end
end

function idx=reflect(n,r)
p=mod(-r:n+r-1,2*n-2);
idx=min(p,2*n-2-p)+1;
end
