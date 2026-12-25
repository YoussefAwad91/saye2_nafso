function image=renderCamera(pose,axleHeight,world,cam)
% Image-space rasterization of the camera's planar and box layers.
% Mount and depth convention match the pinned RGB8 camera. This is a CPU
% renderer with SDF colors and texture, not the Ogre2 shader/lighting engine.
h=cam.height; w=cam.width;
rotation=sensorRotation([0,0,pose(3)]);
origin=[pose(1:2),axleHeight]+cam.mount*rotation';
left=cam.rayLeft*rotation';
step=cam.rayStep*rotation';
cols=0:w-1;

depth=(-origin(3))./left(:,3);
x=origin(1)+depth.*left(:,1);
y=origin(2)+depth.*left(:,2);
dx=depth*step(1); dy=depth*step(2);
floorMask=between(x,dx,world.floor(1:2),cols)&between(y,dy,world.floor(3:4),cols) ...
    & depth>=cam.clip(1) & depth<=cam.clip(2);
rgb=zeros(h,w,3,'uint8');
for channel=1:3
    layer=repmat(uint8(cam.background(channel)),h,w);
    layer(floorMask)=uint8(world.floorRgb(channel));
    rgb(:,:,channel)=layer;
end
if ~isempty(cam.texture)
    [r,c]=find(floorMask);
    tx=mod((x(r)+dx(r).*(c-1))/cam.period,1);
    ty=mod(-(y(r)+dy(r).*(c-1))/cam.period,1);
    th=size(cam.texture,1); tw=size(cam.texture,2);
    index=floor(ty*th)+1+floor(tx*tw)*th;
    for channel=1:3
        layer=rgb(:,:,channel); tile=cam.texture(:,:,channel);
        layer(floorMask)=tile(index);
        rgb(:,:,channel)=layer;
    end
end

tapeMask=false(h,w); tapeDepth=(world.tape(1,6)-origin(3))./left(:,3);
x=origin(1)+tapeDepth.*left(:,1);
y=origin(2)+tapeDepth.*left(:,2);
dx=tapeDepth*step(1); dy=tapeDepth*step(2);
for box=world.tape'
    tapeMask=tapeMask | (between(x,dx,box(1:2),cols)&between(y,dy,box(3:4),cols));
end
tapeMask=tapeMask & tapeDepth>=cam.clip(1) & tapeDepth<=cam.clip(2);
rgb(repmat(tapeMask,1,1,3))=5;

if ~isempty(cam.scene)
    viewDepth=repmat(depth,1,w);
    viewDepth(~floorMask)=Inf;
    tapeSurface=repmat(tapeDepth,1,w);
    viewDepth(tapeMask)=tapeSurface(tapeMask);
    transform=rotation*cam.rotation;
    for k=1:size(cam.scene,1)
        box=cam.scene(k,1:6);
        corners=box([1 3 5;1 3 6;1 4 5;1 4 6;2 3 5;2 3 6;2 4 5;2 4 6]);
        optical=(corners-origin)*transform;
        if max(optical(:,3))<cam.clip(1) || min(optical(:,3))>cam.clip(2), continue, end
        uv=optical(:,1:2)./max(cam.clip(1),optical(:,3))*cam.focal+cam.principal;
        lower=max([1 1],floor(min(uv,[],1)));
        upper=min([w h],ceil(max(uv,[],1)));
        if any(lower>upper), continue, end
        col=lower(1):upper(1); row=lower(2):upper(2);
        [col0,rr]=meshgrid(col-1,row);
        rays=left(rr(:),:)+col0(:)*step;
        t=rayBoxDistance(origin,rays,box);
        previous=viewDepth(row,col);
        hit=t>=cam.clip(1) & t<=cam.clip(2) & t<previous(:);
        if ~any(hit), continue, end
        xx=origin+t(hit).*rays(hit,:);
        shade=.84*ones(nnz(hit),1);
        front=abs(xx(:,1)-box(1))<1e-8 | abs(xx(:,1)-box(2))<1e-8;
        shade(front)=.94;
        shade(abs(xx(:,3)-box(6))<1e-8)=1;
        previous(hit)=t(hit); viewDepth(row,col)=previous;
        for channel=1:3
            layer=rgb(row,col,channel);
            layer(hit)=uint8(shade*cam.scene(k,6+channel));
            rgb(row,col,channel)=layer;
        end
    end
end
image=rgb;
end

function inside=between(origin,step,bounds,cols)
lo=bounds(1); hi=bounds(2);
aligned=abs(step)<1e-12;
step(aligned)=1;
a=(lo-origin)./step; b=(hi-origin)./step;
lower=min(a,b); upper=max(a,b);
clear=aligned & origin>=lo & origin<=hi;
lower(clear)=-Inf; upper(clear)=Inf;
lower(aligned & ~clear)=Inf;
inside=cols>=lower & cols<=upper;
end
