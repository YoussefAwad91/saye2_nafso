function model=robot(ax,c)
% Axle frame. The shell, ribbon, treads and wiring are appearance geometry.
r=c.robot; wheel=r.wheels; radius=wheel.radius; half=wheel.width/2;
black=[.075 .076 .086]; steel=[.42 .45 .49]; caseWhite=[.985 .979 .93];
model.body=hgtransform('Parent',ax,'Tag','Saye2Body');
model.wheels=gobjects(1,2);
body=model.body;
for k=1:9
    a=linspace(0,2*pi,50); 
    patch('Parent',body,'XData',.066+(.116+.005*k)*cos(a), ...
        'YData',(.071+.004*k)*sin(a),'ZData',ones(size(a))*(.0023+.000033*k), ...
        'EdgeColor','none','FaceColor',[.10 .055 .035],'FaceAlpha',.115,'FaceLighting','none');
    for sy=[-1 1]
        patch('Parent',body,'XData',(.026+.002*k)*cos(a), ...
            'YData',sy*wheel.track/2+(.013+.001*k)*sin(a),'ZData',ones(size(a))*(.0028+.00001*k), ...
            'EdgeColor','none','FaceColor',[.09 .055 .035],'FaceAlpha',.19,'FaceLighting','none');
    end
end
% Reuse the actual chassis, front caster and adjustable camera supports.
for p=reshape(c.parts,1,[])
    if ~ismember(string(p.name),["cad_chassis","cad_caster_body","cad_caster_spacer", ...
            "cad_camera_holder_top","cad_camera_holder_base","cad_m4_bolt","cad_m4_cap"]), continue; end
    root=fileparts(fileparts(mfilename('fullpath')));
    st=stlread(fullfile(root,'reference','src','description','meshes',p.mesh));
    points=st.Points*sensorRotation(p.rpy)'+p.position(:)'+[0 0 radius];
    color=caseWhite;
    if strcmp(p.name,'cad_chassis'),color=black;elseif contains(p.name,'bolt'),color=steel;end
    patch('Parent',body,'Vertices',points,'Faces',st.ConnectivityList,'FaceColor',color, ...
        'FaceLighting','gouraud','AmbientStrength',.54,'DiffuseStrength',.58, ...
        'SpecularStrength',.07,'EdgeColor','none');
end
block([-.025 .182 -.069 .069 .020 .031],black);
ball([r.casters.x_offset 0 r.casters.radius],r.casters.radius*[1 1 1],steel);
% Rounded cross-sections make the tapered print with a broad flat top.
x=[-.025 -.023 -.012 .009 .055 .109 .144 .167 .184 .195];
w=[.061 .066 .069 .069 .069 .068 .064 .051 .035 .019];
z=[.071 .080 .088 .093 .097 .096 .089 .077 .061 .043];
t=linspace(0,pi,49)';
a=linspace(x(1),x(end),55);
H=interp1(x,z,a,'pchip'); W=interp1(x,w,a,'pchip');
X=repmat(a,numel(t),1); Y=(sign(cos(t)).*abs(cos(t)).^.46)*W;
Z=.030+sin(t).^.61*(H-.03);
% The front opening in the print exposes the original ToF and camera mount.
X=X-max(X-.153,0).*max(0,min(1,(.028-abs(Y))/.009));
skin(body,X,Y,Z,caseWhite);
for k=[1 numel(a)]
    patch('Parent',body,'XData',X(:,k),'YData',Y(:,k),'ZData',Z(:,k), ...
        'FaceColor',caseWhite*.87,'EdgeColor','none','FaceLighting','flat','AmbientStrength',.83);
end
% Rear handle with an open hand slot.
for s=[-1 1]
    tube([-.022 .056*s .061;-.026 .053*s .094;-.024 .051*s .105;-.019 .049*s .108],.005,caseWhite);
    tube([-.022 .062*s .059;.016 .065*s .078;.089 .062*s .082;.136 .052*s .081],.0018,caseWhite*.86);
end
block([-.030 -.013 -.052 .052 .104 .112],caseWhite*.95);
block([-.0255 -.025 -.042 .042 .056 .071],caseWhite*.84);
block([-.026 -.0255 -.032 .032 .059 .068],caseWhite*.93);
for x0=[.075 .087 .099 .111]
    top=interp1(x,z,x0,'pchip');
    ball([x0 0 top+.00015],[.0027 .022 .0011],black);
end
% Mushroom switch, collar and power rocker on the rear deck.
pin([.012 -.023 .089],[.012 -.023 .101],.011,black);
pin([.012 -.023 .099],[.012 -.023 .107],.013,[.85 .045 .02]);
ball([.012 -.023 .107],[.013 .013 .004],[.99 .102 .044]);
block([.005 .017 .004 .024 .092 .097],black);
block([.007 .009 .008 .019 .097 .098],[.81 .80 .69]);
% Camera and ToF board, with lens, sensor apertures and mounting screws.
cam=r.sensors.camera; xc=cam.x; zc=radius+cam.z;
block([.153 .1725 -.016 .016 .031 .083],caseWhite*.96);
for side=[-1 1]
    ball([.173 side*.010 .039],[.001 .002 .002],black);
end
block([xc-.008 xc-.004 -.014 .014 zc-.012 zc+.012],[.03 .31 .17]);
block([xc-.004 xc+.002 -.007 .007 zc-.007 zc+.007],black);
pin([xc 0 zc],[xc+.007 0 zc],.006,[.04 .048 .064]);
pin([xc+.007 0 zc],[xc+.0073 0 zc],.004,[.085 .152 .20]);
tof=r.sensors.ultrasonic; xt=tof.x; zt=radius+tof.z;
block([xt-.002 xt+.001 -.013 .013 zt-.005 zt+.005],black);
for s=[-1 1]
    ball([xt+.0015 s*.004 zt],[.001 .002 .002],[.26 .26 .30]);
    for zs=[-.009 .009]
        ball([xc-.003 s*.0108 zc+zs],[.0015 .0016 .0016],[.84 .67 .29]);
    end
    ball([xt+.002 s*.010 zt],[.0015 .0016 .0016],steel);
end
% Amber flat-flex loop, thin copper tracks and pale wiring.
flex=[xc-.006 0 zc+.01; .176 -.001 .131;.17 -.007 .17;.154 -.009 .189; ...
    .135 -.009 .192;.124 -.005 .174;.119 .004 .144;.120 .008 .096];
p=curve(flex); bands=[-.009 -.008 -.0074 -.005 -.0045 -.001 -.0004 .002 .0026 .005 .0056 .008 .009];
for j=1:numel(bands)-1
    shade=[.97 .47 .035];
    if mod(j,2)==0,shade=[.77 .32 .025];end
    skin(body,p(:,1)*[1 1],p(:,2)+bands(j:j+1),p(:,3)*[1 1],shade);
end
tube([.119 .032 .088;.075 .045 .100;.021 .042 .099;-.022 .042 .086;-.036 .021 .043;-.034 -.025 .032;-.024 -.035 .054],.0026,[.76 .75 .71]);
tube([.13 .04 .078;.079 .046 .095;.04 .045 .097;-.016 .051 .088;-.027 .043 .059;-.029 .044 .03;-.014 .047 .023],.002,[.89 .885 .82]);
tube([.171 0 zt+.004;.174 .016 .069;.167 .023 .074;.144 .018 .081],.0016,[.91 .54 .12]);
tube([-.021 -.018 .028;-.024 -.026 .013;-.023 -.038 .012;-.013 -.043 .026],.001,[.90 .38 .09]);
for k=1:2
    s=3-2*k;
    y=s*wheel.track/2;
    mount=hgtransform('Parent',body,'Matrix',makehgtform('translate',[wheel.x_offset y radius]));
    rim=hgtransform('Parent',mount,'Tag','Tread');model.wheels(k)=rim;
    % Rounded tire profile. Raised, staggered studs share a single patch.
    ang=linspace(0,2*pi,65)';
    profile=[.84 .92 .96 .976 .976 .96 .92 .84]*radius;
    skin(rim,cos(ang)*profile,ones(size(ang))*[-1 -.96 -.84 -.55 .55 .84 .96 1]*half,sin(ang)*profile,black);
    pal=[.095 .092 .09;.15 .135 .13;.27 .25 .24;.12 .116 .106;.52 .50 .48];
    frac=[.85 .57 .44 .30 .105];
    for j=1:5
        patch('Parent',rim,'XData',radius*frac(j)*cos(ang),'YData',s*(half+.0001*j)*ones(size(ang)), ...
            'ZData',radius*frac(j)*sin(ang),'FaceColor',pal(j,:),'EdgeColor','none','AmbientStrength',.7);
    end
    [theta,lane]=ndgrid(2*pi*(0:29)/30,-2:2);th=theta(:)+.06*mod(lane(:),2);
    q=linspace(0,2*pi,7); step=.0018*cos(q); dy=.0018*sin(q);
    rad=radius-.00035*abs(lane(:));
    px=rad.*cos(th)-sin(th)*step;pz=rad.*sin(th)+cos(th)*step;
    py=lane(:)*.0051+dy;
    vx=[px px*.953]; vy=[py py]; vz=[pz pz*.953];
    verts=[vx(:) vy(:) vz(:)];
    ix=(1:numel(th))'; a0=(0:5)*numel(th); circle=ix+a0;
    j1=circle(:); j2=j1+numel(th); delta=7*numel(th);
    patch('Parent',rim,'Vertices',verts,'Faces',[j1 j2 j2+delta j1+delta], ...
        'FaceColor',[.048 .05 .055],'EdgeColor','none','AmbientStrength',.6);
    patch('Parent',rim,'Vertices',verts,'Faces',circle,'FaceColor',[.14 .135 .13],'EdgeColor','none');
end
    function block(b,col)
        sayeview.solid(body,b,col,'FaceLighting','flat','AmbientStrength',.62,'DiffuseStrength',.47,'SpecularStrength',.07);
    end
    function ball(o,scale,col)
        [u,v,g]=sphere(16);
        skin(body,o(1)+u*scale(1),o(2)+v*scale(2),o(3)+g*scale(3),col);
    end
    function pin(p0,p1,rad,col)
        tube([p0;p1],rad,col)
    end
    function linepts=curve(path)
        linepts=interp1(1:size(path,1),path,linspace(1,size(path,1),max(2,6*size(path,1)))','pchip');
    end
    function tube(pts,rad,col)
        p0=curve(pts);
        d=diff(p0);d=[d;d(end,:)];d=d./vecnorm(d,2,2);
        [~,ix0]=min(max(abs(d),[],1));ref=zeros(size(d));ref(:,ix0)=1;
        u=cross(d,ref,2);u=u./max(1e-8,vecnorm(u,2,2));v=cross(d,u,2);
        phi=linspace(0,2*pi,14);
        xyz=cell(1,3);
        for l=1:3, xyz{l}=p0(:,l)+rad*(u(:,l)*cos(phi)+v(:,l)*sin(phi));end
        skin(body,xyz{:},col);
    end
end
function skin(parent,x,y,z,col)
surface('Parent',parent,'XData',x,'YData',y,'ZData',z,'FaceColor',col, ...
    'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',.49,'DiffuseStrength',.45, ...
    'SpecularStrength',.055,'SpecularExponent',18,'BackFaceLighting','reverselit');
end
