function corridor(ax,c)
% A visual environment only. All coordinates use x forward, y left, z up.
home=fileparts(mfilename('fullpath'));
terrazzo=imread(fullfile(home,'terrazzo.png'));
wall=imread(fullfile(home,'panelling.png'));
w=c.world; half=1.17+(c.task==1)*.2;
mid=.2*(c.task==1);
% Course floor under the drive and a short visual continuation at the end.
for x=-2:1.8:23
    surface(ax,[x x;x+1.8 x+1.8],[mid-half mid+half;mid-half mid+half],zeros(2),terrazzo, ...
        'FaceColor','texturemap','EdgeColor','none','FaceLighting','none');
end
for s=[-1 1]
    y=mid+s*half;
    slab([-2 24 y-.025 y+.025 -.09 2.83],[233 230 224]);
    slab([-2 24 y-.039 y+.039 0 .067],[137 115 103]);
    slab([-2 24 y-.034 y+.034 1.21 1.22],[162 145 123]);
    slab([-2 24 y-.086 y+.086 2.58 2.76],[205 202 195]);
    for x=-2:.63:23.7
        surface(ax,[x x+.629;x x+.629],ones(2)*(y-.03*s),[.065 .065;1.21 1.21],wall, ...
            'FaceColor','texturemap','EdgeColor','none','FaceLighting','none');
        slab([x x+.003 y-.032 y+.032 .09 1.21],[151 133 118]);
    end
    for x=(.2+.6*s):3.55:22
        y0=y-s*.054;
        slab([x-.055 x+.955 y0-.031 y0+.031 0 2.21],[70 43 31]);
        slab([x x+.90 y0-.034 y0+.034 .014 2.15],[128 84 55]);
        slab([x+.055 x+.845 y0-.036 y0+.036 .12 2.04],[107 70 46]);
        for z=[.23 1.19]
            slab([x+.104 x+.79 y0-.038 y0+.038 z z+.71],[125 82 57]);
        end
        slab([x+.72 x+.866 y0-.075 y0+.075 .93 .961],[203 186 141]);
        slab([x+.978 x+1.16 y0-.012 y0+.012 1.5 1.59],[69 76 75]);
        slab([x+1.014 x+1.12 y0-.013 y0+.013 1.537 1.552],[221 219 199]);
    end
end
slab([23.48 23.55 mid-half mid+half 0 2.8],[210 201 188]);
slab([23.40 23.49 mid-.78 mid+.78 0 2.27],[70 48 36]);
slab([-1.99 -1.97 mid-half mid+half 0 2.8],[210 201 188]);
slab([-1.97 -1.93 mid-.78 mid+.78 0 2.27],[105 74 58]);
for j=[-.716 .012]
    slab([23.39 23.41 mid+j mid+j+.704 .012 2.18],[128 85 61]);
    slab([23.38 23.395 mid+j+.063 mid+j+.65 .18 2],[111 72 49]);
end
slab([-2 24 mid-half mid+half 2.71 2.81],[221 218 214]);
for x=-2:.6:23.78
    slab([x x+.006 mid-half mid+half 2.7 2.71],[165 158 150]);
end
for y=-.9:.6:.9
    slab([-2 24 mid+y mid+y+.006 2.7 2.71],[168 161 156]);
end
for x=-2:1.8:23.6
    slab([x+.6 x+1.2 mid-.30 mid+.30 2.675 2.703],[188 188 182]);
    slab([x+.617 x+1.183 mid-.282 mid+.282 2.664 2.677],[255 255 255]);
end
for k=1:size(w.tape,1)
    sayeview.solid(ax,w.tape(k,:),[.088 .084 .082],'Tag','SimulationTape');
end
if c.task==1
    % The original single lane lies between y = -0.2 and +0.2.
    % Extend only the scenery to its left to show the adjacent empty lane.
    side=w.tape(2,:);
    side(3:4)=side(3:4)+mean(side(3:4))-mean(w.tape(1,3:4));
    sayeview.solid(ax,side,[.088 .084 .082],'Tag','SceneryOnlyTape');
end
for obstacle=reshape(w.obstacles,[],6)'
    b=obstacle';
    for j=1:5
        pad=.006*j;
        sayeview.solid(ax,[b(1)-pad b(2)+pad b(3)-pad b(4)+pad 0 .0003+j*.00014], ...
            [.08 .04 .02],'FaceAlpha',.12);
    end
    sayeview.solid(ax,b,[.63 .63 .65],'FaceLighting','flat','AmbientStrength',.54, ...
        'DiffuseStrength',.52,'SpecularStrength',.04,'Tag','SimulationObstacle');
end
light(ax,'Position',[-.7 -.45 1.6],'Style','infinite','Color',[1 .98 .95]);
light(ax,'Position',[.8 .5 .65],'Style','infinite','Color',[.46 .50 .55]);
    function slab(b,col)
        sayeview.solid(ax,b,col/255);
    end
end
