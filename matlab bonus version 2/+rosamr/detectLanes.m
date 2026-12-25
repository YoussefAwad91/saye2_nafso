function lanes=detectLanes(rgb,c)
% Port of perception/lane_detector_node.py, in current/left/right order.
[h,w,~]=size(rgb);
lanes=zeros(3,4);
if h<2 || w<2, return, end
% cv_bridge converts rgb8 to BGR8 before OpenCV applies its BT.601 coefficients.
gray=uint8(floor((double(rgb(:,:,1))*9798+double(rgb(:,:,2))*19235+double(rgb(:,:,3))*3735+16384)/32768));
top=floor(h*c.roi_top_fraction);
roi=gray(top+1:end,:);
dark=roi<=c.black_threshold;
if c.max_relative_brightness>0
    far=movmax(roi,61,2,'Endpoints','shrink');
    reflection=mod(-30:w+29,2*w-2);
    idx=min(reflection,2*w-2-reflection)+1;
    baseline=floor(movmean(double(far(:,idx)),61,2,'Endpoints','discard')+.5);
    dark=dark | (baseline-double(roi)>30 & double(roi)<c.max_relative_brightness*baseline);
end
edge=diff([false(size(dark,1),1),dark,false(size(dark,1),1)],1,2)';
[start,row]=find(edge==1);
stop=find(edge==-1);
stop=mod(stop-1,w+1); % final run pixel (1-based)
lengths=stop-start+1;
keep=lengths>=c.min_line_width_px & lengths<=max(c.min_line_width_px,floor(w*.12));
centers=(start(keep)+stop(keep))/2-1;
row=row(keep);
gaps=diff(centers);
accept=diff(row)==0 & gaps>=max(2*c.min_line_width_px,floor(w*.03)) & gaps<=w*c.max_lane_width_fraction;
left=find(accept);
pairRows=row(left);
pairCenters=(centers(left)+centers(left+1))/2;
pairWidths=gaps(left);
if isempty(left), return, end
mid=(w-1)/2;
distance=abs(pairCenters-mid);
best=accumarray(pairRows,distance,[h 1],@min,Inf);
current=find(distance==best(pairRows));
[~,first]=unique(pairRows(current),'first');
current=current(first);
indices={current, adjacent(current,-1,pairRows), adjacent(current,1,pairRows)};
for role=1:3
    p=indices{role};
    lanes(role,:)=summarize(pairRows(p)+top-1,pairCenters(p),pairWidths(p),mid,h,c);
end
if lanes(1,1)
    guesses=find(~lanes(2:3,1))'+1;
    if ~isempty(guesses) && c.min_neighbour_contrast>0
        p=current;
        rows=pairRows(p)+top-1;
        x=pairCenters(p); width=pairWidths(p);
        left=straight(rows,x-width/2);
        right=straight(rows,x+width/2);
    end
    for k=2:3
        if lanes(k,1)
            lanes(k,3)=lanes(1,3);
        elseif c.min_neighbour_contrast>0
            side=2*k-5;
            contrast=neighbour(gray,left,right,side);
            if contrast>=c.min_neighbour_contrast
                lanes(k,:)=[1,lanes(1,2)-side*c.lane_width_m,lanes(1,3),min(1,contrast)];
            end
        end
    end
end
end

function ix=adjacent(current,side,row)
candidate=max(1,min(numel(row),current+side));
keep=candidate~=current & row(candidate)==row(current);
ix=candidate(keep);
end

function lane=summarize(row,x,width,mid,h,c)
lane=zeros(1,4);
if numel(row)<c.min_valid_rows, return, end
n=max(1,floor(numel(row)/3));
far=1:n; near=numel(row)-n+1:numel(row);
offset=(mid-x)*c.lane_width_m./width;
depth=(2*mid+1)/(2*tan(.7))*c.lane_width_m./(width*cos(.480));
sep=median(depth(far))-median(depth(near));
if sep<=1e-6 || median(row(near))<=median(row(far)), return, end
lat=median(offset(near));
lane=[1,lat,atan2(median(offset(far))-lat,sep),min(1,numel(row)/max(c.min_valid_rows,h*.2))];
end

function line=straight(rows,cols)
line=[];
if numel(rows)<10, return, end
pick=1:max(1,floor(numel(rows)/24)):numel(rows);
% Convert meshgrid's row-major order to column-major indexing for argmax ties.
[first,last]=ndgrid(pick,pick);
valid=rows(last)-rows(first)>=10;
first=first(valid); last=last(valid);
if isempty(first), return, end
slope=(cols(last)-cols(first))./(rows(last)-rows(first));
intercept=cols(first)-slope.*rows(first);
on=abs(slope*rows'+intercept-cols')<=2.5;
[count,i]=max(sum(on,2));
if count>=8, line=polyfit(rows(on(i,:)),cols(on(i,:)),1); end
end

function contrast=neighbour(img,left,right,side)
contrast=0;
if isempty(left) || isempty(right) || right(1)-left(1)<=3.5 || right(1)-left(1)>=4.7, return, end
[h,w]=size(img);
r=(0:h-1)';
lane=polyval(right-left,r);
edge=right;
if side<0, edge=left; end
place=polyval(edge,r)+side*lane;
seen=lane>=70 & place-.35*lane>=0 & place+.35*lane<=w-1;
if nnz(seen)<8, return, end
col=single(place(seen)+lane(seen)*linspace(-.35,.35,61));
col=rosamr.roundEven(col*32)/32;
left=floor(col);
dx=col-left;
rows=r(seen)+1;
a=single(img(rows+left*h)); b=single(img(rows+min(w-1,left+1)*h));
strip=floor(a.*(1-dx)+b.*dx+.5);
strip=strip./max(median(strip,2),1);
profile=conv(double(mean(strip,1)),ones(1,3)/3,'valid');
[~,index]=min(profile(6:end-5)); index=index+5;
floorLight=median([profile(1:max(1,index-6)),profile(index+6:end)]);
contrast=floorLight-profile(index);
end
