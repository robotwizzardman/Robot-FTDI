function result = scan_neck_collisions(maxBatches,checkpointPath)
% Exhaustive 1-degree grid for the current GUI neck limits, all four routings.
% Usage: scan_neck_collisions
% Ctrl+C stops the scan; repeat the command to resume from its checkpoint.
% Optional maxBatches limits THIS invocation (useful for a timing/validation run).
% A pose counts once per routing, even when several cable pairs collide.
% Only cable-to-cable distance is checked, not joints/body, tension or stability.
% A finite angular grid does not guarantee clearance between grid points.
if nargin<1,maxBatches=inf;end
assert(isscalar(maxBatches) && maxBatches>0 && (isinf(maxBatches) || maxBatches==fix(maxBatches)));
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<2,checkpointPath=fullfile(root,'build','neck_collision_progress.mat');end
folder=fileparts(checkpointPath);if ~isempty(folder) && ~isfolder(folder),mkdir(folder);end
source=fileread(fullfile(root,'include','kinematyka.h'));
gui=fileread(fullfile(root,'src','main.cpp'));
token=regexp(gui,'GUI_NECK_LIMIT\s*=\s*([\d.]+)f','tokens','once');
assert(~isempty(token),'GUI_NECK_LIMIT not found');
limit=str2double(token{1}); assert(limit==30,'GUI range changed; review the scan constraints.');
A=readPoints(source,'NECK_BASE'); B=readPoints(source,'NECK_HEAD');
J1=readJoint(source,'NECK_JOINT1_POS'); J2=readJoint(source,'NECK_JOINT2_POS');
maps=[1 2 3 4 5 6;5 6 3 4 1 2;5 6 1 2 3 4;5 6 2 1 4 3];
names={'Obecnie','Poprzednia propozycja','B2-B4 i B3-B1','B4-B1 i B3-B2'};
angles=-limit:1:limit;
[r,p,y]=ndgrid(angles,angles,angles);
top=[r(:),p(:),y(:)];
bottom=top(r(:).^2+p(:).^2<=limit^2,:);
% Zero pose first; then every other grid point exactly once.
top=zeroFirst(top); bottom=zeroFirst(bottom);
batchSize=4096;
chunks=ceil(size(top,1)/batchSize);
total=uint64(size(top,1))*uint64(size(bottom,1));
signature=struct('version',1,'A',A,'B',B,'J1',J1,'J2',J2,'maps',maps, ...
    'angles',angles,'thresholdMm',1,'batchSize',batchSize);
progress=struct('signature',signature,'nextBatch',1,'tested',uint64(0), ...
    'collisions',zeros(1,4,'uint64'),'seconds',0);
if isfile(checkpointPath)
    previous=load(checkpointPath,'progress');
    assert(isequal(previous.progress.signature,signature), ...
        'Checkpoint geometry/settings differ. Use another checkpointPath.');
    progress=previous.progress;
end
fprintf('Krok 1 stopien, prog < 1 mm. Pozycji na wariant: %.0f.\n',double(total));
fprintf('Zero: ');
zeroHits=checkPoseBatch(A,reshape(B,1,6,3),maps);
fprintf('%s=%d; %s=%d; %s=%d; %s=%d (1=kolizja).\n', ...
    names{1},zeroHits(1),names{2},zeroHits(2),names{3},zeroHits(3),names{4},zeroHits(4));
% Precompute only the upper-joint grid, never the 39-billion-pose product.
cr=cosd(top(:,1));sr=sind(top(:,1));cp=cosd(top(:,2));sp=sind(top(:,2));
cy=cosd(top(:,3));sy=sind(top(:,3));
upper=zeros(size(top,1),6,3);
for i=1:6
    q=B(i,:)-J2;
    upper(:,i,1)=J2(1)+cy.*cp*q(1)+(cy.*sp.*sr-sy.*cr)*q(2)+(cy.*sp.*cr+sy.*sr)*q(3);
    upper(:,i,2)=J2(2)+sy.*cp*q(1)+(sy.*sp.*sr+cy.*cr)*q(2)+(sy.*sp.*cr-cy.*sr)*q(3);
    upper(:,i,3)=J2(3)-sp*q(1)+cp.*sr*q(2)+cp.*cr*q(3);
end
lastReport=tic; runClock=tic; savedSeconds=progress.seconds;
firstBatch=progress.nextBatch;
lastBatch=min(size(bottom,1)*chunks,firstBatch+maxBatches-1);
for batch=firstBatch:lastBatch
    bottomIndex=floor((batch-1)/chunks)+1;
    chunk=mod(batch-1,chunks);
    indices=chunk*batchSize+1:min((chunk+1)*batchSize,size(top,1));
    R=rotation(bottom(bottomIndex,:));
    H=zeros(numel(indices),6,3);
    for i=1:6
        points=reshape(upper(indices,i,:),[],3);
        H(:,i,:)=reshape((points-J1)*R.'+J1,[],1,3);
    end
    hits=checkPoseBatch(A,H,maps);
    progress.collisions=progress.collisions+uint64(sum(hits,1));
    progress.tested=progress.tested+uint64(numel(indices));
    progress.nextBatch=batch+1;
    if toc(lastReport)>=30 || batch==lastBatch
        progress.seconds=savedSeconds+toc(runClock);
        % Write a temporary file first; interruption preserves the previous checkpoint.
        tempPath=[checkpointPath '.tmp.mat']; save(tempPath,'progress');
        [ok,message]=movefile(tempPath,checkpointPath,'f');assert(ok,message);
        report(progress,total,names);
        lastReport=tic;
    end
end
result=table(string(names(:)),repmat(progress.tested,4,1),progress.collisions(:), ...
    100*double(progress.collisions(:))/max(1,double(progress.tested)), ...
    'VariableNames',{'Wariant','SprawdzonePozycje','PozycjeZKolizja','Procent'});
if progress.tested==total,fprintf('ZAKONCZONO PELNY PRZEGLAD.\n');
else,fprintf('WYNIK CZESCIOWY. Ponow wywolanie, aby kontynuowac.\n');end
disp(result);
end

function hits=checkPoseBatch(A,H,maps)
n=size(H,1);hits=false(n,size(maps,1));
for variant=1:size(maps,1)
    for i=1:5
        for j=i+1:6
            % Once a pose has a collision, more pairs cannot change its count.
            pending=find(~hits(:,variant)); if isempty(pending),break;end
            B=reshape(H(pending,maps(variant,i),:),[],3);
            D=reshape(H(pending,maps(variant,j),:),[],3);
            hits(pending,variant)=neck_segment_distance2(A(i,:),B,A(j,:),D)<1;
        end
        if all(hits(:,variant)),break;end
    end
end
end
function report(progress,total,names)
fprintf('\nPostep %.6f%%: %.0f / %.0f pozycji na wariant\n', ...
    100*double(progress.tested)/double(total),double(progress.tested),double(total));
for i=1:4
    fprintf('%s: %.0f pozycji z kolizja (%.6f%% sprawdzonych).\n', ...
        names{i},double(progress.collisions(i)),100*double(progress.collisions(i))/max(1,double(progress.tested)));
end
if progress.seconds>0
    rate=double(progress.tested)/progress.seconds;
    fprintf('Srednio %.0f pozycji/s (4 warianty); szacunkowo pozostalo %.1f h.\n', ...
        rate,double(total-progress.tested)/rate/3600);
end
end
function P=zeroFirst(P)
zero=all(P==0,2);P=[P(zero,:);P(~zero,:)];
end
function R=rotation(v)
cr=cosd(v(1));sr=sind(v(1));cp=cosd(v(2));sp=sind(v(2));cy=cosd(v(3));sy=sind(v(3));
R=[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr;sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr;-sp,cp*sr,cp*cr];
end
function P=readPoints(source,name)
block=regexp(source,[name '\s*=\s*\{\{([\s\S]*?)\}\};'],'tokens','once');
assert(~isempty(block),'Missing geometry');
rows=regexp(block{1},'\{\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*\}','tokens');
assert(numel(rows)==6);P=zeros(6,3);
for i=1:6,P(i,:)=double(single(str2double(rows{i})));end
end
function P=readJoint(source,name)
row=regexp(source,[name '\s*=\s*\{\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*\}'],'tokens','once');
assert(~isempty(row));P=double(single(str2double(row)));
end
