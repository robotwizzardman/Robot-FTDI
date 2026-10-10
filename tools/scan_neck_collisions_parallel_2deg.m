function result = scan_neck_collisions_parallel_2deg(maxBatches,checkpointPath,numWorkers)
% Parallel exhaustive 2-degree grid for the current GUI neck limits, all four routings.
% Usage: scan_neck_collisions_parallel_2deg
% Ctrl+C stops the scan; repeat the command to resume from its checkpoint.
% Optional maxBatches limits THIS invocation (useful for a timing/validation run).
% A pose counts once per routing, even when several cable pairs collide.
% Cable-to-cable and cable-to-support checks. Support: J1-J2 cylinder, diameter 10 mm.
% Other body parts, tension and stability are not checked.
% A finite angular grid does not guarantee clearance between grid points.
if nargin<1,maxBatches=inf;end
if nargin<3,numWorkers=4;end
assert(isscalar(numWorkers) && isfinite(numWorkers) && numWorkers>=1 && numWorkers==fix(numWorkers));
assert(isscalar(maxBatches) && maxBatches>0 && (isinf(maxBatches) || maxBatches==fix(maxBatches)));
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<2,checkpointPath=fullfile(root,'build','neck_collision_parallel_2deg_progress.mat');end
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
angles=-limit:2:limit;
[r,p,y]=ndgrid(angles,angles,angles);
top=[r(:),p(:),y(:)];
bottom=top(r(:).^2+p(:).^2<=limit^2,:);
% Zero pose first; then every other grid point exactly once.
top=zeroFirst(top); bottom=zeroFirst(bottom);
batchSize=4096;
chunks=ceil(size(top,1)/batchSize);
total=uint64(size(top,1))*uint64(size(bottom,1));
signature=struct('version',2,'supportRadiusMm',5,'A',A,'B',B,'J1',J1,'J2',J2,'maps',maps, ...
    'angles',angles,'thresholdMm',1,'batchSize',batchSize);
progress=struct('signature',signature,'nextBatch',1,'tested',uint64(0), ...
    'collisions',zeros(1,4,'uint64'),'pairCollisions',zeros(1,4,'uint64'), ...
    'supportCollisions',zeros(1,4,'uint64'),'seconds',0);
if isfile(checkpointPath)
    previous=load(checkpointPath,'progress');
    assert(isequal(previous.progress.signature,signature), ...
        'Checkpoint geometry/settings differ. Use another checkpointPath.');
    progress=previous.progress;
end
fprintf('Krok 2 stopnie, prog < 1 mm. Pozycji na wariant: %.0f.\n',double(total));
fprintf('Zero: ');
[zeroHits,zeroSupport]=checkPoseBatch(A,reshape(B,1,6,3),maps,J1,J2);
zeroHits=zeroHits|zeroSupport;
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
assert(license('test','Distrib_Computing_Toolbox') && exist('gcp','file')~=0 && exist('parpool','file')~=0, ...
    'Parallel Computing Toolbox must be installed and licensed to run this parallel scan.');
pool=gcp('nocreate');
if isempty(pool),pool=parpool('Threads',numWorkers);end
fprintf('Pracownicy rownolegli: %d.\n',pool.NumWorkers);
runClock=tic; savedSeconds=progress.seconds;
firstBatch=progress.nextBatch;
lastBatch=min(size(bottom,1)*chunks,firstBatch+maxBatches-1);
% Commit a complete wave of consecutive batches, so restarting never double-counts.
waveSize=max(1,pool.NumWorkers*2);
for waveStart=firstBatch:waveSize:lastBatch
    ids=waveStart:min(waveStart+waveSize-1,lastBatch);
    counts=zeros(numel(ids),4,'uint64'); pairCounts=counts;supportCounts=counts; sizes=zeros(numel(ids),1,'uint64');
    parfor task=1:numel(ids)
        batch=ids(task);
        bottomIndex=floor((batch-1)/chunks)+1;
        chunk=mod(batch-1,chunks);
        indices=chunk*batchSize+1:min((chunk+1)*batchSize,size(top,1));
        R=rotation(bottom(bottomIndex,:));
        H=zeros(numel(indices),6,3);
        for i=1:6
            points=reshape(upper(indices,i,:),[],3);
            H(:,i,:)=reshape((points-J1)*R.'+J1,[],1,3);
        end
        supportEnd=J1+(J2-J1)*R.';
        [hits,supportHits]=checkPoseBatch(A,H,maps,J1,supportEnd);
        counts(task,:)=uint64(sum(hits|supportHits,1));
        pairCounts(task,:)=uint64(sum(hits,1));
        supportCounts(task,:)=uint64(sum(supportHits,1));
        sizes(task)=uint64(numel(indices));
    end
    progress.collisions=progress.collisions+sum(counts,1,'native');
    progress.pairCollisions=progress.pairCollisions+sum(pairCounts,1,'native');
    progress.supportCollisions=progress.supportCollisions+sum(supportCounts,1,'native');
    progress.tested=progress.tested+sum(sizes,'native');
    progress.nextBatch=ids(end)+1;
    progress.seconds=savedSeconds+toc(runClock);
    tempPath=[checkpointPath '.tmp.mat']; save(tempPath,'progress');
    [ok,message]=movefile(tempPath,checkpointPath,'f');assert(ok,message);
    report(progress,total,names);
end
result=table(string(names(:)),repmat(progress.tested,4,1),progress.collisions(:),progress.pairCollisions(:),progress.supportCollisions(:), ...
    100*double(progress.collisions(:))/max(1,double(progress.tested)), ...
    'VariableNames',{'Wariant','SprawdzonePozycje','PozycjeZKolizja','LinkaLinka','LinkaPodpora','Procent'});
if progress.tested==total,fprintf('ZAKONCZONO PELNY PRZEGLAD.\n');
else,fprintf('WYNIK CZESCIOWY. Ponow wywolanie, aby kontynuowac.\n');end
disp(result);
end

function [hits,supportHits]=checkPoseBatch(A,H,maps,J1,J2)
n=size(H,1);hits=false(n,size(maps,1));supportHits=hits;
for variant=1:size(maps,1)
    for i=1:6
        pending=find(~supportHits(:,variant));if isempty(pending),break;end
        B=reshape(H(pending,maps(variant,i),:),[],3);
        supportHits(pending,variant)=neck_cylinder_collision(A(i,:),B,J1,J2,5,1);
    end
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
fprintf('Pozostalo %.0f pozycji na wariant.\n',double(total-progress.tested));
for i=1:4
    fprintf('%s: %.0f pozycji z kolizja (%.6f%% sprawdzonych).\n', ...
        names{i},double(progress.collisions(i)),100*double(progress.collisions(i))/max(1,double(progress.tested)));
    fprintf('  Linka-linka: %.0f; linka-podpora: %.0f (kategorie moga sie pokrywac).\n',double(progress.pairCollisions(i)),double(progress.supportCollisions(i)));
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
