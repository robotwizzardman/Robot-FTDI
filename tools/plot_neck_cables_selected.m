% Cztery wybrane modele. Bez eksportu PNG i bez uruchamiania duzego skryptu.
% Male ruchy wokol zera; wszystkie wyniki w mm/stopien.
% Rysunki maja rozmiar szerokosci strony LaTeX i sa eksportowane do wektorowych PDF
% (neck_cables_M1.pdf ... obok skryptu); wstawiac z width=\textwidth.

FIG_WIDTH_CM  = 16;     % szerokosc rysunku = \textwidth
FIG_HEIGHT_CM = 9;
FONT_SIZE     = 8;      % w pt; przy width=\textwidth zostaje w dokumencie bez skalowania
EXPORT_PDF    = true;

rootDir = fileparts(fileparts(mfilename('fullpath')));
source = fileread(fullfile(rootDir,'include','kinematyka.h'));
A = readPoints(source,'NECK_BASE');
B = readPoints(source,'NECK_HEAD');
A60 = A;
A60([1 2],1) = 60;
A60([3 4],1) = -30;
A20 = A60;
A20([3 4],1) = -20;
Aold = [10 -45 0; 62.35 36 0; 57.35 44.64 0; ...
    -57.35 44.64 0; -62.35 36 0; -10 -45 0];
Bold = [23.43 -10.26 85; 19.24 34.61 85; ...
    -19.24 34.61 85; -23.43 -10.26 85];
bases = {A,A60,Aold,A20};
heads = {B,B,Bold,B};
maps = {[1 2 5 6 3 4],[1 2 5 6 3 4],[1 1 2 3 4 4],[1 2 5 6 3 4]};
heights = [107 107 105 107];
names = {'Oryginalne punkty - wariant 1', ...
    'A1/A2.x = 60 mm, A3/A4.x = -30 mm - wariant 1', ...
    'Stary model - J2.z=105, B.z=85 mm', ...
    'A1/A2.x = 60 mm, A3/A4.x = -20 mm - wariant 1'};

% Kolejnosc: roll dol, pitch dol, roll gora, pitch gora, yaw gora.
% Trzy kombinacje kompensujace: przeciwne roll, przeciwne pitch,
% oba te ruchy jednoczesnie. Kazdy kierunek ma norme katowa 1 stopien.
directions = [eye(5); 1 0 -1 0 0; 0 1 0 -1 0; 1 1 -1 -1 0];
directions = directions ./ sqrt(sum(directions.^2,2));
labels = {'J1: roll / X','J1: pitch / Y','J2: roll / X', ...
    'J2: pitch / Y','J2: yaw / Z', ...
    'Roll / X: J1 - J2','Pitch / Y: J1 - J2', ...
    '(Roll X + pitch Y): J1 - J2'};
colors = lines(6);
maxResults = zeros(numel(labels),numel(bases));
sumResults = zeros(numel(labels),numel(bases));
rhoResults = zeros(1,numel(bases));

for model = 1:numel(bases)
    A = bases{model};
    B = heads{model};
    map = maps{model};
    h = heights(model);
    J = zeros(6,5);
    for i = 1:6
        b = B(map(i),:);
        direction = (b-A(i,:)) / norm(b-A(i,:));
        bottom = cross(b,direction);
        top = cross(b-[0 0 h],direction);
        J(i,:) = [bottom(1:2),top];
    end
    % Odpowiednik rho dla ustalonej osi/prostej ruchu:
    % min(max(J*u),max(-J*u)); sprawdzamy OBA zwroty ruchu.
    changes = J * directions';
    scores = min(max(changes,[],1),max(-changes,[],1)) * pi/180;
    % Sumujemy tylko wydluzenia: skracajace sie linki nie odejmuja wyniku.
    % Slabszy zwrot wybieramy niezaleznie dla MAX i SUMA.
    sumScores = min(sum(max(changes,0),1), ...
        sum(max(-changes,0),1)) * pi/180;
    rho = localMargin(J) * pi/180;
    maxResults(:,model) = scores(:);
    sumResults(:,model) = sumScores(:);
    rhoResults(model) = rho;

    fig = figure('Name',names{model},'Color','w','Units','centimeters', ...
        'Position',[2 2 FIG_WIDTH_CM FIG_HEIGHT_CM]);
    ax = axes(fig,'Position',[0.06 0.10 0.50 0.78]);
    hold(ax,'on');
    for i = 1:6
        p = [A(i,:);B(map(i),:)];
        plot3(ax,p(:,1),p(:,2),p(:,3),'-','Color',colors(i,:),'LineWidth',1.2);
        scatter3(ax,A(i,1),A(i,2),A(i,3),12,colors(i,:),'s','filled');
        text(ax,A(i,1),A(i,2),A(i,3)-3,sprintf('A%d',i),'FontSize',FONT_SIZE);
    end
    scatter3(ax,B(:,1),B(:,2),B(:,3),12,'k','filled');
    for i = 1:size(B,1)
        text(ax,B(i,1),B(i,2),B(i,3)+3,sprintf('B%d',i),'FontSize',FONT_SIZE);
    end
    plot3(ax,[0 0],[0 0],[0 h],'k:','LineWidth',0.8);
    text(ax,0,0,-7,'J1 - dol','FontWeight','bold','FontSize',FONT_SIZE);
    text(ax,0,0,h-7,'J2 - gora','FontWeight','bold','FontSize',FONT_SIZE);
    drawRotationAxes(ax,[0 0 0],false,FONT_SIZE);
    drawRotationAxes(ax,[0 0 h],true,FONT_SIZE);
    axis(ax,'equal');
    axis(ax,'vis3d');
    grid(ax,'on');
    set(ax,'FontSize',FONT_SIZE,'TitleFontSizeMultiplier',1.0,'LabelFontSizeMultiplier',1.0);
    xlabel(ax,'X [mm]'); ylabel(ax,'Y [mm]'); zlabel(ax,'Z [mm]');
    view(ax,38,22);
    ax.Projection = 'orthographic';
    title(ax,{names{model},sprintf('rho globalne = %.5f mm/%c',rho,176)}, ...
        'Interpreter','none','FontWeight','normal');

    description = {'X czerwony = roll; Y zielony = pitch;', ...
        'Z niebieski = yaw. J1 dol, J2 gora.', ...
        'Strzalki pokazuja dodatnie kierunki osi.', ...
        'Dodatni obrot: regula prawej dloni.', '', ...
        sprintf('Kryterium kierunkowe [mm/%c]',176), ...
        'MAX: jedna linka | SUMA: wszystkie wydluzane', ...
        'Kazda kolumna: minimum z dwoch zwrotow','', ...
        'Ruch: MAX | SUMA'};
    for i = 1:numel(labels)
        description{end+1} = sprintf('%s: %.4f | %.4f', ...
            labels{i},scores(i),sumScores(i));
    end
    annotation(fig,'textbox',[0.58 0.04 0.42 0.92], ...
        'String',description,'Interpreter','none','EdgeColor','none', ...
        'FontSize',FONT_SIZE,'VerticalAlignment','middle');
    rotate3d(fig,'on');
    if EXPORT_PDF
        out = fullfile(rootDir,'tools',sprintf('neck_cables_M%d.pdf',model));
        exportgraphics(fig,out,'ContentType','vector','BackgroundColor','white');
        fprintf('Zapisano %s\n',out);
    end
end

% Zestawienie wszystkich modeli obok siebie w Command Window.
fprintf('\n=== POROWNANIE LINEK: male ruchy, mm/stopien ===\n');
for model = 1:numel(bases)
    fprintf('M%d: %s\n',model,names{model});
end
fprintf('MAX i SUMA: minimum z obu zwrotow, liczone niezaleznie.\n');
fprintf('SUMA obejmuje tylko dodatnie wydluzenia; nie jest suma sil.\n\n');
fprintf('%-32s','Ruch');
for model = 1:numel(bases)
    fprintf(' | %10s %10s',sprintf('M%d MAX',model),sprintf('M%d SUMA',model));
end
fprintf('\n%s\n',repmat('-',1,32+25*numel(bases)));
for i = 1:numel(labels)
    fprintf('%-32s',labels{i});
    for model = 1:numel(bases)
        fprintf(' | %10.5f %10.5f',maxResults(i,model),sumResults(i,model));
    end
    fprintf('\n');
end
fprintf('\nGlobalne rho (minimum po wszystkich kierunkach):\n');
for model = 1:numel(bases)
    fprintf('M%d: %.5f mm/stopien\n',model,rhoResults(model));
end
fprintf('NaN oznacza, ze dodatniego globalnego rho nie wyznaczono.\n');

function drawRotationAxes(ax,origin,hasYaw,fontSize)
    axisColors = [0.85 0.1 0.1; 0.05 0.55 0.15; 0.1 0.3 0.9];
    axisLabels = {'X / roll','Y / pitch','Z / yaw'};
    if ~hasYaw
        axisLabels{3} = 'Z (yaw zablokowany)';
    end
    directions = eye(3);
    for k = 1:3
        arrow = directions(k,:) * 22;
        quiver3(ax,origin(1),origin(2),origin(3), ...
            arrow(1),arrow(2),arrow(3),0, ...
            'Color',axisColors(k,:),'LineWidth',1,'MaxHeadSize',0.35);
        endpoint = origin + directions(k,:) * 26;
        text(ax,endpoint(1),endpoint(2),endpoint(3),axisLabels{k}, ...
            'Color',axisColors(k,:),'FontWeight','bold','FontSize',fontSize);
    end
end

function rho = localMargin(J)
    % Odleglosc zera od najblizszej sciany simpleksu wierszy J.
    M = [J';ones(1,6)];
    rho = NaN;
    if rank(J)<5 || rcond(M)<1e-12
        return;
    end
    tensions = M \ [zeros(5,1);1];
    if any(tensions<=1e-10)
        return;
    end
    rho = Inf;
    for omitted = 1:6
        normal = J(setdiff(1:6,omitted),:) \ ones(5,1);
        rho = min(rho,1/norm(normal));
    end
end

function P = readPoints(source,name)
    block = regexp(source,[name '\s*=\s*\{\{([\s\S]*?)\}\};'],'tokens','once');
    assert(~isempty(block),'Nie znaleziono %s',name);
    rows = regexp(block{1}, ...
        '\{\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*\}', 'tokens');
    assert(numel(rows)==6,'Oczekiwano 6 punktow');
    P = zeros(6,3);
    for i = 1:6
        P(i,:) = str2double(rows{i});
    end
    assert(all(isfinite(P),'all'),'Niepoprawne wspolrzedne');
end
