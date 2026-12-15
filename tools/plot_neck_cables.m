% Porownanie geometrii neutralnej szyi.
% Nie zmienia konfiguracji robota.
%
% Punkty sa odczytywane z aktualnego include/kinematyka.h.
% A_i = dolny punkt linki silnika i
% B_j = fizyczny gorny zaczep j.
%
% Osiem mapowan z dodatnim naciagiem rownowazacym w pozycji neutralnej.
% Dotyczy oryginalnej geometrii i pieciu stopni swobody.
% Nie oznacza sprawdzenia kolizji ani stabilnosci w calym zakresie ruchu.

scriptDir = fileparts(mfilename('fullpath'));
rootDir = fileparts(scriptDir);

source = fileread(fullfile(rootDir,'include','kinematyka.h'));

A = readPoints(source,'NECK_BASE');
B = readPoints(source,'NECK_HEAD');
Aoriginal = A;
Amodified = A;
Amodified([1 2],1) = 60;
Amodified2 = Amodified;
Amodified2([3 4],1) = -30;

%% ------------------------------------------------------------------------
% Mapowania linek
% -------------------------------------------------------------------------

maps = [
    1 2 5 6 3 4;
    3 4 1 2 5 6;
    3 4 3 4 5 6;
    1 2 3 4 5 6;
    3 4 5 6 3 4;
    3 4 5 6 1 2;
    1 2 5 6 1 2;
    1 2 1 2 5 6
];

assert( ...
    all(maps >= 1 & maps <= 6 & maps == fix(maps),'all'), ...
    'Niepoprawne mapowanie zaczepow.');

%% ------------------------------------------------------------------------
% Kolory
% -------------------------------------------------------------------------

colors = lines(6);

%% ------------------------------------------------------------------------
% Automatyczne granice wykresow
%
% Bez sztucznego:
% xlim([-65 65])
% ylim([-65 65])
% zlim([-12 122])
%
% Margines tylko kilka procent rzeczywistej geometrii.
% -------------------------------------------------------------------------

allPoints = [
    A;
    Amodified;
    Amodified2;
    B;
    0 0 0;
    0 0 107
];

xyzMin = min(allPoints,[],1);
xyzMax = max(allPoints,[],1);

xyzSpan = xyzMax - xyzMin;

% 3% marginesu, ale minimum 1 mm.
padding = max(0.03 .* xyzSpan,[1 1 1]);

xLimits = [
    xyzMin(1)-padding(1), ...
    xyzMax(1)+padding(1)
];

yLimits = [
    xyzMin(2)-padding(2), ...
    xyzMax(2)+padding(2)
];

zLimits = [
    xyzMin(3)-padding(3), ...
    xyzMax(3)+padding(3)
];

%% ------------------------------------------------------------------------
% Figure
% -------------------------------------------------------------------------

figures = gobjects(1,7);
axesList = gobjects(1,24);

for window = 1:7

jointHeight = 107;

if window <= 2
    A = Aoriginal;
    geometryLabel = 'Oryginalne punkty';
elseif window <= 4
    A = Amodified;
    geometryLabel = 'A1.x = 60 mm, A2.x = 60 mm';
elseif window <= 6
    A = Amodified2;
    geometryLabel = 'A1/A2.x = 60 mm, A3/A4.x = -30 mm';
else
    A = [10 -45 0; 62.35 36 0; 57.35 44.64 0; ...
        -57.35 44.64 0; -62.35 36 0; -10 -45 0];
    % Stare B sa lokalne wzgledem glowy na z=105 mm.
    jointHeight = 105;
    B = [23.43 -10.26 -20; 19.24 34.61 -20; ...
        -19.24 34.61 -20; -23.43 -10.26 -20] + [0 0 jointHeight];
    geometryLabel = 'Stary uklad: J2.z=105 mm, B.z=85 mm';
end
firstVariant = 4*mod(window-1,2)+1;

fig = figure( ...
    'Name',sprintf('Szyja - %s - warianty %d-%d', ...
        geometryLabel,firstVariant,firstVariant+3), ...
    'Color','w', ...
    'Units','normalized', ...
    'OuterPosition',[0 0 1 1]);

figures(window) = fig;

layoutSize = 2;
panels = (4*window-3):(4*window);
if window == 7
    layoutSize = 1;
    panels = 25;
    fig.Name = ['Szyja - ' geometryLabel];
    points = [A; B; 0 0 0; 0 0 jointHeight];
    lo = min(points,[],1);
    hi = max(points,[],1);
    margin = max(0.08*(hi-lo),[3 3 3]);
    xLimits = [lo(1)-margin(1),hi(1)+margin(1)];
    yLimits = [lo(2)-margin(2),hi(2)+margin(2)];
    zLimits = [lo(3)-margin(3),hi(3)+margin(3)];
end
layout = tiledlayout( ...
    fig, ...
    layoutSize,layoutSize, ...
    'TileSpacing','loose', ...
    'Padding','loose');

%% ========================================================================
% Panele
% ========================================================================

for panel = panels
    variant = mod(panel-1,8)+1;
    map = maps(variant,:);
    if window == 7
        map = [1 1 2 3 4 4];
    end

    ax = nexttile(layout);

    if window <= 6
        axesList(panel) = ax;
    end

    hold(ax,'on');

    %% --------------------------------------------------------------------
    % Kontury A i B
    %
    % Kontury tylko ulatwiaja orientacje.
    % Nie przedstawiaja rzeczywistego obrysu mechaniki.
    % ---------------------------------------------------------------------

    pointSets = {A,B};

    for p = 1:numel(pointSets)

        P = pointSets{p};

        hull = convhull(P(:,1),P(:,2));

        plot3( ...
            ax, ...
            P(hull,1), ...
            P(hull,2), ...
            P(hull,3), ...
            '--', ...
            'Color',[0.7 0.7 0.7], ...
            'LineWidth',1.0, ...
            'HandleVisibility','off');

    end

    %% --------------------------------------------------------------------
    % Os szyi / punkty J1 i J2
    % ---------------------------------------------------------------------

    plot3( ...
        ax, ...
        [0 0], ...
        [0 0], ...
        [0 jointHeight], ...
        'k:', ...
        'LineWidth',1.5, ...
        'HandleVisibility','off');

    scatter3( ...
        ax, ...
        [0 0], ...
        [0 0], ...
        [0 jointHeight], ...
        65, ...
        'k', ...
        'filled', ...
        'HandleVisibility','off');

    text( ...
        ax, ...
        2,2,0, ...
        'J1', ...
        'FontWeight','bold');

    text( ...
        ax, ...
        2,2,jointHeight, ...
        'J2', ...
        'FontWeight','bold');

    %% --------------------------------------------------------------------
    % Linki
    % ---------------------------------------------------------------------

    for i = 1:6

        j = map(i);

        endpoints = [
            A(i,:);
            B(j,:)
        ];

        plot3( ...
            ax, ...
            endpoints(:,1), ...
            endpoints(:,2), ...
            endpoints(:,3), ...
            'Color',colors(i,:), ...
            'LineWidth',2.5, ...
            'DisplayName', ...
            sprintf('Silnik %d: A%d -> B%d',i,i,j));

        % Punkt dolny A

        scatter3( ...
            ax, ...
            A(i,1), ...
            A(i,2), ...
            A(i,3), ...
            65, ...
            colors(i,:), ...
            's', ...
            'filled', ...
            'HandleVisibility','off');

        % Punkt gorny B

        scatter3( ...
            ax, ...
            B(j,1), ...
            B(j,2), ...
            B(j,3), ...
            65, ...
            colors(i,:), ...
            'o', ...
            'filled', ...
            'HandleVisibility','off');

    end

    %% --------------------------------------------------------------------
    % Oznaczenia punktow A i B
    % ---------------------------------------------------------------------

    for i = 1:6

        text( ...
            ax, ...
            A(i,1), ...
            A(i,2), ...
            A(i,3)-3, ...
            sprintf('A%d',i), ...
            'FontWeight','bold', ...
            'HorizontalAlignment','center');

    end

    for i = 1:size(B,1)
        text( ...
            ax, ...
            B(i,1), ...
            B(i,2), ...
            B(i,3)+3, ...
            sprintf('B%d',i), ...
            'FontWeight','bold', ...
            'HorizontalAlignment','center');

    end

    %% --------------------------------------------------------------------
    % Wyglad osi
    % ---------------------------------------------------------------------

    rho = localCableMargin(A,B,map,jointHeight) * pi / 180; % mm/stopien
    marginLabel = sprintf('rho = %.5f mm/%c',rho,176);
    if isnan(rho)
        marginLabel = 'Brak dodatniego zbilansowania / rho niewyznaczone';
    end
    title( ...
        ax, ...
        marginLabel, ...
        'FontSize',11, ...
        'Interpreter','none');

    xlabel(ax,'X [mm]');
    ylabel(ax,'Y [mm]');
    zlabel(ax,'Z [mm]');

    grid(ax,'on');
    box(ax,'on');

    % Zachowanie prawdziwych proporcji geometrycznych.

    axis(ax,'equal');
    axis(ax,'vis3d');

    % Wspolny zakres i niezmienione proporcje geometrii.

    xlim(ax,xLimits);
    ylim(ax,yLimits);
    zlim(ax,zLimits);

    % Widok 3D.
    % Bez wymuszania CameraPosition i CameraViewAngle.

    view(ax,38,22);

    ax.Projection = 'orthographic';

    % Legenda WEWNATRZ panelu.
    % southoutside zabieralo bardzo duzo miejsca osi.

    legend( ...
        ax, ...
        'Location','northeast', ...
        'FontSize',7);

end

%% ------------------------------------------------------------------------
% Opis calej figury
% -------------------------------------------------------------------------

title( ...
    layout, ...
    sprintf('Warianty %d-%d: %s', ...
        firstVariant,firstVariant+3,geometryLabel));

subtitle( ...
    layout, ...
    ['Kwadraty: podstawa A | Kola: zaczepy B | ' ...
     'Kryterium lokalne w zerze | Kolizje niesprawdzone']);

if window == 7
    title(layout,geometryLabel);
end

rotate3d(fig,'on');

end

%% ------------------------------------------------------------------------
% Synchronizacja kamer
%
% Obracanie jednego wykresu obraca pozostale.
% -------------------------------------------------------------------------

drawnow;

% Zapas miejsca w kazdym panelu, takze podczas obrotu.
% Najpierw ustalamy skale po zakonczeniu ukladu obu okien,
% dopiero potem laczymy kamery (linkprop kopiuje pierwsza kamere).
viewAngles = zeros(1,numel(axesList));
for panel = 1:numel(axesList)
    viewAngles(panel) = axesList(panel).CameraViewAngle;
end
commonViewAngle = max(viewAngles) * 1.3;
for panel = 1:numel(axesList)
    axesList(panel).CameraViewAngle = commonViewAngle;
end

cameraLink = linkprop( ...
    axesList, ...
    { ...
        'CameraPosition', ...
        'CameraTarget', ...
        'CameraUpVector', ...
        'CameraViewAngle' ...
    });

for window = 1:6
    setappdata(figures(window),'CameraLink',cameraLink);
end

%% ------------------------------------------------------------------------
% Eksport
% -------------------------------------------------------------------------

outputDir = fullfile(rootDir,'build');

if ~isfolder(outputDir)
    mkdir(outputDir);
end

for window = 1:7
    exportgraphics( ...
        figures(window), ...
        fullfile(outputDir,sprintf('neck_cables_balanced_%d.png',window)), ...
        'Resolution',180);
end

%% ========================================================================
% Funkcje lokalne
% ========================================================================

function rho = localCableMargin(A,B,map,jointHeight)
    % q = [roll dol, pitch dol, roll gora, pitch gora, yaw gora], radiany.
    % Pochodne pelnych dlugosci 3D w pozycji zerowej.
    % Obrot punktu: dP/dkat = os obrotu x (P - srodek obrotu).
    joint = [0 0 jointHeight];
    J = zeros(6,5);
    for i = 1:6
        a = A(i,:);
        b = B(map(i),:);
        L = norm(b-a);
        direction = (b-a) / L;
        bottom = cross(b,direction);
        top = cross(b-joint,direction);
        J(i,:) = [bottom(1:2), top];
    end

    % Szesc wierszy J tworzy simpleks w przestrzeni pieciu katow.
    % Dodatnie wspolrzedne barycentryczne zera potwierdzaja zbilansowanie.
    M = [J'; ones(1,6)];
    rho = NaN;
    if rank(J) < 5 || rcond(M) < 1e-12
        warning('Geometria osobliwa: nie mozna wyznaczyc dodatniego marginesu.');
        return;
    end
    tensions = M \ [zeros(5,1); 1];
    if any(tensions <= 1e-10)
        warning('Brak scisle dodatniego zbilansowania: rho nie wyznaczone.');
        return;
    end

    % rho = min_{norm(u)=1} max(J*u).
    % Gdy zero lezy wewnatrz simpleksu, jest to odleglosc do jego
    % najblizszej sciany. Kazda sciana zawiera piec z szesciu wierszy.
    % Normalna sciany jest kombinacja WSZYSTKICH pieciu osi, nie testem
    % pojedynczej osi. Nie potrzeba siatki kierunkow ani toolboxa.
    rho = Inf;
    for omitted = 1:6
        rows = setdiff(1:6,omitted);
        normal = J(rows,:) \ ones(5,1);
        distance = 1 / norm(normal);
        rho = min(rho,distance);
    end
end

function P = readPoints(source,name)

    pattern = [ ...
        name ...
        '\s*=\s*\{\{([\s\S]*?)\}\};' ...
    ];

    block = regexp( ...
        source, ...
        pattern, ...
        'tokens', ...
        'once');

    assert( ...
        ~isempty(block), ...
        'Nie znaleziono %s', ...
        name);

    rows = regexp( ...
        block{1}, ...
        ['\{\s*' ...
         '([-\d.]+)f?\s*,\s*' ...
         '([-\d.]+)f?\s*,\s*' ...
         '([-\d.]+)f?\s*' ...
         '\}'], ...
        'tokens');

    assert( ...
        numel(rows) == 6, ...
        'Oczekiwano 6 punktow %s', ...
        name);

    P = zeros(6,3);

    for n = 1:6
        P(n,:) = str2double(rows{n});
    end

    assert( ...
        all(isfinite(P),'all'), ...
        'Niepoprawne wspolrzedne');

end
