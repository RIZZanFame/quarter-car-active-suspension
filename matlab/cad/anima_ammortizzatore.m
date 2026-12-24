function anima_ammortizzatore(s, compressione, titolo, salva_video)
%ANIMA_AMMORTIZZATORE Anima il CAD Mono_ZF con i segnali della simulazione.
if nargin < 4, salva_video = false; end
g = load(fullfile(fileparts(mfilename('fullpath')), 'geometria.mat'));
finestra = [0.8 3];          % s   parte da mostrare
rallenta = 4;                % 4 = quattro volte piu' lento del reale
fps = 25;
istanti = finestra(1):1/(fps*rallenta):finestra(2);

fig = figure('Color', 'w', 'Position', [80 80 1100 640], 'Name', 'CAD Mono_ZF');
ax = axes('Parent', fig, 'Position', [0.02 0.05 0.42 0.86]);
hold(ax, 'on');
in_piedi = @(V) [V(:,1), -V(:,3), V(:,2)];     % la Y del CAD diventa verticale
disegna = @(q, col) patch('Parent', ax, 'Faces', q.F, 'Vertices', in_piedi(q.V), ...
    'FaceColor', col, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
disegna(g.testa, [0.30 0.30 0.33]);
stelo = disegna(g.stelo, [0.62 0.64 0.68]);
molla = disegna(g.molla, [0.80 0.10 0.12]);
axis(ax, 'equal');  axis(ax, 'off');
axis(ax, [-75 75 -100 60 -262 85]);
view(ax, 35, 15);
light('Parent', ax, 'Position', [1 -2 2]);
light('Parent', ax, 'Position', [-2 -1 0.5], 'Color', [0.5 0.5 0.5]);
scritta = title(ax, titolo);

segnali = {1e3*s.zr, 1e3*s.escursione, s.forza, s.accelerazione};
nomi = {'Strada (mm)', 'z_s - z_u (mm)', 'Forza (N)', 'Acc. cassa (m/s^2)'};
cursori = zeros(1, 4);
for j = 1:4
    b = axes('Parent', fig, 'Position', [0.54 0.80-0.235*(j-1) 0.42 0.15]);
    plot(b, s.t, segnali{j}, 'LineWidth', 1.3, 'Color', [0.10 0.35 0.65]);
    hold(b, 'on');  grid(b, 'on');  xlim(b, finestra);
    lim = [min(segnali{j}) max(segnali{j})];
    lim = lim + [-1 1]*max(0.08*diff(lim), 1e-3);
    ylim(b, lim);  ylabel(b, nomi{j});
    cursori(j) = plot(b, finestra([1 1]), lim, 'r', 'LineWidth', 1);
    if j == 4, xlabel(b, 'Tempo (s)'); end
end

if salva_video
    video = VideoWriter('ammortizzatore.mp4', 'MPEG-4');
    video.FrameRate = fps;  open(video);
end
alto = -30;                  % mm  appoggio superiore della molla (precarico)
L0 = 130;                    % mm  lunghezza della molla nel CAD
for t = istanti
    if ~ishandle(fig), break; end
    c = 1e3*interp1(s.t, compressione, t);
    V = g.stelo.V;  V(:,2) = V(:,2) + c;
    set(stelo, 'Vertices', in_piedi(V));
    V = g.molla.V;  V(:,2) = alto + (V(:,2) - alto)*(L0 - c)/L0;
    set(molla, 'Vertices', in_piedi(V));
    set(cursori, 'XData', [t t]);
    set(scritta, 'String', sprintf('%s   t = %.2f s   compressione %.1f mm', titolo, t, c));
    drawnow;
    if salva_video, writeVideo(video, getframe(fig)); else, pause(1/fps); end
end
if salva_video, close(video); end
end
