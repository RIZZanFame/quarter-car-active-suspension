function y = mostra_cad(compressione)
%MOSTRA_CAD Sposta il CAD Mono_ZF alla compressione data [m]. Usata da Simulink.
persistent fig stelo molla scritta g
y = compressione;
if isempty(fig) || ~ishandle(fig)
    g = load(fullfile(fileparts(mfilename('fullpath')), 'geometria.mat'));
    fig = figure('Color', 'w', 'Position', [80 80 520 700], 'Name', 'CAD Mono_ZF (Simulink)');
    ax = axes('Parent', fig, 'Position', [0.02 0.02 0.96 0.88]);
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
    scritta = title(ax, '');
end
c = 1e3*compressione;
V = g.stelo.V;  V(:,2) = V(:,2) + c;
set(stelo, 'Vertices', in_piedi(V));
V = g.molla.V;  V(:,2) = -30 + (V(:,2) + 30)*(130 - c)/130;   % molla: 130 mm nel CAD
set(molla, 'Vertices', in_piedi(V));
set(scritta, 'String', sprintf('compressione %.1f mm', c));
drawnow limitrate
end

function W = in_piedi(V)
W = [V(:,1), -V(:,3), V(:,2)];      % la Y del CAD diventa verticale
end
