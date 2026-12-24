%AVVIA_COLLEGAMENTO Muove il CAD Mono_ZF con il controllo del progetto.
%   Metti la cartella "cad" dentro la tua cartella "matlab", poi premi Run.
%   Basta MATLAB: non servono Simulink, plug-in o SolidWorks.

controllo = 'LQR';           % 'passivo', 'PID', 'LQR' oppure 'MPC'
salva_video = false;         % true: scrive anche ammortizzatore.mp4

cartella = fileparts(mfilename('fullpath'));
addpath(genpath(fileparts(cartella)));
if exist('build_plant', 'file') ~= 2
    error('Metti la cartella "cad" dentro la cartella "matlab" del progetto.');
end

p = params();
strada = make_bump(p);
ctrl = scegli_controllo(controllo, p);
sim_cad = simula_controllo(ctrl, strada, p);
a = dati_ammortizzatore(p);

compressione = a.equilibrio - a.rapporto*sim_cad.escursione;
fprintf('\n%s: escursione max %.1f mm, forza max %.0f N, accelerazione RMS %.3f m/s^2\n', ...
    controllo, 1e3*max(abs(sim_cad.escursione)), max(abs(sim_cad.forza)), ...
    sqrt(trapz(sim_cad.t, sim_cad.accelerazione.^2)/sim_cad.t(end)));
fprintf('Ammortizzatore: da %.1f a %.1f mm di compressione su %.1f mm\n', ...
    1e3*min(compressione), 1e3*max(compressione), 1e3*a.corsa);
if min(compressione) < 0 || max(compressione) > a.corsa
    warning('Il movimento supera la corsa dell''ammortizzatore nel CAD.');
end

anima_ammortizzatore(sim_cad, compressione, controllo, salva_video);
