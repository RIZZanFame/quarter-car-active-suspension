%PREPARA_SIMULINK Dati per sospensione_cad.slx. Il modello lo esegue da solo
%   ogni volta che premi Run: per cambiare controllo modifica questa riga,
%   oppure imposta cad_controllo prima di aprire il modello.
controllo = 'LQR';           % 'passivo', 'PID', 'LQR' oppure 'MPC'
if exist('cad_controllo', 'var') && ~isempty(cad_controllo)
    controllo = cad_controllo;
end

addpath(genpath(fileparts(fileparts(mfilename('fullpath')))));
p_cad = params();
strada = make_bump(p_cad);
strada_cad = [strada.t strada.zr_dot];
impianto_cad = build_plant(p_cad);
amm_cad = dati_ammortizzatore(p_cad);
ctrl_cad = scegli_controllo(controllo, p_cad);
passo_controllo('init', ctrl_cad);
