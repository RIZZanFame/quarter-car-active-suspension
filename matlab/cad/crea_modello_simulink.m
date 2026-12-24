%CREA_MODELLO_SIMULINK Crea sospensione_cad.slx: controllo in anello chiuso
%   che muove il CAD durante la simulazione. Serve Simulink, non Simscape.
%   Va eseguito una volta sola: poi apri sospensione_cad.slx e premi Run.

nome = 'sospensione_cad';
cartella = fileparts(mfilename('fullpath'));
file_modello = fullfile(cartella, [nome '.slx']);
if exist(file_modello, 'file')
    error('Esiste gia'' %s: aprilo, oppure rinominalo per ricrearlo.', file_modello);
end
if bdIsLoaded(nome), error('Chiudi prima il modello %s.', nome); end
prepara_simulink;

load_system('simulink');
new_system(nome, 'Model');
b = @(n) [nome '/' n];
add_block('simulink/Sources/From Workspace', b('Velocita strada'), ...
    'VariableName', 'strada_cad', 'Position', [40 175 130 205]);
add_block('simulink/Signal Routing/Mux', b('Ingressi'), 'Inputs', '2', ...
    'Position', [330 90 335 210]);
add_block('simulink/Continuous/State-Space', b('Quarto di veicolo'), ...
    'A', 'impianto_cad.A', 'B', '[impianto_cad.B impianto_cad.L]', ...
    'C', 'eye(4)', 'D', 'zeros(4,2)', 'X0', 'impianto_cad.x0', 'Position', [390 125 500 175]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', b('Controllo'), ...
    'MATLABFcn', 'passo_controllo', 'OutputDimensions', '1', ...
    'SampleTime', 'ctrl_cad.Ts', 'Position', [170 95 280 135]);
add_block('simulink/Math Operations/Gain', b('Escursione'), 'Gain', '[1 0 0 0]', ...
    'Multiplication', 'Matrix(K*u)', 'Position', [560 130 620 170]);
add_block('simulink/Math Operations/Gain', b('Rapporto'), 'Gain', '-amm_cad.rapporto', ...
    'Position', [670 130 730 170]);
add_block('simulink/Math Operations/Bias', b('Equilibrio'), 'Bias', 'amm_cad.equilibrio', ...
    'Position', [780 130 840 170]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', b('CAD'), ...
    'MATLABFcn', 'mostra_cad', 'OutputDimensions', '1', ...
    'SampleTime', '0.01', 'Position', [890 125 1000 175]);
add_block('simulink/Sinks/Terminator', b('Fine'), 'Position', [1040 140 1060 160]);
add_block('simulink/Sinks/Scope', b('Segnali'), 'NumInputPorts', '2', ...
    'Position', [670 220 710 270]);
add_block('simulink/Sinks/To Workspace', b('Registro'), 'VariableName', 'x_cad', ...
    'SaveFormat', 'Structure With Time', 'Position', [560 40 640 70]);

linee = {'Controllo/1', 'Ingressi/1'; 'Velocita strada/1', 'Ingressi/2'
    'Ingressi/1', 'Quarto di veicolo/1'; 'Quarto di veicolo/1', 'Controllo/1'
    'Quarto di veicolo/1', 'Escursione/1'; 'Quarto di veicolo/1', 'Registro/1'
    'Escursione/1', 'Rapporto/1'; 'Rapporto/1', 'Equilibrio/1'
    'Equilibrio/1', 'CAD/1'; 'CAD/1', 'Fine/1'
    'Escursione/1', 'Segnali/1'; 'Controllo/1', 'Segnali/2'};
for k = 1:size(linee, 1)
    add_line(nome, linee{k,1}, linee{k,2}, 'autorouting', 'on');
end
set_param(nome, 'InitFcn', 'prepara_simulink;', 'StopTime', '3', ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'p_cad.sim.dt', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'EnablePacing', 'on', 'PacingRate', '0.25');     % 4 volte piu' lento del reale
save_system(nome, file_modello);
open_system(nome);

% Prima simulazione e confronto con simula_controllo.m
uscita = sim(nome);
s = simula_controllo(ctrl_cad, strada, p_cad);
n = numel(uscita.x_cad.time);
scarto = max(abs(uscita.x_cad.signals.values(:,1) - s.escursione(1:n)));
fprintf('Scarto massimo tra Simulink e MATLAB: %.2g mm\n', 1e3*scarto);
