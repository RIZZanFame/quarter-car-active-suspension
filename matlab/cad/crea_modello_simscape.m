%CREA_MODELLO_SIMSCAPE Modello Simulink: controllo in anello chiuso + CAD.
%   Richiede Simulink, Simscape e Simscape Multibody. Non serve il plug-in
%   di SolidWorks: la geometria arriva da testa.stl e stelo.stl.
%   La molla non c'e', perche' in Simscape questi solidi sono rigidi.
%   NON PROVATO: su questo computer Simscape Multibody non e' installato.
%   Usa crea_modello_simulink.m, che non ne ha bisogno.

controllo = 'LQR';           % 'passivo', 'PID', 'LQR' oppure 'MPC'
nome = 'sospensione_simscape';

if exist('smimport', 'file') ~= 2
    error('Installa prima Simscape Multibody da Add-Ons > Get Add-Ons.');
end

cartella = fileparts(mfilename('fullpath'));
addpath(genpath(fileparts(cartella)));
file_modello = fullfile(cartella, [nome '.slx']);
if exist(file_modello, 'file')
    error('Esiste gia'' %s: spostalo o rinominalo, poi riprova.', file_modello);
end
if bdIsLoaded(nome), error('Chiudi prima il modello %s.', nome); end

p = params();
strada = make_bump(p);
ctrl_cad = scegli_controllo(controllo, p);
a = dati_ammortizzatore(p);
impianto_cad = build_plant(p);
strada_cad = [strada.t strada.zr_dot];

% 1. CAD: due corpi e un giunto scorrevole
smimport(fullfile(cartella, 'ammortizzatore.urdf'), 'ModelName', nome);
tutti = find_system(nome, 'Type', 'Block');
rif = strrep(get_param(tutti, 'ReferenceBlock'), newline, ' ');
giunto = tutti(strcmp(rif, 'sm_lib/Joints/Prismatic Joint'));
assert(numel(giunto) == 1, 'Giunto scorrevole non trovato nel modello importato.');
giunto = giunto{1};

% 2. Giunto comandato in posizione, forza calcolata da Simscape
imposta(giunto, 'ForceActuationMode$', 'ComputedForce');
imposta(giunto, 'MotionActuationMode$', 'InputMotion');

% 3. Controllo e quarto di veicolo
load_system('simulink');  load_system('nesl_utility');
b = @(n) [nome '/' n];
add_block('simulink/Sources/From Workspace', b('Velocita strada'), 'VariableName', 'strada_cad');
add_block('simulink/Signal Routing/Mux', b('Ingressi'), 'Inputs', '2');
add_block('simulink/Continuous/State-Space', b('Quarto di veicolo'), ...
    'A', 'impianto_cad.A', 'B', '[impianto_cad.B impianto_cad.L]', ...
    'C', 'eye(4)', 'D', 'zeros(4,2)', 'X0', 'impianto_cad.x0');
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', b('Controllo'), ...
    'MATLABFcn', 'passo_controllo', 'OutputDimensions', '1', 'SampleTime', 'ctrl_cad.Ts');
add_block('simulink/Math Operations/Gain', b('Rapporto'), ...
    'Gain', sprintf('[%.12g 0 0 0]', -a.rapporto), 'Multiplication', 'Matrix(K*u)');
add_block('simulink/Math Operations/Bias', b('Equilibrio'), 'Bias', sprintf('%.12g', a.equilibrio));
add_block('nesl_utility/Simulink-PS Converter', b('Verso Simscape'), 'Unit', 'm', ...
    'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
    'InputFilterTimeConstant', '0.001');
add_block('simulink/Sinks/To Workspace', b('Stati'), 'VariableName', 'x_cad', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/Scope', b('Forza'));

add_line(nome, 'Controllo/1', 'Ingressi/1');
add_line(nome, 'Velocita strada/1', 'Ingressi/2');
add_line(nome, 'Ingressi/1', 'Quarto di veicolo/1');
add_line(nome, 'Quarto di veicolo/1', 'Controllo/1');
add_line(nome, 'Quarto di veicolo/1', 'Rapporto/1');
add_line(nome, 'Quarto di veicolo/1', 'Stati/1');
add_line(nome, 'Controllo/1', 'Forza/1');
add_line(nome, 'Rapporto/1', 'Equilibrio/1');
add_line(nome, 'Equilibrio/1', 'Verso Simscape/1');
porte_conv = get_param(b('Verso Simscape'), 'PortHandles');
porte_giunto = get_param(giunto, 'PortHandles');
assert(numel(porte_giunto.LConn) == 2, 'Il giunto non mostra l''ingresso di posizione.');
add_line(get_param(giunto, 'Parent'), porte_conv.RConn(1), porte_giunto.LConn(2));

% 4. Simulazione e controllo incrociato con simula_controllo.m
set_param(nome, 'Solver', 'ode23t', 'MaxStep', num2str(p.sim.dt), ...
    'StopTime', num2str(strada.t(end)), 'ReturnWorkspaceOutputs', 'on', ...
    'InitFcn', sprintf('cad_controllo = ''%s''; prepara_simulink;', controllo));
Simulink.BlockDiagram.arrangeSystem(nome);
save_system(nome, file_modello);
open_system(nome);
uscita = sim(nome);
s = simula_controllo(ctrl_cad, strada, p);
x1 = squeeze(uscita.x_cad.Data);
if size(x1, 1) == 4, x1 = x1'; end
[t_sl, unici] = unique(uscita.x_cad.Time);
scarto = max(abs(interp1(t_sl, x1(unici, 1), s.t) - s.escursione));
fprintf('Scarto massimo tra Simulink e MATLAB: %.3f mm\n', 1e3*scarto);

function imposta(blocco, finale, valore)
% Cerca il nome completo del parametro, che ha come prefisso l'asse del giunto
nomi = fieldnames(get_param(blocco, 'DialogParameters'));
trovato = nomi(~cellfun('isempty', regexp(nomi, finale, 'once')));
assert(~isempty(trovato), 'Parametro %s non trovato in %s.', finale, blocco);
set_param(blocco, trovato{1}, valore);
end
