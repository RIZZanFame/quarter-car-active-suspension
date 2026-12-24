function ctrl = scegli_controllo(nome, p)
%SCEGLI_CONTROLLO Progetta il controllore con le funzioni del progetto.
%   nome: 'passivo', 'PID', 'LQR' oppure 'MPC'
switch lower(nome)
    case 'passivo'
        ctrl = struct('type', 'passivo', 'Ts', p.sim.dt);
    case 'pid'
        ctrl = pid_design(p);       % la taratura puo' richiedere un po'
        ctrl.Ts = p.sim.dt;
    case 'lqr'
        ctrl = lqr_design(p);
    case 'mpc'
        ctrl = mpc_design(p);
    otherwise
        error('Scegli ''passivo'', ''PID'', ''LQR'' oppure ''MPC''.');
end
ctrl.parameters = p;
end
