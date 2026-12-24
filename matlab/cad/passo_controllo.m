function u = passo_controllo(x, ctrl)
%PASSO_CONTROLLO Un passo dei controllori del progetto, da chiamare ogni Ts.
%   passo_controllo('init', ctrl)  azzera la memoria e sceglie il controllore
%   u = passo_controllo(x)         forza applicata [N], gia' limitata
%   x = [zs-zu; zs_dot; zu-zr; zu_dot], come in build_plant.m.
persistent c ws integrale filtro ePrec
if ischar(x)
    c = ctrl;  ws = [];  integrale = 0;  filtro = 0;  ePrec = 0;  u = 0;
    return
end
x = x(:);
umax = c.parameters.force_max;
switch c.type
    case 'passivo'
        u = 0;
    case 'lqr'
        u = -c.K * x;
    case 'mpc'
        [u, ws] = mpc_step(c, x, ws);
    case 'pid'
        % stesse equazioni di pid_design.m, integrate a passo Ts
        e = -x(1);
        q = exp(-c.Ts/c.Tf);  h = c.Tf/c.Ts*(1 - q);
        filtro = q*filtro + (h - q)*ePrec + (1 - h)*e;   % e lineare nel passo
        ePrec = e;
        pd = c.Kp*e + c.Kd/c.Tf*(e - filtro);
        u = pd + integrale;
        integrale = integrale + c.Ts*(c.Ki*e + ...
            pid_antiwindup(pd, integrale, umax, c.antiwindup.tracking_time));
    otherwise
        error('Controllore non riconosciuto: %s', c.type);
end
u = min(max(u, -umax), umax);
end
