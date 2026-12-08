% model.m - model quarter car
ms = 400; mu = 50; ks = 2e4; bs = 2e3; kt = 2.5e5;   % parameters
Fmax = 2000; tmax = 0.08;                            % limit: force [N] and suspension travel [m]

% stati: x = [zs; zs_dot; zu; zu_dot] input: Fa, zr (road)
A = [  0       1       0           0;
     -ks/ms  -bs/ms   ks/ms       bs/ms;
       0       0       0           1;
      ks/mu   bs/mu  -(ks+kt)/mu  -bs/mu];
B = [0; 1/ms; 0; -1/mu];        % input Fa
E = [0; 0; 0; kt/mu];           % input road zr

% output: 	suspension travel, acceleration of the upper mass, dynamic tire load
C = [1 0 -1 0;  A(2,:);  0 0 -kt 0];
D = [0 0;  1/ms 0;  0 kt];

plant = ss(A, [B E], C, D);
plant.InputName  = {'Fa', 'zr'};
plant.OutputName = {'travel', 'zs_ddot', 'dFt'};