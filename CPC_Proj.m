% Proiect Festo. Ruleaza sectiunile de mai jos in ordine.
% Etapa 2 este realizata in modelul Simulink existent.

%% Etapa 1 - Parametrii modelului neliniar
A = 332.5;                  % aria rezervorului [cm^2]
C = 9;                      % coeficientul evacuarii: qe = C*sqrt(h)
k = 0.035;                  % rezistenta circuitului hidraulic
k1 = 0.624; k2 = -0.015; k3 = -0.0006;
Rm = 3;                     % rezistenta motorului [ohm]
keta = 8e-5;                % coeficientul randamentului
k11 = k2^2 + 4*(k-k3)*k1;
k12 = 8*(k-k3);
k13 = 2*(k-k3);
epsilon = 0.001;            % evita impartirea la zero in calculul curentului
Tf = 1;                     % constanta filtrului [s]
h0 = 0; q0 = 0;             % conditii initiale: nivel [cm], debit [cm^3/s]
ua_initial = 0; ua_final = 5; t_step = 1;
t_stop = 1000;

%% Etapa 3 - Identificarea functiei de transfer (pag. 26-29)
% Valori citite din raspunsul procesului la treapta 5 -> 5.5 V.
u_op = 5;                  % comanda initiala [V]
h_op = 10.5;               % nivelul initial de echilibru [cm]
q_op = 29.2;               % debitul initial de echilibru [cm^3/s]
u_final = 5.5;             % comanda dupa treapta [V]
h_final = 13;         % nivelul final citit din grafic [cm]

delta_u = u_final - u_op;
delta_h = h_final - h_op
K_h = delta_h/delta_u;     % amplificare pentru nivelul in cm
Kp_proces = K_h/3         % includem traductorul de 1/3 V/cm

h_63 = h_op + 0.63*delta_h % nivelul la 63.2% din variatia finala
t_treapta_id = 10;          % momentul aplicarii treptei [s]
t_63 = 170;                 % momentul citit din grafic, rotunjit [s]
Tp_proces = t_63 - t_treapta_id; % constanta de timp, aproximativ 160 s
Hp = tf(Kp_proces, [Tp_proces 1])

% Setarile pentru rularea manuala a testului de identificare in Simulink.
h0 = h_op; 
q0 = q_op;
ua_initial = u_op;
ua_final = u_final;
t_step = t_treapta_id;
t_stop = 1510;

%% Etapa 4 - Calculul regulatorului PI
% Impunem performante procesului din bucla inchisa
tr_impus = 160;             % timpul de raspuns dorit [s]
To = tr_impus/4;
Ho = tf(1, [To 1])
Hr = Ho/(Hp*(1-Ho))

Ti = Tp_proces;
Kr = Tp_proces/(Kp_proces*To);
Ki = Kr/Ti;

h_referinta = 13;           % nivelul dorit [cm]
t_referinta = 10;           % momentul schimbarii referintei [s]

% In CPC_PIModel, PID Controller este configurat PI, forma Parallel:
% P = Kr, I = Ki, conditia initiala a integratorului = u_op (5 V).

%% Etapa 5.1 - Perturbatii pe debitul de iesire
t_perturbatie = 250;        
C_perturbat = 11;          % C_perturbat = C fara perturbatii
                           % C_perturbat = 11 cu perturbatie


%% Etapa 5.2 - Perturbatii pe debitul de intrare
t_perturbatie = 250;        % momentul modificarii robinetului [s]
C_perturbat = 11;           % test evacuare: C creste de la 9 la 11
k_perturbat = k;            % alimentarea ramane nemodificata

% Pentru testul de alimentare, schimba doar cele doua valori de mai sus:
% C_perturbat = C;
% k_perturbat = 0.045;      % rezistenta mai mare, debit de intrare mai mic

%% Etapa 6 - PI cu feedforward
q_ff_initial = 29.2;         % debit initial [cm^3/s]
q_ff_final = 34.2;           % debit final folosit la calculul compensatorului
delta_q_ff = q_ff_final - q_ff_initial;

% Ambele amplificari folosesc tensiunea senzorului: delta_uPV = delta_h/3.
KpFF = (delta_h/3)/delta_q_ff; % efectul variatiei debitului asupra masurarii
%Kff = KpFF/Kp_proces;          % compensator [V/(cm^3/s)], rezulta 0.1
Kff = 0;                      % Pentru comparatia cu PI simplu: Kff = 0;

%% Etapa 7 - Reglare in cascada (pag. 41-46)
% Bucla interna: comanda -> debit, cu nivelul mentinut la h_op.
% Valori citite din raspunsul la treapta u_op -> u_final.
q_debit_initial = 29.1797;
q_debit_final = 34.4788;
t_debit_treapta = 10;
t_debit_63 = 10.7802;
Kp_debit = (q_debit_final-q_debit_initial)/(u_final-u_op);
Tp_debit = t_debit_63-t_debit_treapta;
Hp_debit = tf(Kp_debit,[Tp_debit 1]);

tr_debit = 4;               % timpul de raspuns impus buclei interne [s]
To_debit = tr_debit/4;
Ti_debit = Tp_debit;
Kr_debit = Tp_debit/(Kp_debit*To_debit);
Ki_debit = Kr_debit/Ti_debit;

% Bucla externa: referinta de debit -> nivel, cu bucla interna inchisa.
q_nivel_initial = q_op;
q_nivel_final = 34.2;       % referinta de debit impusa la identificare [cm^3/s]
h_nivel_initial = h_op;
h_nivel_final = 14.4395;
t_nivel_treapta = 10;
t_nivel_63 = 279.5399;
Kp_nivel = ((h_nivel_final-h_nivel_initial)/3)/(q_nivel_final-q_nivel_initial);
Tp_nivel = t_nivel_63-t_nivel_treapta;
Hp_nivel = tf(Kp_nivel,[Tp_nivel 1]);

tr_nivel = tr_impus;
To_nivel = tr_nivel/4;
Ti_nivel = Tp_nivel;
Kr_nivel = Tp_nivel/(Kp_nivel*To_nivel);
Ki_nivel = Kr_nivel/Ti_nivel;

% PI_nivel: P=Kr_nivel, I=Ki_nivel, integrator initial=q_op [cm^3/s].
% PI_debit: P=Kr_debit, I=Ki_debit, integrator initial=u_op [V].
% Test cascada: perturbatie pe alimentare, evacuare nemodificata.
C_perturbat = C;
k_perturbat = 0.045;
