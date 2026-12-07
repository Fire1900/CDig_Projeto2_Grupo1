% =========================================================================
% INICIALIZAÇÃO COMPLETA DO WORKSPACE PARA O SIMULINK (Prj2CDig.slx)
% Grupo 1: w0 = 0.06544985 rad/s, PO = 45 C, Mp = 10%, s0 = -0.0921 +- j0.1257
% =========================================================================
clear; clc;

% --- 1. CONDIÇÕES INICIAIS E PERTURBAÇÃO ---
AmpW0 = 0.02;   % Amplitude da perturbação
xii   = 0; %AmpW0;  % Condição inicial do integrador da perturbação triangular (I4)
x1i   = 0;      % Condição inicial do estado 1
x2i   = 0;      % Condição inicial do estado 2
xs1i  = 0;      % Condição inicial do estado 1 do observador
xs2i  = 0;      % Condição inicial do estado 2 do observador
x1ei  = 0;      % Condição inicial da estimativa 1
x2ei  = 0;      % Condição inicial da estimativa 2

% --- 2. PARÂMETROS DO PROCESSO TÉRMICO (Prj1CDig / Grupo 1) ---
Kp  = 0.1239;
Tp1 = 449.04;
Tp2 = 31.96;
Tz  = 367.32;
Td  = 6.67;

Ta  = 28;       % Temperatura Ambiente em ºC
PO  = 45;       % Ponto de Operação em ºC
Sat = 800;      % Saturação do PWM

% --- 3. TAXA DE AMOSTRAGEM E MODELO DISCRETO ---
Ts  = Td / 2;   % Ts = 3.335 s

Am = (Tz - Tp1) / (Tp2 - Tp1);
Bm = 1 - Am;

A_E = [ 1-Ts/Tp1      0          0    0 ;
    0       1-Ts/Tp2      0    0 ;
    Am*Ts/Tp1  Bm*Ts/Tp2     0    0 ;
    0          0          1    0 ];
B_E = [ Kp ; Kp ; 0 ; 0 ];
C_E = [ 0  , 0  , 0 , 1 ];

ssE = ss(A_E, B_E, C_E, 0, Ts);

% --- 4. CONTROLADOR AUMENTADO E PRÉ-FILTRO Nb ---
Aa = [ ssE.A zeros(4,1) ;
      -ssE.C 1 ];
Ba = [ ssE.B ; 0 ];
Ca = [ ssE.C 0 ];

pv = [-0.04256316+0.0580722i, -0.04256316-0.0580722i]; % Polos dominantes (Para atender as especificações do projeto)
p_s = [-1/Tp2, -1/Tz, pv ];
p_z = [exp(Ts * p_s), 0];
% p_z(5) = 0;

Ka = place(Aa, Ba, p_z);
K  = Ka(1:4);
Ki = -Ka(5);
Nb = -Ki / (p_z(1) - 1);

% --- 5. OBSERVADOR DE PERTURBAÇÃO (w0 - Grupo 1) ---
w0  = 0.06544985; % rad/s (período = 96 s, Grupo 1)
Phi = [ 2*cos(w0*Ts)  -1 ; 1  0 ];
Pha = [ ssE.A  ssE.B*[1 0] ; zeros(2,4) Phi ];
Ca_obs = [ ssE.C , 0 , 0 ];

o_v = -25/Tp1 * [1+1i, 1-1i, 1];
o_s = 10 * [-1/Tp1, -1/Tp2, -1/Tz, o_v]; 
o_z = exp(Ts * o_s);

L   = acker(Pha', Ca_obs', o_z)';
Lo  = L(5:6);
L_p = L(1:4);

fprintf('const float K[4]  = { %.6ff, %.6ff, %.6ff, %.6ff };\n', K(1), K(2), K(3), K(4)); %[output:9b52d32d]
fprintf('const float Ki    = %.6ff;\n', Ki); %[output:949192d7]
fprintf('const float Nb    = %.6ff;\n', Nb); %[output:81e30cef]
fprintf('const float L[4]  = { %.6ff, %.6ff, %.6ff, %.6ff };\n', L(1), L(2), L(3), L(4)); %[output:6c0ff9ab]
fprintf('const float Lo[2] = { %.6ff, %.6ff };\n', Lo(1), Lo(2)); %[output:4d78bc30]

disp('>>> WORKSPACE INICIALIZADO COM SUCESSO! PROCESSO PRONTO PARA O SIMULINK! <<<'); %[output:6213fabb]

open_system('Prj2CDig');

texto = ['com Anti-WindUp, com ObsW' ; ...
    'com Anti-WindUp, sem ObsW' ; ...
    'sem Anti-WindUp, com ObsW' ; ...
    'sem Anti-WindUp, sem ObsW'];

% disp(['>> Simulando: ', texto(2*i+j+1,:)]); %[output:95fbe40f]
set_param('Prj2CDig/Anti-WindUp', 'sw', '0');
set_param('Prj2CDig/ObsW', 'sw', '0');
sim('Prj2CDig');

% for i = 1:-1:0
%     for j = 1:-1:0
%         disp(['>> Simulando: ', texto(2*i+j+1,:)]);
%         set_param('Prj2CDig/Anti-WindUp', 'sw', int2str(i));
%         set_param('Prj2CDig/ObsW', 'sw', int2str(j));
%         sim('Prj2CDig');
%         % pause; % Descomente se quiser pausar entre os 4 cenários para ver os Scopes
%     end
% end

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:9b52d32d]
%   data: {"dataType":"text","outputData":{"text":"const float K[4]  = { -0.082486f, -5.619999f, 64.599470f, 0.465928f };\n","truncated":false}}
%---
%[output:949192d7]
%   data: {"dataType":"text","outputData":{"text":"const float Ki    = 0.465928f;\n","truncated":false}}
%---
%[output:81e30cef]
%   data: {"dataType":"text","outputData":{"text":"const float Nb    = 4.702104f;\n","truncated":false}}
%---
%[output:6c0ff9ab]
%   data: {"dataType":"text","outputData":{"text":"const float L[4]  = { 216.110064f, 19.416373f, 1.660086f, 1.269508f };\n","truncated":false}}
%---
%[output:4d78bc30]
%   data: {"dataType":"text","outputData":{"text":"const float Lo[2] = { 35.729817f, 40.770314f };\n","truncated":false}}
%---
%[output:6213fabb]
%   data: {"dataType":"text","outputData":{"text":">>> WORKSPACE INICIALIZADO COM SUCESSO! PROCESSO PRONTO PARA O SIMULINK! <<<\n","truncated":false}}
%---
%[output:95fbe40f]
%   data: {"dataType":"error","outputData":{"errorType":"runtime","text":"Index in position 1 is invalid. Array indices must be positive integers or logical values."}}
%---
