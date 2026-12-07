% =========================================================================
% PRJ2CDIG - PASSO 2: Discretização da Planta, Gerador da Senoide e Anti-WindUp
% =========================================================================
clear; clc; close all;

% 1. Parâmetros Identificados (CDig.pdf)
Kp  = 0.1239;
Tp1 = 449.04;
Tp2 = 31.96;
Tz  = 367.32;
Td  = 6.67;

% 2. Taxa de Amostragem Fixada (Td/2)
Ts = Td / 2; % Ts = 3.335 s

% 3. Frações Parciais Modais
Am = (Tz - Tp1) / (Tp2 - Tp1);
Bm = 1 - Am;

% 4. Matrizes Discretas da Planta com Atraso z^-2 (4x4)
A_E = [ 1-Ts/Tp1      0          0    0 ;
    0       1-Ts/Tp2      0    0 ;
    Am*Ts/Tp1  Bm*Ts/Tp2     0    0 ;
    0          0          1    0 ];

B_E = [ Kp ; Kp ; 0 ; 0 ];
C_E = [ 0  , 0  , 0 , 1 ];

ssE = ss(A_E, B_E, C_E, 0, Ts);

% 5. Gerador Discreto da Perturbação (w0 = 0.09817 rad/s do cooler)
w0 = 0.09817477;
Phi = [ 2*cos(w0*Ts)  -1 ;
    1         0 ];

% 6. Limites de Saturação do Atuador para o Anti-WindUp
Sat_Max = 800; % PWM Máximo (ou 12V)
Sat_Min = 0;   % PWM Mínimo

disp('>>> Passo 2 Concluído: Planta Discretizada em 4 Estados e Gerador Discreto Pronto <<<'); %[output:88b4c8bc]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:88b4c8bc]
%   data: {"dataType":"text","outputData":{"text":">>> Passo 2 Concluído: Planta Discretizada em 4 Estados e Gerador Discreto Pronto <<<\n","truncated":false}}
%---
