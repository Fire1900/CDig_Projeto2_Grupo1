% =========================================================================
% PRJ2CDIG - PASSO 4: Projeto do Observador de Perturbação Aumentado (6x6)
% =========================================================================

% 1. Estrutura Aumentada da Planta (4x4) + Gerador da Senóide (2x2)
C_sen = [1, 0];
Pha = [ ssE.A         ssE.B * C_sen ;
    zeros(2,4)    Phi          ];

Ba_obs = [ ssE.B ; 0 ; 0 ];
Ca_obs = [ ssE.C , 0 , 0 ];

% 2. Definição dos Polos do Observador (5 a 6 vezes mais rápidos)
pv = -25/Tp1 * [1+1i, 1-1i, 1];     % Polinômio de Vyshnegradsky do controlador
o_s = 6 * [ -1/Tp2, -1/Tz, -1/Tp1, pv ]; % 6 Polos contínuos acelerados
o_z = exp(Ts * o_s);                 % Mapeamento para o plano z

% 3. Alocação Dual via Ackermann (Pha', Ca_obs')
L = acker(Pha', Ca_obs', o_z)'; %[output:89573f9d]

% 4. Separação dos Ganhos do Observador
L_p = L(1:4); % Ganhos para a Planta
L_o = L(5:6); % Ganhos para o Cooler (w_hat)

disp('>>> Passo 4 Concluído: Matriz L do Observador calculada com sucesso! <<<'); %[output:82a0d900]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:89573f9d]
%   data: {"dataType":"text","outputData":{"text":"Warning: Pole locations are more than 10% in error.\n","truncated":false}}
%---
%[output:82a0d900]
%   data: {"dataType":"text","outputData":{"text":">>> Passo 4 Concluído: Matriz L do Observador calculada com sucesso! <<<\n","truncated":false}}
%---
