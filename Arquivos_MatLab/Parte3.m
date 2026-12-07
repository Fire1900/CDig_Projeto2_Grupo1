% =========================================================================
% PRJ2CDIG - PASSO 3: Alocação de Polos Aumentada e Cálculo de Nb
% =========================================================================

% 1. Matrizes Aumentadas Discretas (5x5)
Aa = [ ssE.A       zeros(4,1); %[output:group:4ea48c4c] %[output:646a11d4]
    -ssE.C            1     ] %[output:group:4ea48c4c] %[output:646a11d4]
Ba = [ ssE.B ; 0 ] %[output:911a805e]
Ca = [ ssE.C   0 ] %[output:9eefeab3]

% 2. Escolha dos Polos em s e Conversão para z (p_z = exp(Ts*p_s))
pv = -25/Tp1 * [1+1i, 1-1i, 1]   % Polinômio de Vyshnegradsky (sem overshoot) %[output:22b24329]
p_s = [ -1/Tp2, -1/Tz, pv ]      % 5 Polos contínuos %[output:8afb4aec]
p_z = exp(Ts * p_s)               % Mapeamento para o plano z %[output:1044a41d]
p_z(5) = 0                        % Polo Deadbeat no z=0 para o atraso %[output:15509092]

% 3. Alocação de Polos via Ackermann Discreto
Ka = acker(Aa, Ba, p_z) %[output:91409520]
K  = Ka(1:4)                       % Vetor de realimentação de estados (4x1) %[output:20f20f31]
Ki = -Ka(5)                        % Ganho do canal integral %[output:09bf25fc]

% 4. Ganho Nb Discreto (Cancela o polo p_z(1))
Nb = -Ki / (p_z(1) - 1) %[output:8e91d87d]

disp('>>> Passo 3 Concluído: Ganhos K, Ki e Nb calculados com sucesso! <<<') %[output:7010d017]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:646a11d4]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"Aa","rows":5,"type":"double","value":[["0.9926","0","0","0","0"],["0","0.8957","0","0","0"],["0.0015","0.0839","0","0","0"],["0","0","1.0000","0","0"],["0","0","0","-1.0000","1.0000"]]}}
%---
%[output:911a805e]
%   data: {"dataType":"matrix","outputData":{"columns":1,"name":"Ba","rows":5,"type":"double","value":[["0.1239"],["0.1239"],["0"],["0"],["0"]]}}
%---
%[output:9eefeab3]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"Ca","rows":1,"type":"double","value":[["0","0","0","1","0"]]}}
%---
%[output:22b24329]
%   data: {"dataType":"matrix","outputData":{"columns":3,"name":"pv","rows":1,"type":"complex","value":[["-0.0557 - 0.0557i","-0.0557 + 0.0557i","-0.0557 + 0.0000i"]]}}
%---
%[output:8afb4aec]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"p_s","rows":1,"type":"complex","value":[["-0.0313 + 0.0000i","-0.0027 + 0.0000i","-0.0557 - 0.0557i","-0.0557 + 0.0557i","-0.0557 + 0.0000i"]]}}
%---
%[output:1044a41d]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"p_z","rows":1,"type":"complex","value":[["0.9009 + 0.0000i","0.9910 + 0.0000i","0.8163 - 0.1533i","0.8163 + 0.1533i","0.8305 + 0.0000i"]]}}
%---
%[output:15509092]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"p_z","rows":1,"type":"complex","value":[["0.9009 + 0.0000i","0.9910 + 0.0000i","0.8163 - 0.1533i","0.8163 + 0.1533i","0.0000 + 0.0000i"]]}}
%---
%[output:91409520]
%   data: {"dataType":"matrix","outputData":{"columns":5,"name":"Ka","rows":1,"type":"double","value":[["-0.0726","-5.0621","59.2973","0.5341","-0.5341"]]}}
%---
%[output:20f20f31]
%   data: {"dataType":"matrix","outputData":{"columns":4,"name":"K","rows":1,"type":"double","value":[["-0.0726","-5.0621","59.2973","0.5341"]]}}
%---
%[output:09bf25fc]
%   data: {"dataType":"textualVariable","outputData":{"name":"Ki","value":"0.5341"}}
%---
%[output:8e91d87d]
%   data: {"dataType":"textualVariable","outputData":{"name":"Nb","value":"5.3902"}}
%---
%[output:7010d017]
%   data: {"dataType":"text","outputData":{"text":">>> Passo 3 Concluído: Ganhos K, Ki e Nb calculados com sucesso! <<<\n","truncated":false}}
%---
