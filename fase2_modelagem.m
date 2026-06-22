%% FASE 2 - Modelagem: Funcao de Transferencia e Espaco de Estados
clear; clc; close all;

%% 1) Parametros fisicos do robo (ver tabela da Fase 1)
M = 0.5;      % kg   - massa do corpo
m = 0.1;      % kg   - massa de cada roda
L = 0.3;      % m    - distancia do eixo ao centro de massa do corpo
I = 0.06;     % kg*m^2 - momento de inercia do corpo
r = 0.03;     % m    - raio da roda
b = 0.1;      % N*m*s - atrito viscoso roda/chao
g = 9.81;     % m/s^2 - gravidade
Bp = 0.04;    % N*m*s/rad - atrito viscoso na junta angular do pendulo

fprintf('=== Parametros do robo ===\n');
fprintf('M=%.3f kg | m=%.3f kg | L=%.3f m | I=%.4f kg*m^2 | r=%.3f m | b=%.2f | Bp=%.3f | g=%.2f\n\n', ...
    M, m, L, I, r, b, Bp, g);

%% 2) Funcao de transferencia G(s) = Theta(s)/Tau(s)  -- malha aberta
den_a2 = I + M*L^2;      % coeficiente de s^2
den_a1 = Bp;             % coeficiente de s^1 (amortecimento angular)
den_a0 = -M*L*g;         % coeficiente de s^0
num_b0 = -(1 + L/r);     % numerador (constante)

num = num_b0;
den = [den_a2, den_a1, den_a0];   % [a2 a1 a0]

G = tf(num, den);
fprintf('=== Funcao de transferencia G(s) = theta(s)/tau(s) ===\n');
G

%% 3) Polos de malha aberta -> prova de instabilidade
polos = pole(G);
fprintf('=== Polos de malha aberta ===\n');
disp(polos);

for k = 1:length(polos)
    if real(polos(k)) > 0
        fprintf('Polo p%d = %.4f  -> PARTE REAL POSITIVA: sistema INSTAVEL\n', k, polos(k));
    else
        fprintf('Polo p%d = %.4f  -> parte real negativa (estavel, isoladamente)\n', k, polos(k));
    end
end
fprintf('\n');

%% 4) Espaco de estados completo
a_theta_theta = (M*L*g)/(I + M*L^2);          % d(theta_ddot)/d(theta)
a_theta_dtheta = -Bp/(I + M*L^2);             % d(theta_ddot)/d(dtheta) - amortecimento angular
a_theta_tau   = -(1 + L/r)/(I + M*L^2);       % d(theta_ddot)/d(tau)

% Substituindo theta_ddot na equacao de x:
a_x_theta = (M*L*a_theta_theta) / ((M+m)*r);          % efeito de theta sobre x_ddot
a_x_dtheta = (M*L*a_theta_dtheta) / ((M+m)*r);        % efeito de dtheta sobre x_ddot
a_x_xdot  = -b/(r*(M+m)*r);                            % efeito de dx sobre x_ddot (atrito)
a_x_tau   = (1/r + M*L*a_theta_tau) / ((M+m)*r);       % efeito de tau sobre x_ddot

A = [0           1   0   0;
     a_theta_theta a_theta_dtheta  0   0;
     0           0   0   1;
     a_x_theta   a_x_dtheta   0   a_x_xdot];

B = [0; a_theta_tau; 0; a_x_tau];

C = [1 0 0 0;   % saida 1: theta
     0 0 1 0];  % saida 2: posicao x
D = [0; 0];

sys_ss = ss(A, B, C, D);
sys_ss.StateName = {'theta','dtheta','x','dx'};
sys_ss.InputName = {'tau'};
sys_ss.OutputName = {'theta','x'};

fprintf('=== Espaco de estados ===\n');
fprintf('Matriz A:\n'); disp(A);
fprintf('Matriz B:\n'); disp(B);
fprintf('Matriz C:\n'); disp(C);

autovalores = eig(A);
fprintf('=== Autovalores de A (devem bater com os polos de G(s)) ===\n');
disp(autovalores);

%% 5) Checagem cruzada: polos de G(s) vs autovalores de A (so para theta)
fprintf('=== Checagem: polos de G(s) vs autovalores associados a theta ===\n');
fprintf('Polos de G(s):        %.4f , %.4f\n', polos(1), polos(2));
fprintf('Autovalores (theta):  ');
disp(autovalores(1:2)');

%% 6) salva tudo
save('modelo_robo.mat', 'M','m','L','I','r','b','Bp','g', 'G', 'sys_ss', 'A','B','C','D');
fprintf('\nModelo salvo em modelo_robo.mat\n');