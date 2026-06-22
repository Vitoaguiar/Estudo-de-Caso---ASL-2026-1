%% FASE 5 - Controlador 2: SMC (Sliding Mode Control)
clear; clc; close all;
load('modelo_robo.mat');   % carrega M, m, L, I, r, b, Bp, g

%% 1) Parametros do SMC
lam = 6.0;    % inclinacao da superficie de deslizamento (rad/s)
eta = 5.0;    % ganho de chaveamento
phi = 0.5;    % espessura da boundary layer (elimina chattering)

fprintf('=== Parametros SMC ===\n');
fprintf('lambda=%.1f | eta=%.1f | phi=%.2f\n\n', lam, eta, phi);

%% 2) Funcao auxiliar: saturacao suavizada
%    sat(x, phi) = x/phi se |x/phi|<=1, senao sign(x)
sat_fn = @(x, ph) max(-1, min(1, x/ph));

%% 3) Simulacao no tempo via loop (Euler explicito - dt=0.5ms)
ref = 1.0;   % referencia normalizada
dt  = 0.0005;
T   = 2.0;
t   = 0:dt:T-dt;
n   = length(t);

function [ys, us] = run_smc(t, dt, ref, a2, a1, a0, nb, lam, eta, phi, sat_fn)
n = length(t);
ys = zeros(1,n);  us = zeros(1,n);
theta = 0;  dtheta = 0;
for k = 1:n
    e    = ref - theta;
    edot = -dtheta;
    sigma   = edot + lam * e;
    tau_eq  = (a2*(lam*edot) - a1*dtheta - a0*theta) / nb;
    tau_sw  = -eta * sat_fn(sigma, phi);
    u       = tau_eq + tau_sw;
    tdd     = (-a1*dtheta - a0*theta + nb*u) / a2;
    dtheta  = dtheta + tdd*dt;
    theta   = theta  + dtheta*dt;
    ys(k) = theta;  us(k) = u;
end
end

% Coeficientes nominais
a2_n = I + M*L^2;
a1_n = Bp;
a0_n = -M*L*g;
nb_n = -(1 + L/r);

[y_nom, u_nom] = run_smc(t, dt, ref, a2_n, a1_n, a0_n, nb_n, lam, eta, phi, sat_fn);

% Coeficientes com variacao parametrica (+20% em M e L)
pct  = 0.20;
M_v  = M*(1+pct);   L_v = L*(1+pct);
a2_v = I + M_v*L_v^2;
a1_v = Bp;
a0_v = -M_v*L_v*g;
nb_v = -(1 + L_v/r);

[y_var, u_var] = run_smc(t, dt, ref, a2_v, a1_v, a0_v, nb_v, lam, eta, phi, sat_fn);

fprintf('Overshoot nominal: %.2f%%\n', (max(y_nom)-1)*100);
fprintf('Overshoot c/ variacao: %.2f%%\n', (max(y_var)-1)*100);
fprintf('Erro residual nominal: %.4f\n', abs(y_nom(end)-1));
fprintf('Erro residual c/ variacao: %.4f\n', abs(y_var(end)-1));

%% 4) Figura: saida + referencia e sinal de controle
figure('Name','SMC - Malha Fechada');

subplot(2,1,1);
plot(t, ones(size(t)), 'k--', 'LineWidth', 1); hold on;
plot(t, y_nom, 'LineWidth', 1.8, 'Color', [0.094 0.373 0.647]);
plot(t, y_var, 'LineWidth', 1.8, 'Color', [0.847 0.353 0.188]);
xlabel('Tempo (s)'); ylabel('\theta (rad, normalizado)');
title('Controlador SMC - malha fechada: saída vs referência');
legend('referência \theta_{ref}', '\theta(t) - nominal', ...
    '\theta(t) - parâmetros +20% (M, L)', 'Location', 'southeast');
grid on;

subplot(2,1,2);
plot(t, u_nom, 'LineWidth', 1.5, 'Color', [0.059 0.431 0.337]); hold on;
plot(t, u_var, 'LineWidth', 1.5, 'Color', [0.6 0.235 0.075]);
xlabel('Tempo (s)'); ylabel('\tau (N\cdotm)');
title('Sinal de controle SMC');
legend('\tau(t) - nominal', '\tau(t) - parâmetros +20%', 'Location', 'northeast');
grid on;

saveas(gcf, 'fig_smc_malha_fechada.png');

%% 5) Salvar resultados
save('smc_resultado.mat', 'lam','eta','phi','t','y_nom','u_nom','y_var','u_var','M_v','L_v');
fprintf('\nResultado SMC salvo em smc_resultado.mat\n');