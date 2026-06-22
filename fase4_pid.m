%% FASE 4 - Controlador 1: PID
clear; clc; close all;
load('modelo_robo.mat');  % carrega M, m, L, I, r, b, Bp, g

%% 1) Ganhos do PID (projetados por alocacao de polos)
% Polos desejados: -42, -6.65 +- 2.19j  (zeta=0.95, wn=7)
Kp = -5.93359090909091;
Ki = -19.6445454545455;
Kd = -0.524227272727273;

fprintf('=== Ganhos PID ===\n');
fprintf('Kp = %.4f | Ki = %.4f | Kd = %.4f\n\n', Kp, Ki, Kd);

%% 2) Coeficientes da planta - caso nominal
a2_n = I + M*L^2;
a1_n = Bp;
a0_n = -M*L*g;
nb_n = -(1 + L/r);

%% 3) Coeficientes da planta - variacao parametrica (+20% em M e L)
pct   = 0.20;
M_var = M*(1+pct);
L_var = L*(1+pct);
a2_v  = I + M_var*L_var^2;
a1_v  = Bp;
a0_v  = -M_var*L_var*g;
nb_v  = -(1 + L_var/r);

%% 4) Simulacao por loop Euler
ref = 1.0;
dt  = 0.0005;
T   = 2.0;
t_nom = (0:dt:T-dt)';
n_pts = length(t_nom);

[y_nom, u_nom] = sim_pid(a2_n, a1_n, a0_n, nb_n, Kp, Ki, Kd, ref, n_pts, dt);
[y_var, u_var] = sim_pid(a2_v, a1_v, a0_v, nb_v, Kp, Ki, Kd, ref, n_pts, dt);
t_var = t_nom;

fprintf('Overshoot nominal:    %.2f%%\n', (max(y_nom)-1)*100);
fprintf('Overshoot c/variacao: %.2f%%\n', (max(y_var)-1)*100);
fprintf('u_nom max: %.4f  u_var max: %.4f\n', max(abs(u_nom)), max(abs(u_var)));

%% 5) Figura: saida + referencia e sinal de controle
figure('Name','PID - Malha Fechada');
set(gcf,'Position',[100 100 800 600]);

subplot(2,1,1);
plot(t_nom, ones(size(t_nom)), 'k--', 'LineWidth', 1); hold on;
plot(t_nom, y_nom, 'LineWidth', 1.8, 'Color', [0.094 0.373 0.647]);
plot(t_var, y_var, 'LineWidth', 1.8, 'Color', [0.847 0.353 0.188]);
xlabel('Tempo (s)'); ylabel('\theta (rad, normalizado)');
title('Controlador PID - malha fechada: saída vs referência');
legend('referência \theta_{ref}', '\theta(t) - nominal', ...
       '\theta(t) - +20% (M, L)', 'Location', 'southeast');
grid on;

subplot(2,1,2);
plot(t_nom, u_nom, 'LineWidth', 1.5, 'Color', [0.059 0.431 0.337]); hold on;
plot(t_var, u_var, 'LineWidth', 1.5, 'Color', [0.6 0.235 0.075]);
xlabel('Tempo (s)'); ylabel('\tau (N.m)');
title('Sinal de controle PID');
legend('\tau(t) - nominal', '\tau(t) - +20%', 'Location', 'northeast');
grid on;

saveas(gcf, 'fig_pid_malha_fechada.png');
fprintf('\nFigura salva: fig_pid_malha_fechada.png\n');

%% 6) Salvar para Fase 6 (metricas e espectrograma)
save('pid_resultado.mat', 'Kp','Ki','Kd', ...
     't_nom','y_nom','u_nom','t_var','y_var','u_var','M_var','L_var');
fprintf('Resultado salvo em pid_resultado.mat\n');

%% Funcao local
function [ys, us] = sim_pid(a2, a1, a0, nb, Kp, Ki, Kd, ref, n, dt)
    ys = zeros(n,1);
    us = zeros(n,1);
    theta = 0; dtheta = 0; z = 0;
    for k = 1:n
        e    = ref - theta;
        edot = -dtheta;
        u    = Kp*e + Ki*z + Kd*edot;
        tdd  = (-a1*dtheta - a0*theta + nb*u) / a2;
        dtheta = dtheta + tdd*dt;
        theta  = theta  + dtheta*dt;
        z      = z + e*dt;
        ys(k) = theta;
        us(k) = u;
    end
end