%% FASE 7 - Comparacao consolidada PID vs SMC
clear; clc; close all;
load('modelo_robo.mat');

%% 1) Recriar simulacoes
% Parametros PID
Kp = -5.93359090909091;
Ki = -19.6445454545455;
Kd = -0.524227272727273;

% Parametros SMC
lam = 6.0; eta = 5.0; phi = 0.5;

% Configuracao da simulacao
ref = 1.0; dt = 0.0005; T = 2.0;
t   = (0:dt:T-dt)';
n   = length(t);
pct = 0.20;

% Coeficientes nominais
a2n = I + M*L^2;  a1n = Bp;  a0n = -M*L*g;  nbn = -(1+L/r);

% Coeficientes com variacao +20% M e L
Mv = M*(1+pct); Lv = L*(1+pct);
a2v = I+Mv*Lv^2; a1v = Bp; a0v = -Mv*Lv*g; nbv = -(1+Lv/r);

% Simular PID
[y_pid_n, u_pid_n] = sim_pid(a2n,a1n,a0n,nbn, Kp,Ki,Kd, ref,n,dt);
[y_pid_v, u_pid_v] = sim_pid(a2v,a1v,a0v,nbv, Kp,Ki,Kd, ref,n,dt);

% Simular SMC
[y_smc_n, u_smc_n] = sim_smc(a2n,a1n,a0n,nbn, lam,eta,phi, ref,n,dt);
[y_smc_v, u_smc_v] = sim_smc(a2v,a1v,a0v,nbv, lam,eta,phi, ref,n,dt);

%% 2) Figura A: resposta angular consolidada (2x2 subplots)
figure('Name','Comparacao PID vs SMC');
set(gcf, 'Position', [100 100 1000 700]);

% --- Subplot 1: resposta nominal
subplot(2,2,1);
plot(t, ones(size(t)), 'k--', 'LineWidth', 1); hold on;
plot(t, y_pid_n, 'LineWidth', 2.0, 'Color', [0.094 0.373 0.647]);
plot(t, y_smc_n, 'LineWidth', 2.0, 'Color', [0.847 0.353 0.188]);
xlabel('Tempo (s)'); ylabel('\theta (rad, norm.)');
title('Resposta angular — parâmetros nominais');
legend('referência','PID','SMC','Location','southeast');
grid on; ylim([-0.1 1.4]);

% Subplot 2: resposta com variacao
subplot(2,2,2);
plot(t, ones(size(t)), 'k--', 'LineWidth', 1); hold on;
plot(t, y_pid_v, 'LineWidth', 2.0, 'Color', [0.094 0.373 0.647], 'LineStyle','--');
plot(t, y_smc_v, 'LineWidth', 2.0, 'Color', [0.847 0.353 0.188], 'LineStyle','--');
xlabel('Tempo (s)'); ylabel('\theta (rad, norm.)');
title('Resposta angular — parâmetros +20% (M, L)');
legend('referência','PID +20%','SMC +20%','Location','southeast');
grid on; ylim([-0.1 1.4]);

% Subplot 3: sinal de controle nominal
subplot(2,2,3);
plot(t, u_pid_n, 'LineWidth', 1.8, 'Color', [0.094 0.373 0.647]);
hold on;
plot(t, u_smc_n, 'LineWidth', 1.8, 'Color', [0.847 0.353 0.188]);
xlabel('Tempo (s)'); ylabel('\tau (N.m)');
title('Sinal de controle — parâmetros nominais');
legend('PID','SMC','Location','northeast');
grid on;

% Subplot 4: sinal de controle com variacao
subplot(2,2,4);
plot(t, u_pid_v, 'LineWidth', 1.8, 'Color', [0.094 0.373 0.647], 'LineStyle','--');
hold on;
plot(t, u_smc_v, 'LineWidth', 1.8, 'Color', [0.847 0.353 0.188], 'LineStyle','--');
xlabel('Tempo (s)'); ylabel('\tau (N.m)');
title('Sinal de controle — parâmetros +20% (M, L)');
legend('PID +20%','SMC +20%','Location','northeast');
grid on;

sgtitle('Comparacao PID vs SMC — nominal e variação paramétrica', 'FontSize', 12);
saveas(gcf, 'fig_comparacao_consolidada.png');
fprintf('Figura comparação salva.\n');

%% 3) Tabela
fprintf('%-30s %10s %10s\n', 'Indicador', 'PID', 'SMC');
fprintf('%s\n', repmat('-',1,52));
fprintf('%-30s %10.2f %10.2f\n', 'Overshoot nominal (%)',    (max(y_pid_n)-1)*100, (max(y_smc_n)-1)*100);
fprintf('%-30s %10.2f %10.2f\n', 'Overshoot +20%% (%)',      (max(y_pid_v)-1)*100, (max(y_smc_v)-1)*100);
fprintf('%-30s %10.4f %10.4f\n', 'Erro residual nominal',    abs(y_pid_n(end)-1),  abs(y_smc_n(end)-1));
fprintf('%-30s %10.4f %10.4f\n', 'Erro residual +20%%',      abs(y_pid_v(end)-1),  abs(y_smc_v(end)-1));
fprintf('%-30s %10.4f %10.4f\n', 'u_max nominal (N.m)',      max(abs(u_pid_n)),     max(abs(u_smc_n)));
fprintf('%-30s %10.4f %10.4f\n', 'u_max +20%% (N.m)',        max(abs(u_pid_v)),     max(abs(u_smc_v)));

%% Funcoes locais
function [ys, us] = sim_pid(a2,a1,a0,nb, Kp,Ki,Kd, ref,n,dt)
    ys=zeros(n,1); us=zeros(n,1);
    theta=0; dtheta=0; z=0;
    for k=1:n
        e=ref-theta; edot=-dtheta;
        u=Kp*e+Ki*z+Kd*edot;
        tdd=(-a1*dtheta-a0*theta+nb*u)/a2;
        dtheta=dtheta+tdd*dt; theta=theta+dtheta*dt; z=z+e*dt;
        ys(k)=theta; us(k)=u;
    end
end

function [ys, us] = sim_smc(a2,a1,a0,nb, lam,eta,phi, ref,n,dt)
    ys=zeros(n,1); us=zeros(n,1);
    theta=0; dtheta=0;
    for k=1:n
        e=ref-theta; edot=-dtheta;
        sigma=edot+lam*e;
        tau_eq=(a2*(lam*edot)-a1*dtheta-a0*theta)/nb;
        tau_sw=-eta*max(-1,min(1,sigma/phi));
        u=tau_eq+tau_sw;
        tdd=(-a1*dtheta-a0*theta+nb*u)/a2;
        dtheta=dtheta+tdd*dt; theta=theta+dtheta*dt;
        ys(k)=theta; us(k)=u;
    end
end