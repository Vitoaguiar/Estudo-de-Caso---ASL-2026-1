%% FASE 3 - Analise de malha aberta
clear; clc; close all;
load('modelo_robo.mat');  % carrega G, sys_ss, A, B, C, D, parametros

fprintf('=== G(s) de malha aberta ===\n');
G

%% 1) Lugar das raizes (root locus)
figure('Name','Lugar das Raízes - Malha Aberta');
rlocus(G);
title('Lugar das raizes - G(s) malha aberta');
grid on;
sgrid;  % adiciona linhas de amortecimento/freq natural de referencia

% Marcar polos de malha aberta explicitamente
hold on;
p = pole(G);
plot(real(p), imag(p), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
legend('Lugar das raízes', 'Polos de malha aberta (K=1)', 'Location', 'best');
saveas(gcf, 'fig_root_locus.png');

%% 2) Diagrama de Bode (magnitude e fase)
figure('Name','Bode - Malha Aberta');
bode(G);
grid on;
title('Resposta em frequência (Bode) - G(s) malha aberta');
saveas(gcf, 'fig_bode_malha_aberta.png');

% Margens de ganho e fase 
[Gm, Pm, Wcg, Wcp] = margin(G);
fprintf('=== Margens (malha aberta) ===\n');
fprintf('Margem de ganho: %.3f (%.2f dB) em w=%.3f rad/s\n', Gm, 20*log10(Gm), Wcg);
fprintf('Margem de fase: %.3f graus em w=%.3f rad/s\n', Pm, Wcp);

%% 3) Resposta ao degrau no dominio do tempo
figure('Name','Resposta ao Degrau - Malha Aberta');
t = 0:0.001:1.5;
[y, tout] = step(G, t);
plot(tout, y, 'LineWidth', 1.5, 'Color', [0.06 0.43 0.34]);
xlabel('Tempo (s)');
ylabel('\theta (rad)');
title('Resposta ao degrau - malha aberta (sistema instavel)');
legend('\theta(t) com torque degrau constante', 'Location', 'best');
grid on;
saveas(gcf, 'fig_step_malha_aberta.png');

fprintf('\nValor final simulado de theta: %.2f rad (diverge - confirma instabilidade)\n', y(end));


fprintf('Polos de malha aberta: '); disp(p');
fprintf('-> Polo em Re(s)=%.3f > 0 confirma instabilidade em malha aberta\n', max(real(p)));
fprintf('Margem de fase: %.2f graus | Margem de ganho: %.2f dB\n', Pm, 20*log10(Gm));