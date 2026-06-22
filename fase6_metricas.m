%% FASE 6 - Metricas de erro e espectrograma de u(t)
clear; clc; close all;
load('modelo_robo.mat');

pid_data = load('pid_resultado.mat');
smc_data = load('smc_resultado.mat');

% PID: parametros nominais
t_pid = pid_data.t_nom(:);
y_pid = pid_data.y_nom(:);
u_pid = pid_data.u_nom(:);

% SMC: tempo salvo como 't', nao 't_nom'
t_smc = smc_data.t(:);
y_smc = smc_data.y_nom(:);
u_smc = smc_data.u_nom(:);

% Garantir mesmo tamanho
n = min([length(t_pid), length(y_pid), length(t_smc), length(y_smc)]);
t_pid = t_pid(1:n); y_pid = y_pid(1:n); u_pid = u_pid(1:n);
t_smc = t_smc(1:n); y_smc = y_smc(1:n); u_smc = u_smc(1:n);

% Diagnostico — confirme esses valores antes de continuar
fprintf('Amostras: %d\n', n);
fprintf('y_pid: min=%.4f max=%.4f final=%.4f\n', min(y_pid), max(y_pid), y_pid(end));
fprintf('y_smc: min=%.4f max=%.4f final=%.4f\n', min(y_smc), max(y_smc), y_smc(end));
fprintf('u_pid: max=%.4f\n', max(abs(u_pid)));
fprintf('u_smc: max=%.4f\n', max(abs(u_smc)));
ref = 1.0;
[rmse_pid, ise_pid, iae_pid, itae_pid] = calc_metrics(t_pid, y_pid, ref);
[rmse_smc, ise_smc, iae_smc, itae_smc] = calc_metrics(t_smc, y_smc, ref);

%% Tabela no Command Window
fprintf('=== Metricas de Performance ===\n');
fprintf('%-8s %12s %12s %10s\n','Metrica','PID','SMC','Melhor');
fprintf('%s\n', repmat('-',1,46));
nomes = {'RMSE','ISE','IAE','ITAE'};
vp = [rmse_pid, ise_pid, iae_pid, itae_pid];
vs = [rmse_smc, ise_smc, iae_smc, itae_smc];
for i = 1:4
    if vp(i) < vs(i), melhor = 'PID'; else, melhor = 'SMC'; end
    fprintf('%-8s %12.5f %12.5f %10s\n', nomes{i}, vp(i), vs(i), melhor);
end

%% Figura 1: barras comparativas
figure('Name','Metricas PID vs SMC');
set(gcf, 'Position', [100 100 1100 420]);
nomes_met = {'RMSE','ISE','IAE','ITAE'};
vp = [rmse_pid, ise_pid, iae_pid, itae_pid];
vs = [rmse_smc, ise_smc, iae_smc, itae_smc];
for i = 1:4
    subplot(1,4,i);
    b = bar([vp(i), vs(i)], 0.5);
    b.FaceColor = 'flat';
    b.CData = [0.094 0.373 0.647; 0.847 0.353 0.188];
    set(gca, 'XTick', [1 2], 'XTickLabel', {'PID','SMC'}, 'FontSize', 10);
    title(nomes_met{i}, 'FontSize', 11);
    ylabel('valor', 'FontSize', 9);
    grid on;
    ylim([0, max(vp(i),vs(i))*1.25]);
    text(1, vp(i)*1.05, sprintf('%.4f',vp(i)), 'HorizontalAlignment','center','FontSize',9);
    text(2, vs(i)*1.05, sprintf('%.4f',vs(i)), 'HorizontalAlignment','center','FontSize',9);
end
sgtitle('Metricas de performance — PID vs SMC', 'FontSize', 12);
saveas(gcf, 'fig_metricas.png');

%% Figura 2: espectrograma manual (nao depende do Signal Processing Toolbox)
figure('Name','Espectrograma u(t)');
set(gcf, 'Position', [100 100 1100 480]);

fs      = round(1/(t_pid(2)-t_pid(1)));  % 2000 Hz
nwin    = 1024;   % janela maior = mais resolucao em frequencia
noverlap = 900;   % overlap alto = mais resolucao temporal
nfft    = 2048;   % zero-padding para suavizar
flim    = 30;     % limitar a 30 Hz (onde esta toda a acao relevante)

for idx = 1:2
    subplot(1,2,idx);
    if idx == 1
        u_plot = u_pid;  ttl = 'Espectrograma u(t) — PID';
    else
        u_plot = u_smc;  ttl = 'Espectrograma u(t) — SMC';
    end

    hop   = nwin - noverlap;
    nsegs = floor((length(u_plot) - noverlap) / hop);
    win   = hann(nwin);
    S     = zeros(nfft/2+1, nsegs);
    t_ax  = zeros(1, nsegs);
    for k = 1:nsegs
        idx0 = (k-1)*hop + 1;
        seg  = u_plot(idx0 : idx0+nwin-1) .* win;
        X    = fft(seg, nfft);
        S(:,k) = abs(X(1:nfft/2+1)).^2 / (fs * sum(win.^2));
        t_ax(k) = (idx0 + nwin/2 - 1) / fs;
    end
    f_ax  = (0:nfft/2) * fs / nfft;
    fmask = f_ax <= flim;

    [F_grid, T_grid] = meshgrid(f_ax(fmask), t_ax);
    pcolor(T_grid, F_grid, 10*log10(S(fmask,:)' + 1e-12));
    shading interp;
    colormap(gca, 'parula');
    caxis([-120 -20]);
    cb = colorbar;
    cb.Label.String = 'dB/Hz';
    xlabel('Tempo (s)'); ylabel('Frequência (Hz)');
    title(ttl, 'FontSize', 11);
end
sgtitle('Espectrograma do sinal de controle u(t)', 'FontSize', 12);
saveas(gcf, 'fig_espectrograma.png');
fprintf('Figuras salvas.\n');
%% Funcao local
function [rmse, ise, iae, itae] = calc_metrics(t, y, ref)
    t = t(:); y = y(:);
    n    = min(length(t), length(y));   % corta para o menor tamanho
    t    = t(1:n);  y = y(1:n);
    e    = ref - y;
    dt   = t(2) - t(1);
    rmse = sqrt(mean(e.^2));
    ise  = dt * sum(e.^2);
    iae  = dt * sum(abs(e));
    itae = dt * sum(t .* abs(e));
end