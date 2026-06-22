# Controle de Pêndulo Invertido em Robô Autoequilibrante de Duas Rodas
### PID vs. Controle por Modos Deslizantes (SMC)
**Estudo de Caso — Controle de Processos Industriais**
Instituto Federal do Paraná — Campus Paranavaí | SIMPROIN 2025

---

## Descrição

Este repositório contém os scripts MATLAB utilizados no estudo de caso sobre
controle de um robô autoequilibrante de duas rodas (equivalente físico de um
pêndulo invertido). O trabalho abrange modelagem dinâmica via Transformada de
Laplace, análise de estabilidade em malha aberta, projeto de dois controladores
(PID e SMC) e comparação quantitativa por métricas de erro e espectrograma.

---

## Requisitos

- MATLAB R2021a ou superior
- Control System Toolbox (para `tf`, `pole`, `bode`, `rlocus`)
- Signal Processing Toolbox (opcional — o script da Fase 6 usa implementação
  própria de espectrograma via `fft` + janela de Hann, não dependendo do toolbox)

---

## Estrutura dos arquivos

```
📁 projeto/
│
├── fase2_modelagem.m          → Monta G(s) e espaço de estados; gera modelo_robo.mat
├── fase3_malha_aberta.m       → Root locus, Bode e resposta ao degrau (malha aberta)
├── fase4_pid.m                → Controlador PID: nominal e variação paramétrica +20%
├── fase5_smc.m                → Controlador SMC: nominal e variação paramétrica +20%
├── fase6_metricas.m           → Métricas RMSE/ISE/IAE/ITAE e espectrograma de u(t)
├── fase7_comparacao.m         → Figura comparativa consolidada PID vs SMC
│
├── artigo_simproin.tex        → Artigo completo no template SIMPROIN (LaTeX/IEEEtran)
├── artigo_simproin.pdf        → PDF compilado do artigo
│
└── README.md                  → Este arquivo
```

---

## Ordem de execução obrigatória

Os scripts dependem de arquivos `.mat` gerados sequencialmente.
**Execute sempre nesta ordem:**

```
1. fase2_modelagem.m     →  gera: modelo_robo.mat
2. fase3_malha_aberta.m  →  usa:  modelo_robo.mat
                            gera: fig_root_locus.png
                                  fig_bode_malha_aberta.png
                                  fig_step_malha_aberta.png
3. fase4_pid.m           →  usa:  modelo_robo.mat
                            gera: pid_resultado.mat
                                  fig_pid_malha_fechada.png
4. fase5_smc.m           →  usa:  modelo_robo.mat
                            gera: smc_resultado.mat
                                  fig_smc_malha_fechada.png
5. fase6_metricas.m      →  usa:  pid_resultado.mat
                                  smc_resultado.mat
                            gera: fig_metricas.png
                                  fig_espectrograma.png
6. fase7_comparacao.m    →  usa:  modelo_robo.mat
                            gera: fig_comparacao_consolidada.png
```

---

## Parâmetros do modelo

Todos os parâmetros físicos são definidos no `fase2_modelagem.m` e
salvos em `modelo_robo.mat`, sendo carregados automaticamente pelos
scripts seguintes. Não é necessário redefinir parâmetros em nenhum
outro script.

| Símbolo | Parâmetro                  | Valor  | Unidade     |
|---------|----------------------------|--------|-------------|
| M       | Massa do corpo             | 0,500  | kg          |
| m       | Massa de cada roda         | 0,100  | kg          |
| L       | Distância ao centro de massa | 0,300 | m          |
| I       | Momento de inércia         | 0,060  | kg·m²       |
| r       | Raio da roda               | 0,030  | m           |
| Bp      | Atrito viscoso angular     | 0,040  | N·m·s/rad   |
| b       | Atrito viscoso roda/chão   | 0,100  | N·m·s       |
| g       | Gravidade                  | 9,810  | m/s²        |

---

## Parâmetros dos controladores

### PID
Ganhos calculados por alocação de polos (polos desejados: −42; −6,65 ± j2,19):

| Ganho | Valor       |
|-------|-------------|
| Kp    | −5,9336     |
| Ki    | −19,6445    |
| Kd    | −0,5242     |
| Tf    | 0,01 s (filtro derivativo) |

### SMC
| Parâmetro | Valor | Significado                        |
|-----------|-------|------------------------------------|
| λ         | 6,0   | Inclinação da superfície (rad/s)   |
| η         | 5,0   | Ganho de chaveamento (N·m)         |
| φ         | 0,5   | Espessura da boundary layer (rad/s)|

---

## Resultados esperados

Ao executar todos os scripts na ordem indicada, o Command Window
exibirá a seguinte tabela de métricas:

```
=== Metricas de Performance ===
Metrica           PID          SMC     Melhor
----------------------------------------------
RMSE          0.17028      0.21022        PID
ISE           0.05799      0.08839        PID
IAE           0.14510      0.17308        PID
ITAE          0.03502      0.03274        SMC
```

E serão geradas 7 figuras `.png` prontas para inserção no artigo.

---

## Hipóteses adotadas

- Modelo linearizado válido para ângulos pequenos (|θ| ≲ 15°)
- Referência de equilíbrio θ_ref = 0 (corpo vertical)
- Entrada de referência em degrau unitário normalizado
- Variação paramétrica de +20% aplicada simultaneamente a M e L
- Integração numérica por método de Euler explícito (Δt = 0,5 ms)

---

## Artigo

O arquivo `artigo_simproin.tex` contém o artigo completo no formato
IEEEtran (template oficial SIMPROIN 2025). Para compilar:

```bash
pdflatex artigo_simproin.tex
pdflatex artigo_simproin.tex   # segunda vez para referências cruzadas
```

Os arquivos `IEEEtran.cls` e `simproinConfig.tex` devem estar na
mesma pasta do `.tex` (disponíveis no template oficial do SIMPROIN).

---

## Equipe

| Nome | E-mail |
|------|--------|
| [Vitor Leonardo Oliveira Aguiar] | vitoraguiar@alunos.utfpr.edu.br |
| [Luigi Marc¸on Leite] | luigileite@alunos.utfpr.edu.br |
| [Cleiton Verissimo Gonzaga Junior] | juniorc.2006@alunos.utfpr.edu.br |
