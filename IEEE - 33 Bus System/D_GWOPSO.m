clc; clear; close all;

%% ==========================================================
% IEEE 33-BUS FINAL REALISTIC COMPARISON
% Manual vs PSO vs GWO vs HGWOPSO (GWO->PSO->GWO loop)
%
% Direct Approach Load Flow (Backward/Forward Sweep)
%
% EVCS: fixed 2 MW (40 EVs × 50 kW), PF=1
% DG  : optimized (Bus + Size), PF=0.95 lagging (injects Q)
%
% Constraints:
%   Vmin >= 0.95 pu
% DG bounds:
%   DGsize in [0.5, 1.5] MW
%
% HGWOPSO Settings (as per your instruction):
%   Max Iter = 100
%   NSA (wolves) = 30
%   PSO Swarm = 50
%   inertia w = 0.9 -> 0.4
%   C1 = 2.01, C2 = 2.02
%
% HGWOPSO Steps:
% Step 1: Initialize max iterations
% Step 2: Initialize NSA
% Step 3: Run GWO
% Step 4: GWO best points -> PSO initial points
% Step 5: Run PSO
% Step 6: Updated best -> back to GWO
% Step 7: Increase iteration
% Step 8: Stop if termination
% Step 9: gbest = HGWOPSO solution
%% ==========================================================

baseMVA = 100;
baseKV  = 12.66;
Zbase   = (baseKV^2)/baseMVA;

Vlimit  = 0.95;
DGminMW = 0.5;
DGmaxMW = 1.5;
pf_DG   = 0.95; % lagging (inject Q)

%% D-GWOPSO parameters
maxIterHG = 100;
NSA       = 30;     % wolves
swarmSize = 50;     % PSO swarm

w_max = 0.9;
w_min = 0.4;
c1 = 2.01;
c2 = 2.02;   % if you want 20.2, tell me, I'll change

%% ---------------------------
% BUS DATA (kW, kVAr)
% ---------------------------
busdata = [
  1    0      0;
  2  100     60;
  3   90     40;
  4  120     80;
  5   60     30;
  6   60     20;
  7  200    100;
  8  200    100;
  9   60     20;
 10   60     20;
 11   45     30;
 12   60     35;
 13   60     35;
 14  120     80;
 15   60     10;
 16   60     20;
 17   60     20;
 18   90     40;
 19   90     40;
 20   90     40;
 21   90     40;
 22   90     40;
 23   90     50;
 24  420    200;
 25  420    200;
 26   60     25;
 27   60     25;
 28   60     20;
 29  120     70;
 30  200    600;
 31  150     70;
 32  210    100;
 33   60     40
];

%% ---------------------------
% LINE DATA (ohm)
% ---------------------------
linedata = [
  1  2  0.0922   0.0470;
  2  3  0.4930   0.2511;
  3  4  0.3660   0.1864;
  4  5  0.3811   0.1941;
  5  6  0.8190   0.7070;
  6  7  0.1872   0.6188;
  7  8  1.7114   1.2351;
  8  9  1.0300   0.7400;
  9 10  1.0440   0.7400;
 10 11  0.1966   0.0650;
 11 12  0.3744   0.1238;
 12 13  1.4680   1.1550;
 13 14  0.5416   0.7129;
 14 15  0.5910   0.5260;
 15 16  0.7463   0.5450;
 16 17  1.2890   1.7210;
 17 18  0.7320   0.5740;

  2 19  0.1640   0.1565;
 19 20  1.5042   1.3554;
 20 21  0.4095   0.4784;
 21 22  0.7089   0.9373;

  3 23  0.4512   0.3083;
 23 24  0.8980   0.7091;
 24 25  0.8960   0.7011;

  6 26  0.2030   0.1034;
 26 27  0.2842   0.1447;
 27 28  1.0590   0.9337;
 28 29  0.8042   0.7006;
 29 30  0.5075   0.2585;
 30 31  0.9744   0.9630;
 31 32  0.3105   0.3619;
 32 33  0.3410   0.5302
];

%% ===========================
% Convert to PU
%% ===========================
nbus = size(busdata,1);
nbranch = size(linedata,1);

Pload_pu = busdata(:,2)/1000/baseMVA;
Qload_pu = busdata(:,3)/1000/baseMVA;
Sload_base = Pload_pu + 1j*Qload_pu;

from_bus = linedata(:,1);
to_bus   = linedata(:,2);

Rpu = linedata(:,3)/Zbase;
Xpu = linedata(:,4)/Zbase;
Zpu = Rpu + 1j*Xpu;

%% ===========================
% EVCS fixed load (2 MW)
%% ===========================
nEV = 40;
charger_kW = 50;
pf_evcs = 1.0;

PEV_kW = nEV*charger_kW;   % 2000 kW
PEV_MW = PEV_kW/1000;

if pf_evcs == 1
    QEV_MVAr = 0;
else
    QEV_MVAr = PEV_MW*tan(acos(pf_evcs));
end

PEV_pu = PEV_MW/baseMVA;
QEV_pu = QEV_MVAr/baseMVA;

%% ==========================================================
% CASE-1: Manual EVCS@19 (No DG)
%% ==========================================================
bus_manual = 19;

S_manual = Sload_base;
S_manual(bus_manual) = S_manual(bus_manual) + (PEV_pu + 1j*QEV_pu);

[V_manual, I_manual, PlossBr_manual, QlossBr_manual] = runBFS_full(S_manual, from_bus, to_bus, Zpu, baseMVA);
Ploss_manual = sum(PlossBr_manual);
Qloss_manual = sum(QlossBr_manual);
[Vmin_manual, busVmin_manual] = min(abs(V_manual));

%% ==========================================================
% CASE-2: PSO (EVCS + DG)
%% ==========================================================
[PSO_EVCS, PSO_DG, PSO_DG_MW, histPSO] = pso_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit);

S_pso = apply_EVCS_DG(Sload_base, PSO_EVCS, PSO_DG, PSO_DG_MW, PEV_pu, QEV_pu, pf_DG, baseMVA);
[V_pso, I_pso, PlossBr_pso, QlossBr_pso] = runBFS_full(S_pso, from_bus, to_bus, Zpu, baseMVA);
Ploss_pso = sum(PlossBr_pso);
Qloss_pso = sum(QlossBr_pso);
[Vmin_pso, busVmin_pso] = min(abs(V_pso));

%% ==========================================================
% CASE-3: GWO (EVCS + DG)
%% ==========================================================
[GWO_EVCS, GWO_DG, GWO_DG_MW, histGWO] = gwo_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit);

S_gwo = apply_EVCS_DG(Sload_base, GWO_EVCS, GWO_DG, GWO_DG_MW, PEV_pu, QEV_pu, pf_DG, baseMVA);
[V_gwo, I_gwo, PlossBr_gwo, QlossBr_gwo] = runBFS_full(S_gwo, from_bus, to_bus, Zpu, baseMVA);
Ploss_gwo = sum(PlossBr_gwo);
Qloss_gwo = sum(QlossBr_gwo);
[Vmin_gwo, busVmin_gwo] = min(abs(V_gwo));

%% ==========================================================
% CASE-4: D-GWOPSO (EVCS + DG)  <<--- your required method
%% ==========================================================
[HG_EVCS, HG_DG, HG_DG_MW, histHG] = HGWOPSO_EVCS_DG( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit, ...
    maxIterHG, NSA, swarmSize, w_max, w_min, c1, c2);

S_hg = apply_EVCS_DG(Sload_base, HG_EVCS, HG_DG, HG_DG_MW, PEV_pu, QEV_pu, pf_DG, baseMVA);
[V_hg, I_hg, PlossBr_hg, QlossBr_hg] = runBFS_full(S_hg, from_bus, to_bus, Zpu, baseMVA);
Ploss_hg = sum(PlossBr_hg);
Qloss_hg = sum(QlossBr_hg);
[Vmin_hg, busVmin_hg] = min(abs(V_hg));

%% ==========================================================
% OUTPUT TABLE (VERY IMPORTANT)
%% ==========================================================
fprintf("\n==================== FINAL COMPARISON (IEEE 33) ====================\n");

fprintf("\nMANUAL EVCS@19 (No DG)\n");
fprintf("Ploss = %.4f kW | Qloss = %.4f kVAr | Vmin = %.6f pu at Bus %d\n", ...
    Ploss_manual, Qloss_manual, Vmin_manual, busVmin_manual);

fprintf("\nPSO (EVCS+DG)\n");
fprintf("EVCS Bus = %d | DG Bus = %d | DG = %.4f MW | Ploss = %.4f kW | Vmin = %.6f pu\n", ...
    PSO_EVCS, PSO_DG, PSO_DG_MW, Ploss_pso, Vmin_pso);

fprintf("\nGWO (EVCS+DG)\n");
fprintf("EVCS Bus = %d | DG Bus = %d | DG = %.4f MW | Ploss = %.4f kW | Vmin = %.6f pu\n", ...
    GWO_EVCS, GWO_DG, GWO_DG_MW, Ploss_gwo, Vmin_gwo);

fprintf("\nHGWOPSO (EVCS+DG)\n");
fprintf("EVCS Bus = %d | DG Bus = %d | DG = %.4f MW | Ploss = %.4f kW | Vmin = %.6f pu\n", ...
    HG_EVCS, HG_DG, HG_DG_MW, Ploss_hg, Vmin_hg);

fprintf("\n--------------------- LOSS REDUCTION vs MANUAL ---------------------\n");
fprintf("Manual -> PSO     = %.4f kW\n", Ploss_manual - Ploss_pso);
fprintf("Manual -> GWO     = %.4f kW\n", Ploss_manual - Ploss_gwo);
fprintf("Manual -> HGWOPSO = %.4f kW\n", Ploss_manual - Ploss_hg);
fprintf("--------------------------------------------------------------------\n");

%% ==========================================================
% PLOTS: Voltage comparison (Manual vs PSO vs GWO vs HGWOPSO)
%% ==========================================================
figure;
bar(1:nbus, [abs(V_manual) abs(V_pso) abs(V_gwo) abs(V_hg)], 'grouped');
grid on;
xlabel("Bus Number"); ylabel("Voltage (p.u.)");
title("Voltage Profile Comparison: Manual vs PSO vs GWO vs HGWOPSO");
legend("Manual","PSO","GWO","HGWOPSO","Location","best");

%% Current Profile Comparison
figure;
bar(1:nbranch, [abs(I_manual) abs(I_pso) abs(I_gwo) abs(I_hg)], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Current (p.u.)");
title("Current Profile Comparison: Manual vs PSO vs GWO vs HGWOPSO");
legend("Manual","PSO","GWO","HGWOPSO","Location","best");

%% Active Loss/Branch Comparison
figure;
bar(1:nbranch, [PlossBr_manual PlossBr_pso PlossBr_gwo PlossBr_hg], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Active Loss (kW)");
title("Active Loss/Branch Comparison");
legend("Manual","PSO","GWO","HGWOPSO","Location","best");

%% Reactive Loss/Branch Comparison
figure;
bar(1:nbranch, [QlossBr_manual QlossBr_pso QlossBr_gwo QlossBr_hg], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Reactive Loss (kVAr)");
title("Reactive Loss/Branch Comparison");
legend("Manual","PSO","GWO","HGWOPSO","Location","best");

%% Total Loss Comparison
figure;
bar([Ploss_manual Ploss_pso Ploss_gwo Ploss_hg; Qloss_manual Qloss_pso Qloss_gwo Qloss_hg]);
grid on;
set(gca,'XTickLabel',{'Total Active Loss (kW)','Total Reactive Loss (kVAr)'});
ylabel("Loss Value");
title("Total Loss Comparison: Manual vs PSO vs GWO vs HGWOPSO");
legend("Manual","PSO","GWO","HGWOPSO","Location","best");

%% Convergence Comparison
figure;
bar(1:length(histPSO), histPSO, 'FaceAlpha',0.55); hold on;
bar(1:length(histGWO), histGWO, 'FaceAlpha',0.55);
bar(1:length(histHG),  histHG,  'FaceAlpha',0.55);
grid on;
xlabel("Iteration"); ylabel("Best Fitness (kW)");
title("Convergence Comparison: PSO vs GWO vs HGWOPSO");
legend("PSO","GWO","HGWOPSO","Location","best");

%% ==========================================================
% ======================= FUNCTIONS ==========================
%% ==========================================================

function Snew = apply_EVCS_DG(Sbase, busEV, busDG, DG_MW, PEV_pu, QEV_pu, pf_DG, baseMVA)
Snew = Sbase;

% EVCS load add
Snew(busEV) = Snew(busEV) + (PEV_pu + 1j*QEV_pu);

% DG injection reduces net load (P and Q)
PDG_pu = DG_MW/baseMVA;
QDG_MVAr = DG_MW * tan(acos(pf_DG));
QDG_pu = QDG_MVAr/baseMVA;

Snew(busDG) = Snew(busDG) - (PDG_pu + 1j*QDG_pu);
end

%% ---------------- PSO (Realistic) ----------------
function [bestBusEV, bestBusDG, bestDG_MW, bestHist] = pso_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, DGminMW, DGmaxMW, pf_DG, Vlimit)

nParticles = 40;
maxIter = 60;

w = 0.7; c1 = 1.5; c2 = 1.5;

LB = [2 2 DGminMW];
UB = [33 33 DGmaxMW];

pos = zeros(nParticles,3);
vel = zeros(nParticles,3);

for p = 1:nParticles
    pos(p,1) = LB(1) + (UB(1)-LB(1))*rand;
    pos(p,2) = LB(2) + (UB(2)-LB(2))*rand;
    pos(p,3) = LB(3) + (UB(3)-LB(3))*rand;
end

pbest_pos = pos;
pbest_fit = inf(nParticles,1);

gbest_pos = pos(1,:);
gbest_fit = inf;

bestHist = zeros(maxIter,1);

for iter = 1:maxIter
    for p = 1:nParticles
        busEV = round(pos(p,1));
        busDG = round(pos(p,2));
        DG_MW = pos(p,3);

        busEV = max(LB(1), min(UB(1), busEV));
        busDG = max(LB(2), min(UB(2), busDG));
        DG_MW = max(LB(3), min(UB(3), DG_MW));

        fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
            Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA);

        if fit < pbest_fit(p)
            pbest_fit(p) = fit;
            pbest_pos(p,:) = [busEV busDG DG_MW];
        end

        if fit < gbest_fit
            gbest_fit = fit;
            gbest_pos = [busEV busDG DG_MW];
        end
    end

    for p = 1:nParticles
        r1 = rand(1,3);
        r2 = rand(1,3);

        vel(p,:) = w*vel(p,:) + c1*r1.*(pbest_pos(p,:) - pos(p,:)) + c2*r2.*(gbest_pos - pos(p,:));
        pos(p,:) = pos(p,:) + vel(p,:);

        pos(p,1) = max(LB(1), min(UB(1), pos(p,1)));
        pos(p,2) = max(LB(2), min(UB(2), pos(p,2)));
        pos(p,3) = max(LB(3), min(UB(3), pos(p,3)));
    end

    bestHist(iter) = gbest_fit;
end

bestBusEV = round(gbest_pos(1));
bestBusDG = round(gbest_pos(2));
bestDG_MW = gbest_pos(3);
end

%% ---------------- GWO (Realistic) ----------------
function [bestBusEV, bestBusDG, bestDG_MW, bestHist] = gwo_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, DGminMW, DGmaxMW, pf_DG, Vlimit)

nWolves = 40;
maxIter = 60;

LB = [2 2 DGminMW];
UB = [33 33 DGmaxMW];

X = zeros(nWolves,3);
for i = 1:nWolves
    X(i,1) = LB(1) + (UB(1)-LB(1))*rand;
    X(i,2) = LB(2) + (UB(2)-LB(2))*rand;
    X(i,3) = LB(3) + (UB(3)-LB(3))*rand;
end

Alpha = X(1,:); Beta = X(1,:); Delta = X(1,:);
Alpha_fit = inf; Beta_fit = inf; Delta_fit = inf;

bestHist = zeros(maxIter,1);

for iter = 1:maxIter
    a = 2 - iter*(2/maxIter);

    for i = 1:nWolves
        busEV = round(X(i,1));
        busDG = round(X(i,2));
        DG_MW = X(i,3);

        busEV = max(LB(1), min(UB(1), busEV));
        busDG = max(LB(2), min(UB(2), busDG));
        DG_MW = max(LB(3), min(UB(3), DG_MW));

        fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
            Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA);

        if fit < Alpha_fit
            Delta_fit = Beta_fit; Delta = Beta;
            Beta_fit  = Alpha_fit; Beta = Alpha;
            Alpha_fit = fit; Alpha = [busEV busDG DG_MW];
        elseif fit < Beta_fit
            Delta_fit = Beta_fit; Delta = Beta;
            Beta_fit  = fit; Beta = [busEV busDG DG_MW];
        elseif fit < Delta_fit
            Delta_fit = fit; Delta = [busEV busDG DG_MW];
        end
    end

    for i = 1:nWolves
        for d = 1:3
            r1 = rand; r2 = rand;
            A1 = 2*a*r1 - a; C1 = 2*r2;
            D_alpha = abs(C1*Alpha(d) - X(i,d));
            X1 = Alpha(d) - A1*D_alpha;

            r1 = rand; r2 = rand;
            A2 = 2*a*r1 - a; C2 = 2*r2;
            D_beta = abs(C2*Beta(d) - X(i,d));
            X2 = Beta(d) - A2*D_beta;

            r1 = rand; r2 = rand;
            A3 = 2*a*r1 - a; C3 = 2*r2;
            D_delta = abs(C3*Delta(d) - X(i,d));
            X3 = Delta(d) - A3*D_delta;

            X(i,d) = (X1 + X2 + X3)/3;
        end

        X(i,1) = max(LB(1), min(UB(1), X(i,1)));
        X(i,2) = max(LB(2), min(UB(2), X(i,2)));
        X(i,3) = max(LB(3), min(UB(3), X(i,3)));
    end

    bestHist(iter) = Alpha_fit;
end

bestBusEV = round(Alpha(1));
bestBusDG = round(Alpha(2));
bestDG_MW = Alpha(3);
end

%% ---------------- D-GWOPSO (Your required GWO<->PSO loop) ----------------
function [bestBusEV, bestBusDG, bestDG_MW, bestHist] = HGWOPSO_EVCS_DG( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit, ...
    maxIterHG, NSA, swarmSize, w_max, w_min, c1, c2)

LB = [2 2 DGminMW];
UB = [33 33 DGmaxMW];

% Step-1 & Step-2: Initialize max iterations and NSA
X = zeros(NSA,3);
for i = 1:NSA
    X(i,1) = LB(1) + (UB(1)-LB(1))*rand;
    X(i,2) = LB(2) + (UB(2)-LB(2))*rand;
    X(i,3) = LB(3) + (UB(3)-LB(3))*rand;
end

Alpha = X(1,:); Beta = X(1,:); Delta = X(1,:);
Alpha_fit = inf; Beta_fit = inf; Delta_fit = inf;

gbest = X(1,:);
gbest_fit = inf;

bestHist = zeros(maxIterHG,1);

for iter = 1:maxIterHG

    % Step-3: Run GWO
    a = 2 - iter*(2/maxIterHG);

    for i = 1:NSA
        busEV = round(X(i,1));
        busDG = round(X(i,2));
        DG_MW = X(i,3);

        busEV = max(LB(1), min(UB(1), busEV));
        busDG = max(LB(2), min(UB(2), busDG));
        DG_MW = max(LB(3), min(UB(3), DG_MW));

        fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
            Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA);

        if fit < Alpha_fit
            Delta_fit = Beta_fit; Delta = Beta;
            Beta_fit  = Alpha_fit; Beta = Alpha;
            Alpha_fit = fit; Alpha = [busEV busDG DG_MW];
        elseif fit < Beta_fit
            Delta_fit = Beta_fit; Delta = Beta;
            Beta_fit  = fit; Beta = [busEV busDG DG_MW];
        elseif fit < Delta_fit
            Delta_fit = fit; Delta = [busEV busDG DG_MW];
        end
    end

    % Update wolves positions (GWO movement)
    for i = 1:NSA
        for d = 1:3
            r1 = rand; r2 = rand;
            A1 = 2*a*r1 - a; C1 = 2*r2;
            D_alpha = abs(C1*Alpha(d) - X(i,d));
            X1 = Alpha(d) - A1*D_alpha;

            r1 = rand; r2 = rand;
            A2 = 2*a*r1 - a; C2 = 2*r2;
            D_beta = abs(C2*Beta(d) - X(i,d));
            X2 = Beta(d) - A2*D_beta;

            r1 = rand; r2 = rand;
            A3 = 2*a*r1 - a; C3 = 2*r2;
            D_delta = abs(C3*Delta(d) - X(i,d));
            X3 = Delta(d) - A3*D_delta;

            X(i,d) = (X1 + X2 + X3)/3;
        end

        X(i,1) = max(LB(1), min(UB(1), X(i,1)));
        X(i,2) = max(LB(2), min(UB(2), X(i,2)));
        X(i,3) = max(LB(3), min(UB(3), X(i,3)));
    end

    % Step-4: pass GWO minimized points to PSO as initial points
    initSwarm = zeros(swarmSize,3);
    initSwarm(1,:) = Alpha;
    initSwarm(2,:) = Beta;
    initSwarm(3,:) = Delta;

    for s = 4:swarmSize
        initSwarm(s,1) = LB(1) + (UB(1)-LB(1))*rand;
        initSwarm(s,2) = LB(2) + (UB(2)-LB(2))*rand;
        initSwarm(s,3) = LB(3) + (UB(3)-LB(3))*rand;
    end

    % Step-5: Run PSO
    w = w_max - ((w_max - w_min) * (iter/maxIterHG));

    [psoBest, psoBestFit] = PSO_oneCycle(initSwarm, w, c1, c2, LB, UB, ...
        Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, pf_DG, Vlimit);

    % Step-6: Updated points back to GWO (update Alpha if better)
    if psoBestFit < Alpha_fit
        Alpha_fit = psoBestFit;
        Alpha     = psoBest;
    end

    % Track global best
    if Alpha_fit < gbest_fit
        gbest_fit = Alpha_fit;
        gbest = Alpha;
    end

    bestHist(iter) = gbest_fit;
end

bestBusEV = round(gbest(1));
bestBusDG = round(gbest(2));
bestDG_MW = gbest(3);

end

function [bestPos, bestFit] = PSO_oneCycle(initSwarm, w, c1, c2, LB, UB, ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, pf_DG, Vlimit)

nP = size(initSwarm,1);
dim = 3;

pos = initSwarm;
vel = zeros(nP,dim);

pbest = pos;
pbest_fit = inf(nP,1);

gbest = pos(1,:);
gbest_fit = inf;

% Evaluate initial swarm
for i = 1:nP
    busEV = round(pos(i,1));
    busDG = round(pos(i,2));
    DG_MW = pos(i,3);

    busEV = max(LB(1), min(UB(1), busEV));
    busDG = max(LB(2), min(UB(2), busDG));
    DG_MW = max(LB(3), min(UB(3), DG_MW));

    fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
        Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA);

    pbest(i,:) = [busEV busDG DG_MW];
    pbest_fit(i) = fit;

    if fit < gbest_fit
        gbest_fit = fit;
        gbest = [busEV busDG DG_MW];
    end
end

% Update once (single PSO cycle)
for i = 1:nP
    r1 = rand(1,dim);
    r2 = rand(1,dim);

    vel(i,:) = w*vel(i,:) + c1*r1.*(pbest(i,:) - pos(i,:)) + c2*r2.*(gbest - pos(i,:));
    pos(i,:) = pos(i,:) + vel(i,:);

    pos(i,1) = max(LB(1), min(UB(1), pos(i,1)));
    pos(i,2) = max(LB(2), min(UB(2), pos(i,2)));
    pos(i,3) = max(LB(3), min(UB(3), pos(i,3)));
end

% Return best
bestPos = gbest;
bestFit = gbest_fit;
end

%% -------- Objective function with penalty --------
function fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA)

Snew = Sload_base;

Snew(busEV) = Snew(busEV) + (PEV_pu + 1j*QEV_pu);

PDG_pu = DG_MW/baseMVA;
QDG_MVAr = DG_MW * tan(acos(pf_DG));
QDG_pu = QDG_MVAr/baseMVA;

Snew(busDG) = Snew(busDG) - (PDG_pu + 1j*QDG_pu);

[V, ~, PlossBr, ~] = runBFS_full(Snew, from_bus, to_bus, Zpu, baseMVA);

Ploss = sum(PlossBr);
Vmin  = min(abs(V));

if Vmin < Vlimit
    fit = Ploss + 1e6*(Vlimit - Vmin);
else
    fit = Ploss;
end
end

%% -------- BFS Load Flow --------
function [V, Ibranch, Ploss_branch, Qloss_branch] = runBFS_full(Sload_pu, from_bus, to_bus, Zpu, baseMVA)

nbus = length(Sload_pu);
nbranch = length(from_bus);

parent = zeros(nbus,1);
for k = 1:nbranch
    parent(to_bus(k)) = from_bus(k);
end

V = ones(nbus,1); V(1) = 1;

maxIter = 200; tol = 1e-6;

for iter = 1:maxIter
    Vprev = V;

    Iinj = zeros(nbus,1);
    for b = 2:nbus
        Iinj(b) = conj(Sload_pu(b)/V(b));
    end

    Ibus = Iinj;
    Ibranch = zeros(nbranch,1);

    for b = nbus:-1:2
        p = parent(b);
        if p ~= 0
            idx = find(from_bus==p & to_bus==b);
            Ibranch(idx) = Ibus(b);
            Ibus(p) = Ibus(p) + Ibus(b);
        end
    end

    V(1) = 1;
    for k = 1:nbranch
        f = from_bus(k);
        t = to_bus(k);
        V(t) = V(f) - Ibranch(k)*Zpu(k);
    end

    if max(abs(V - Vprev)) < tol
        break;
    end
end

Ploss_branch = zeros(nbranch,1);
Qloss_branch = zeros(nbranch,1);

for k = 1:nbranch
    Sk_loss = (abs(Ibranch(k))^2) * Zpu(k);
    Ploss_branch(k) = real(Sk_loss) * baseMVA * 1000;
    Qloss_branch(k) = imag(Sk_loss) * baseMVA * 1000;
end
end




%% ==========================================================
% FINAL DASHBOARD FIGURE (IEEE 33-BUS BEST RESULT: D-GWOPSO)
%% ==========================================================

figure('Color','w','Position',[100 100 1200 700]);

tiledlayout(2,2,'Padding','compact','TileSpacing','compact');

% ---------------- A: Voltage Profile ----------------
nexttile;
plot(1:nbus, abs(V_hg),'o-','LineWidth',1.8,'MarkerSize',4);
grid on;
xlabel('Bus Number');
ylabel('Voltage (p.u.)');
title('A: Voltage Profile (HGWOPSO Optimal)');

[Vmin_val, idx] = min(abs(V_hg));
hold on;
plot(idx, Vmin_val,'ro','MarkerFaceColor','r');
text(idx, Vmin_val-0.01, sprintf('%.4f',Vmin_val), ...
    'HorizontalAlignment','center','FontWeight','bold');

ylim([0.88 1.02]);

% ---------------- B: Current Profile ----------------
nexttile;
bar(1:nbranch, abs(I_hg));
grid on;
xlabel('Branch Number');
ylabel('Branch Current (p.u.)');
title('B: Current Profile');

% ---------------- C: Active Power Loss ----------------
nexttile;
bar(1:nbranch, PlossBr_hg);
grid on;
xlabel('Branch Number');
ylabel('Active Power Loss (kW)');
title('C: Active Power Loss');

% ---------------- D: Reactive Power Loss ----------------
nexttile;
bar(1:nbranch, QlossBr_hg);
grid on;
xlabel('Branch Number');
ylabel('Reactive Power Loss (kVAr)');
title('D: Reactive Power Loss');

% -------- Main Title ----------
sgtitle('IEEE 33-Bus System: Performance Analysis using D-GWOPSO Optimal Placement',...
        'FontSize',14,'FontWeight','bold');


%% ==========================================================
% FIGURE: BAR CHART - TOTAL ACTIVE POWER LOSS (ALL METHODS)
%% ==========================================================

% Base case loss (no EVCS, no DG)
[~,~,PlossBr_base,~] = runBFS_full(Sload_base, from_bus, to_bus, Zpu, baseMVA);
Ploss_base = sum(PlossBr_base);

figure('Color','w');

loss_values = [Ploss_base Ploss_manual Ploss_pso Ploss_gwo Ploss_hg];

bar(loss_values, 'FaceAlpha',0.85);
grid on;

set(gca,'XTickLabel',{'Base Case','Manual @19','PSO','GWO','D-GWOPSO'});
ylabel('Total Active Power Loss (kW)');
title('Bar Chart Comparing Total Active Power Loss Across All Methods');

% Optional: annotate values on bars
for i = 1:length(loss_values)
    text(i, loss_values(i), sprintf('%.2f',loss_values(i)), ...
        'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');
end

%% ==========================================================
% FIGURE: BAR CHART - TOTAL REACTIVE POWER LOSS (ALL METHODS)
%% ==========================================================

[~,~,~,QlossBr_base] = runBFS_full(Sload_base, from_bus, to_bus, Zpu, baseMVA);
Qloss_base = sum(QlossBr_base);

figure('Color','w');

qloss_values = [Qloss_base Qloss_manual Qloss_pso Qloss_gwo Qloss_hg];

bar(qloss_values, 'FaceAlpha',0.85);
grid on;

set(gca,'XTickLabel',{'Base Case','Manual @19','PSO','GWO','D-GWOPSO'});
ylabel('Total Reactive Power Loss (kVAr)');
title('Bar Chart Comparing Total Reactive Power Loss Across All Methods');

for i = 1:length(qloss_values)
    text(i, qloss_values(i), sprintf('%.2f',qloss_values(i)), ...
        'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');
end


%% ==========================================================
% FIGURE: CONVERGENCE COMPARISON (PSO vs GWO vs D-GWOPSO)
%% ==========================================================

figure('Color','w'); hold on;

plot(histPSO,'LineWidth',2);
plot(histGWO,'LineWidth',2);
plot(histHG ,'LineWidth',2);

grid on;
xlabel('Iteration');
ylabel('Best Fitness (kW)');
title('Convergence Comparison: PSO vs GWO vs D-GWOPSO');

legend('PSO','GWO','D-GWOPSO','Location','best');

% Make axes tight and clean
xlim([1 max([length(histPSO), length(histGWO), length(histHG)])]);
box on;
set(gca,'FontName','Times New Roman','FontSize',12,'LineWidth',1.2);


%% ==========================================================
% BUS VOLTAGE TABLE (HGWOPSO)
%% ==========================================================

fprintf('\n\n================ BUS VOLTAGE PROFILE (HGWOPSO) ================\n');
fprintf('| Bus | Voltage (p.u.) |\n');
fprintf('--------------------------------\n');

for i = 1:nbus
    fprintf('| %3d | %12.6f |\n', i, abs(V_hg(i)));
end

fprintf('--------------------------------\n');


%% ==========================================================
% BRANCH CURRENT TABLE (HGWOPSO)
%% ==========================================================

fprintf('\n\n================ BRANCH CURRENT PROFILE (HGWOPSO) ================\n');
fprintf('| Branch | From Bus | To Bus | Current (p.u.) |\n');
fprintf('-------------------------------------------------\n');

for k = 1:nbranch
    fprintf('| %4d | %8d | %6d | %12.6f |\n', ...
        k, from_bus(k), to_bus(k), abs(I_hg(k)));
end

fprintf('-------------------------------------------------\n');


%% ==========================================================
% POWER LOSS PER BUS RESULTS (D-GWOPSO / HGWOPSO)
%% ==========================================================

% Initialize arrays for bus-wise losses
Bus_Ploss_HG = zeros(nbus, 1);
Bus_Qloss_HG = zeros(nbus, 1);

% Map branch losses to the 'To Bus'
% Bus 1 remains 0.00 as it is the source
for k = 1:nbranch
    target_bus = to_bus(k);
    Bus_Ploss_HG(target_bus) = PlossBr_hg(k);
    Bus_Qloss_HG(target_bus) = QlossBr_hg(k);
end

fprintf('\nTable: Active and Reactive Power Losses per Bus (D-GWOPSO / HGWOPSO)\n');
fprintf('-----------------------------------------------------------------\n');
fprintf('| Bus Number | Active Loss (kW) | Reactive Loss (kVAr) |\n');
fprintf('-----------------------------------------------------------------\n');

for i = 1:nbus
    fprintf('| %-10d | %-16.4f | %-20.4f |\n', i, Bus_Ploss_HG(i), Bus_Qloss_HG(i));
end

fprintf('-----------------------------------------------------------------\n');
% Total matches the final optimized D-GWOPSO results
fprintf('| TOTAL      | %-16.4f | %-20.4f |\n', Ploss_hg, Qloss_hg);
fprintf('-----------------------------------------------------------------\n');