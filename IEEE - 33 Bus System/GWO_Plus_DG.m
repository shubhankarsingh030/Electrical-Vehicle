clc; clear; close all;

%% ==========================================================
% REALISTIC GWO OPTIMIZATION: EVCS + DG (Bus + Size)
% IEEE 33-Bus | Direct Approach BFS
%
% Constraints:
%   Vmin >= 0.95 pu
% DG Bounds:
%   DGsize in [0.5, 1.5] MW
% DG PF:
%   PF = 0.95 lagging (injects Q)
%
% EVCS:
%   Fixed 2 MW (40 EVs × 50 kW), PF=1
%
% Output + Comparison:
%   Manual EVCS@19 vs GWO(EVCS+DG)
%% ==========================================================

baseMVA = 100;
baseKV  = 12.66;
Zbase   = (baseKV^2)/baseMVA;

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

Pload_pu = busdata(:,2)/1000/baseMVA;
Qload_pu = busdata(:,3)/1000/baseMVA;
Sload_base = Pload_pu + 1j*Qload_pu;

from_bus = linedata(:,1);
to_bus   = linedata(:,2);
nbranch  = size(linedata,1);

Rpu = linedata(:,3)/Zbase;
Xpu = linedata(:,4)/Zbase;
Zpu = Rpu + 1j*Xpu;

%% ===========================
% EVCS Fixed Load (2 MW)
%% ===========================
nEV = 40;
charger_kW = 50;
pf_evcs = 1.0;

PEV_kW = nEV * charger_kW;
PEV_MW = PEV_kW/1000;

if pf_evcs == 1
    QEV_MVAr = 0;
else
    phi = acos(pf_evcs);
    QEV_MVAr = PEV_MW * tan(phi);
end

PEV_pu = PEV_MW/baseMVA;
QEV_pu = QEV_MVAr/baseMVA;

%% ===========================
% DG (Realistic settings)
%% ===========================
DGminMW = 0.5;
DGmaxMW = 1.5;
pf_DG   = 0.95;   % lagging -> inject Q
Vlimit  = 0.95;

%% ==========================================================
% CASE: Manual EVCS@19 (no DG)
%% ==========================================================
bus_manual = 19;

S_manual = Sload_base;
S_manual(bus_manual) = S_manual(bus_manual) + (PEV_pu + 1j*QEV_pu);

[V_manual, I_manual, PlossBr_manual, QlossBr_manual] = runBFS_full(S_manual, from_bus, to_bus, Zpu, baseMVA);
Ploss_manual = sum(PlossBr_manual);
Qloss_manual = sum(QlossBr_manual);
[Vmin_manual, busVmin_manual] = min(abs(V_manual));

%% ==========================================================
% GWO Optimization (EVCS bus + DG bus + DG size)
%% ==========================================================
[busEV, busDG, DG_MW, histGWO] = gwo_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit);

% Apply best solution
S_best = Sload_base;

% EVCS is load add
S_best(busEV) = S_best(busEV) + (PEV_pu + 1j*QEV_pu);

% DG injects P & Q (reduces net load)
PDG_pu = DG_MW/baseMVA;
QDG_MVAr = DG_MW * tan(acos(pf_DG)); % lagging => +Q
QDG_pu = QDG_MVAr/baseMVA;

S_best(busDG) = S_best(busDG) - (PDG_pu + 1j*QDG_pu);

[V_best, I_best, PlossBr_best, QlossBr_best] = runBFS_full(S_best, from_bus, to_bus, Zpu, baseMVA);
Ploss_best = sum(PlossBr_best);
Qloss_best = sum(QlossBr_best);
[Vmin_best, busVmin_best] = min(abs(V_best));

%% ==========================================================
% OUTPUT
%% ==========================================================
fprintf("\n================= REALISTIC GWO RESULTS =================\n");

fprintf("\nManual EVCS@19 (No DG)\n");
fprintf("Ploss = %.4f kW | Qloss = %.4f kVAr | Vmin = %.6f pu at Bus %d\n", ...
    Ploss_manual, Qloss_manual, Vmin_manual, busVmin_manual);

fprintf("\nGWO Optimal EVCS + DG (Realistic)\n");
fprintf("EVCS Bus = %d\n", busEV);
fprintf("DG Bus   = %d\n", busDG);
fprintf("DG Size  = %.4f MW\n", DG_MW);
fprintf("DG PF    = %.2f lagging (injects Q)\n", pf_DG);
fprintf("Ploss    = %.4f kW\n", Ploss_best);
fprintf("Qloss    = %.4f kVAr\n", Qloss_best);
fprintf("Vmin     = %.6f pu at Bus %d\n", Vmin_best, busVmin_best);

fprintf("\nLoss Reduction (Manual -> GWO) = %.4f kW\n", (Ploss_manual - Ploss_best));
fprintf("==========================================================\n");

%% ==========================================================
% PLOTS (Manual vs GWO)
%% ==========================================================
figure;
bar(1:nbus, [abs(V_manual) abs(V_best)], 'grouped');
grid on;
xlabel("Bus Number"); ylabel("Voltage (p.u.)");
title("Voltage Profile: Manual EVCS@19 vs GWO Optimal (EVCS+DG)");
legend("Manual","GWO","Location","best");

figure;
bar(1:nbranch, [abs(I_manual) abs(I_best)], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Current (p.u.)");
title("Current Profile: Manual EVCS@19 vs GWO Optimal (EVCS+DG)");
legend("Manual","GWO","Location","best");

figure;
bar(1:nbranch, [PlossBr_manual PlossBr_best], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Active Loss (kW)");
title("Active Loss/Branch: Manual vs GWO");
legend("Manual","GWO","Location","best");

figure;
bar(1:nbranch, [QlossBr_manual QlossBr_best], 'grouped');
grid on;
xlabel("Branch Number"); ylabel("Reactive Loss (kVAr)");
title("Reactive Loss/Branch: Manual vs GWO");
legend("Manual","GWO","Location","best");

figure;
bar([Ploss_manual Ploss_best; Qloss_manual Qloss_best]);
grid on;
set(gca,'XTickLabel',{'Total Active Loss (kW)','Total Reactive Loss (kVAr)'});
ylabel("Loss Value");
title("Total Loss Comparison: Manual vs GWO");
legend("Manual","GWO","Location","best");

figure;
bar(1:length(histGWO), histGWO, 'FaceAlpha',0.85);
grid on;
xlabel("Iteration"); ylabel("Best Fitness (kW)");
title("GWO Convergence Curve (Realistic Constraints)");

%% ==========================================================
% ======================== FUNCTIONS =========================
%% ==========================================================

function [bestBusEV, bestBusDG, bestDG_MW, bestHist] = gwo_EVCS_DG_realistic( ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA, ...
    DGminMW, DGmaxMW, pf_DG, Vlimit)

nWolves = 40;
maxIter = 60;

LB = [2 2 DGminMW];
UB = [33 33 DGmaxMW];

% Initialize wolves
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
            Beta_fit = Alpha_fit; Beta = Alpha;

            Alpha_fit = fit; Alpha = [busEV busDG DG_MW];
        elseif fit < Beta_fit
            Delta_fit = Beta_fit; Delta = Beta;
            Beta_fit = fit; Beta = [busEV busDG DG_MW];
        elseif fit < Delta_fit
            Delta_fit = fit; Delta = [busEV busDG DG_MW];
        end
    end

    % Update wolves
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

        % Apply bounds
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

function fit = objective_realistic(busEV, busDG, DG_MW, pf_DG, Vlimit, ...
    Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA)

Snew = Sload_base;

% Add EVCS
Snew(busEV) = Snew(busEV) + (PEV_pu + 1j*QEV_pu);

% DG injection (P and Q)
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
% DASHBOARD FIGURE (IEEE 33-BUS PERFORMANCE - GWO RESULT)
%% ==========================================================

figure('Color','w','Position',[100 100 1200 700]);

tiledlayout(2,2,'Padding','compact','TileSpacing','compact');

% ---------------- A: Voltage Profile ----------------
nexttile;
plot(1:nbus, abs(V_best),'o-','LineWidth',1.8,'MarkerSize',4);
grid on;
xlabel('Bus Number');
ylabel('Voltage (p.u.)');
title('A: Voltage Profile');

[Vmin_val, idx] = min(abs(V_best));
hold on;
plot(idx, Vmin_val,'ro','MarkerFaceColor','r');
text(idx, Vmin_val-0.01, sprintf('%.4f',Vmin_val), ...
    'HorizontalAlignment','center','FontWeight','bold');

ylim([0.88 1.02]);

% ---------------- B: Current Profile ----------------
nexttile;
bar(1:nbranch, abs(I_best));
grid on;
xlabel('Branch Number');
ylabel('Branch Current (p.u.)');
title('B: Current Profile');

% ---------------- C: Active Power Loss ----------------
nexttile;
bar(1:nbranch, PlossBr_best);
grid on;
xlabel('Branch Number');
ylabel('Active Power Loss (kW)');
title('C: Active Power Loss');

% ---------------- D: Reactive Power Loss ----------------
nexttile;
bar(1:nbranch, QlossBr_best);
grid on;
xlabel('Branch Number');
ylabel('Reactive Power Loss (kVAr)');
title('D: Reactive Power Loss');

% -------- Main title ----------
sgtitle('IEEE 33-Bus System: Performance Analysis using GWO Optimal Placement',...
        'FontSize',14,'FontWeight','bold');


%% ===========================
% BUS VOLTAGE RESULTS (GWO)
%% ===========================

fprintf('\nTable: Bus Voltage Profile (GWO Optimal Case)\n');
fprintf('---------------------------------------------\n');
fprintf('| Bus Number | Voltage (p.u.) |\n');
fprintf('---------------------------------------------\n');

for i = 1:nbus
    fprintf('| %-10d | %-12.6f |\n', i, abs(V_best(i)));
end

fprintf('---------------------------------------------\n');

%% ===========================
% BRANCH CURRENT RESULTS (GWO)
%% ===========================

fprintf('\nTable: Branch Current Results (GWO Optimal Case)\n');
fprintf('---------------------------------------------------------------\n');
fprintf('| Branch | From Bus | To Bus | Current (p.u.) |\n');
fprintf('---------------------------------------------------------------\n');

for k = 1:nbranch
    fprintf('| %-6d | %-8d | %-6d | %-13.6f |\n', ...
        k, from_bus(k), to_bus(k), abs(I_best(k)));
end

fprintf('---------------------------------------------------------------\n');


%% ==========================================================
% POWER LOSS PER BUS RESULTS (GWO OPTIMAL CASE)
%% ==========================================================

% Initialize arrays for bus-wise losses
Bus_Ploss_GWO = zeros(nbus, 1);
Bus_Qloss_GWO = zeros(nbus, 1);

% Map branch losses to the 'To Bus'
% Bus 1 remains 0.00 as it is the slack bus with no incoming branch
for k = 1:nbranch
    target_bus = to_bus(k);
    Bus_Ploss_GWO(target_bus) = PlossBr_best(k);
    Bus_Qloss_GWO(target_bus) = QlossBr_best(k);
end

fprintf('\nTable: Active and Reactive Power Losses per Bus (GWO Optimal Case)\n');
fprintf('-----------------------------------------------------------------\n');
fprintf('| Bus Number | Active Loss (kW) | Reactive Loss (kVAr) |\n');
fprintf('-----------------------------------------------------------------\n');

for i = 1:nbus
    fprintf('| %-10d | %-16.4f | %-20.4f |\n', i, Bus_Ploss_GWO(i), Bus_Qloss_GWO(i));
end

fprintf('-----------------------------------------------------------------\n');
% Total matches the sum of the optimal losses calculated by GWO
fprintf('| TOTAL      | %-16.4f | %-20.4f |\n', Ploss_best, Qloss_best);
fprintf('-----------------------------------------------------------------\n');