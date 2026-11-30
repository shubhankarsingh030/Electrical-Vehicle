clc; clear; close all;

%% ==========================================================
% IEEE 33-BUS EVCS PLACEMENT COMPARISON
% Direct Approach Load Flow (Backward/Forward Sweep)
%
% EVCS Load: 40 EVs, 50 kW each => 2 MW on 100 MVA base
%
% CASE-1: Base Case (Reference only)
% CASE-2: Manual EVCS placement at Bus 19
% CASE-3: PSO Optimal EVCS placement
%
% Main Goal: Compare Manual vs PSO (Both WITH EVCS)
% Objective: Minimize Total Active Loss
% Constraint: Vmin >= 0.90 pu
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
% Convert to pu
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
% EVCS Model (2 MW)
%% ===========================
nEV = 40;
charger_kW = 50;
pf = 1.0;

PEV_kW = nEV * charger_kW;      % 2000 kW
PEV_MW = PEV_kW/1000;           % 2 MW

if pf == 1
    QEV_MVAr = 0;
else
    phi = acos(pf);
    QEV_MVAr = PEV_MW * tan(phi);
end

PEV_pu = PEV_MW/baseMVA;
QEV_pu = QEV_MVAr/baseMVA;

%% ==========================================================
% CASE-1: BASE CASE (Reference)
%% ==========================================================
[V_base, Ibr_base, Ploss_br_base, Qloss_br_base] = runBFS_full(Sload_base, from_bus, to_bus, Zpu, baseMVA);
Total_Ploss_base_kW   = sum(Ploss_br_base);
Total_Qloss_base_kVAr = sum(Qloss_br_base);
[Vmin_base, busVmin_base] = min(abs(V_base));

%% ==========================================================
% CASE-2: MANUAL EVCS at BUS 19
%% ==========================================================
bus_manual = 19;

Sload_19 = Sload_base;
Sload_19(bus_manual) = Sload_19(bus_manual) + (PEV_pu + 1j*QEV_pu);

[V_19, Ibr_19, Ploss_br_19, Qloss_br_19] = runBFS_full(Sload_19, from_bus, to_bus, Zpu, baseMVA);
Total_Ploss_19_kW   = sum(Ploss_br_19);
Total_Qloss_19_kVAr = sum(Qloss_br_19);
[Vmin_19, busVmin_19] = min(abs(V_19));

%% ==========================================================
% CASE-3: PSO OPTIMAL EVCS Placement
%% ==========================================================
nParticles = 30;
maxIter = 50;

w  = 0.7;
c1 = 1.5;
c2 = 1.5;

LB = 2; UB = 33;

pos = LB + (UB-LB).*rand(nParticles,1);
vel = zeros(nParticles,1);

pbest_pos = pos;
pbest_fit = inf(nParticles,1);

gbest_pos = pos(1);
gbest_fit = inf;

bestLoss_history = zeros(maxIter,1);

for iter = 1:maxIter

    for p = 1:nParticles
        EV_bus = round(pos(p));
        EV_bus = max(LB, min(UB, EV_bus));

        fit = objective_EVCS(EV_bus, Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA);

        if fit < pbest_fit(p)
            pbest_fit(p) = fit;
            pbest_pos(p) = EV_bus;
        end

        if fit < gbest_fit
            gbest_fit = fit;
            gbest_pos = EV_bus;
        end
    end

    for p = 1:nParticles
        r1 = rand; r2 = rand;

        vel(p) = w*vel(p) + c1*r1*(pbest_pos(p) - pos(p)) + c2*r2*(gbest_pos - pos(p));
        pos(p) = pos(p) + vel(p);

        if pos(p) < LB, pos(p) = LB; end
        if pos(p) > UB, pos(p) = UB; end
    end

    bestLoss_history(iter) = gbest_fit;
end

bus_pso = round(gbest_pos);

Sload_pso = Sload_base;
Sload_pso(bus_pso) = Sload_pso(bus_pso) + (PEV_pu + 1j*QEV_pu);

[V_pso, Ibr_pso, Ploss_br_pso, Qloss_br_pso] = runBFS_full(Sload_pso, from_bus, to_bus, Zpu, baseMVA);
Total_Ploss_pso_kW   = sum(Ploss_br_pso);
Total_Qloss_pso_kVAr = sum(Qloss_br_pso);
[Vmin_pso, busVmin_pso] = min(abs(V_pso));

%% ==========================================================
% OUTPUT (Main: Manual vs PSO)
%% ==========================================================
fprintf("\n================== BASE CASE (REFERENCE) ==================\n");
fprintf("Ploss = %.4f kW | Qloss = %.4f kVAr | Vmin = %.6f pu at Bus %d\n", ...
    Total_Ploss_base_kW, Total_Qloss_base_kVAr, Vmin_base, busVmin_base);

fprintf("\n================== EVCS CASES COMPARISON ==================\n");
fprintf("Manual EVCS at Bus %d:\n", bus_manual);
fprintf("Ploss = %.4f kW (%.6f MW)\n", Total_Ploss_19_kW, Total_Ploss_19_kW/1000);
fprintf("Qloss = %.4f kVAr (%.6f MVAr)\n", Total_Qloss_19_kVAr, Total_Qloss_19_kVAr/1000);
fprintf("Vmin  = %.6f pu at Bus %d\n", Vmin_19, busVmin_19);

fprintf("\nPSO Optimal EVCS at Bus %d:\n", bus_pso);
fprintf("Ploss = %.4f kW (%.6f MW)\n", Total_Ploss_pso_kW, Total_Ploss_pso_kW/1000);
fprintf("Qloss = %.4f kVAr (%.6f MVAr)\n", Total_Qloss_pso_kVAr, Total_Qloss_pso_kVAr/1000);
fprintf("Vmin  = %.6f pu at Bus %d\n", Vmin_pso, busVmin_pso);

fprintf("\n----------- DIFFERENCE (Manual - PSO) -----------\n");
fprintf("Active Loss Improvement  = %.4f kW\n", (Total_Ploss_19_kW - Total_Ploss_pso_kW));
fprintf("Reactive Loss Improvement= %.4f kVAr\n", (Total_Qloss_19_kVAr - Total_Qloss_pso_kVAr));
fprintf("Vmin Difference (PSO - Manual)= %.6f pu\n", (Vmin_pso - Vmin_19));
fprintf("-------------------------------------------------\n");

%% ==========================================================
% PLOTS (Main: Manual vs PSO)
%% ==========================================================

% Voltage Profile: Manual vs PSO
figure;
bar(1:nbus, [abs(V_19) abs(V_pso)], 'grouped');
grid on;
xlabel("Bus Number");
ylabel("Voltage Magnitude (p.u.)");
title("Voltage Profile Comparison: Manual EVCS@19 vs PSO Optimal");
legend("Manual EVCS@19","PSO Optimal","Location","best");

% Current Profile: Manual vs PSO
figure;
bar(1:nbranch, [abs(Ibr_19) abs(Ibr_pso)], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Branch Current (p.u.)");
title("Branch Current Comparison: Manual EVCS@19 vs PSO Optimal");
legend("Manual EVCS@19","PSO Optimal","Location","best");

% Active Loss per Branch: Manual vs PSO
figure;
bar(1:nbranch, [Ploss_br_19 Ploss_br_pso], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Active Power Loss (kW)");
title("Active Power Loss/Branch: Manual EVCS@19 vs PSO Optimal");
legend("Manual EVCS@19","PSO Optimal","Location","best");

% Reactive Loss per Branch: Manual vs PSO
figure;
bar(1:nbranch, [Qloss_br_19 Qloss_br_pso], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Reactive Power Loss (kVAr)");
title("Reactive Power Loss/Branch: Manual EVCS@19 vs PSO Optimal");
legend("Manual EVCS@19","PSO Optimal","Location","best");

% Total Loss Comparison: Manual vs PSO
figure;
bar([Total_Ploss_19_kW Total_Ploss_pso_kW; Total_Qloss_19_kVAr Total_Qloss_pso_kVAr]);
grid on;
set(gca,'XTickLabel',{'Total Active Loss (kW)','Total Reactive Loss (kVAr)'});
ylabel("Loss Value");
title("Total Loss Comparison: Manual EVCS@19 vs PSO Optimal");
legend("Manual EVCS@19","PSO Optimal","Location","best");

% PSO Convergence Curve
figure;
bar(1:maxIter, bestLoss_history, 'FaceAlpha',0.85);
grid on;
xlabel("Iteration");
ylabel("Best Fitness (Total Active Loss kW)");
title("PSO Convergence Curve");

%% ==========================================================
% OBJECTIVE FUNCTION (Minimize Loss with Voltage Constraint)
%% ==========================================================
function fit = objective_EVCS(EV_bus, Sload_base, PEV_pu, QEV_pu, from_bus, to_bus, Zpu, baseMVA)

Snew = Sload_base;
Snew(EV_bus) = Snew(EV_bus) + (PEV_pu + 1j*QEV_pu);

[V, ~, Ploss_br, ~] = runBFS_full(Snew, from_bus, to_bus, Zpu, baseMVA);

Ploss = sum(Ploss_br);
Vmin  = min(abs(V));

Vlimit = 0.90;

if Vmin < Vlimit
    penalty = 1e6 * (Vlimit - Vmin);
    fit = Ploss + penalty;
else
    fit = Ploss;
end
end

%% ==========================================================
% Direct Approach Load Flow (Backward/Forward Sweep)
% Returns Voltage, Branch Current, Branch Losses
%% ==========================================================
function [V, Ibranch, Ploss_branch, Qloss_branch] = runBFS_full(Sload_pu, from_bus, to_bus, Zpu, baseMVA)

nbus = length(Sload_pu);
nbranch = length(from_bus);

% Parent mapping
parent = zeros(nbus,1);
for k = 1:nbranch
    parent(to_bus(k)) = from_bus(k);
end

% Initialize voltages
V = ones(nbus,1);
V(1) = 1;

maxIter = 200;
tol = 1e-6;

for iter = 1:maxIter
    Vprev = V;

    % Injection current
    Iinj = zeros(nbus,1);
    for b = 2:nbus
        Iinj(b) = conj(Sload_pu(b)/V(b));
    end

    % Backward sweep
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

    % Forward sweep
    V(1) = 1;
    for k = 1:nbranch
        f = from_bus(k);
        t = to_bus(k);
        V(t) = V(f) - Ibranch(k)*Zpu(k);
    end

    % Convergence check
    if max(abs(V - Vprev)) < tol
        break;
    end
end

% Loss calculation (kW, kVAr)
Ploss_branch = zeros(nbranch,1);
Qloss_branch = zeros(nbranch,1);

for k = 1:nbranch
    Sk_loss = (abs(Ibranch(k))^2) * Zpu(k);  % pu
    Ploss_branch(k) = real(Sk_loss) * baseMVA * 1000; % kW
    Qloss_branch(k) = imag(Sk_loss) * baseMVA * 1000; % kVAr
end

end
