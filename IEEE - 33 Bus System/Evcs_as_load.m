clc; clear; close all;

%% ==========================================
% IEEE 33-BUS BASE CASE vs EVCS at BUS 19
% Direct Approach Load Flow (Backward/Forward Sweep)
%% ==========================================

baseMVA = 100;
baseKV  = 12.66;
Zbase   = (baseKV^2)/baseMVA;

%% ---------------------------
% BUS DATA (kW, kVAr)
% Columns: [Bus   P(kW)   Q(kVAr)]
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
% Columns: [From  To   R(ohm)  X(ohm)]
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
% Convert loads to per-unit
%% ===========================
nbus = size(busdata,1);
nbranch = size(linedata,1);

Pload_pu = busdata(:,2)/1000/baseMVA;
Qload_pu = busdata(:,3)/1000/baseMVA;
Sload_base = Pload_pu + 1j*Qload_pu;

%% Convert line impedance to PU
from_bus = linedata(:,1);
to_bus   = linedata(:,2);

Rpu = linedata(:,3)/Zbase;
Xpu = linedata(:,4)/Zbase;
Zpu = Rpu + 1j*Xpu;

%% ===========================
% EVCS Model (2 MW, pf=1)
%% ===========================
nEV = 40;
charger_kW = 50;
pf = 0.95;

PEV_kW = nEV * charger_kW;    % 2000 kW
PEV_MW = PEV_kW/1000;         % 2 MW

if pf == 1
    QEV_MVAr = 0;
else
    phi = acos(pf);
    QEV_MVAr = PEV_MW * tan(phi);
end

PEV_pu = PEV_MW/baseMVA;
QEV_pu = QEV_MVAr/baseMVA;

EV_bus = 19; % <-- Manual placement on Bus 19

%% ===========================
% Case 1: BASE CASE
%% ===========================
[V_base, Ibr_base, Ploss_br_base, Qloss_br_base] = runBFS_full(Sload_base, from_bus, to_bus, Zpu, baseMVA);

Total_Ploss_base_kW = sum(Ploss_br_base);
Total_Qloss_base_kVAr = sum(Qloss_br_base);

%% ===========================
% Case 2: EVCS at Bus 19
%% ===========================
Sload_evcs = Sload_base;
Sload_evcs(EV_bus) = Sload_evcs(EV_bus) + (PEV_pu + 1j*QEV_pu);

[V_evcs, Ibr_evcs, Ploss_br_evcs, Qloss_br_evcs] = runBFS_full(Sload_evcs, from_bus, to_bus, Zpu, baseMVA);

Total_Ploss_evcs_kW = sum(Ploss_br_evcs);
Total_Qloss_evcs_kVAr = sum(Qloss_br_evcs);

%% ===========================
% PRINT OUTPUTS
%% ===========================
Total_Load_kW   = sum(busdata(:,2));
Total_Load_kVAr = sum(busdata(:,3));

fprintf("\n================== BASE CASE OUTPUT ==================\n");
fprintf("Total Load = %.2f kW + j%.2f kVAr\n", Total_Load_kW, Total_Load_kVAr);
fprintf("Total Load = %.4f MW + j%.4f MVAr\n", Total_Load_kW/1000, Total_Load_kVAr/1000);
fprintf("Total Active Loss   = %.4f kW (%.6f MW)\n", Total_Ploss_base_kW, Total_Ploss_base_kW/1000);
fprintf("Total Reactive Loss = %.4f kVAr (%.6f MVAr)\n", Total_Qloss_base_kVAr, Total_Qloss_base_kVAr/1000);
fprintf("Min Voltage = %.6f pu\n", min(abs(V_base)));
fprintf("======================================================\n");

fprintf("\n=============== EVCS CASE OUTPUT (BUS 19) =============\n");
fprintf("EVCS Load Added at Bus %d = %.2f kW (%.4f MW)\n", EV_bus, PEV_kW, PEV_MW);
fprintf("Total Active Loss   = %.4f kW (%.6f MW)\n", Total_Ploss_evcs_kW, Total_Ploss_evcs_kW/1000);
fprintf("Total Reactive Loss = %.4f kVAr (%.6f MVAr)\n", Total_Qloss_evcs_kVAr, Total_Qloss_evcs_kVAr/1000);
fprintf("Min Voltage = %.6f pu\n", min(abs(V_evcs)));
fprintf("======================================================\n");

%% ===========================
% PLOTS (BAR STYLE)
%% ===========================

% Voltage Comparison Plot
figure;
bar(1:nbus, [abs(V_base) abs(V_evcs)], 'grouped');
grid on;
xlabel("Bus Number");
ylabel("Voltage Magnitude (p.u.)");
title("Voltage Profile Comparison: Base vs EVCS at Bus 19");
legend("Base Case", "EVCS at Bus 19", "Location","best");

% Current Comparison Plot
figure;
bar(1:nbranch, [abs(Ibr_base) abs(Ibr_evcs)], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Branch Current (p.u.)");
title("Branch Current Comparison: Base vs EVCS at Bus 19");
legend("Base Case", "EVCS at Bus 19", "Location","best");

% Active Loss per Branch Comparison
figure;
bar(1:nbranch, [Ploss_br_base Ploss_br_evcs], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Active Power Loss (kW)");
title("Active Power Loss per Branch: Base vs EVCS at Bus 19");
legend("Base Case", "EVCS at Bus 19", "Location","best");

% Reactive Loss per Branch Comparison
figure;
bar(1:nbranch, [Qloss_br_base Qloss_br_evcs], 'grouped');
grid on;
xlabel("Branch Number");
ylabel("Reactive Power Loss (kVAr)");
title("Reactive Power Loss per Branch: Base vs EVCS at Bus 19");
legend("Base Case", "EVCS at Bus 19", "Location","best");

%% ===========================
% TOTAL LOSS COMPARISON (BAR)
%% ===========================
figure;
bar([Total_Ploss_base_kW Total_Ploss_evcs_kW; Total_Qloss_base_kVAr Total_Qloss_evcs_kVAr]);
grid on;
set(gca, 'XTickLabel', {'Total Active Loss (kW)', 'Total Reactive Loss (kVAr)'});
ylabel("Loss Value");
title("Total Loss Comparison: Base Case vs EVCS at Bus 19");
legend("Base Case", "EVCS at Bus 19", "Location","best");

%% =====================================================
% FUNCTION: BFS load flow returning all parameters
%% =====================================================
function [V, Ibranch, Ploss_branch, Qloss_branch] = runBFS_full(Sload_pu, from_bus, to_bus, Zpu, baseMVA)

nbus = length(Sload_pu);
nbranch = length(from_bus);

% parent mapping
parent = zeros(nbus,1);
for k = 1:nbranch
    parent(to_bus(k)) = from_bus(k);
end

% initialize voltages
V = ones(nbus,1);
V(1) = 1;

maxIter = 200;
tol = 1e-6;

for iter = 1:maxIter
    Vprev = V;

    % injection current
    Iinj = zeros(nbus,1);
    for b = 2:nbus
        Iinj(b) = conj(Sload_pu(b)/V(b));
    end

    % backward sweep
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

    % forward sweep
    V(1) = 1;
    for k = 1:nbranch
        f = from_bus(k);
        t = to_bus(k);
        V(t) = V(f) - Ibranch(k)*Zpu(k);
    end

    % convergence
    if max(abs(V - Vprev)) < tol
        break;
    end
end

% Branch losses
Ploss_branch = zeros(nbranch,1);
Qloss_branch = zeros(nbranch,1);

for k = 1:nbranch
    Sk_loss = (abs(Ibranch(k))^2) * Zpu(k);         % pu
    Ploss_branch(k) = real(Sk_loss) * baseMVA * 1000; % kW
    Qloss_branch(k) = imag(Sk_loss) * baseMVA * 1000; % kVAr
end

end


%% ===========================
% BUS VOLTAGE OUTPUT
%% ===========================

fprintf('\n================ BUS VOLTAGE RESULTS ================\n');
fprintf('Bus Number\tVoltage (p.u.)\n');

for i = 1:nbus
    fprintf('%d\t\t%.6f\n', i, abs(V_evcs(i)));
end

fprintf('=====================================================\n');

%% ===========================
% BRANCH CURRENT OUTPUT
%% ===========================

fprintf('\n================ BRANCH CURRENT RESULTS ================\n');
fprintf('Branch\tFrom Bus\tTo Bus\tCurrent (p.u.)\n');

for k = 1:nbranch
    fprintf('%d\t%d\t\t%d\t%.6f\n', k, from_bus(k), to_bus(k), abs(Ibr_evcs(k)));
end

fprintf('========================================================\n');