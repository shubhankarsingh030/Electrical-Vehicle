clc; clear; close all;

%% ===========================
% IEEE 33-BUS MANUAL EVCS TEST
% ALL BUS SCANNING (2 to 33)
% Direct Approach BFS
% ============================

baseMVA = 100;
baseKV  = 12.66;
Zbase   = (baseKV^2)/baseMVA;

%% BUS DATA (kW, kVAr)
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

%% LINE DATA (ohm)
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

%% Convert to pu
nbus = size(busdata,1);
nbranch = size(linedata,1);

Pload_pu = busdata(:,2)/1000/baseMVA;
Qload_pu = busdata(:,3)/1000/baseMVA;
Sload_base = Pload_pu + 1j*Qload_pu;

Rpu = linedata(:,3)/Zbase;
Xpu = linedata(:,4)/Zbase;
Zpu = Rpu + 1j*Xpu;

from_bus = linedata(:,1);
to_bus   = linedata(:,2);

%% ===========================
% EVCS MODEL (2 MW)
%% ===========================
nEV = 40;
charger_kW = 50;
pf = 0.95;   % change if needed

PEV_kW = nEV * charger_kW;
PEV_MW = PEV_kW/1000;

if pf == 1
    QEV_MVAr = 0;
else
    phi = acos(pf);
    QEV_MVAr = PEV_MW * tan(phi);
end

PEV_pu = PEV_MW/baseMVA;
QEV_pu = QEV_MVAr/baseMVA;

%% ===========================
% Scan EVCS placement on ALL buses
% Performance Indices:
% 1) Voltage Deviation Index (VD)
% 2) Minimum Voltage (Vmin)
% 3) Total Active Power Loss (Ploss)
%% ===========================

test_buses = (2:33)';          % all buses except slack

TotalLoss_kW = zeros(length(test_buses),1);
VD_index     = zeros(length(test_buses),1);
Vmin_val     = zeros(length(test_buses),1);

% Base case reference
[V_base, Ploss_base] = runBFS(Sload_base, from_bus, to_bus, Zpu, baseMVA);

VD_base   = sum(abs(abs(V_base) - 1));
Vmin_base = min(abs(V_base));

fprintf("\n=========== BASE CASE REFERENCE ===========\n");
fprintf("Base Total Active Loss = %.4f kW\n", Ploss_base);
fprintf("Base Voltage Deviation (VD) = %.6f\n", VD_base);
fprintf("Base Minimum Voltage (Vmin) = %.6f pu\n", Vmin_base);
fprintf("===========================================\n");

% Run EVCS placement bus-by-bus
for i = 1:length(test_buses)

    EV_bus = test_buses(i);

    % Add EVCS load at EV_bus
    Sload_new = Sload_base;
    Sload_new(EV_bus) = Sload_new(EV_bus) + (PEV_pu + 1j*QEV_pu);

    % Load flow
    [V_new, Ploss_new] = runBFS(Sload_new, from_bus, to_bus, Zpu, baseMVA);

    % Store results
    TotalLoss_kW(i) = Ploss_new;
    VD_index(i)     = sum(abs(abs(V_new) - 1));
    Vmin_val(i)     = min(abs(V_new));
end

%% ===========================
% BEST BUS RESULTS
%% ===========================

% Best voltage profile based on VD (minimum is best)
[bestVD, idxVD] = min(VD_index);
bestBus_VD = test_buses(idxVD);

% Best minimum voltage (maximum is best)
[bestVmin, idxVmin] = max(Vmin_val);
bestBus_Vmin = test_buses(idxVmin);

% Best loss (minimum is best)
[bestLoss, idxLoss] = min(TotalLoss_kW);
bestBus_Loss = test_buses(idxLoss);

fprintf("\n============= BEST BUS RESULTS =============\n");
fprintf("Best Voltage Profile Bus (min VD)   : Bus %d | VD = %.6f\n", bestBus_VD, bestVD);
fprintf("Best Minimum Voltage Bus (max Vmin) : Bus %d | Vmin = %.6f pu\n", bestBus_Vmin, bestVmin);
fprintf("Best Loss Bus (min Ploss)           : Bus %d | Ploss = %.4f kW\n", bestBus_Loss, bestLoss);
fprintf("============================================\n");

%% ===========================
% OUTPUT TABLE (Bus, VD, Vmin, Loss)
%% ===========================

fprintf("\nEVCS Bus\tVmin(pu)\tVD Index\tTotal Loss (kW)\n");
fprintf("---------------------------------------------------------\n");

for i = 1:length(test_buses)
    fprintf("%d\t\t%.6f\t%.6f\t%.4f\n", test_buses(i), Vmin_val(i), VD_index(i), TotalLoss_kW(i));
end

%% ===========================
% PLOTS (BAR STYLE)
%% ===========================

%% Plot 1: Minimum Voltage comparison (WITH INDICATORS)
figure;
bar(test_buses, Vmin_val, 'FaceAlpha',0.85);
grid on;
xlabel("EVCS Placement Bus (2 to 33)");
ylabel("Minimum Voltage (p.u.)");
title("EVCS Placement: Minimum Voltage Comparison (Higher = Better)");

hold on;

% Base case minimum voltage reference
yline(Vmin_base, '--k', 'Base Vmin', 'LineWidth',2);

% Best minimum voltage reference
yline(bestVmin, '--r', 'Best Vmin', 'LineWidth',2);

% Mark the best bus clearly
plot(bestBus_Vmin, bestVmin, 'kp', 'MarkerSize', 12, 'MarkerFaceColor','y');

% Add text label
text(bestBus_Vmin, bestVmin+0.002, ...
    sprintf(" Best Bus = %d", bestBus_Vmin), ...
    'FontSize', 10, 'FontWeight','bold', 'Color','k');

hold off;

% Plot 2: Voltage Deviation Index comparison
figure;
bar(test_buses, VD_index, 'FaceAlpha',0.85);
grid on;
xlabel("EVCS Placement Bus (2 to 33)");
ylabel("Voltage Deviation Index (VD)");
title("EVCS Placement: Voltage Deviation Index (Lower = Better)");
hold on;
yline(VD_base, '--k', 'Base VD', 'LineWidth',2);
hold off;

% Plot 3: Total Active Power Loss comparison
figure;
bar(test_buses, TotalLoss_kW, 'FaceAlpha',0.85);
grid on;
xlabel("EVCS Placement Bus (2 to 33)");
ylabel("Total Active Power Loss (kW)");
title("EVCS Placement: Total Active Power Loss (Lower = Better)");
hold on;
yline(Ploss_base, '--k', 'Base Loss', 'LineWidth',2);
hold off;

% Plot 4: Combined plot (Vmin + Loss)
figure;
yyaxis left
bar(test_buses, Vmin_val, 'FaceAlpha',0.85);
ylabel("Minimum Voltage (p.u.)");
grid on;

yyaxis right
plot(test_buses, TotalLoss_kW, 'o-', 'LineWidth',2);
ylabel("Total Active Power Loss (kW)");

xlabel("EVCS Placement Bus");
title("EVCS Placement Comparison: Minimum Voltage vs Active Loss");
legend("Vmin", "Ploss", "Location","best");

%% ===========================
% FUNCTION: Backward-Forward Sweep
%% ===========================
function [V, TotalPloss_kW] = runBFS(Sload_pu, from_bus, to_bus, Zpu, baseMVA)

nbus = length(Sload_pu);
nbranch = length(from_bus);

% parent mapping
parent = zeros(nbus,1);
for k = 1:nbranch
    parent(to_bus(k)) = from_bus(k);
end

V = ones(nbus,1);
V(1) = 1;

maxIter = 200;
tol = 1e-6;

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

Ploss = zeros(nbranch,1);
for k = 1:nbranch
    Sk_loss = (abs(Ibranch(k))^2) * Zpu(k);
    Ploss(k) = real(Sk_loss) * baseMVA * 1000; % kW
end

TotalPloss_kW = sum(Ploss);
end







%% ================================
% Store Total Active Power Loss for each EVCS bus
%% ================================

test_buses = (2:33)';
TotalLoss_kW = zeros(length(test_buses),1);

for i = 1:length(test_buses)

    EV_bus = test_buses(i);

    % Add EVCS load
    Sload_new = Sload_base;
    Sload_new(EV_bus) = Sload_new(EV_bus) + (PEV_pu + 1j*QEV_pu);

    % Load flow
    [~, Ploss_new] = runBFS(Sload_new, from_bus, to_bus, Zpu, baseMVA);

    % Store loss
    TotalLoss_kW(i) = Ploss_new;
end

%% Print results in output window
fprintf("\n=========== TOTAL ACTIVE LOSS FOR EACH BUS (EVCS) ===========\n");
fprintf("EVCS Bus\tTotal Active Loss (kW)\n");
fprintf("------------------------------------------------------------\n");

for i = 1:length(test_buses)
    fprintf("%d\t\t%.4f\n", test_buses(i), TotalLoss_kW(i));
end
fprintf("============================================================\n");



%% ===========================
% FINAL IEEE LIGHT PLOT (WHITE PAPER STYLE)
%% ===========================

figure('Color','white','InvertHardcopy','off','Position',[200 150 950 420])

ax = gca;
ax.Color = 'white';      % force white axes background
ax.XColor = 'black';
ax.YColor = 'black';

% -------- LEFT AXIS : Minimum Voltage --------
yyaxis left
b = bar(test_buses, Vmin_val, 0.75);
b.FaceColor = [0.3 0.6 0.9];     % light blue
b.EdgeColor = 'none';
ylabel('Minimum Bus Voltage (p.u.)',...
    'FontName','Times New Roman','FontSize',12,'Color','black')
ylim([0 1])
hold on

% mark best voltage bus
plot(bestBus_Vmin, bestVmin,'kp','MarkerSize',11,'MarkerFaceColor','yellow')

% base reference line
yline(Vmin_base,'--','Base V_{min}',...
    'LineWidth',1.3,'Color',[0.2 0.2 0.2])

% -------- RIGHT AXIS : Power Loss --------
yyaxis right
p = plot(test_buses, TotalLoss_kW,'o-','LineWidth',1.8,...
     'MarkerSize',6);
p.Color = [0.85 0.33 0.1];      % MATLAB default orange

ylabel('Total Active Power Loss (kW)',...
    'FontName','Times New Roman','FontSize',12,'Color','black')

% mark best loss bus
plot(bestBus_Loss, bestLoss,'ks','MarkerSize',8,'MarkerFaceColor','green')

% -------- LABELS --------
xlabel('Candidate Bus for EVCS Placement',...
    'FontName','Times New Roman','FontSize',12,'Color','black')

set(gca,'FontName','Times New Roman',...
        'FontSize',11,...
        'LineWidth',1)

grid on
ax.GridColor = [0.85 0.85 0.85];   % light grid
ax.GridAlpha = 0.5;

legend({'Minimum Voltage','Best Voltage Bus','Base Voltage',...
        'Power Loss','Best Loss Bus'},...
        'Location','northwest',...
        'FontName','Times New Roman',...
        'Color','white')

title('EVCS Placement Performance Comparison',...
      'FontName','Times New Roman','FontSize',13,'Color','black')

% -------- EXPORT HIGH QUALITY --------
set(gcf,'PaperPositionMode','auto')
print(gcf,'EVCS_Placement_IEEE','-dpng','-r600')
