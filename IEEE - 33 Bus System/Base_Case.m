clc; clear; close all;

%% ===========================
%   IEEE 33-BUS BASE CASE
%   DIRECT APPROACH (BFS)
% ============================

baseMVA = 100;     % MATPOWER base
baseKV  = 12.66;   % kV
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
% LINE DATA
% Columns: [From   To   R(ohm)    X(ohm)]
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

%% Convert loads to PU
nbus = size(busdata,1);
Pload_pu = busdata(:,2)/1000/baseMVA;   % kW -> MW -> pu
Qload_pu = busdata(:,3)/1000/baseMVA;   % kVAr -> MVAr -> pu
Sload_pu = Pload_pu + 1j*Qload_pu;

%% Convert line impedance to PU
nbranch = size(linedata,1);
from_bus = linedata(:,1);
to_bus   = linedata(:,2);

Rpu = linedata(:,3)/Zbase;
Xpu = linedata(:,4)/Zbase;
Zpu = Rpu + 1j*Xpu;

%% Build parent-child structure (Radial)
children = cell(nbus,1);
parent   = zeros(nbus,1);

for k = 1:nbranch
    f = from_bus(k);
    t = to_bus(k);
    parent(t) = f;
    children{f} = [children{f}, t];
end

%% Load Flow (Backward/Forward Sweep)
V = ones(nbus,1);          % initial voltage = 1.0 pu
V(1) = 1.0;                % slack/source bus
maxIter = 200;
tol = 1e-6;

for iter = 1:maxIter

    Vprev = V;

    % --- Injection current at buses
    Iinj = zeros(nbus,1);
    for b = 2:nbus
        if abs(V(b)) == 0
            Iinj(b) = 0;
        else
            Iinj(b) = conj(Sload_pu(b)/V(b));
        end
    end

    % --- Backward Sweep: branch currents
    Ibranch = zeros(nbranch,1);
    Ibus = Iinj;

    for b = nbus:-1:2
        p = parent(b);
        if p ~= 0
            % find branch index (p -> b)
            idx = find(from_bus==p & to_bus==b);
            Ibranch(idx) = Ibus(b);
            Ibus(p) = Ibus(p) + Ibus(b);
        end
    end

    % --- Forward Sweep: update voltages
    V(1) = 1.0;
    for k = 1:nbranch
        f = from_bus(k);
        t = to_bus(k);
        V(t) = V(f) - Ibranch(k)*Zpu(k);
    end

    % Convergence check
    if max(abs(V - Vprev)) < tol
        fprintf("\n✅ Converged in %d iterations\n", iter);
        break;
    end
end

%% Loss Calculation
Ploss_branch = zeros(nbranch,1);
Qloss_branch = zeros(nbranch,1);

for k = 1:nbranch
    Sk_loss = (abs(Ibranch(k))^2) * Zpu(k);  % pu
    Ploss_branch(k) = real(Sk_loss) * baseMVA * 1000; % kW
    Qloss_branch(k) = imag(Sk_loss) * baseMVA * 1000; % kVAr
end

Total_Ploss_kW = sum(Ploss_branch);
Total_Qloss_kVAr = sum(Qloss_branch);

%% Total Load
Total_Load_kW   = sum(busdata(:,2));
Total_Load_kVAr = sum(busdata(:,3));

fprintf("\n==================== OUTPUT ====================\n");
fprintf("Total Load  = %.2f kW  +  j%.2f kVAr\n", Total_Load_kW, Total_Load_kVAr);
fprintf("Total Active Power Loss = %.4f kW\n", Total_Ploss_kW);
fprintf("Total Reactive Power Loss = %.4f kVAr\n", Total_Qloss_kVAr);
fprintf("================================================\n");



%% =========================
%   BUS VOLTAGE RESULTS
% =========================
fprintf("\n================ BUS VOLTAGES =================\n");
fprintf("Bus\tVoltage(p.u.)\n");

for b = 1:nbus
    fprintf("%d\t%.5f\n", b, abs(V(b)));
end
fprintf("===============================================\n");

%% =========================
%   BRANCH CURRENT RESULTS
% =========================
fprintf("\n================ BRANCH CURRENTS =================\n");
fprintf("From\tTo\tCurrent(p.u.)\n");

for k = 1:nbranch
    fprintf("%d\t%d\t%.5f\n", from_bus(k), to_bus(k), abs(Ibranch(k)));
end
fprintf("==================================================\n");
%% =========================
%         PLOTS (BAR STYLE)
% =========================

% 1) Voltage Profile (Bar + Min Voltage Line)
figure;
bar(1:nbus, abs(V), 'FaceAlpha', 0.85);
grid on;
xlabel('Bus Number');
ylabel('Voltage Magnitude (p.u.)');
title('Voltage Profile (IEEE 33-Bus Base Case)');
hold on;
yline(min(abs(V)), '--r', 'Min Voltage', 'LineWidth', 2);
hold off;

% 2) Branch Current Profile (Bar + Max Current Line)
figure;
bar(1:nbranch, abs(Ibranch), 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Branch Current (p.u.)');
title('Branch Current Profile');
hold on;
yline(max(abs(Ibranch)), '--r', 'Max Current', 'LineWidth', 2);
hold off;

% 3) Active Power Loss per Branch (Bar + Total Line)
figure;
bar(1:nbranch, Ploss_branch, 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Active Power Loss (kW)');
title('Active Power Loss per Branch');
hold on;
yline(mean(Ploss_branch), '--r', 'Average Loss', 'LineWidth', 2);
hold off;

% 4) Reactive Power Loss per Branch (Bar + Total Line)
figure;
bar(1:nbranch, Qloss_branch, 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Reactive Power Loss (kVAr)');
title('Reactive Power Loss per Branch');
hold on;
yline(mean(Qloss_branch), '--r', 'Average Loss', 'LineWidth', 2);
hold off;


%% =========================
%     MERGED BAR PLOTS
% =========================

figure('Color','w','Position',[100 100 1200 700]);
tiledlayout(2,2,'Padding','compact','TileSpacing','compact');

%% 1) Voltage Profile
nexttile;
bar(1:nbus, abs(V), 'FaceAlpha', 0.85);
grid on;
xlabel('Bus Number');
ylabel('Voltage Magnitude (p.u.)');
title('Voltage Profile (IEEE 33-Bus Base Case)');
hold on;
yline(min(abs(V)), '--r', 'Min Voltage', 'LineWidth', 2);
hold off;

%% 2) Branch Current Profile
nexttile;
bar(1:nbranch, abs(Ibranch), 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Branch Current (p.u.)');
title('Branch Current Profile');
hold on;
yline(max(abs(Ibranch)), '--r', 'Max Current', 'LineWidth', 2);
hold off;

%% 3) Active Power Loss per Branch
nexttile;
bar(1:nbranch, Ploss_branch, 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Active Power Loss (kW)');
title('Active Power Loss per Branch');
hold on;
yline(mean(Ploss_branch), '--r', 'Average Loss', 'LineWidth', 2);
hold off;

%% 4) Reactive Power Loss per Branch
nexttile;
bar(1:nbranch, Qloss_branch, 'FaceAlpha', 0.85);
grid on;
xlabel('Branch Number');
ylabel('Reactive Power Loss (kVAr)');
title('Reactive Power Loss per Branch');
hold on;
yline(mean(Qloss_branch), '--r', 'Average Loss', 'LineWidth', 2);
hold off;

sgtitle('IEEE 33-Bus System Performance Analysis','FontSize',14,'FontWeight','bold');


%% ==========================================================
% POWER LOSS PER BUS RESULTS (BASE CASE)
%% ==========================================================

% Initialize arrays for bus-wise losses
Bus_Ploss = zeros(nbus, 1);
Bus_Qloss = zeros(nbus, 1);

% Map branch losses to the 'To Bus'
% Bus 1 (Slack) will remain 0.00 as it is the source and has no incoming branch
for k = 1:nbranch
    target_bus = to_bus(k);
    Bus_Ploss(target_bus) = Ploss_branch(k);
    Bus_Qloss(target_bus) = Qloss_branch(k);
end

fprintf('\nTable: Active and Reactive Power Losses per Bus (Base Case)\n');
fprintf('-----------------------------------------------------------------\n');
fprintf('| Bus Number | Active Loss (kW) | Reactive Loss (kVAr) |\n');
fprintf('-----------------------------------------------------------------\n');

for i = 1:nbus
    fprintf('| %-10d | %-16.4f | %-20.4f |\n', i, Bus_Ploss(i), Bus_Qloss(i));
end

fprintf('-----------------------------------------------------------------\n');
% Total matches the sum of all branch losses calculated earlier
fprintf('| TOTAL      | %-16.4f | %-20.4f |\n', Total_Ploss_kW, Total_Qloss_kVAr);
fprintf('-----------------------------------------------------------------\n');