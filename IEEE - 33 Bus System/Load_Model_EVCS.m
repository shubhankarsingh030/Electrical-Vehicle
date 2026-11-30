%% ============================
% EVCS LOAD MODEL (40 EVs)
% ============================

nEV = 40;
charger_kW = 50;
baseMVA = 100;

% Choose power factor
pf = 0.95;     % <-- change to 0.95 or 0.9 if needed

% Total Active Power
PEV_kW = nEV * charger_kW;      % kW
PEV_MW = PEV_kW/1000;           % MW

% Reactive power (based on PF)
if pf == 1
    QEV_MVAr = 0;
else
    phi = acos(pf);
    QEV_MVAr = PEV_MW * tan(phi);
end

QEV_kVAr = QEV_MVAr * 1000;

% Per-unit conversion
PEV_pu = PEV_MW / baseMVA;
QEV_pu = QEV_MVAr / baseMVA;

fprintf("\n================ EVCS LOAD MODEL OUTPUT ================\n");
fprintf("Total EVs = %d\n", nEV);
fprintf("Charger Rating = %d kW\n", charger_kW);
fprintf("Power Factor = %.2f\n", pf);

fprintf("\nEVCS Load = %.2f kW + j%.2f kVAr\n", PEV_kW, QEV_kVAr);
fprintf("EVCS Load = %.4f MW + j%.4f MVAr\n", PEV_MW, QEV_MVAr);

fprintf("\nOn Base = %.0f MVA:\n", baseMVA);
fprintf("EVCS Load (pu) = %.6f + j%.6f pu\n", PEV_pu, QEV_pu);
fprintf("========================================================\n");
