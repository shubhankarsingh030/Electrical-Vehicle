clc; clear; close all;

%% ==========================================================
% IEEE-33 TECHNO-ECONOMIC ANALYSIS (IMPROVED)
% Manual vs PSO vs GWO vs HGWOPSO
%
% Includes:
% ✅ Loss cost (₹/year)
% ✅ DG CAPEX (paid once)
% ✅ DG annualized cost (for comparison only)
% ✅ DG revenue/benefit (₹/year) from energy generation
% ✅ Net Annual Cost
% ✅ Payback + NPV
%% ==========================================================

%% --------------------------
% STEP-1: Economic Assumptions (India)
%% --------------------------
tariff = 7;                    % ₹/kWh
DG_capex_per_kW = 50000;        % ₹/kW (solar)
DG_OM_rate = 0.02;              % 2% per year

CF_solar = 0.20;                % capacity factor (solar)

i = 0.10;                       % discount rate
n_years = 15;                   % lifespan
H_year = 8760;                  % hours/year

% CRF: converts one-time CAPEX to equivalent annual cost
CRF = (i*(1+i)^n_years)/(((1+i)^n_years)-1);

%% --------------------------
% STEP-2: IEEE-33 Results (your outputs)
%% --------------------------
methods = ["Manual","PSO","GWO","HGWOPSO"];

Ploss_kW = [
    231.5800;
    109.8846;
    104.2053;
    104.2053
];

DG_MW_total = [
    0.0;
    1.5;
    1.5;
    1.5
];

DG_kW_total = DG_MW_total * 1000;

%% --------------------------
% STEP-3: Annual Loss Cost
%% --------------------------
C_loss_annual = Ploss_kW * H_year * tariff;

%% --------------------------
% STEP-4: DG CAPEX (Paid Once)
%% --------------------------
C_DG_capex = DG_kW_total * DG_capex_per_kW;   % ₹ one-time

%% --------------------------
% STEP-5: DG Annual Cost (Equivalent Annual Cost)
%% --------------------------
C_DG_OM_annual = DG_OM_rate * C_DG_capex;

C_DG_annual = (C_DG_capex * CRF) + C_DG_OM_annual;

%% --------------------------
% STEP-6: DG Annual Revenue / Benefit
%% --------------------------
E_DG_kWh = DG_kW_total * CF_solar * H_year;
R_DG_annual = E_DG_kWh * tariff;   % ₹/year

%% --------------------------
% STEP-7: Net Annual Cost (Key Result)
%% --------------------------
C_net_annual = C_loss_annual + C_DG_annual - R_DG_annual;

%% --------------------------
% STEP-8: Savings vs Manual
%% --------------------------
Savings_annual = C_net_annual(1) - C_net_annual;

%% --------------------------
% STEP-9: Payback (Years)
% Payback = CAPEX / annual savings
%% --------------------------
Payback_years = zeros(length(methods),1);

for k = 1:length(methods)
    if k == 1
        Payback_years(k) = 0;
    else
        if Savings_annual(k) > 0
            Payback_years(k) = C_DG_capex(k) / Savings_annual(k);
        else
            Payback_years(k) = inf;
        end
    end
end

%% --------------------------
% STEP-10: NPV
%% --------------------------
NPV = zeros(length(methods),1);

for k = 1:length(methods)
    if k == 1
        NPV(k) = 0;
    else
        pv_savings = 0;
        for t = 1:n_years
            pv_savings = pv_savings + (Savings_annual(k)/(1+i)^t);
        end
        NPV(k) = -C_DG_capex(k) + pv_savings;
    end
end

%% --------------------------
%% ============================
% Better Display Units
% ============================
toCrore = 1e-7;   % ₹ to Crore (1 Crore = 1e7 ₹)
toLakh  = 1e-5;   % ₹ to Lakh  (1 Lakh  = 1e5 ₹)

% Convert values
LossCost_Cr   = C_loss_annual * toCrore;
DGcapex_Cr    = C_DG_capex   * toCrore;
DGannual_Cr   = C_DG_annual  * toCrore;
DGrev_Cr      = R_DG_annual  * toCrore;
NetCost_Cr    = C_net_annual * toCrore;
Savings_Cr    = Savings_annual * toCrore;
NPV_Cr        = NPV * toCrore;

%% ============================
% Clean Summary Table
% ============================
Results = table(methods', ...
    Ploss_kW, ...
    LossCost_Cr, ...
    DG_MW_total, ...
    DGcapex_Cr, ...
    DGannual_Cr, ...
    DGrev_Cr, ...
    NetCost_Cr, ...
    Savings_Cr, ...
    Payback_years, ...
    NPV_Cr, ...
    'VariableNames', { ...
    'Method','Ploss_kW','LossCost_Cr_perYr','DG_MW','DG_CAPEX_Cr', ...
    'DG_AnnualCost_Cr_perYr','DG_Revenue_Cr_perYr','NetCost_Cr_perYr', ...
    'Savings_Cr_perYr','Payback_Years','NPV_Cr'});

disp(" ");
disp("=============== IEEE-33 CLEAN ECONOMIC SUMMARY (CRORE FORMAT) ===============");
disp(Results);

%% ==========================================================
% ✅ PLOTS (More Understandable)
%% ==========================================================

% Plot-1: Loss Cost Only (₹ Crore/year)
figure;
bar(methods, LossCost_Cr);
grid on;
ylabel("Loss Cost (₹ Crore/year)");
title("IEEE-33: Annual Energy Loss Cost (Lower is Better)");

% Plot-2: DG Cashflow Components (Cost vs Revenue)
figure;
bar(methods, [DGannual_Cr DGrev_Cr], 'grouped');
grid on;
ylabel("₹ Crore/year");
title("IEEE-33: DG Annual Cost vs DG Revenue");
legend("DG Annual Cost","DG Revenue","Location","best");

% Plot-3: Net Annual Cost Comparison (Best plot)
figure;
bar(methods, NetCost_Cr);
grid on;
ylabel("Net Cost (₹ Crore/year)");
title("IEEE-33: Net Annual Cost = Loss Cost + DG Cost - DG Revenue");
yline(NetCost_Cr(1), '--k', 'Manual Reference', 'LineWidth', 2);

% Plot-4: Annual Savings vs Manual
figure;
bar(methods, Savings_Cr);
grid on;
ylabel("Savings (₹ Crore/year)");
title("IEEE-33: Annual Savings Compared to Manual (Higher is Better)");
yline(0,'--k','LineWidth',1.5);

% Plot-5: Payback period (years)
figure;
bar(methods, Payback_years);
grid on;
ylabel("Payback Period (years)");
title("IEEE-33: Payback Period (Lower is Better)");

% Plot-6: NPV (₹ Crore)
figure;
bar(methods, NPV_Cr);
grid on;
ylabel("NPV (₹ Crore)");
title("IEEE-33: Net Present Value over 15 years (Higher is Better)");
yline(0,'--k','LineWidth',1.5);



