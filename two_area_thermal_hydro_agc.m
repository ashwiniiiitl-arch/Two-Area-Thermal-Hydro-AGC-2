%% Two-Area Thermal-Hydro Automatic Generation Control (AGC)
% Keep agc_rhs.m in the SAME folder as this script.
% Run: two_area_thermal_hydro_agc
% Area 1: Thermal unit; Area 2: Hydro unit.
% Positive Ptie means Area 1 exports power to Area 2.
% Frequency deviations are in Hz; power deviations are in pu.

clear; clc; close all;

%% 1. System parameters
p.f0 = 50;
p.H1 = 5.0; p.H2 = 4.0;
p.D1 = 0.8; p.D2 = 0.9;
p.R1 = 2.4; p.R2 = 2.4;

% Thermal governor and reheat turbine (Area 1)
p.Tg1 = 0.08; p.Tt1 = 0.30; p.Tr1 = 5.0; p.Fh = 0.30;

% Hydro governor and water column (Area 2)
p.Tg2 = 0.20; p.Tw = 8.0;

% Tie-line, frequency bias, and integral AGC gains
p.T12 = 0.0707;
p.B1 = 0.425; p.B2 = 0.425;
p.Ki1 = 0.15; p.Ki2 = 0.12;

%% 2. Load disturbance
p.load_step_area = 1;   % Set to 1 or 2
p.load_step_pu = 0.01;   % Load increase in pu
p.load_step_time = 1.0; % Disturbance time in seconds

if ~ismember(p.load_step_area, [1 2])
    error('p.load_step_area must be 1 or 2.');
end

%% 3. Run simulation
tspan = [0 60];
x0 = zeros(10,1);
options = odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',0.05);

[t,x] = ode45(@(t,x) agc_rhs(t,x,p), tspan, x0, options);

%% 4. Calculate outputs
df1 = x(:,1); df2 = x(:,2); ptie = x(:,3);
turbine1 = x(:,5); reheat1 = x(:,6);
g2 = x(:,7); water2 = x(:,8);

frequency1 = p.f0 + df1;
frequency2 = p.f0 + df2;
ACE1 = p.B1 .* df1 + ptie;
ACE2 = p.B2 .* df2 - ptie;
Pm1 = p.Fh .* turbine1 + (1-p.Fh) .* reheat1;
Pm2 = 2 .* water2 - g2;

%% 5. Create results directory
outdir = fullfile(pwd,'results_matlab');
if ~exist(outdir,'dir')
    mkdir(outdir);
end

%% 6. Frequency response
figure('Name','Frequency Response','Color','w');
plot(t,frequency1,'LineWidth',1.5); hold on;
plot(t,frequency2,'LineWidth',1.5);
plot(t,p.f0*ones(size(t)),'k--');
grid on; xlabel('Time (s)'); ylabel('Frequency (Hz)');
title('Two-Area Thermal-Hydro AGC: Frequency Response');
legend('Area 1 - Thermal','Area 2 - Hydro','Nominal','Location','best');
saveas(gcf,fullfile(outdir,'frequency_response.png'));

%% 7. Tie-line response
figure('Name','Tie-Line Response','Color','w');
plot(t,ptie,'LineWidth',1.5); hold on; plot(t,zeros(size(t)),'k--');
grid on; xlabel('Time (s)'); ylabel('Tie-line deviation (pu)');
title('Tie-Line Power Deviation');
legend('Delta P tie','Zero','Location','best');
saveas(gcf,fullfile(outdir,'tie_line_response.png'));

%% 8. ACE response
figure('Name','Area Control Error','Color','w');
plot(t,ACE1,'LineWidth',1.5); hold on;
plot(t,ACE2,'LineWidth',1.5); plot(t,zeros(size(t)),'k--');
grid on; xlabel('Time (s)'); ylabel('ACE (pu)');
title('Area Control Error');
legend('ACE 1','ACE 2','Zero','Location','best');
saveas(gcf,fullfile(outdir,'area_control_error.png'));

%% 9. Mechanical power response
figure('Name','Mechanical Power Response','Color','w');
plot(t,Pm1,'LineWidth',1.5); hold on;
plot(t,Pm2,'LineWidth',1.5);
grid on; xlabel('Time (s)'); ylabel('Mechanical power deviation (pu)');
title('Thermal and Hydro Mechanical Power');
legend('Thermal','Hydro','Location','best');
saveas(gcf,fullfile(outdir,'mechanical_power_response.png'));

%% 10. Export data
results = table(t,frequency1,frequency2,df1,df2,ptie,ACE1,ACE2,Pm1,Pm2, ...
    'VariableNames',{'time_s','frequency_area1_hz','frequency_area2_hz', ...
    'frequency_deviation_area1_hz','frequency_deviation_area2_hz', ...
    'tie_line_deviation_pu','ACE1_pu','ACE2_pu', ...
    'thermal_mechanical_power_pu','hydro_mechanical_power_pu'});
writetable(results,fullfile(outdir,'simulation_data_matlab.csv'));

%% 11. Print final values
fprintf('\nSimulation completed.\n');
fprintf('Final Area 1 frequency: %.8f Hz\n',frequency1(end));
fprintf('Final Area 2 frequency: %.8f Hz\n',frequency2(end));
fprintf('Final tie-line deviation: %.8e pu\n',ptie(end));
fprintf('Final ACE 1: %.8e pu\n',ACE1(end));
fprintf('Final ACE 2: %.8e pu\n',ACE2(end));
fprintf('Results saved in: %s\n',outdir);
