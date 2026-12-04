%% CART-PENDULUM REPORT EVALUATION: PFL + LQR VS PFL + POLE PLACEMENT
% Required external files in the same folder:
%   pendcart.m   - exact nonlinear plant
%   pflcontrol.m - nominal PFL force and virtual input
%   drawpend.m   - optional animation

clear
close all
clc

script_folder = fileparts(mfilename('fullpath'));
if isempty(script_folder)
    script_folder = pwd;
end
addpath(script_folder)

results_folder = fullfile(script_folder,'results');
if ~exist(results_folder,'dir')
    mkdir(results_folder)
end

%% 1. NOMINAL PHYSICAL PARAMETERS
nom.m = 0.5;       % pendulum point mass [kg]
nom.M = 5;         % cart mass [kg]
nom.l = 1;         % pivot-to-mass distance [m]
nom.g = 9.81;      % gravitational magnitude [m/s^2]
nom.b = 1;         % cart viscous friction [N s/m]

Tfinal = 15;
tspan = 0:0.05:Tfinal;
ode_options = odeset('RelTol',1e-8,'AbsTol',1e-9, ...
    'MaxStep',0.01,'Events',@simulationGuard);

% Multistate settling tolerances used for every table.
tols = [0.005, 0.01, deg2rad(0.5), deg2rad(1.0)];
hold_time = 1.0;                 % final in-tolerance hold [s]

% Non-ideal test settings.
u_limit = 15;                    % actuator saturation limit [N]
disturbance = @(t) 10*(t >= 4.0 && t <= 4.2); % external force [N]
no_disturbance = @(t) 0;

fprintf('CART-PENDULUM REPORT EVALUATION\n');

%% 2. LOCAL PFL DESIGN MODEL
Av = [0 1 0 0;
      0 0 0 0;
      0 0 0 1;
      0 0 nom.g/nom.l 0];
Bv = [0; 1; 0; 1/nom.l];

fprintf('\nPFL-model controllability rank = %d\n',rank(ctrb(Av,Bv)));
if rank(ctrb(Av,Bv)) ~= 4
    error('The local PFL model is not controllable.');
end

%% 3. LQR DESIGN
Q = diag([10 1 150 10]);
R = 0.5;
[K_LQR,~,poles_LQR] = lqr(Av,Bv,Q,R);

fprintf('\nLQR gain:\n');
disp(K_LQR)
fprintf('LQR closed-loop poles:\n');
disp(poles_LQR)

%% 4. POLE-PLACEMENT DESIGN
desired_poles = [-1.5 -2 -3 -4];
K_PP = place(Av,Bv,desired_poles);
poles_PP = eig(Av-Bv*K_PP);

fprintf('Pole-placement gain:\n');
disp(K_PP)
fprintf('Pole-placement closed-loop poles:\n');
disp(poles_PP)

controller_names = ["PFL + LQR"; "PFL + Pole Placement"];
gains = {K_LQR; K_PP};

%% 5. PHYSICAL FORCE-INPUT MODEL ANALYSIS
Ap = [0 1 0 0;
      0 -nom.b/nom.M nom.m*nom.g/nom.M 0;
      0 0 0 1;
      0 -nom.b/(nom.M*nom.l) ...
        (nom.M+nom.m)*nom.g/(nom.M*nom.l) 0];
Bp = [0; 1/nom.M; 0; 1/(nom.M*nom.l)];
Cp = [1 0 0 0;
      0 0 1 0];

fprintf('PHYSICAL LOCAL MODEL ANALYSIS\n');
fprintf('Open-loop eigenvalues:\n');
disp(eig(Ap))
fprintf('Physical controllability rank = %d\n',rank(ctrb(Ap,Bp)));
fprintf('Physical observability rank   = %d\n',rank(obsv(Ap,Cp)));

%% 6. EXACT NONLINEAR OPEN-LOOP RESPONSE
y0_open = [0; 0; deg2rad(5); 0];
[t_open,y_open] = ode45(@(t,y) pendcart(y,nom.m,nom.M,nom.l, ...
    nom.g,nom.b,0),tspan,y0_open,ode_options);

figOL = figure('Color','w','Name','Open-Loop Exact Nonlinear Plant', ...
    'NumberTitle','off','Position',[100 100 950 650]);
subplot(2,2,1)
plot(t_open,y_open(:,1),'r','LineWidth',1.5); grid on
xlabel('Time [s]'); ylabel('x [m]'); title('Cart Position')
subplot(2,2,2)
plot(t_open,y_open(:,2),'r','LineWidth',1.5); grid on
xlabel('Time [s]'); ylabel('dx/dt [m/s]'); title('Cart Velocity')
subplot(2,2,3)
plot(t_open,rad2deg(y_open(:,3)),'r','LineWidth',1.5); grid on
yline(0,'--k'); xlabel('Time [s]'); ylabel('\phi [deg]');
title('Pendulum Angle')
subplot(2,2,4)
plot(t_open,rad2deg(y_open(:,4)),'r','LineWidth',1.5); grid on
yline(0,'--k'); xlabel('Time [s]'); ylabel('d\phi/dt [deg/s]');
title('Angular Velocity')
sgtitle('Open-Loop Response: Exact Nonlinear Plant, u = 0')
exportgraphics(figOL, fullfile(results_folder,'open_loop.png'),'Resolution',300)


%% 6B. LINEAR VS. NONLINEAR OPEN-LOOP & DIRECT LINEAR LQR BENCHMARK

phi_grid = linspace(-pi,pi,501);
xdd_nl = zeros(size(phi_grid));
phidd_nl = zeros(size(phi_grid));
xdd_lin = zeros(size(phi_grid));
phidd_lin = zeros(size(phi_grid));

for k = 1:length(phi_grid)
    z_test = [0; 0; phi_grid(k); 0];

    dz_nl = pendcart(z_test,nom.m,nom.M,nom.l, ...
        nom.g,nom.b,0);

    dz_lin = Ap*z_test;

    xdd_nl(k) = dz_nl(2);
    phidd_nl(k) = dz_nl(4);
    xdd_lin(k) = dz_lin(2);
    phidd_lin(k) = dz_lin(4);
end

figValidity = figure('Color','w');

subplot(1,2,1)
plot(rad2deg(phi_grid),xdd_nl,'r','LineWidth',1.5)
hold on
plot(rad2deg(phi_grid),xdd_lin,'--k','LineWidth',1.5)
grid on
xlabel('\phi [deg]')
ylabel('$\ddot{x}\ \mathrm{[m/s^2]}$', 'Interpreter', 'latex')
title('Cart Acceleration')
legend('Exact nonlinear','Local linear','Location','best')

subplot(1,2,2)
plot(rad2deg(phi_grid),phidd_nl,'r','LineWidth',1.5)
hold on
plot(rad2deg(phi_grid),phidd_lin,'--k','LineWidth',1.5)
grid on
xlabel('\phi [deg]')
ylabel('$\ddot{\phi}\ \mathrm{[rad/s^2]}$', 'Interpreter', 'latex')
title('Pendulum Angular Acceleration')
legend('Exact nonlinear','Local linear','Location','best')

sgtitle('Global Nonlinear Dynamics versus Upright Linearization')

exportgraphics(figValidity, ...
    fullfile(results_folder,'model_validity_acceleration.png'), ...
    'Resolution',300)

ode_opts_no_guard = odeset('RelTol', 1e-8, 'AbsTol', 1e-9, 'MaxStep', 0.01);
[~, y_lin_open] = ode45(@(t,y) Ap*y, t_open, y0_open, ode_opts_no_guard);
y_lin_open = y_lin_open(1:length(t_open), :);

idx_div = find(abs(rad2deg(y_open(:,3) - y_lin_open(:,3))) > 5, 1);
fprintf('\nLINEAR VS. NONLINEAR OPEN-LOOP DIVERGENCE\n');
fprintf('Angle error > 5 deg at t = %.2f s (phi_nl = %.1f deg, phi_lin = %.1f deg)\n', ...
    t_open(idx_div), rad2deg(y_open(idx_div,3)), rad2deg(y_lin_open(idx_div,3)));

figLinComp = figure('Color','w','Name','Linear vs Nonlinear Open Loop', ...
    'NumberTitle','off','Position',[100 100 900 450]);
subplot(1,2,1)
plot(t_open, rad2deg(y_open(:,3)), 'r', 'LineWidth', 1.8); hold on
plot(t_open, rad2deg(y_lin_open(:,3)), 'k--', 'LineWidth', 1.5);
yline(180, 'b:', 'Downward eq. (180 deg)', 'LabelHorizontalAlignment', 'left');
ylim([-20 250]); grid on
xlabel('Time [s]'); ylabel('\phi [deg]');
title('Pendulum Angle: Nonlinear Fall vs. Linearized Growth')
legend('Exact Nonlinear Plant', 'Local Linear Model (A_p)', 'Location', 'northwest')

subplot(1,2,2)
plot(t_open, y_open(:,1), 'r', 'LineWidth', 1.8); hold on
plot(t_open, y_lin_open(:,1), 'k--', 'LineWidth', 1.5);
ylim([-0.2 1.5]); grid on
xlabel('Time [s]'); ylabel('x [m]');
title('Cart Position: Reaction Reversal vs. Divergence')
legend('Exact Nonlinear Plant', 'Local Linear Model (A_p)', 'Location', 'northwest')
exportgraphics(figLinComp, fullfile(results_folder,'linear_vs_nonlinear.png'),'Resolution',300)

K_lin_only = lqr(Ap, Bp, Q, R);
yref_nom = [0; 0; 0; 0];
direct_lin_results = table;

for u_lim_test = [inf, u_limit]
    for phi_deg = [15, 35, 45, 50]
        y0_t = [0; 0; deg2rad(phi_deg); 0];
        [t_c, y_c] = ode45(@(t,y) pendcart(y, nom.m, nom.M, nom.l, nom.g, nom.b, ...
            saturate(-K_lin_only*(y - yref_nom), u_lim_test)), tspan, y0_t, ode_options);
        u_req_c = (-K_lin_only * (y_c - yref_nom')')';
        u_app_c = saturate(u_req_c, u_lim_test);
        xdd_c = zeros(length(t_c), 1);
        for k = 1:length(t_c)
            dy_c = pendcart(y_c(k,:)', nom.m, nom.M, nom.l, nom.g, nom.b, u_app_c(k));
            xdd_c(k) = dy_c(2);
        end
        met_c = computeMetrics(t_c, y_c, yref_nom, y0_t, u_req_c, u_app_c, ...
            zeros(size(t_c)), xdd_c, zeros(size(t_c)), tols, hold_time, false, Tfinal);
        cond_str = sprintf('Direct LQR, phi0=%d deg, umax=%.0f', phi_deg, u_lim_test);
        direct_lin_results = [direct_lin_results; metricsRow("Direct Linear LQR", cond_str, met_c)]; %#ok<AGROW>
    end
end

fprintf('\nDIRECT LINEAR LQR BENCHMARK (ALL 4 STATES + 15 N SATURATION):\n');
disp(direct_lin_results(:, {'Condition','Recovered','SettlingTimeS','PeakCartErrorM','PeakForceN','Ju','SaturationDurationS'}))
writetable(direct_lin_results, fullfile(results_folder,'direct_linear_lqr_results.csv'))



%% 7. TABLE 3: NOMINAL REGULATION COMPARISON
y0_nom = [0; 0; deg2rad(15); 0];
yref_nom = [0; 0; 0; 0];
nominal_results = table;
nominal_runs = cell(2,1);

for i = 1:2
    run = simulateCase(nom,nom,gains{i},y0_nom,yref_nom,tspan, ...
        ode_options,inf,no_disturbance,tols,hold_time,false);
    nominal_runs{i} = run;
    nominal_results = [nominal_results; metricsRow(controller_names(i), ...
        "Nominal 15 deg",run.metrics)]; %#ok<AGROW>
end

fprintf('TABLE 3: NOMINAL NONLINEAR COMPARISON\n');
fprintf('Initial state: [0, 0, 15 deg, 0]^T\n');
disp(nominal_results)
writetable(nominal_results,fullfile(results_folder,'nominal_results.csv'))

figNom = comparisonFigure(nominal_runs,controller_names,0, ...
    'Nominal Nonlinear Regulation from 15 deg');
exportgraphics(figNom, fullfile(results_folder,'nominal_comparison.png'),'Resolution',300)

%% 8. TABLE 4: CONSTANT CART-POSITION TRACKING
y0_trk = [0; 0; 0; 0];
yref_trk = [0.2; 0; 0; 0];
tracking_results = table;
tracking_runs = cell(2,1);

for i = 1:2
    run = simulateCase(nom,nom,gains{i},y0_trk,yref_trk,tspan, ...
        ode_options,inf,no_disturbance,tols,hold_time,true);
    tracking_runs{i} = run;
    tracking_results = [tracking_results; metricsRow(controller_names(i), ...
        "Tracking xref = 0.2 m",run.metrics)]; %#ok<AGROW>
end

fprintf('TABLE 4: CONSTANT-REFERENCE TRACKING\n');
disp(tracking_results)
writetable(tracking_results,fullfile(results_folder,'tracking_results.csv'))

figTrk = figure('Color','w','Name','Reference Tracking Comparison', ...
    'NumberTitle','off','Position',[100 100 900 600]);
subplot(2,1,1)
plot(tracking_runs{1}.t,tracking_runs{1}.y(:,1),'b','LineWidth',1.5)
hold on
plot(tracking_runs{2}.t,tracking_runs{2}.y(:,1),'r--','LineWidth',1.5)
yline(yref_trk(1),'k:','Reference'); grid on
ylabel('x [m]'); title('Cart-Position Reference Tracking')
legend(controller_names(1),controller_names(2),'x_{ref}','Location','best')
subplot(2,1,2)
plot(tracking_runs{1}.t,rad2deg(tracking_runs{1}.y(:,3)), ...
    'b','LineWidth',1.5)
hold on
plot(tracking_runs{2}.t,rad2deg(tracking_runs{2}.y(:,3)), ...
    'r--','LineWidth',1.5)
yline(0,'k:'); grid on
xlabel('Time [s]'); ylabel('\phi [deg]')
title('Pendulum Excursion During Tracking')
legend(controller_names(1),controller_names(2),'Location','best')
exportgraphics(figTrk,fullfile(results_folder,'reference_tracking.png'),'Resolution',300)

%% 9. TABLE 5A: FORCE-PULSE DISTURBANCE REJECTION
y0_dist = [0; 0; 0; 0];
disturbance_results = table;
disturbance_runs = cell(2,1);

for i = 1:2
    run = simulateCase(nom,nom,gains{i},y0_dist,yref_nom,tspan, ...
        ode_options,inf,disturbance,tols,hold_time,false);
    disturbance_runs{i} = run;
    disturbance_results = [disturbance_results; ...
        metricsRow(controller_names(i),"10 N pulse, 4.0-4.2 s", ...
        run.metrics)]; %#ok<AGROW>
end

fprintf('TABLE 5A: FORCE-PULSE DISTURBANCE REJECTION\n');
disp(disturbance_results)
writetable(disturbance_results,fullfile(results_folder,'disturbance_results.csv'))

figDist = figure('Color','w','Name','Disturbance Rejection', ...
    'NumberTitle','off','Position',[100 100 900 600]);
subplot(2,1,1)
plot(disturbance_runs{1}.t,disturbance_runs{1}.y(:,1), ...
    'b','LineWidth',1.5); hold on
plot(disturbance_runs{2}.t,disturbance_runs{2}.y(:,1), ...
    'r--','LineWidth',1.5); grid on
ylabel('x [m]'); title('Cart Response to 10 N Force Pulse')
legend(controller_names(1),controller_names(2),'Location','best')
subplot(2,1,2)
plot(disturbance_runs{1}.t,rad2deg(disturbance_runs{1}.y(:,3)), ...
    'b','LineWidth',1.5); hold on
plot(disturbance_runs{2}.t,rad2deg(disturbance_runs{2}.y(:,3)), ...
    'r--','LineWidth',1.5); grid on
xlabel('Time [s]'); ylabel('\phi [deg]');
title('Pendulum Response to 10 N Force Pulse')
legend(controller_names(1),controller_names(2),'Location','best')
exportgraphics(figDist,fullfile(results_folder,'disturbance_comparison.png'),'Resolution',300)

%% 10. TABLE 5B: ACTUATOR SATURATION
saturation_results = table;
saturation_runs = cell(2,1);

for i = 1:2
    run = simulateCase(nom,nom,gains{i},y0_nom,yref_nom,tspan, ...
        ode_options,u_limit,no_disturbance,tols,hold_time,false);
    saturation_runs{i} = run;
    saturation_results = [saturation_results; ...
        metricsRow(controller_names(i),"Saturation at 15 N", ...
        run.metrics)]; %#ok<AGROW>
end

fprintf('TABLE 5B: ACTUATOR SATURATION, |u| <= %.1f N\n',u_limit);
disp(saturation_results)
writetable(saturation_results,fullfile(results_folder,'saturation_results.csv'))

figSat = figure('Color','w','Name','Actuator Saturation', ...
    'NumberTitle','off','Position',[100 100 900 600]);
subplot(2,1,1)
plot(saturation_runs{1}.t,rad2deg(saturation_runs{1}.y(:,3)), ...
    'b','LineWidth',1.5); hold on
plot(saturation_runs{2}.t,rad2deg(saturation_runs{2}.y(:,3)), ...
    'r--','LineWidth',1.5); grid on
ylabel('\phi [deg]'); title('Pendulum Recovery with 15 N Saturation')
legend(controller_names(1),controller_names(2),'Location','best')
subplot(2,1,2)
plot(saturation_runs{1}.t,saturation_runs{1}.u_requested, ...
    'b:','LineWidth',1.1); hold on
plot(saturation_runs{1}.t,saturation_runs{1}.u_applied, ...
    'b','LineWidth',1.5)
plot(saturation_runs{2}.t,saturation_runs{2}.u_requested, ...
    'r:','LineWidth',1.1)
plot(saturation_runs{2}.t,saturation_runs{2}.u_applied, ...
    'r--','LineWidth',1.5)
yline(u_limit,'k:'); yline(-u_limit,'k:'); grid on
xlabel('Time [s]'); ylabel('Force u [N]')
title('Requested and Applied Actuator Force')
legend('LQR requested','LQR applied','PP requested','PP applied', ...
    'Location','best')
exportgraphics(figSat,fullfile(results_folder,'saturation_comparison.png'),'Resolution',300)

%% 11. TABLE 5C: ONE-AT-A-TIME PARAMETER UNCERTAINTY
uncertainty_cases = {
    "m true = 1.25 m nominal", setParameter(nom,'m',1.25*nom.m);
    "M true = 0.85 M nominal", setParameter(nom,'M',0.85*nom.M);
    "l true = 1.15 l nominal", setParameter(nom,'l',1.15*nom.l)};
uncertainty_results = table;

for c = 1:size(uncertainty_cases,1)
    plant = uncertainty_cases{c,2};
    for i = 1:2
        run = simulateCase(plant,nom,gains{i},y0_nom,yref_nom,tspan, ...
            ode_options,inf,no_disturbance,tols,hold_time,false);
        uncertainty_results = [uncertainty_results; ...
            metricsRow(controller_names(i),uncertainty_cases{c,1}, ...
            run.metrics)]; %#ok<AGROW>
    end
end

fprintf('TABLE 5C: PARAMETER UNCERTAINTY\n');
disp(uncertainty_results)
writetable(uncertainty_results,fullfile(results_folder,'uncertainty_results.csv'))

% Combined file corresponding to the report's complete non-ideal table.
nonideal_results = [disturbance_results; saturation_results; ...
    uncertainty_results];
writetable(nonideal_results,fullfile(results_folder,'nonideal_results.csv'))

%% 12. INITIAL-ANGLE SWEEP WITH UNLIMITED FORCE
angles_deg = (5:5:75)';
angle_sweep_results = table;
peak_force_plot = nan(length(angles_deg),2);

for i = 1:2
    for j = 1:length(angles_deg)
        y0_sweep = [0; 0; deg2rad(angles_deg(j)); 0];
        run = simulateCase(nom,nom,gains{i},y0_sweep,yref_nom,tspan, ...
            ode_options,inf,no_disturbance,tols,hold_time,false);
        row = metricsRow(controller_names(i), ...
            string(sprintf('Initial angle %.0f deg',angles_deg(j))), ...
            run.metrics);
        row.InitialAngleDeg = angles_deg(j);
        angle_sweep_results = [angle_sweep_results; row]; %#ok<AGROW>
        if run.metrics.Recovered
            peak_force_plot(j,i) = run.metrics.PeakForceN;
        end
    end
end

fprintf('INITIAL-ANGLE SWEEP\n');
disp(angle_sweep_results)
writetable(angle_sweep_results,fullfile(results_folder,'angle_sweep_results.csv'))

figSweep = figure('Color','w','Name','Initial-Angle Sweep', ...
    'NumberTitle','off','Position',[100 100 900 500]);
plot(angles_deg,peak_force_plot(:,1),'bo-','LineWidth',1.5); hold on
plot(angles_deg,peak_force_plot(:,2),'rs--','LineWidth',1.5); grid on
xlabel('Initial angle |\phi(0)| [deg]')
ylabel('Peak actuator force [N]')
title('Recovered Initial-Angle Cases with Unlimited Force')
legend(controller_names(1),controller_names(2),'Location','northwest')
exportgraphics(figSweep,fullfile(results_folder,'angle_sweep.png'),'Resolution',300)

%% 13. PRELIMINARY COMBINED 50-DEGREE STRESS TEST
y0_large = [0; 0.5; deg2rad(50); 0.5];
large_angle_results = table;
for i = 1:2
    run = simulateCase(nom,nom,gains{i},y0_large,yref_nom,tspan, ...
        ode_options,inf,no_disturbance,tols,hold_time,false);
    large_angle_results = [large_angle_results; ...
        metricsRow(controller_names(i), ...
        "Combined 50 deg stress test",run.metrics)]; %#ok<AGROW>
end
fprintf('COMBINED 50-DEGREE STRESS TEST\n');
fprintf('Initial state: [0, 0.5 m/s, 50 deg, 0.5 rad/s]^T\n');
disp(large_angle_results)
writetable(large_angle_results,fullfile(results_folder,'large_angle_results.csv'))

%% 14. OPTIONAL NOMINAL ANIMATION
animate_nominal = true;
animation_controller = 1; % 1 = LQR, 2 = pole placement
if animate_nominal
    run = nominal_runs{animation_controller};
    figAnimation = figure('Color','w','Name', ...
        char(controller_names(animation_controller)), ...
        'NumberTitle','off','Position',[100 100 1000 500]);
    ax = axes('Parent',figAnimation,'Position',[0.08 0.13 0.88 0.72]);
    for k = 1:length(run.t)
        if ~isgraphics(figAnimation,'figure'), break, end
        if ~isgraphics(ax,'axes')
            ax = axes('Parent',figAnimation, ...
                'Position',[0.08 0.13 0.88 0.72]);
        end
        cla(ax); axes(ax); %#ok<LAXES>
        drawpend(run.y(k,:),nom.m,nom.M,nom.l)
        xlim(ax,[-5 5]); ylim(ax,[-2 2.5]);
        set(ax,'XLimMode','manual','YLimMode','manual'); grid(ax,'on')
        title(ax,sprintf('%s: t = %.2f s, phi = %.2f deg, u = %.2f N', ...
            controller_names(animation_controller),run.t(k), ...
            rad2deg(run.y(k,3)),run.u_applied(k)))
        drawnow
        if k == 1, pause(1), else, pause(0.005), end
    end
end

fprintf('\nAll tables were exported as CSV files and all report figures as PNG files.\n');

%% LOCAL FUNCTIONS
function run = simulateCase(plant,nom,K,y0,yref,tspan,ode_options, ...
        umax,distFcn,tols,hold_time,is_tracking)
    rhs = @(t,y) closedLoopRhs(t,y,plant,nom,K,yref,umax,distFcn);
    [t,y] = ode45(rhs,tspan,y0,ode_options);
    [u_req,u_app,v,xdd,d] = reconstructSignals(t,y,plant,nom,K, ...
        yref,umax,distFcn);
    metrics = computeMetrics(t,y,yref,y0,u_req,u_app,v,xdd,d, ...
        tols,hold_time,is_tracking,tspan(end));
    run = struct('t',t,'y',y,'u_requested',u_req,'u_applied',u_app, ...
        'v',v,'xdd',xdd,'disturbance',d,'metrics',metrics);
end

function dy = closedLoopRhs(t,y,plant,nom,K,yref,umax,distFcn)
    u_req = pflcontrol(y,nom.m,nom.M,nom.l,nom.g,nom.b,K,yref);
    u_app = saturate(u_req,umax);
    u_total = u_app + distFcn(t);
    dy = pendcart(y,plant.m,plant.M,plant.l,plant.g,plant.b,u_total);
end

function [u_req,u_app,v,xdd,d] = reconstructSignals(t,y,plant,nom, ...
        K,yref,umax,distFcn)
    n = length(t);
    u_req = zeros(n,1); u_app = zeros(n,1); v = zeros(n,1);
    xdd = zeros(n,1); d = zeros(n,1);
    for k = 1:n
        state = y(k,:)';
        [u_req(k),v(k)] = pflcontrol(state,nom.m,nom.M,nom.l, ...
            nom.g,nom.b,K,yref);
        u_app(k) = saturate(u_req(k),umax);
        d(k) = distFcn(t(k));
        dy = pendcart(state,plant.m,plant.M,plant.l,plant.g, ...
            plant.b,u_app(k)+d(k));
        xdd(k) = dy(2);
    end
end

function met = computeMetrics(t,y,yref,y0,u_req,u_app,v,xdd,d, ...
        tols,hold_time,is_tracking,requested_horizon)
    err = y-yref';
    inside = abs(err(:,1)) <= tols(1) & ...
             abs(err(:,2)) <= tols(2) & ...
             abs(err(:,3)) <= tols(3) & ...
             abs(err(:,4)) <= tols(4);

    completed = t(end) >= requested_horizon-1e-8;
    [settling_time,recovered] = settlingResult(t,inside,hold_time,completed);
    final_window = t >= max(t(1),t(end)-hold_time);

    met = struct;
    met.Recovered = recovered;
    met.CompletedHorizon = completed;
    met.SettlingTimeS = settling_time;
    met.PeakCartErrorM = max(abs(err(:,1)));
    met.PeakPhiDeg = max(abs(rad2deg(err(:,3))));
    met.PeakVirtualAccel = max(abs(v));
    met.PeakRequestedForceN = max(abs(u_req));
    met.PeakForceN = max(abs(u_app));
    met.Jv = trapz(t,v.^2);
    met.Ju = trapz(t,u_app.^2);
    met.FinalWindowCartErrorM = max(abs(err(final_window,1)));
    met.FinalWindowPhiDeg = max(abs(rad2deg(err(final_window,3))));
    met.PFLResidual = max(abs(xdd-v));
    met.SaturationDurationS = trapz(t,abs(u_req-u_app) > 1e-8);
    met.PeakDisturbanceN = max(abs(d));
    met.RiseTimeS = NaN;
    met.OvershootPercent = NaN;

    if is_tracking
        step_size = yref(1)-y0(1);
        if abs(step_size) > eps
            progress = (y(:,1)-y0(1))/step_size;
            i10 = find(progress >= 0.1,1,'first');
            i90 = find(progress >= 0.9,1,'first');
            if ~isempty(i10) && ~isempty(i90) && i90 >= i10
                met.RiseTimeS = t(i90)-t(i10);
            end
            directed_overshoot = (y(:,1)-yref(1))*sign(step_size);
            met.OvershootPercent = max(0, ...
                max(directed_overshoot)/abs(step_size)*100);
        end
    end
end

function [ts,recovered] = settlingResult(t,inside,hold_time,completed)
    ts = NaN; recovered = false;
    if ~completed || (t(end)-t(1) < hold_time), return, end
    last_out = find(~inside,1,'last');
    if isempty(last_out)
        ts = t(1); recovered = true; return
    end
    if last_out < length(t)
        candidate = last_out+1;
        if all(inside(candidate:end)) && t(end)-t(candidate) >= hold_time
            ts = t(candidate); recovered = true;
        end
    end
end

function row = metricsRow(controller,condition,met)
    row = table(string(controller),string(condition),met.Recovered, ...
        met.CompletedHorizon,met.SettlingTimeS,met.RiseTimeS, ...
        met.OvershootPercent,met.PeakCartErrorM,met.PeakPhiDeg, ...
        met.PeakVirtualAccel,met.PeakRequestedForceN,met.PeakForceN, ...
        met.Jv,met.Ju,met.FinalWindowCartErrorM, ...
        met.FinalWindowPhiDeg,met.PFLResidual,met.SaturationDurationS, ...
        met.PeakDisturbanceN, ...
        'VariableNames',{'Controller','Condition','Recovered', ...
        'CompletedHorizon','SettlingTimeS','RiseTimeS', ...
        'OvershootPercent','PeakCartErrorM','PeakPhiDeg', ...
        'PeakVirtualAccel','PeakRequestedForceN','PeakForceN', ...
        'Jv','Ju','FinalWindowCartErrorM','FinalWindowPhiDeg', ...
        'PFLResidual','SaturationDurationS','PeakDisturbanceN'});
end

function fig = comparisonFigure(runs,names,xref,main_title)
    fig = figure('Color','w','Name',main_title,'NumberTitle','off', ...
        'Position',[100 100 950 720]);
    labels = {'x [m]','dx/dt [m/s]','\phi [deg]', ...
        'd\phi/dt [deg/s]'};
    titles = {'Cart Position','Cart Velocity','Pendulum Angle', ...
        'Angular Velocity'};
    for j = 1:4
        subplot(3,2,j)
        if j <= 2
            y1 = runs{1}.y(:,j); y2 = runs{2}.y(:,j);
        else
            y1 = rad2deg(runs{1}.y(:,j));
            y2 = rad2deg(runs{2}.y(:,j));
        end
        plot(runs{1}.t,y1,'b','LineWidth',1.5); hold on
        plot(runs{2}.t,y2,'r--','LineWidth',1.5); grid on
        if j == 1, yline(xref,'k:'); else, yline(0,'k:'); end
        xlabel('Time [s]'); ylabel(labels{j}); title(titles{j})
        if j == 1
            legend(names(1),names(2),'Location','best')
        end
    end
    subplot(3,2,[5 6])
    plot(runs{1}.t,runs{1}.u_applied,'b','LineWidth',1.5); hold on
    plot(runs{2}.t,runs{2}.u_applied,'r--','LineWidth',1.5); grid on
    xlabel('Time [s]'); ylabel('Applied force u [N]')
    title('Physical Actuator Force')
    legend(names(1),names(2),'Location','best')
    sgtitle(main_title)
end

function value = saturate(value,limit)
    if isfinite(limit)
        value = min(max(value,-limit),limit);
    end
end

function out = setParameter(in,name,value)
    out = in;
    out.(name) = value;
end

function [value,isterminal,direction] = simulationGuard(~,y)
    value = [10-abs(y(1)); pi-abs(y(3))];
    isterminal = [1; 1];
    direction = [-1; -1];
end
