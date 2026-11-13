%% CART-PENDULUM CONTROL USING PFL AND LQR/POLE PLACEMENT
clear all
close all
clc
%% ================================================================
%  1. PHYSICAL PARAMETERS
m = 0.5;       % pendulum point mass [kg]
M = 5;         % cart mass [kg]
l = 1;         % pivot-to-mass distance [m]
g = 9.81;      % positive gravitational magnitude [m/s^2]
b = 1;         % cart viscous-friction coefficient [N s/m]

%% ================================================================
%  2. SIMULATION SETTINGS
tspan = 0:0.1:30;
% State definition:
% y(1) = x,  y(2) = x_dot, y(3) = phi, y(4) = phi_dot
% theta = pi + phi, phi = 0 corresponds to the upright equilibrium.

% Initial angular-velocity disturbance
y0 = [0; 0.5; deg2rad(50); 0.5];

%% Desired equilibrium
x_ref = 0;
yref = [x_ref; 0; 0; 0];
%% Numerical solver settings
ode_options = odeset('RelTol',1e-8,'AbsTol',1e-9,'MaxStep',0.01);

%% ================================================================
%  3. PARTIAL FEEDBACK-LINEARIZED MODEL

A = [0  1   0   0;
     0  0   0   0;
     0  0   0   1;
     0  0  g/l  0];
B = [0; 1; 0; 1/l];
fprintf('====================================================\n');
fprintf('PARTIAL FEEDBACK-LINEARIZED MODEL\n');
fprintf('====================================================\n');
fprintf('\nA matrix:\n');
disp(A);
fprintf('B matrix:\n');
disp(B);
fprintf('Open-loop eigenvalues:\n');
disp(eig(A));
%% ================================================================
%  4. CONTROLLABILITY
Co = ctrb(A,B);
controllability_rank = rank(Co);
fprintf('Controllability rank = %d\n',controllability_rank);
fprintf('Number of states     = %d\n',size(A,1));
if controllability_rank == size(A,1)
    fprintf('The PFL model is completely controllable.\n');
else
    error('The PFL model is not completely controllable.');
end
%% ================================================================
%  5. LQR CONTROLLER
% State weights:
Q = diag([10 1 150 10]);
R = 0.5;
[K_LQR,~,poles_LQR] = lqr(A,B,Q,R);
fprintf('\n====================================================\n');
fprintf('LQR DESIGN\n');
fprintf('====================================================\n');
fprintf('\nLQR gain:\n');
disp(K_LQR);
fprintf('LQR closed-loop poles:\n');
disp(poles_LQR);
%% ================================================================
%  6. POLE-PLACEMENT CONTROLLER
desired_poles = [-1.5 -2 -3 -4];
K_PP = place(A,B,desired_poles);
poles_PP = eig(A-B*K_PP);
fprintf('\n====================================================\n');
fprintf('POLE-PLACEMENT DESIGN\n');
fprintf('====================================================\n');
fprintf('\nPole-placement gain:\n');
disp(K_PP);
fprintf('Pole-placement closed-loop poles:\n');
disp(poles_PP);
%% ================================================================
%  7. SELECT CONTROLLER
% Select either:
% controllerType = 'LQR';
% controllerType = 'PolePlacement';
controllerType = 'LQR';
switch controllerType
    case 'LQR'
        K = K_LQR;
    case 'PolePlacement'
        K = K_PP;
    otherwise
        error('Select either LQR or PolePlacement.');
end
fprintf('\n====================================================\n');
fprintf('SELECTED CONTROLLER\n');
fprintf('====================================================\n');
fprintf('\nController: %s\n',controllerType);
fprintf('Selected gain K:\n');
disp(K);
fprintf('Selected closed-loop poles:\n');
disp(eig(A-B*K));
%% ================================================================
%  8. OPEN-LOOP NONLINEAR SIMULATION
% Physical input is zero:
% u = 0
[t_open,y_open] = ode45( ...
    @(t,y) pendcart(y,m,M,l,g,b,0), ...
    tspan, ...
    y0, ...
    ode_options);
%% ================================================================
%  9. CLOSED-LOOP NONLINEAR SIMULATION
% At every ode45 evaluation:
% 1. pflcontrol calculates v = -K(y-yref).
% 2. PFL converts v into physical force u.
% 3. pendcart applies u to the exact nonlinear plant.
[t,y] = ode45( ...
    @(t,y) pendcart( ...
        y,m,M,l,g,b, ...
        pflcontrol(y,m,M,l,g,b,K,yref)), ...
    tspan, ...
    y0, ...
    ode_options);
%% ================================================================
%  10. RECONSTRUCT CONTROL SIGNALS
number_samples = length(t);
u_history = zeros(number_samples,1);
v_history = zeros(number_samples,1);
xdd_history = zeros(number_samples,1);
for k = 1:number_samples
    current_state = y(k,:)';
    [u_history(k),v_history(k)] = pflcontrol( ...
        current_state,m,M,l,g,b,K,yref);
    state_derivative = pendcart( ...
        current_state,m,M,l,g,b,u_history(k));
    xdd_history(k) = state_derivative(2);
end
%% ================================================================
%  11. VERIFY PARTIAL FEEDBACK LINEARIZATION
% Exact PFL should give:
% x_ddot = v
pfl_error = xdd_history-v_history;
maximum_pfl_error = max(abs(pfl_error));
fprintf('\n====================================================\n');
fprintf('CLOSED-LOOP SIMULATION RESULTS\n');
fprintf('====================================================\n');
fprintf('\nInitial state:\n');
fprintf('x(0)       = %.4f m\n',y0(1));
fprintf('x_dot(0)   = %.4f m/s\n',y0(2));
fprintf('phi(0)     = %.4f deg\n',rad2deg(y0(3)));
fprintf('phi_dot(0) = %.4f rad/s\n',y0(4));
fprintf('\nFinal state:\n');
fprintf('x           = %.6f m\n',y(end,1));
fprintf('x_dot       = %.6f m/s\n',y(end,2));
fprintf('phi         = %.6f deg\n',rad2deg(y(end,3)));
fprintf('phi_dot     = %.6f deg/s\n',rad2deg(y(end,4)));
fprintf('\nPerformance:\n');
fprintf('Peak |x|           = %.6f m\n',max(abs(y(:,1))));
fprintf('Peak |phi|         = %.6f deg\n', ...
    max(abs(rad2deg(y(:,3)))));
fprintf('Peak |u|           = %.6f N\n',max(abs(u_history)));
fprintf('Maximum |xddot-v|  = %.4e m/s^2\n', ...
    maximum_pfl_error);
if maximum_pfl_error < 1e-6
    fprintf('PFL verification: PASS\n');
else
    fprintf('PFL verification: CHECK REQUIRED\n');
end
%% ================================================================
%  12. OPEN-LOOP RESPONSE FIGURE
figure( ...
    'Color','w', ...
    'Name','Open-Loop Exact Nonlinear Plant', ...
    'NumberTitle','off');
subplot(2,2,1)
plot(t_open,y_open(:,1),'r','LineWidth',1.5);
grid on
xlabel('Time, t [s]')
ylabel('Cart position, x [m]')
title('Open Loop: Cart Position')
subplot(2,2,2)
plot(t_open,y_open(:,2),'r','LineWidth',1.5);
grid on
xlabel('Time, t [s]')
ylabel('Cart velocity, dx/dt [m/s]')
title('Open Loop: Cart Velocity')
subplot(2,2,3)
plot(t_open,rad2deg(y_open(:,3)), ...
    'r','LineWidth',1.5);
hold on
yline(0,'--k','Upright equilibrium');
grid on
xlabel('Time, t [s]')
ylabel('Pendulum angle, \phi [deg]')
title('Open Loop: Pendulum Angle')
subplot(2,2,4)
plot(t_open,rad2deg(y_open(:,4)), ...
    'r','LineWidth',1.5);
hold on
yline(0,'--k');
grid on
xlabel('Time, t [s]')
ylabel('Angular velocity, d\phi/dt [deg/s]')
title('Open Loop: Angular Velocity')
sgtitle({ ...
    'OPEN-LOOP RESPONSE: EXACT NONLINEAR PLANT', ...
    'No controller is applied: u = 0'});
%% ================================================================
%  13. CLOSED-LOOP RESPONSE FIGURE
figure( ...
    'Color','w', ...
    'Name',['Closed Loop: PFL + ',controllerType], ...
    'NumberTitle','off');
subplot(2,2,1)
plot(t,y(:,1),'b','LineWidth',1.5);
hold on
yline(x_ref,'--k','Reference');
grid on
xlabel('Time, t [s]')
ylabel('Cart position, x [m]')
title('Closed Loop: Cart Position')
legend('Controlled response','Reference','Location','best')
subplot(2,2,2)
plot(t,y(:,2),'b','LineWidth',1.5);
hold on
yline(0,'--k','Desired value');
grid on
xlabel('Time, t [s]')
ylabel('Cart velocity, dx/dt [m/s]')
title('Closed Loop: Cart Velocity')
legend('Controlled response','Desired value','Location','best')
subplot(2,2,3)
plot(t,rad2deg(y(:,3)),'b','LineWidth',1.5);
hold on
yline(0,'--k','Upright equilibrium');
grid on
xlabel('Time, t [s]')
ylabel('Pendulum angle, \phi [deg]')
title('Closed Loop: Pendulum Angle')
legend( ...
    'Controlled response', ...
    'Upright equilibrium', ...
    'Location','best');
subplot(2,2,4)
plot(t,rad2deg(y(:,4)),'b','LineWidth',1.5);
hold on
yline(0,'--k','Desired value');
grid on
xlabel('Time, t [s]')
ylabel('Angular velocity, d\phi/dt [deg/s]')
title('Closed Loop: Angular Velocity')
legend('Controlled response','Desired value','Location','best')
sgtitle({ ...
    ['CLOSED-LOOP RESPONSE: PFL + ',upper(controllerType)], ...
    'Controller applied to the exact nonlinear plant'});
%% ================================================================
%  14. OPEN-LOOP VERSUS CLOSED-LOOP
figure('Color','w','Name','Open-Loop versus Closed-Loop Comparison','NumberTitle','off');
subplot(2,2,1)
plot(t_open,y_open(:,1),'r--','LineWidth',1.2);
hold on
plot(t,y(:,1),'b','LineWidth',1.5);
yline(x_ref,':k');
grid on
xlabel('Time, t [s]')
ylabel('Cart position, x [m]')
title('Cart Position')
legend('Open loop','Closed loop','Reference','Location','best')
subplot(2,2,2)
plot(t_open,y_open(:,2),'r--','LineWidth',1.2);
hold on
plot(t,y(:,2),'b','LineWidth',1.5);
yline(0,':k');
grid on
xlabel('Time, t [s]')
ylabel('Cart velocity, dx/dt [m/s]')
title('Cart Velocity')
legend('Open loop','Closed loop','Location','best')
subplot(2,2,3)
plot(t_open,rad2deg(y_open(:,3)),'r--','LineWidth',1.2);
hold on
plot(t,rad2deg(y(:,3)),'b','LineWidth',1.5);
yline(0,':k');
grid on
xlabel('Time, t [s]')
ylabel('Pendulum angle, \phi [deg]')
title('Pendulum Angle')
legend('Open loop','Closed loop','Upright','Location','best')
subplot(2,2,4)
plot(t_open,rad2deg(y_open(:,4)),'r--','LineWidth',1.2);
hold on
plot(t,rad2deg(y(:,4)),'b','LineWidth',1.5);
yline(0,':k');
grid on
xlabel('Time, t [s]')
ylabel('Angular velocity, d\phi/dt [deg/s]')
title('Angular Velocity')
legend('Open loop','Closed loop','Location','best')
sgtitle({ ...
    'OPEN-LOOP VERSUS CLOSED-LOOP COMPARISON', ...
    ['Closed-loop controller: PFL + ',upper(controllerType)]});
%% ================================================================
%  15. CONTROLLER SIGNALS
figControl = figure('Color','w', 'Name','Closed-Loop Controller Signals','NumberTitle','off');
ax1 = subplot(2,1,1,'Parent',figControl);
plot(ax1,t,v_history,'Color',[0 0.45 0.74],'LineWidth',1.5);
hold(ax1,'on')
yline(ax1,0,'--k');
grid(ax1,'on')
xlabel(ax1,'Time, t [s]')
ylabel(ax1,'Virtual input, v [m/s^2]')
title(ax1,'Closed Loop: Virtual Acceleration Command v')
ax2 = subplot(2,1,2,'Parent',figControl);
plot(ax2,t,u_history,'Color',[0.85 0.33 0.10],'LineWidth',1.5);
hold(ax2,'on')
yline(ax2,0,'--k');
grid(ax2,'on')
xlabel(ax2,'Time, t [s]')
ylabel(ax2,'Physical force, u [N]')
title(ax2,'Closed Loop: Physical Force Applied to Plant')
sgtitle(figControl,{ ...
    ['CONTROLLER SIGNALS: PFL + ',upper(controllerType)], ...
    'Virtual acceleration v is converted into physical force u'});
%% ================================================================
%  16. PFL VERIFICATION FIGURE
figure( ...
    'Color','w', ...
    'Name','PFL Verification', ...
    'NumberTitle','off');
plot(t,xdd_history,'b','LineWidth',1.8);
hold on
plot(t,v_history,'r--','LineWidth',1.5);
grid on
xlabel('Time, t [s]')
ylabel('Acceleration [m/s^2]')
title({ ...
    'PARTIAL FEEDBACK LINEARIZATION VERIFICATION', ...
    'The exact nonlinear plant satisfies x-ddot = v'});
legend( ...
    'x-ddot from exact plant', ...
    'Virtual input v', ...
    'Location','best');
%% ================================================================
%  17. ANIMATION SELECTION
% Set to true if you want to animate the open-loop response.
% Keep false when testing only the controller.
showOpenLoopAnimation = false;
showClosedLoopAnimation = true;
animation_step = 1;
%% ================================================================
%  18. OPEN-LOOP ANIMATION
if showOpenLoopAnimation
    figOpen = figure('Color','w','Name','OPEN-LOOP ANIMATION: NO CONTROLLER', ...
        'NumberTitle','off','Position',[100 100 1000 500]);
    axOpen = axes('Parent',figOpen,'Position',[0.08 0.13 0.88 0.72]);
    for k = 1:animation_step:length(t_open)
        % Clear objects without destroying the axes
        cla(axOpen)
        % Make axOpen the active axes for drawpend
        axes(axOpen)
        drawpend(y_open(k,:),m,M,l);
        % Enforce constant animation limits
        xlim(axOpen,[-5 5]);
        ylim(axOpen,[-2 2.5]);
        set(axOpen,'XLimMode','manual','YLimMode','manual');
        grid(axOpen,'on')
        xlabel(axOpen,'Horizontal position [m]')
        ylabel(axOpen,'Vertical position [m]')
        title(axOpen,{'OPEN-LOOP SIMULATION — NO CONTROLLER', ...
            sprintf(['Time = %.2f s,  phi = %.2f deg,', 'u = 0 N'], ...
                     t_open(k),rad2deg(y_open(k,3)))}, ...
                     'Color',[0.8 0 0],'FontWeight','bold');
        text(axOpen,-4.7,2.1,'CONTROL: OFF','Color',[0.8 0 0], ...
            'FontWeight','bold','FontSize',11);
        drawnow
        if k == 1
            pause(1)
        elseif k > 1
            pause(0.005)
        end
    end
end
%% ================================================================
%  19. CLOSED-LOOP ANIMATION

if showClosedLoopAnimation
    figClosed = figure('Color','w', ...
        'Name',['CLOSED-LOOP ANIMATION: PFL + ',controllerType], ...
        'NumberTitle','off','Position',[100 100 1000 500]);
    axClosed = axes('Parent',figClosed,'Position',[0.08 0.13 0.88 0.72]);
    for k = 1:animation_step:length(t)
        % Stop safely if the animation window is manually closed
        if ~isgraphics(figClosed,'figure')
            fprintf('Closed-loop animation window was closed.\n');
            break
        end
        % Recreate the axes if they were deleted
        if ~isgraphics(axClosed,'axes')
            axClosed = axes('Parent',figClosed,'Position',[0.08 0.13 0.88 0.72]);
        end
        % Select the correct animation figure and axes
        figure(figClosed)
        axes(axClosed)
        % Clear only graphics inside the axes
        cla(axClosed)
        % Draw the cart-pendulum
        drawpend(y(k,:),m,M,l);
        % Restore the fixed limits after drawing
        xlim(axClosed,[-5 5]);
        ylim(axClosed,[-2 2.5]);
        set(axClosed,'XLimMode','manual','YLimMode','manual');
        grid(axClosed,'on')
        xlabel(axClosed,'Horizontal position [m]')
        ylabel(axClosed,'Vertical position [m]')
        title(axClosed,{ ...
            ['CLOSED-LOOP SIMULATION — PFL + ', ...
             upper(controllerType)], ...
            sprintf(['Time = %.2f s,  phi = %.2f deg,  ', ...
                     'v = %.2f m/s^2,  u = %.2f N'],t(k),rad2deg(y(k,3)), ...
                     v_history(k),u_history(k))},'Color',[0 0.35 0.75], ...
                     'FontWeight','bold');
        text(axClosed,-4.7,2.1, ...
            'FEEDBACK CONTROL: ACTIVE','Color',[0 0.5 0], ...
            'FontWeight','bold','FontSize',11);
        text(axClosed,-4.7,1.8, ...
            sprintf('Controller: PFL + %s',controllerType),'FontSize',10);
        drawnow
        if k == 1
            pause(1)
        elseif k > 1
            pause(0.005)
        end
    end
end



