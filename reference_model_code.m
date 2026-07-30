clc; clear; close all;

set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');

%% ================= PARAMETERS =================
n = 4;
a = 82.4549;
b = 49.6533;

ke = 0.5;
k_sigma = 100;
k_sigma_dot = 10;

Va = 15;
dt  = 0.01;
T_total = 100;
N = round(T_total/dt);

%% ================= REFERENCE CURVE =================
theta = linspace(0,2*pi,1000);
r = ((abs(cos(theta)/a)).^n + (abs(sin(theta)/b)).^n).^(-1/n);
x_curve = r .* cos(theta);
y_curve = r .* sin(theta);

%% ================= INITIAL CONDITIONS =================
x0 = -10;
y0 = -10;

sigma = 0.6043;
sigma_dot = 0.005;

x = x0;
y = y0;

x_dot = Va*cos(sigma);
y_dot = Va*sin(sigma);

trajectory = [x; y];
error = [];

%% ================= SIMULATION LOOP =================
for steps = 1:N

    betaVal = (abs(x/a))^n + (abs(y/b))^n;
    error = [error betaVal-1];

    %% First derivatives
    Fx = (n*abs(x)^(n-1)/a^n) * sign(x);
    Fy = (n*abs(y)^(n-1)/b^n) * sign(y);

    %% Second derivatives
    Fxx = (n*(n-1)*abs(x)^(n-2)/a^n);
    Fyy = (n*(n-1)*abs(y)^(n-2)/b^n);

    %% Desired heading
    sigma_t = atan2(Fx,-Fy);

    sigma_o = pi/2 - asin(1/(1+(ke*(betaVal-1)^2)));

    beta_dot = Fx*x_dot + Fy*y_dot;

    sigma_t_dot = ((Fx*Fyy*y_dot)-(Fy*Fxx*x_dot)) / ...
                  (Fx^2 + Fy^2 + 1e-6);

    sigma_o_dot = (2*ke*beta_dot) / ...
        ((1+(ke*(betaVal-1)^2))*sqrt((2*ke+(ke*(betaVal-1)^2))));

    if betaVal >= 1
        sigma_d = sigma_t + sigma_o;
        sigma_d_dot = sigma_t_dot + sigma_o_dot;
    else
        sigma_d = sigma_t - sigma_o;
        sigma_d_dot = sigma_t_dot - sigma_o_dot;
    end

    % Wrap desired angle
    sigma_d = wrapToPi(sigma_d);

    %% Controller (wrapped error)
    e_sigma = wrapToPi(sigma_d - sigma);

    sigma_dot_dot = k_sigma*e_sigma + ...
                    k_sigma_dot*(sigma_d_dot - sigma_dot);

    %% Integration
    sigma_dot = sigma_dot + sigma_dot_dot*dt;
    sigma = sigma + sigma_dot*dt;

    % Wrap actual heading
    sigma = wrapToPi(sigma);

    x_dot = Va*cos(sigma);
    y_dot = Va*sin(sigma);

    x = x + x_dot*dt;
    y = y + y_dot*dt;

    trajectory = [trajectory [x; y]];
end

time = 0:dt:dt*(length(error)-1);

%% ================= TRAJECTORY PLOT =================
figure('Units','inches','Position',[1 1 6 5]);

plot(x_curve,y_curve,'k--','LineWidth',2,...
    'DisplayName','$\mathrm{Lam\acute{e}\ Curve}$'); hold on;

plot(trajectory(1,:),trajectory(2,:),...
    'b','LineWidth',2,'DisplayName','Sigma-Based Controller');

plot(x0,y0,'ko','MarkerFaceColor','k','DisplayName','Start');

xlabel('$\mathbf{X\ Position\ (m)}$','FontSize',12);
ylabel('$\mathbf{Y\ Position\ (m)}$','FontSize',12);
title('\textbf{Trajectory Tracking using Sigma-Based Guidance}','FontSize',13);

grid on; axis equal; box on;
xlim([-160,120]);
ylim([-180,80]);

legend('Location','southeast','FontSize',9,'Box','on');

set(gca,'FontSize',11,'TickLabelInterpreter','latex','LineWidth',1.2);

%% ================= CROSS TRACK ERROR =================
figure('Units','inches','Position',[1 1 6 5]);

plot(time,error,'r','LineWidth',2);

xlabel('$\mathbf{Time\ (s)}$','FontSize',12);
ylabel('$\mathbf{Cross\ Track\ Error\ (\beta-1)}$','FontSize',12);
title('\textbf{Cross-Track Error}','FontSize',13);

grid on; box on;
set(gca,'FontSize',11,'TickLabelInterpreter','latex','LineWidth',1.2);

%% ================= CONVERGENCE TIME =================
tolerance = 2e-2;
idx = find(abs(error) < tolerance, 1, 'first');

if ~isempty(idx)
    fprintf('Point of Convergence is at: %.4f seconds\n', time(idx));
else
    fprintf('Convergence not reached within tolerance.\n');
end