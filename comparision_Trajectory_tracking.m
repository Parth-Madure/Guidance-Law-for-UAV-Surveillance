clc; clear; close all;
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');

%% ================= COMMON PARAMETERS =================
a = 82.4549; 
b = 49.6533;
n = 4.0631;
Va = 15;          
dt = 0.01;         
T_total = 40;           
N = round(T_total/dt);
g = 9.8;
threshold = 0.1;

% Same Initial Condition
x0 = 0;
y0 = 0;

%% ================= REFERENCE CURVE =================
theta = linspace(0,2*pi,1000);
x_curve = a*sign(cos(theta)).*abs(cos(theta)).^(2/n);
y_curve = b*sign(sin(theta)).*abs(sin(theta)).^(2/n);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ============= REFERENCE MODEL (ALGO 1) =============
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
ke = 0.5;
k_sigma = 100;
k_sigma_dot = 10;
x = x0; y = y0;
sigma = pi/2;
sigma_dot = 0;
x_dot = Va*cos(sigma);
y_dot = Va*sin(sigma);
traj1 = [x;y];
cte1 = [];
t_break1 = T_total; % Default value

for k = 1:N
    t = (k-1)*dt;
    betaVal = (abs(x/a))^n + (abs(y/b))^n;
    err = betaVal-1;
    cte1 = [cte1 err];
    
    % Breaking condition
    % if abs(err) < threshold
    %     t_break1 = t;
    %     break;
    % end
    
    Fx = (n*abs(x)^(n-1)/a^n)*sign(x);
    Fy = (n*abs(y)^(n-1)/b^n)*sign(y);
    Fxx = (n*(n-1)*abs(x)^(n-2)/a^n);
    Fyy = (n*(n-1)*abs(y)^(n-2)/b^n);
    sigma_t = atan2(Fx,-Fy);
    sigma_o = pi/2 - asin(1/(1+(ke*(betaVal-1)^2)));
    beta_dot = Fx*x_dot + Fy*y_dot;
    sigma_t_dot = ((Fx*Fyy*y_dot)-(Fy*Fxx*x_dot))/(Fx^2+Fy^2+1e-6);
    sigma_o_dot = (2*ke*beta_dot)/...
        ((1+(ke*(betaVal-1)^2))*sqrt((2*ke+(ke*(betaVal-1)^2))));
    if betaVal >= 1
        sigma_d = sigma_t + sigma_o;
        sigma_d_dot = sigma_t_dot + sigma_o_dot;
    else
        sigma_d = sigma_t - sigma_o;
        sigma_d_dot = sigma_t_dot - sigma_o_dot;
    end
    sigma_d = wrapToPi(sigma_d);
    e_sigma = wrapToPi(sigma_d - sigma);
    sigma_dd = k_sigma*e_sigma + ...
               k_sigma_dot*(sigma_d_dot - sigma_dot);
    sigma_dot = sigma_dot + sigma_dd*dt;
    sigma = wrapToPi(sigma + sigma_dot*dt);
    x_dot = Va*cos(sigma);
    y_dot = Va*sin(sigma);
    x = x + x_dot*dt;
    y = y + y_dot*dt;
    traj1 = [traj1 [x;y]];
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ============== PROPOSED MODEL (ALGO 2) =============
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
k_gain = 3;
k1 = 64;
k2 = 18;
x = x0; y = y0;
psi = (pi+0.2)/2;
dot_psi = 0;
traj2 = [x;y];
cte2 = [];
t_break2 = T_total; % Default value

for i = 1:N
    t = (i-1)*dt;
    beta = (abs(x)/a)^n + (abs(y)/b)^n;
    err = beta-1;
    cte2 = [cte2 err];
    
    % Breaking condition
    % if abs(err) < threshold
    %     t_break2 = t;
    %     break;
    % end
    
    eps_val = 1e-6;
    Fx = sign(x)*n*((abs(x)+eps_val)^(n-1))/a^n;
    Fy = sign(y)*n*((abs(y)+eps_val)^(n-1))/b^n;
    psi_t = atan2(Fx,-Fy);
    c=0.3; f=0.3;
    if beta>1
        beta_mod = beta + c;
    else
        beta_mod = beta - f;
    end
    psi_o = (pi/2)*exp(-1/(k_gain*(beta_mod-1)^2+eps_val));
    psi_d = psi_t + psi_o*(beta>1) - psi_o*(beta<=1);
    psi_d = wrapToPi(psi_d);
    Fxx = n*(n-1)*((abs(x)+eps_val)^(n-2))/a^n;
    Fyy = n*(n-1)*((abs(y)+eps_val)^(n-2))/b^n;
    d_beta = Fx*Va*cos(psi)+Fy*Va*sin(psi);
    d_psi_t = (Fx*Fyy*Va*sin(psi)-Fy*Fxx*Va*cos(psi))/(Fx^2+Fy^2+eps_val);
    beta_err = beta-1;
    d_psi_o = (pi/(k_gain*beta_err^3+eps_val))*...
              exp(-1/(k_gain*beta_err^2+eps_val))*d_beta;
    d_psi_d = d_psi_t + d_psi_o*(beta>1) - d_psi_o*(beta<=1);
    e_psi = wrapToPi(psi_d-psi);
    ddot_psi = k1*e_psi + k2*(d_psi_d-dot_psi);
    dot_psi = dot_psi + ddot_psi*dt;
    dot_psi = max(min(dot_psi,g/Va),-g/Va);
    psi = wrapToPi(psi + dot_psi*dt);
    x = x + Va*cos(psi)*dt;
    y = y + Va*sin(psi)*dt;
    traj2 = [traj2 [x;y]];
end

% Adjust time vectors for plotting
time1 = 0:dt:dt*(length(cte1)-1);
time2 = 0:dt:dt*(length(cte2)-1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ================= TRAJECTORY PLOT ==================
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% --- Figure Initialization ---
figure('Units','inches','Position',[1 1 6 5]);
hold on;

% --- 1. Plot Trajectories and Reference Curve ---
h_curve = plot(x_curve, y_curve, 'k', 'LineWidth', 2, ...
    'DisplayName', '$\mathrm{Lam\acute{e}\ Curve}$');

h_traj1 = plot(traj1(1,:), traj1(2,:), 'b', 'LineWidth', 2, ...
    'DisplayName', 'Reference Model (Sigma Guidance)');

h_traj2 = plot(traj2(1,:), traj2(2,:), 'r--', 'LineWidth', 2, ...
    'DisplayName', 'Proposed Model (VFG)');

h_start = plot(x0, y0, 'ko', 'MarkerFaceColor', 'k', ...
    'DisplayName', 'Start');

% --- 2. Bold Axis Labels and Titles ---
% Using \mathbf for bold LaTeX formatting
xlabel('$\mathbf{X-Position [m]}$', 'FontSize', 12, 'Interpreter', 'latex'); 
ylabel('$\mathbf{Y-Position [m]}$', 'FontSize', 12, 'Interpreter', 'latex');
title('\textbf{Trajectory Tracking: Reference vs Proposed}', 'FontSize', 13);

% --- 3. Legend Configuration ---
% Clean legend containing only trajectory information
lgd = legend([h_curve, h_traj1, h_traj2, h_start], ...
             'Location', 'southeast', 'FontSize', 9);
set(lgd, 'Box', 'on', ...
         'EdgeColor', [0.3 0.3 0.3], ... 
         'LineWidth', 0.8, ...       
         'Interpreter', 'latex');

% --- 4. Final Formatting ---
grid on; 
axis equal; % Ensures geometric integrity of the Lamé curve
box on; 

% Apply limits and research-grade axes properties
set(gca, 'FontSize', 11, 'TickLabelInterpreter', 'latex', ...
    'XLim', [-100, 100], 'YLim', [-100, 100], 'LineWidth', 1.2);

hold off;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% =========== ABSOLUTE CROSS TRACK ERROR =============
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
figure('Units','inches','Position',[1 1 6 5]);
plot(time1,abs(cte1),'b','LineWidth',2,...
    'DisplayName','Reference Model'); hold on;
plot(time2,abs(cte2),'r--','LineWidth',2,...
    'DisplayName','Proposed Model');
ylim([-0.2 1]);
xlim([8 18]);
xlabel('$\mathbf{Time\ (s)}$');
ylabel('$\mathbf{|\beta - 1|}$');
title('\textbf{Absolute Cross-Track Error Comparison}');
grid on; box on;
legend('Location','northeast');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ================= RMS & TIME COMPARISON ============
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
rms1 = sqrt(mean(cte1.^2));
rms2 = sqrt(mean(cte2.^2));
fprintf('\n========== PERFORMANCE COMPARISON ==========\n');
fprintf('Threshold for convergence: %.2f\n', threshold);
fprintf('--------------------------------------------\n');
fprintf('Reference Model Convergence Time = %.2f s\n', t_break1);
fprintf('Proposed  Model Convergence Time = %.2f s\n', t_break2);
fprintf('--------------------------------------------\n');
fprintf('Reference Model RMS Error        = %.6f\n', rms1);
fprintf('Proposed  Model RMS Error        = %.6f\n', rms2);
fprintf('============================================\n');