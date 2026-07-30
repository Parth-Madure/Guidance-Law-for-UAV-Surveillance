%% --- MATLAB Research-Grade Multi-Case Trajectory Tracking ---
set(groot, 'defaultTextInterpreter', 'latex'); 
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');

clc; clear; close all;

%% --- 1. Parameters ---
% Lamé curve parameters
a = 82.4549; b = 49.6533; n = 4.0631; 

% UAV parameters
Va = 15; dt = 0.01; T_total = 40; N = round(T_total/dt);
g = 9.8; r_min = Va^2/g; eps_val = 1e-6;

% Obstacle parameters
Xo = -100; Yo = -100; ro = 10;
ro1 = ro + r_min;
r_safe = ro1 + (r_min + ro)/2;

% Controller gains (Gains from your provided code)
k_gain = 1.9; k1 = 8; k2 = 4;
c_param = 0.3; f_param = 0.3;

% Define Initial Positions for Case A and Case B
% Format: [x, y, initial_psi]
init_states = [ -140,    -160, (pi+0.2)/2;   % Case A
               -100,  -160, pi/2];        % Case B
           
case_labels = {'Case A', 'Case B'};
line_styles = {'b-', 'r-'}; % Blue solid for A, Red solid for B

%% --- 2. Generate Reference Lamé Curve ---
theta = linspace(0, 2*pi, 1000);
x_curve = a * sign(cos(theta)) .* (abs(cos(theta))).^(2/n);
y_curve = b * sign(sin(theta)) .* (abs(sin(theta))).^(2/n);

%% --- 3. Main Simulation Loop ---
figure('Name', 'Multi-Case Trajectory Tracking', 'Units', 'inches', 'Position', [1 1 7 6]);
h_ref = plot(x_curve, y_curve, 'k-', 'LineWidth', 1.5, 'DisplayName', 'Reference Curve'); hold on;

for idx = 1:2
    % Reset States
    x = init_states(idx, 1);
    y = init_states(idx, 2);
    psi = init_states(idx, 3);
    dot_psi = 0;
    
    trajectory = zeros(2, N);
    
    for i = 1:N
        % Current Position Data
        beta = (abs(x)/a)^n + (abs(y)/b)^n;
        Fx = sign(x)*n*((abs(x)+eps_val)^(n - 1)) / a^n;
        Fy = sign(y)*n*((abs(y)+eps_val)^(n - 1)) / b^n;
        psi_t = atan2(Fx, -Fy);
        
        % Vector Field Shaping logic
        if beta > 1
            beta_sh = beta + c_param;
            psi_o = (pi/2) * exp(-1 / (k_gain * (beta_sh - 1)^2 + eps_val));
        else
            beta_sh = beta - f_param;
            psi_o = (pi/2) * exp(-1 / (k_gain * (beta_sh - 1)^2 + eps_val));
        end
        
        % Desired Heading Calculation
        psi_d = psi_t + psi_o * (beta > 1) - psi_o * (beta <= 1);
        
        % Obstacle Avoidance logic
        d_obs = sqrt((Xo - x)^2 + (Yo - y)^2);
        d_center = sqrt(Xo^2 + Yo^2);
        psi_r = atan2((y - Yo), (x - Xo));
        psi_t_o = psi_r + (pi/2);
        
        if (d_center <= (a + ro)) % Internal Curve Obstacle
            weight = (d_obs > ro1) * sin((d_obs - ro1) * pi * 0.5 / (r_safe - ro1));
            if (d_obs <= r_safe)
                if (psi_d >= psi_t_o)
                    psi_d = weight * psi_d + (1 - weight) * psi_t_o;
                else
                    psi_d = weight * psi_d + (1 - weight) * (psi_t_o - 2*pi);
                end
            end
        else % External Curve Obstacle
            weight = (d_obs > ro1) * sin((d_obs - ro1) * pi * 0.5 / r_min);
            if (d_obs <= r_safe)
                if (psi_d >= psi_r)
                    if ((psi_d - psi_r) >= pi), psi_d = weight*psi_d + (psi_t_o+pi)*(1-weight);
                    else, psi_d = weight*psi_d + psi_t_o*(1-weight); end
                else
                    if ((psi_r - psi_d) <= pi), psi_d = weight*psi_d + (psi_t_o-pi)*(1-weight);
                    else, psi_d = weight*psi_d + psi_t_o*(1-weight); end
                end
            end
        end
        psi_d = atan2(sin(psi_d), cos(psi_d));
        
        % Controller Dynamics (Feedforward components)
        Fxx = n*(n-1)*((abs(x)+eps_val)^(n-2)) / a^n;
        Fyy = n*(n-1)*((abs(y)+eps_val)^(n-2)) / b^n;
        d_beta = Fx * Va * cos(psi) + Fy * Va * sin(psi);
        d_psi_t = (Fx*Fyy*Va*sin(psi) - Fy*Fxx*Va*cos(psi)) / (Fx^2 + Fy^2 + eps_val);
        d_psi_o = pi / (k_gain * (beta-1)^3 + eps_val) * exp(-1 / (k_gain * (beta-1)^2 + eps_val)) * d_beta;
        d_psi_d = d_psi_t + d_psi_o * (beta > 1) - d_psi_o * (beta <= 1);
        
        % Angular Acceleration Controller
        e_psi = atan2(sin(psi_d - psi), cos(psi_d - psi));
        ddot_psi = k1 * e_psi + k2 * (d_psi_d - dot_psi);
        
        % Integration
        dot_psi = dot_psi + ddot_psi * dt;
        dot_psi_max = g / Va;
        if abs(dot_psi) > dot_psi_max, dot_psi = dot_psi_max * sign(dot_psi); end
        
        psi = atan2(sin(psi + dot_psi * dt), cos(psi + dot_psi * dt));
        x = x + Va * cos(psi) * dt;
        y = y + Va * sin(psi) * dt;
        
        trajectory(:, i) = [x; y];
    end
    
    % Plot Trajectory for each Case
    plot(trajectory(1,:), trajectory(2,:), line_styles{idx}, 'LineWidth', 1.5, 'DisplayName', case_labels{idx});
    % Plot Start Position Only
    plot(init_states(idx,1), init_states(idx,2), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4, 'HandleVisibility', 'off');
end

%% --- 4. Plot Aesthetics (Updated Legend Box) ---
% Set the research-specified viewing window
xlim([-160, 120]);
ylim([-180, 80]);

% Obstacle Visualization
viscircles([Xo, Yo], ro, 'Color','r','LineWidth',1.2);      % Red
viscircles([Xo, Yo], ro1, 'Color','m','LineStyle','--','LineWidth', 1); % Magenta
viscircles([Xo, Yo], r_safe,'Color','g','LineStyle','--','LineWidth', 1); % Green

% Legend Proxy Elements
h_obs    = plot(NaN, NaN, 'r-',  'LineWidth', 1.2, 'DisplayName', 'Obstacle Boundary');
h_strong = plot(NaN, NaN, 'm--', 'LineWidth', 1,   'DisplayName', 'Strong Repulsive Zone');
h_safe   = plot(NaN, NaN, 'g--', 'LineWidth', 1,   'DisplayName', 'Obstacle Safety Zone');

% Bold Axis Labels
xlabel('$\mathbf{X-Position [m]}$', 'FontSize', 12, 'Interpreter', 'latex'); 
ylabel('$\mathbf{Y-Position [m]}$', 'FontSize', 12, 'Interpreter', 'latex');
title('\textbf{UAV Multi-Case Trajectory Tracking with Obstacle Avoidance}', 'FontSize', 13);

% Legend Configuration with Box
lgd = legend('Location', 'southeast', 'FontSize', 9);
set(lgd, 'Box', 'on', ...            % Enable the box
         'EdgeColor', [0.3 0.3 0.3], ... % Subtle grey border
         'LineWidth', 0.8, ...       % Thin border line
         'Interpreter', 'latex');

% Final Formatting
grid on; 
axis equal; 
box on; % This puts the box around the entire plot area

% Apply limits and ensure LaTeX tick labels
set(gca, 'FontSize', 11, 'TickLabelInterpreter', 'latex', ...
    'XLim', [-160, 120], 'YLim', [-180, 80], 'LineWidth', 1.2);

% Commenting out analytical plots as requested
% figure; plot(time, error); % etc.