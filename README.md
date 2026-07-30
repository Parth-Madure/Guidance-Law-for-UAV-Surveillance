# Guidance-Law-for-UAV-Surveillance
set(groot, 'defaultTextInterpreter', 'latex'); % Apply LaTeX interpreter globally
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');

clc; clear; close all;

% Lamé curve parameters
a = 82.4549; 
b = 49.6533; 
n = 4.0631; 

% UAV parameters
Va = 15;          
dt = 0.01;         
T = 40;           
N = round(T/dt);
g=9.8;
r_min =Va^2/g;


% Initial state
x = 0.1;
y = 0;
beta = (abs(x)/a)^n + (abs(y)/b)^n;
psi = (pi+0.2)/2;
dot_psi = 0;

% Obstacle parameters
Xo = 100;     % Obstacle X
Yo = 100;     % Obstacle Y
ro = 10;
ro1= ro+(r_min);
r_safe = ro1+(r_min+ro)/2;
Ko = 5;

% Controller gains
k  = 1.9;
k1 = 8;
k2 = 4;
Fx = sign(x)*n*((abs(x)+eps)^(n - 1)) / a^n;
Fy = sign(y)*n*((abs(y)+eps)^(n - 1)) / b^n;

% Data storage
trajectory = [x; y];
beta_error = [];
psi_vals = psi;
dot_psi_vals = dot_psi;
psi_t_vals = [];
psi_o_vals = [];
psi_d_vals = [];
psi_error_vals = [];
e=0;
% Generate Lamé curve
theta = linspace(0, 2*pi, 1000);
x_curve = a * sign(cos(theta)) .* (abs(cos(theta))).^(2/n);
y_curve = b * sign(sin(theta)) .* (abs(sin(theta))).^(2/n);

for T = 1:N
    t = (T-1)*dt;

    beta = (abs(x)/a)^n + (abs(y)/b)^n;
    beta_error = [beta_error, beta - 1];
    d = sqrt((Xo - x)^2 + (Yo - y)^2);

    % Gradient of Lamé curve
    eps = 1e-6;
    Fx = sign(x)*n*((abs(x)+eps)^(n - 1)) / a^n;
    Fy = sign(y)*n*((abs(y)+eps)^(n - 1)) / b^n;
    psi_t = atan2(Fx, -Fy);
    psi_n = atan2(Fy, Fx);
    psi_t_vals = [psi_t_vals, psi_t];
    % k = compute_shaping_gain(r_min, Va, Fx, Fy, psi);
    % Shaping function
    c=0.3;
    f=0.3;
    if beta > 1
        beta = beta +c;
        psi_o = pi*exp(-1/(k*(beta-1)^2+eps))/2;
    elseif (beta - 1) < 0
        beta = beta - f;
        psi_o = pi*exp(-1/(k*(beta-1)^2+eps))/2;
    else
        psi_o = 0;
    end
    psi_o_vals = [psi_o_vals, psi_o];
    psi_d = psi_t + psi_o * (beta > 1) - psi_o * (beta <= 1);
    psi_d = atan2(sin(psi_d), cos(psi_d)); 
   
    % Obstacle avoidance
    d1 = sqrt(Xo^2+Yo^2);
    if (d1 <= (a+ro))
        if(d>ro1)
            weight=sin((d-ro1)*pi*0.5/(r_safe-ro1));
        else
            weight=0;
        end
        psi_r=atan2((y-Yo),(x-Xo));
        psi_t_o=psi_r+(pi/2);
        if(d<=r_safe)
            if(psi_d>=psi_t_o)
                psi_d=weight*psi_d+(1-weight)*psi_t_o;
            else
                psi_d=weight*psi_d+(1-weight)*(psi_t_o-2*pi);
            end
        end
    else
        if(d>ro1)
            weight=sin((d-ro1)*pi*0.5/r_min);
        else
            weight=0;
        end
        psi_r=atan2((y-Yo),(x-Xo));
        psi_t_o=psi_r+(pi/2);
        if (d <= r_safe)
            if(psi_d>=psi_r)
                if((psi_d-psi_r)>=pi)
                    psi_d=weight*psi_d+(psi_t_o+pi)*(1-weight);
                else
                    psi_d=weight*psi_d+psi_t_o*(1-weight);
                end
    
            elseif(psi_d<psi_r)
                if((psi_r-psi_d)<=pi)
                  psi_d=weight*psi_d+(psi_t_o-pi)*(1-weight);
                else
                    psi_d=weight*psi_d+(psi_t_o)*(1-weight);
                end
            end
        end
    end


    
    % % Define limit for psi_d
    % Calculate the maximum allowable heading rate change
%     delta_psi_max = Va * dt / r_min;
% 
% % Limit the value of psi_d to be within delta_psi_max from psi_d_vals(e)
%     if e >= 1
%         delta_psi = psi_d - psi_d_vals(e);
%         delta_psi_limited = max(-delta_psi_max, min(delta_psi, delta_psi_max));
%         psi_d = psi_d_vals(e) + delta_psi_limited;
%     end

    psi_d = atan2(sin(psi_d), cos(psi_d));    
        e=e+1;
        % Derivatives
    Fxx = n*(n-1)*((abs(x)+eps)^(n-2)) / a^n;
    Fyy = n*(n-1)*((abs(y)+eps)^(n-2)) / b^n;

    d_beta = Fx * Va * cos(psi) + Fy * Va * sin(psi);
    d_psi_t = (Fx*Fyy*Va*sin(psi) - Fy*Fxx*Va*cos(psi)) / (Fx^2 + Fy^2);
    eps_ = beta - 1;
    d_psi_o = pi / (k * eps_^3+eps) * exp(-1 / (k * eps_^2+eps)) * d_beta;
    if beta > 1
        beta = beta - c;
    elseif beta < 1
        beta = beta + f;
        %d_psi_o = (pi/2) * d_beta * exp(-1 / (k * eps_^2+eps)) * (-1 + 2 / (k * eps_^2+eps));
    else
        d_psi_o = 0;
    end
    
    d_psi_d = d_psi_t + d_psi_o * (beta > 1) - d_psi_o * (beta <= 1);
    % Controller
    e_psi = atan2(sin(psi_d-psi),cos(psi_d-psi));
    e_dot_psi = d_psi_d - dot_psi;
    ddot_psi = k1 * e_psi + k2 * e_dot_psi;

    % Integrate
    dot_psi = dot_psi + ddot_psi * dt;
    dot_psi_max =g/Va ;
    if abs(dot_psi) > dot_psi_max
        dot_psi = dot_psi_max * sign(dot_psi);
    end
    psi = psi + dot_psi * dt;
    psi = atan2(sin(psi), cos(psi));
    e_psi = atan2(sin(psi_d - psi), cos(psi_d - psi));
    % Store data
    % if(psi<=0)
    %     psi=2*pi+psi;
    % end
    psi_vals = [psi_vals, psi];
    dot_psi_vals = [dot_psi_vals, dot_psi];

    % Update UAV position
    x = x + Va * cos(psi) * dt;
    y = y + Va * sin(psi) * dt;
    trajectory = [trajectory, [x; y]];
    % if(psi_d<=0)
    %     psi_d=2*pi+psi_d;
    % end
    psi_d_vals = [psi_d_vals, psi_d];
    psi_error_vals = [psi_error_vals, e_psi];
    % stopping condition
    % if (abs(beta - 1)< 10^-1)&(abs(beta_error(end-200)<10^-1))&(abs(beta_error(end-300)<10^-1))
    %     disp(t*Va); 
    %     break;
    % end
    % if(t==8)
    %     disp(t*Va);
    %     break;
    % end
end
    
% Time vector
time = 0:dt:dt*(length(beta_error)-1);
time1=[0,time];

% --- Plot 1: UAV Trajectory ---
figure('Name', 'UAV Trajectory','Units','inches','Position',[1 1 6 5]);
h_curve = plot(x_curve, y_curve, 'k-', 'LineWidth', 1.2); hold on;
h_traj = plot(trajectory(1,:), trajectory(2,:), 'b-', 'LineWidth', 1.2);
h_start = plot(trajectory(1,1), trajectory(2,1), 'go', 'MarkerFaceColor', 'g');
h_end   = plot(trajectory(1,end), trajectory(2,end), 'ro', 'MarkerFaceColor', 'r');
%
h_obs = plot(NaN, NaN, 'r-', 'LineWidth', 1.5);
h_strong= plot(NaN, NaN, 'm--', 'LineWidth', 1.5); 
h_safe = plot(NaN, NaN, 'g--', 'LineWidth', 1.5);
%
viscircles([Xo, Yo], ro, 'Color','r','LineWidth',1.5); 
viscircles([Xo, Yo], ro1, 'Color','m','LineStyle','--');
viscircles([Xo, Yo], r_safe,'Color','g','LineStyle','--');
axis equal;
xlabel('X-Position [m]','FontSize',10,'Interpreter','latex');
ylabel('Y-Position [m]','FontSize',10,'Interpreter','latex');
% legend([h_curve, h_traj, h_start, h_end], ...
%     'Lamé Curve', 'UAV Trajectory', 'Start', 'End', ...
%     'Location', 'southeast','FontSize',9,'Interpreter','latex');
%
legend([h_curve, h_traj, h_start, h_end, h_obs, h_strong, h_safe], ... 
'Lamé Curve', 'UAV Trajectory', 'Start', 'End', ...
'Obstacle', 'Strong Repulsive Zone', 'Obstacle Repulsive Zone', ...
'Location', 'southeast');
set(gca,'FontSize',8,'LineWidth',1,'TickLabelInterpreter','latex', ...
    'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
exportgraphics(gcf,'UAV_Trajectory.pdf','ContentType','vector','BackgroundColor','white','Resolution',300);

% 
% % --- Plot 2: Tracking Error (β - 1) ---
% figure('Name','Tracking Error','Units','inches','Position',[1 1 6 5]);
% plot(time, beta_error, 'k-', 'LineWidth', 1.2); hold on;
% xlabel('Time [s]', 'Interpreter','latex', 'FontSize',10);
% ylabel('$\beta - 1$ [Beta Error]', 'Interpreter','latex', 'FontSize',10);
% legend('Tracking Error','Location','northeast','FontSize',9,'Interpreter','latex');
% grid on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf,'TrackingError.pdf','ContentType','vector','BackgroundColor','white','Resolution',300);
% 
% 
% % --- Plot 3: Heading Angle ψ ---
% figure('Name','Heading Angle $\psi$','Units','inches','Position',[1 1 6 5]);
% plot(time1, psi_vals, 'r', 'LineWidth', 1.2);
% xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 10);
% ylabel('$\psi$ [rad]', 'Interpreter', 'latex', 'FontSize', 10);
% legend('$\psi$','Interpreter','latex','FontSize',9,'Location','northeast');
% grid on; box on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf, 'heading_angle_plot.pdf', 'ContentType', 'vector');
% 
% 
% 
% % --- Plot 4: Heading Rate ψ̇ ---
% figure('Name', 'Heading Rate $\dot{\psi}$','Units','inches','Position',[1 1 6 5]);
% plot(time1, dot_psi_vals, 'g-', 'LineWidth', 1.2); hold on;
% 
% % Create the label text with the value included
% dot_psi_max_label = sprintf('$\\dot{\\psi}_{\\max} = %g$', dot_psi_max);
% dot_psi_min_label = sprintf('$-\\dot{\\psi}_{\\max} = %g$', -dot_psi_max);
% 
% % Plot the upper line with the label and its font size
% yline(dot_psi_max, 'k--', 'LineWidth', 1.0, ...
%     'Label', dot_psi_max_label, ...
%     'Interpreter', 'latex', ...
%     'LabelHorizontalAlignment', 'left', ...
%     'LabelVerticalAlignment', 'bottom', ...
%     'FontSize', 10); % Correct way to set the font size
% 
% % Plot the lower line with the label and its font size
% yline(-dot_psi_max, 'k--', 'LineWidth', 1.0, ...
%     'Label', dot_psi_min_label, ...
%     'Interpreter', 'latex', ...
%     'LabelHorizontalAlignment', 'left', ...
%     'LabelVerticalAlignment', 'top', ...
%     'FontSize', 10); % Correct way to set the font size
% 
% xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 10);
% ylabel('$\dot{\psi}$ [rad/s]', 'Interpreter', 'latex', 'FontSize', 10);
% legend('$\dot{\psi}$','Interpreter','latex','FontSize',9,'Location','northeast');
% grid on; box on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf, 'HeadingRatePlot.pdf', 'ContentType', 'vector', 'Resolution', 600);
% % --- Plot 5a: Tangent Angle ψ_t ---
% figure('Name','Tangent Angle','Units','inches','Position',[1 1 6 5]);
% plot(time, psi_t_vals, 'b', 'LineWidth', 1.2);
% xlabel('Time [s]', 'Interpreter','latex','FontSize',10);
% ylabel('$\psi_t$ [rad]', 'Interpreter','latex','FontSize',10);
% legend('$\psi_t$','Interpreter','latex','FontSize',9,'Location','northeast');
% grid on; box on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf,'psi_t_plot.pdf','ContentType','vector');
% 
% 
% % --- Plot 5b: Offset Angle ψ_o ---
% figure('Name','Offset Angle','Units','inches','Position',[1 1 6 5]);
% plot(time, psi_o_vals, 'r', 'LineWidth', 1.2);
% xlabel('Time [s]', 'Interpreter','latex','FontSize',10);
% ylabel('$\psi_o$ [rad]', 'Interpreter','latex','FontSize',10);
% legend('$\psi_o$','Interpreter','latex','FontSize',9,'Location','northeast');
% grid on; box on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf,'psi_o_plot.pdf','ContentType','vector');
% 
% 
% % --- Plot 5c: Desired Heading Angle ψ_d ---
% figure('Name','Desired Heading Angle','Units','inches','Position',[1 1 6 5]);
% plot(time, psi_d_vals, 'k', 'LineWidth', 1.2);
% xlabel('Time [s]', 'Interpreter','latex','FontSize',10);
% ylabel('$\psi_d$ [rad]', 'Interpreter','latex','FontSize',10);
% legend('$\psi_d$','Interpreter','latex','FontSize',9,'Location','northeast');
% grid on; box on;
% set(gca,'FontSize',8,'LineWidth',1,'TickLabelInterpreter','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf,'psi_d_plot.pdf','ContentType','vector');
% 
% 
% % --- Plot 6: Heading Error ψ - ψ_d ---
% figure('Name','Heading Error','Units','inches','Position',[1 1 6 5]);
% plot(time, psi_error_vals, 'c-', 'LineWidth', 1.2);
% xlabel('Time [s]', 'Interpreter','latex','FontSize',10);
% ylabel('$\psi - \psi_d$ [rad]', 'Interpreter','latex','FontSize',10);
% legend('Heading Error','Location','northeast','FontSize',9,'Interpreter','latex');
% grid on; box on;
% set(gca,'FontSize',10,'LineWidth',1,'TickLabelInterpreter

https://github.com/user-attachments/assets/4c1ba1af-0a39-407c-9df6-5f0710399563



https://github.com/user-attachments/assets/6b6b090a-fdab-4d64-9542-7f29dbc2c6c2



https://github.com/user-attachments/assets/c4561863-f71d-4dac-9c5c-6715613e5759



https://github.com/user-attachments/assets/b3c08442-a826-4be4-97a3-e0d8d060e363

','latex', ...
%     'LabelFontSizeMultiplier',1.25,'TitleFontSizeMultiplier',1.1);
% exportgraphics(gcf,'heading_error_plot.pdf','ContentType','vector');

% --- Compute Total Path Length ---
% total_distance = 0;
% for i = 2:length(trajectory)
%     dx = trajectory(1,i) - trajectory(1,i-1);
%     dy = trajectory(2,i) - trajectory(2,i-1);
%     total_distance = total_distance + sqrt(dx^2 + dy^2);
% end
% fprintf('Total Path Length Covered by UAV: %.2f meters\n', total_distance);
% 
% --- Max Heading Error ---
% max_heading_error = max(abs(psi_error_vals));
% fprintf('Maximum Heading Error |ψ - ψ_d|: %.4f rad (%.2f deg)\n', ...
%     max_heading_error, rad2deg(max_heading_error));
