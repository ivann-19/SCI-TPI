% ------------------------- %
%   Sistemas de Control I   %
%                           %
%       TP integrador       %
% ------------------------- %

%% Reset
close all
clear
clc
addpath('../')

%% Plot settings
set(groot, 'defaultAxesXGrid', 'on');
set(groot, 'defaultAxesYGrid', 'on');
set(groot, 'defaultAxesZGrid', 'on');
set(groot, 'defaultAxesFontSize', 12);
set(groot, 'defaultAxesTitleFontSizeMultiplier', 1.2);
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');

%% System Parameters

% Actuator (VFD + pump)
Ka      = 0.05;                 % Actuator gain
tau_a   = 2;                    % Actuator time constant

% Process (greenhouse)
Kp      = 50;                   % Process gain
tau_p   = 600;                  % Process time constant
theta_p = 30;                   % Process dead time

%% Transfer functions

% Laplace variable definition
s = tf('s');

% Actuator transfer function
Ga = Ka / (tau_a*s + 1)         %#ok<NOPTS>

% Process transfer function
Gp = Kp / (tau_p*s + 1)         %#ok<NOPTS>

% Sensor transfer function
H = 1;

% Open-loop TF (no controller)
G = Ga * Gp                     %#ok<NOPTS>
G_zpk = zpk(G)                  %#ok<NOPTS>

% Closed-loop TF w/o controller
G_cl = feedback(G, H)           %#ok<NOPTS>
G_cl_zpk = zpk(G_cl)            %#ok<NOPTS>

%% Compensation

% Define controller
Gc = (s+1/600)/s;

% Add PI controller to plant TF
G_ol = minreal(G * Gc)          %#ok<NOPTS>
G_cl_comp = feedback(G_ol, H);
G_cl_comp_zpk = zpk(G_cl_comp);

% Root locus
figure(3); hold all
rlocus(G_ol);
title('Root locus', 'Interpreter', 'latex');
grid on;
sgrid;

% Multiply by chosen Kc
Kc = 30;
C = Kc*Gc;
F_ol = minreal(G * C);
F_ol_zpk = zpk(F_ol)                    %#ok<NOPTS>
F_cl_comp = minreal(feedback(F_ol, H))  %#ok<NOPTS>
F_cl_comp_zpk = zpk(F_cl_comp)          %#ok<NOPTS>

%% Control action
G_u = minreal(C/(1+F_ol));
figure(500)
step(G_u)

%% Plots

% Step response 

figure(1); hold all;
[y, t] = step(G_cl, 1200);
plot(t, y, 'LineWidth', 1.5)
yline(y(end), '--k', 'Label', ['Final value (' num2str(y(end), '%.3f') ')'], ...
    'LineWidth', 1.2, 'LabelVerticalAlignment', 'top');
xlabel('Time [s]', 'Interpreter', 'latex')
ylabel('Amplitude', 'Interpreter', 'latex')
ylim padded
title('Step response', 'Interpreter', 'latex')
grid on;
print -depsc img/stepGcl

% Ramp response
t_end = 2500;
dt = 1;
t = 0:dt:t_end;
u = t;
y = lsim(G_cl, u, t);
figure(5);
plot(t, u, '--k', 'LineWidth', 1);
hold on;
plot(t, y, 'LineWidth', 1.5);
hold off;
title('Ramp response');
xlabel('Time [s]', 'Interpreter', 'latex');
ylabel('Amplitude', 'Interpreter', 'latex');
% legend('Ramp Input (u=t)', 'System Response (y)', 'Location', 'southeast');
grid on;
print -depsc img/ramp

% Parabolic response
t_end = 10000;
dt = 1;
t = 0:dt:t_end;
u = 0.5 * t.^2;
y = lsim(G_cl, u, t);
figure(6);
plot(t, u, '--k', 'LineWidth', 1);
hold on;
plot(t, y, 'LineWidth', 1.5);
hold off;
title('Parabolic response');
xlabel('Time [s]', 'Interpreter', 'latex');
ylabel('Amplitude', 'Interpreter', 'latex');
% legend('Parabolic Input (u=0.5*t^2)', 'System Response (y)', 'Location', 'southeast');
grid on;
print -depsc img/parabole

%% Compensated system plots

% Step response 'Color', [0.8500 0.3250 0.0980]
figure(2); hold all;
[y, t] = step(F_cl_comp); 
plot(t, y, 'LineWidth', 1.5)
yline(y(end), '--', 'Label', ['Final value (' num2str(y(end), '%.2f') ')'], ...
    'LineWidth', 1.2, 'LabelVerticalAlignment', 'top');
xlabel('Time [s]', 'Interpreter', 'latex')
ylabel('Amplitude', 'Interpreter', 'latex')
ylim padded
title('Step response', 'Interpreter', 'latex')
grid on;
print -depsc img/stepGcl_comp

figure(4); hold all
pzmap(G_cl);
poles = findobj(gca, 'Type', 'line', 'Marker', 'x');
zeros = findobj(gca, 'Type', 'line', 'Marker', 'o');
set(poles, 'MarkerSize', 10, 'LineWidth', 2);
set(zeros, 'MarkerSize', 10, 'LineWidth', 2);
title('Poles and zeroes', 'Interpreter', 'latex')
print -depsc img/pzmap

drawnow;