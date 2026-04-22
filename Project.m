%% ASEN 5010 Project - Emmett Peters
clearvars; close all; clc;

addpath("Functions/")

% Initial Conditions
I = diag([10; 5; 7.5]); % [kg m2]
sigma_BN_0 = [0.3; -0.4; 0.5];
B_w_BN_0 = deg2rad([1; 1.75; -2.2]); % [rad/s]
X0 = [sigma_BN_0; B_w_BN_0];

% Get P and K
decay = 120; % [s]
damp = 1;
P = 2*max(I, [], 'all')/decay; % min P
K = P^2 / min(diag(I)) / damp^2; % min K

% Time [s]
tf = 500; dt = 1;
tspan = 0:dt:500;

%% 7 Numerical Attitude Simulator
clc; close all;

% No Control
u_function = @(X) [0;0;0];

% Propagate
[X,u] = prop_attitude(tspan, X0, u_function, "None");

% Plot
plot_attitude(tspan, X, "No")

% Check results
omegaBN = X(4:6,end);
sigmaBN = X(1:3,end);
B_H = I * omegaBN;
T = 1/2 * omegaBN.' * I * omegaBN;
BN = convert_MRP2DCM(sigmaBN);
N_H = BN.' * B_H;

%% Constant Control [Nm]
% tspan = 0:dt:100;
u_function = @(X) [0.01; -0.01; 0.02];

% Propagate
[X,u] = prop_attitude(tspan, X0, u_function, "None");

% Plot
plot_attitude(tspan, X, "Constant")

% Check
idx = find(tspan==100);
sigma_100 = X(1:3,idx);

%% 8 Sun Pointing Control
clc; close all;

% PD Control [Nm]
u_function = @(X) -K*X(1:3) - P*X(4:6);

% Propagate
[X,u] = prop_attitude(tspan, X0, u_function, "Sun");

% Plot
plot_attitude(tspan, X, "Sun Pointing PD")
plot_control(tspan, u, "Sun Pointing PD")

% Check
t = 100;
idx = find(tspan==t);
sigma_test = X(1:3,idx).';

%% 9 Nadir Pointing Control
clc; close all;

% PD Control [Nm]
u_function = @(X) -K*X(1:3) - P*X(4:6);

% Propagate
[X,u] = prop_attitude(tspan, X0, u_function, "Nadir");

% Reference MRPs
sigma_R = nan(size(u));
for k = 1:length(tspan)
    tk = tspan(k);
    sigma_R(:,k) = convert_DCM2MRP(get_RnN(tk));
end

% Plot
plot_attitude2(tspan, X, sigma_R, "Nadir Pointing PD")
plot_control(tspan, u, "Nadir Pointing PD")

% Check
t = 200;
idx = find(tspan==t);
sigma_test = X(1:3,idx).';

%% 10 GMO Pointing Control
clc; close all;

% PD Control [Nm]
u_function = @(X) -K*X(1:3) - P*X(4:6);

% Propagate
[X,u] = prop_attitude(tspan, X0, u_function, "Comm");

% Reference MRPs
sigma_R = nan(size(u));
for k = 1:length(tspan)
    tk = tspan(k);
    sigma_R(:,k) = convert_DCM2MRP(get_RcN(tk));
end

% Plot
plot_attitude2(tspan, X, sigma_R, "GMO Pointing PD")
plot_control(tspan, u, "GMO Pointing PD")

% Check
t = 200;
idx = find(tspan==t);
sigma_test = X(1:3,idx).';

%% 11 Mission Scenario Simulation
clearvars; close all; clc;

addpath("Functions/")

% Initial Conditions
I = diag([10; 5; 7.5]); % [kg m2]
sigma_BN_0 = [0.3; -0.4; 0.5];
B_w_BN_0 = deg2rad([1; 1.75; -2.2]); % [rad/s]
X0 = [sigma_BN_0; B_w_BN_0];

% Get P and K
decay = 120; % [s]
damp = 1;
P = 2*max(I, [], 'all')/decay; % min P
K = P^2 / min(diag(I)) / damp^2; % min K

% Time [s]
tf = 6500; dt = 1;
tspan = 0:dt:6500;

% PD Control [Nm]
u_function = @(X) -K*X(1:3) - P*X(4:6);

% Propagate
[X,u,sigma_R,Ref] = prop_attitude_full(tspan, X0, u_function);

% Check
t = 3400;
idx = find(tspan==t);
sigma_test = X(1:3,idx).';

%% Plot
clc; close all;
plot_attitude_full2(tspan, X, sigma_R, u, Ref)
% plot_attitude_full(tspan, X, sigma_R, u, Ref)