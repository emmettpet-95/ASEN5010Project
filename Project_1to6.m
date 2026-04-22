%% ASEN 5010 Project - Emmett Peters
clearvars; close all; clc;

addpath("Functions/")

% Given
R_M = 3396.19; % Mars radius [km]
h = 400; % LMO altitude [km]
r_LMO = R_M + h;
mu = 42828.3; % [km3/s2]
r_GMO = 20424.2; % GMO orbit radius [km]

% Circular Orbits
% e_LMO = 0; a_LMO = r_LMO;
thetadot_LMO = sqrt(mu/r_LMO^3); % LMO mean motion [rad/s]
% e_GMO = 0; a_GMO = r_GMO;
thetadot_GMO = sqrt(mu/r_GMO^3); % GMO mean motion [rad/s]

% Initial Values
Omega_LMO = 20; i_LMO = 30; theta_LMO_0 = 60; % [deg]
Omega_GMO = 0; i_GMO = 0; theta_GMO_0 = 250; % [deg]
sigma_BN_0 = [0.3; -0.4; 0.5];
B_w_BN_0 = [1; 1.75; -2.2]; % [deg/s]
B_I = diag([10; 5; 7.5]); % [kg m2]

%% 1 Orbit Simulation
% oe = [r,Omega,i,theta] in deg and km
oe_LMO = [r_LMO, Omega_LMO, i_LMO, theta_LMO_0];
N_X_LMO_0 = convert_oe2rv(oe_LMO);

oe_GMO = [r_GMO, Omega_GMO, i_GMO, theta_GMO_0];
N_X_GMO_0 = convert_oe2rv(oe_GMO);

% Check 
% oe = convert_rv2oe(N_X_LMO_0);
% test = oe - oe_LMO;  % should be near zero

% Simulate orbit
tf = 2*pi/thetadot_GMO; dt = 0.1; % [s]
% tf = 1150; dt = 1; % [s]
tspan = 0:dt:tf;
X_LMO = generate_X(tspan, N_X_LMO_0);
X_GMO = generate_X(tspan, N_X_GMO_0);
plot_states(tspan, X_LMO, X_GMO)

% Check Results
% idx = find(tspan == 1150);
% test = X_GMO(1:3,idx);

%% 2 Orbit frame orientation
t = 300;
HN = get_HN(t);

% Check Results
% HN_300 = get_HN(300); HN = HN_300.'; 
% test = HN(:)';

%% 3 Sun-Pointing reference frame orientation
t = 0;
RsN = get_RsN(t);
N_w_RsN = get_N_w_RsN(t);

% Check Results
% RsNcheck = RsN.';
% test = RsNcheck(:)';

%% 4 Nadir Pointing Reference Frame Orientation
t = 330;
RnN = get_RnN(t);
N_w_RnN = get_N_w_RnN(t);

% Check Results
% RnN_330 = get_RnN(330); RnN = RnN_330.'; 
% test = RnN(:)';
% test2 = get_N_w_RnN(330).';

%% 5 GMO-Pointing Reference Frame Orientation
t = 330;
RcN = get_RcN(t);
N_w_RcN = get_N_w_RcN(t);

% Check Results
% RcN_330 = get_RcN(330); RcN = RcN_330.'; 
% test = RcN(:)';
% test2 = get_N_w_RcN(330).';

%% 6 Attitude Error Evaluation
% [sigma_BR, omega_BR] = get_attitude_error(sigma_BN, omega_BN, RN, omega_RN);

t = 0;
sigma_BN_0 = [0.3; -0.4; 0.5];
B_w_BN_0 = deg2rad([1; 1.75; -2.2]); % [rad/s]

% Check sun
RN = get_RsN(t); 
omega_RN = get_N_w_RsN(t);
[sun_sigma_BR, sun_omega_BR] = get_attitude_error(sigma_BN_0, B_w_BN_0, RN, omega_RN);

% Check nadir
RN = get_RnN(t); 
omega_RN = get_N_w_RnN(t);
[nadir_sigma_BR, nadir_omega_BR] = get_attitude_error(sigma_BN_0, B_w_BN_0, RN, omega_RN);

% Check GMO
RN = get_RcN(t); 
omega_RN = get_N_w_RcN(t);
[GMO_sigma_BR, GMO_omega_BR] = get_attitude_error(sigma_BN_0, B_w_BN_0, RN, omega_RN);