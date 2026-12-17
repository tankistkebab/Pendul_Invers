
clear;
clc;
close all;


%% Parametri fizici

M = 0.150;       % Masa estimata carucior [kg]

%% Geometria pendulului

L = 0.300;       % Lungimea totala [m]
w = 0.020;       % Latimea [m]
h = 0.002;       % Grosimea [m]
d = 0.005;       % Distanta ax - capatul barei [m]

rho = 2700;      % Densitate aluminiu [kg/m^3]
g = 9.81;

%% Calculul masei

m_bara = rho*L*w*h;

m_ax = 0.008;    % Masa estimata surub, piulite,
                 % saibe si magnet care se rotesc

m = m_bara + m_ax;

%% Centrul de masa

l_bara = L/2 - d;

l = (m_bara*l_bara)/m;

%% Momentul de inertie - teorema Steiner

J_cm = m_bara*(L^2 + w^2)/12;

J = J_cm + m_bara*l_bara^2;

%% Lungimea dinamica echivalenta

Leq = J/(m*l);


%% Conditii initiale

x0 = 0;
x_dot0 = 0;

theta0 = deg2rad(5);
theta_dot0 = 0;

%% Perioade de esantionare

Ts_angle = 0.005;
Ts_position = 0.020;

%% Regulator PID unghi

wn = 12;          % Pulsatia naturala [rad/s]
zeta = 1;         % Factorul de amortizare

Kp_angle = g + Leq*wn^2;
Ki_angle = 0;
Kd_angle = 2*zeta*wn*Leq;

a_max = 6;        % Acceleratia maxima [m/s^2]
theta_ref = 0;    % Unghiul de referinta [rad]

%% Regulator PD pozitie

Kp_pos = 0.08551;
Ki_pos = 0;
Kd_pos = 0.14751;

x_ref = 0;

theta_ref_max = deg2rad(3);

%% Parametri senzor AS5600

encoder_bits = 12;
encoder_counts = 2^encoder_bits;

theta_resolution = 2*pi/encoder_counts;

%% Filtru trece-jos pentru viteza unghiulara

tau_filter = 0.020;

alpha = 1 - exp(-Ts_angle/tau_filter);

num_filter = [alpha 0];
den_filter = [1 -(1-alpha)];


%% Model aproximativ motor stepper

tau_motor = 0.020;    % Constanta de timp estimata [s]

v_max = 0.40;         % Viteza liniara maxima [m/s]
a_motor_max = 6;      % Acceleratia maxima [m/s^2]

%% Parametri motor stepper si transmisie

motor_steps = 200;
microsteps = 16;

belt_pitch = 0.002;    % Pas curea GT2 [m]
pulley_teeth = 20;

distance_per_rev = belt_pitch*pulley_teeth;

rpm_resolution = 30000/(microsteps*motor_steps);

v_resolution = rpm_resolution*distance_per_rev/60;

%% Encoder motor MT6816

motor_encoder_bits = 14;
motor_encoder_counts = 2^motor_encoder_bits;

x_resolution = distance_per_rev/motor_encoder_counts;

%% Intarziere comunicatie UART

T_uart = 0.015;    % Intarziere de 15 ms