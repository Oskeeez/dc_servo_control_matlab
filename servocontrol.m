%% initialisation
clear; close all; clc;

%% Defining Km and Alpha from previous report
Km = 6.334190914029678;
Alpha = 5.130288359264891;
%% Task 1: Modelling system
% Open loop transfer function
s = tf('s');
G = Km / (s * (s + Alpha));

t = 0:0.01:2;    % 0 to 2 seconds
[y, t_out] = step(G, t);

figure
plot(t_out, y, 'LineWidth', 1.5)
title('Unit Step Response of Open-Loop Servo System (Indicative 2s Duration)')
xlabel('Time (s)')
ylabel('Output \theta(t)')
grid on
%% 1.5 - Closed Loop System Representation and Step Response (K = 1)
K = 1;  % controller gain

% Closed-loop transfer function with unity negative feedback
T = feedback(K*G, 1);  % equivalent to T(s) = K*G / (1 + K*G)

% Plot unit step response
figure('Color','w')
step(T)
title('Unit Step Response of Closed-Loop System (K = 1)')
xlabel('Time (s)')
ylabel('\theta(t)')
grid on

% Cutting off unnecessary plot area to better show transience at beginning
xlim([0 5])

%% Now with updated K value
K = 2.183;  % designed controller gain

% Redoing transfer funnction setup to update gain
s = tf('s');
G = Km / (s*(s + Alpha));
T = feedback(K*G, 1); 

% Plot unit step response
figure('Color','w')
step(T)
title('Unit Step Response of Closed-Loop System (K = 2.183)')
xlabel('Time (s)')
ylabel('\theta(t)')
grid on

xlim([0 5])

%% Testing the upper and lower k values

% Defining Km and Alpha from previous report
Km = 6.334190914029678;
Alpha = 5.130288359264891;

% Redoing transfer funnction setup to update gain
s = tf('s');
G = Km / (s*(s + Alpha));

% Define K values
K_small = 0.2183;      % overdamped
K_design = 2.183;      % designed K
K_large = 4.366;       % underdamped

% Closed-loop systems
T_small = feedback(K_small*G, 1);
T_design = feedback(K_design*G, 1);
T_large = feedback(K_large*G, 1);

% Plotting the responses on same graph 
figure('Color','w');
hold on
[h1, t1] = step(T_small);
[h2, t2] = step(T_design);
[h3, t3] = step(T_large);

plot(t1, h1, 'r', 'LineWidth', 1.2)
plot(t2, h2, 'g', 'LineWidth', 1.2)
plot(t3, h3, 'b', 'LineWidth', 1.2)

legend('K = 0.2183 (Overdamped)', 'K = 2.183 (Designed Gain)', 'K = 4.366 (Underdamped)', 'Location','best')
title('Unit Step Response of Closed-Loop System for Various K Values')
xlabel('Time (s)')
ylabel('\theta(t)')
grid on
xlim([0 20])

%% Checking locus
clear; close all; clc;

% Given parameters
Km = 6.334190914029678;
Alpha = 5.130288359264891;
beta = 10*Alpha;  % Fast extra pole case
s = tf('s');

% Open-loop system with extra fast pole
G = (Km * beta) / (s * (s + Alpha) * (s + beta));

% Root locus
figure('Color','w');
rlocus(G)
title('Root Locus of G(s) with Extra Fast Pole (\beta = 10\alpha)')
xlabel('Real Axis')
ylabel('Imaginary Axis')
grid on

% Overlay damping ratio line for 5% overshoot
zeta = 0.69;
sgrid(zeta, [])

% Optional: click to find K at desired damping
% [K, poles] = rlocfind(G)

%% Checking fast locus 

clear; close all; clc;

% Given parameters
Km = 6.334190914029678;
Alpha = 5.130288359264891;
beta = 2*Alpha;  % Fast extra pole case
s = tf('s');

% Open-loop system with extra fast pole
G = (Km * beta) / (s * (s + Alpha) * (s + beta));

% Root locus
figure('Color','w');
rlocus(G)
title('Root Locus of G(s) with Extra Fast Pole (\beta = 10\alpha)')
xlabel('Real Axis')
ylabel('Imaginary Axis')
grid on

% Overlay damping ratio line for 5% overshoot
zeta = 0.69;
sgrid(zeta, [])

% Optional: click to find K at desired damping
% [K, poles] = rlocfind(G)

%% Task 3 fast pole

clear; close all; clc;

Km = 6.334190914029678;
Alpha = 5.130288359264891;
beta = 10*Alpha;
s = tf('s');

G = (Km * beta) / (s * (s + Alpha) * (s + beta));

Kfo = 1.95;

Tfo = feedback(Kfo * G, 1);

figure('Color','w');
step(Tfo);
title('Unit Step Response of Closed-Loop System - Fast Extra Pole (K = 1.95)');
xlabel('Time (s)');
ylabel('\theta(t)');
grid on;
xlim([0 5]);

%% Slow Pole

clear; close all; clc;

Km = 6.334190914029678;
Alpha = 5.130288359264891;
beta = 2*Alpha;
s = tf('s');

G = (Km * beta) / (s * (s + Alpha) * (s + beta));

Kso = 1.38;

Tfo = feedback(Kso * G, 1);

figure('Color','w');
step(Tfo);
title('Unit Step Response of Closed-Loop System - Slow Pole (K = 1.38)');
xlabel('Time (s)');
ylabel('\theta(t)');
grid on;
xlim([0 5]);


%% Mismatch cases
clear; close all; clc;

Km = 6.334190914029678;
Alpha = 5.130288359264891;
beta_fast = 10*Alpha;
beta_slow = 2*Alpha;
s = tf('s');

KTask1 = 2.183;
Kfo    = 1.95;
Kso    = 1.38;

G_base = Km / (s*(s + Alpha));
G_fast = (Km * beta_fast) / (s*(s + Alpha)*(s + beta_fast));
G_slow = (Km * beta_slow) / (s*(s + Alpha)*(s + beta_slow));

function plotStep(T, appliedSystem, gainName)
    info = stepinfo(T);
    PO = info.Overshoot;
    figure('Color','w');
    step(T);
    grid on;
    title(sprintf('Unit Step Response of %s with Gain %s\nPercent Overshoot: %.2f%%', ...
        appliedSystem, gainName, PO));
    xlabel('Time (s)');
    ylabel('\theta(t)');
    xlim([0 5]);
end

% 6 mismatch cases
plotStep(feedback(KTask1*G_fast,1), 'Fast Pole System', 'KTask1');
plotStep(feedback(KTask1*G_slow,1), 'Slow Pole System', 'KTask1');

plotStep(feedback(Kfo*G_base,1), 'Base System', 'Kfo');
plotStep(feedback(Kfo*G_slow,1), 'Slow Pole System', 'Kfo');

plotStep(feedback(Kso*G_base,1), 'Base System', 'Kso');
plotStep(feedback(Kso*G_fast,1), 'Fast Pole System', 'Kso');

%% Part 4
clear; clc; close all;

Km = 6.334190914029678;
Alpha = 5.130288359264891;

s = tf('s');
G = Km / (s*(s + Alpha)); % Task 1 open-loop system

% Initial guess for compensator
%Zc = 7.2;     % zero (will move left of -Alpha)
%Pc = 2*Alpha;     % pole (must be to the right of -Zc, e.g. -5 < -1)
Zc = Alpha;     % zero (will move left of -Alpha)
Pc = 10;     % pole (must be to the right of -Zc, e.g. -5 < -1)

% Compensated open-loop
G_comp = G * (s + Zc) / (s + Pc);

% Root locus for graphical design
figure('Color','w');
rlocus(G_comp)
sgrid(0.69, []) % same damping ratio
title('Root Locus for Lead Compensator Design');
xlabel('Real Axis'); ylabel('Imag Axis'); grid on;

% I had a settling time of 2 seconds before so now i want 1
%% Step response
clear; clc; close all;

% System parameters
Km = 6.334190914029678;
Alpha = 5.130288359264891;

% Open-loop system
s = tf('s');
G = Km / (s*(s + Alpha)); 

% Compensator Variables
Zc = Alpha;   
Pc = 10;        

% Compensated open-loop transfer function
G_comp = G * (s + Zc) / (s + Pc);

Klead =  8.1792;

% Closed-loop system
G_cl = feedback(Klead*G_comp, 1);

% Step response
figure('Color','w');
step(G_cl)
grid on
title('Unit Step Response of System With Compensator')
xlabel('Time (s)')
ylabel('\theta(t)');

