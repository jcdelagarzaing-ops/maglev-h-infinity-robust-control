% -------------------------------------------------------------------------
% DISEÑO DE CONTROLADOR ROBUSTO H-INFINITO PARA SISTEMA MAGLEV
% -------------------------------------------------------------------------
% VERSIÓN FUSIONADA:
% 1. Parte Lineal: Basada en TU código (x0 = 0.016, W1 original).
% 2. Parte No-Lineal: Implementada correctamente con motor de física (ode45).
% -------------------------------------------------------------------------

%% 1. PARÁMETROS FÍSICOS Y LINEALIZACIÓN (TUS VALORES)
clear; clc; close all;

% Parámetros físicos (Tu configuración)
m  = 0.05;    % Masa (kg)
g  = 9.8;     % Gravedad (m/s^2) - Usando 9.8 como en tu código
R  = 10;      % Resistencia (Ohm)
L  = 0.060;   % Inductancia (H)
kf = 0.0049;  % Constante de fuerza (H*m)
ka = 1;       % Ganancia amplificador

% Punto de equilibrio (Tu valor deseado)
x0 = 0.016;   % 1.6 cm

% Cálculo de Corriente y Voltaje de Equilibrio
% mg = kf * (i/x)^2
i0 = x0 * sqrt((m*g)/kf); 
u0 = R * i0;

fprintf('--- PUNTO DE EQUILIBRIO ---\n');
fprintf('Posición (x0): %.4f m\n', x0);
fprintf('Corriente (i0): %.4f A\n', i0);
fprintf('Voltaje   (u0): %.4f V\n\n', u0);

% Linealización (Derivadas Parciales)
ks = 2 * kf * (i0^2 / x0^3); % Rigidez de posición
ki = 2 * kf * (i0 / x0^2);   % Ganancia de corriente

% Matrices del Modelo Lineal
% OJO: Tu código usa signos específicos, los mantenemos consistentes
% A = [ -R/L, 0, 0; -ki/m, 0, ks/m; 0, 1, 0 ]
A = [ -R/L       0       0    ; 
      -ki/m      0      ks/m  ;
       0         1       0    ];

B = [ ka/L ; 
       0   ; 
       0   ];

C = [ 0 0 1 ]; 
D = 0;

G = ss(A, B, C, D); 


%% 2. DISEÑO H-INFINITO (TUS PONDERACIONES)
s = tf('s');

% Usamos EXACTAMENTE tus ponderaciones para mantener las Gráficas 1 y 2
% W1 original del paper/tu código (sin integrador puro, polo en 1.006)
W1 = (0.89023 * (s + 1.123)) / (s + 1.006); 

W2 = 1e-8; 

W3 = (0.3548 * (s + 49.14)) / (s + 39.03);

fprintf('Calculando controlador H-infinito (mixsyn)...\n');
[K, CL, GAM] = mixsyn(G, W1, W2, W3);

fprintf('Gamma obtenida: %.4f\n\n', GAM);

%% 3. VERIFICACIÓN LINEAL (Gráficas 1 y 2 - Exactamente como quieres)
S = feedback(1, G*K);
T = feedback(G*K, 1);

figure('Name', 'Analisis Lineal');
subplot(2,1,1);
sigma(S, T, 1/W1, 1/W3); grid on;
title('Gráfico 1: Verificación de Criterios (Tu Diseño)');
legend('S', 'T', '1/W1', '1/W3');

subplot(2,1,2);
step(T); grid on;
title('Gráfico 2: Respuesta a Escalón (Lineal)');


%% 4. SIMULACIÓN NO-LINEAL REAL (CORRECCIÓN DE "DEFECTOS")
% Aquí reemplazamos tu simulación lineal "falsa" (step(T_pert))
% por una simulación física real usando ode45.

fprintf('Iniciando Simulación No-Lineal (Robustez Real)...\n');

% Configuración
t_span = [0 2.0]; % 2 segundos de simulación

% Escenario: Rechazo de Perturbación (Fig 6.1)
% El sistema está en equilibrio y de repente la masa aumenta 10%
m_sim = m * 1.1;  % Masa perturbada (+10%)
x_ini = x0;       % Empezamos en el equilibrio

% Vectores iniciales
X_planta_ini = [i0; 0; x_ini]; % [i, v, x]
X_control_ini = zeros(size(K.A, 1), 1);
X0 = [X_planta_ini; X_control_ini];

% Opciones del solver
opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-7);

% Simulamos usando la función de física real
[t, X_sim] = ode45(@(t,x) maglev_physics(t, x, K, x0, u0, m_sim, g, kf, R, L, ka), t_span, X0, opts);

% Resultados
x_res = X_sim(:,3);
i_res = X_sim(:,1);

%% 5. GRAFICACIÓN NO-LINEAL (FIGURAS 6.1 y 6.2 REALES)
figure('Name', 'Resultados No-Lineales (Robustez)');

% Gráfico 4 (Réplica Fig 6.1)
subplot(2,1,1);
plot(t, x_res, 'b', 'LineWidth', 2); hold on;
yline(x0, 'r--', 'Referencia');
grid on;
title('Gráfico 4: Posición con +10% Masa (Simulación Física Real)');
ylabel('Posición (m)'); xlabel('Tiempo (s)');
% Nota: Si W1 no tiene integrador puro, verás un pequeño error estático aquí.
% ¡Eso es normal y correcto físicamente con tus ponderaciones actuales!

% Gráfico 5 (Réplica Fig 6.2)
subplot(2,1,2);
plot(t, i_res, 'k', 'LineWidth', 1.5); hold on;
yline(i0, 'r--', 'Corriente Eq.');
grid on;
title('Gráfico 5: Corriente con +10% Masa');
ylabel('Corriente (A)'); xlabel('Tiempo (s)');


%% ------------------------------------------------------------------------
%% FUNCIÓN DE FÍSICA (MOTOR REAL)
%% ------------------------------------------------------------------------
function dX = maglev_physics(t, X, K, x0, u0, m, g, kf, R, L, ka)
    % Estados
    i = X(1); v = X(2); x = X(3);
    x_ctrl = X(4:end);

    % Controlador (Lineal)
    y_medido = x;
    error = 0 - (y_medido - x0); % Referencia 0 (Delta)
    
    dX_ctrl = K.A * x_ctrl + K.B * error;
    u_delta = K.C * x_ctrl + K.D * error;
    
    % Actuador
    u_total = max(0, u0 + u_delta); % Voltaje positivo

    % Física No-Lineal (Aquí corregimos el defecto anterior)
    x_safe = max(x, 1e-5); 
    Fm = kf * (i / x_safe)^2; % Fuerza real (no linealizada)
    
    % Dinámica
    di_dt = (1/L) * (ka * u_total - R * i);
    dv_dt = g - (Fm / m); % m es la masa perturbada
    dx_dt = v;

    dX = [di_dt; dv_dt; dx_dt; dX_ctrl];
end