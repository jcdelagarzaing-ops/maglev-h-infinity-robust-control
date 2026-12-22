% =========================================================================
%       DISEÑO DE CONTROLADOR ROBUSTO H-INFINITO PARA SISTEMA MAGLEV
% =========================================================================
% DESCRIPCIÓN:
% Este script diseña un controlador robusto para estabilizar una bola
% magnética y simula su respuesta física ante perturbaciones de carga.
%
% CARACTERÍSTICAS:
% 1. Diseño H-infinito con Acción Integral (Error cero).
% 2. Simulación No-Lineal completa (Física real).
% 3. Perturbación Programable (Golpe de masa en tiempo t específico).
% =========================================================================

%% 1. CONFIGURACIÓN DE TIEMPOS Y PARÁMETROS FÍSICOS
clear; clc; close all;

% --- VARIABLES DE TIEMPO INDEPENDIENTES---
T_simulacion    = 5.0; % [s] Duración TOTAL de la simulación (para ver estabilidad a largo plazo).
T_visualizacion = 2.0; % [s] Zoom en la gráfica (hasta qué segundo ver).
T_perturbacion  = 0.5; % [s] Momento exacto donde ocurre el "GOLPE" (+10% masa).

% --- Parámetros Físicos del Maglev ---
m  = 0.05;    % Masa nominal de la bola [kg]
g  = 9.8;     % Gravedad [m/s^2]
R  = 10;      % Resistencia de la bobina [Ohm]
L  = 0.060;   % Inductancia de la bobina [H]
kf = 0.0049;  % Constante de fuerza magnética [N*m^2/A^2]
ka = 1;       % Ganancia del amplificador [V/V]

% --- Punto de Equilibrio (Diseño) ---
x0 = 0.006;   % Posición deseada: 6 mm [m] (Punto rígido del paper)

% Cálculo de condiciones de equilibrio (Fuerza Mag = Peso)
i0 = x0 * sqrt((m*g)/kf); % Corriente necesaria para sostener m [A]
u0 = R * i0;              % Voltaje necesario para mantener i0 [V]

fprintf('--- PUNTO DE OPERACIÓN ---\n');
fprintf('Posición: %.4f m | Corriente: %.4f A\n\n', x0, i0);


%% 2. LINEALIZACIÓN Y MODELO G(s)
% Convertimos las ecuaciones no-lineales en matrices A,B,C,D
% usando Series de Taylor alrededor de (x0, i0).

ks = 2 * kf * (i0^2 / x0^3); % Rigidez de Posición (dF/dx)
ki = 2 * kf * (i0 / x0^2);   % Ganancia de Corriente (dF/di)

% Matrices de Espacio de Estados
A = [ -R/L       0       0    ;  % Dinámica Eléctrica
      -ki/m      0      ks/m  ;  % Dinámica Mecánica
       0         1       0    ]; % Cinemática (v = dx/dt)
       
B = [ ka/L ; 0 ; 0 ];        % Entrada (Voltaje)
C = [ 0 0 1 ];               % Salida (Posición)
D = 0;

G = ss(A, B, C, D); % Planta Lineal


%% 3. SÍNTESIS DEL CONTROLADOR H-INFINITO
% Usamos 'mixsyn' para crear un controlador K que sea robusto.

s = tf('s');

% --- Funciones de Ponderación (Weights) ---
% W1: Rendimiento. El polo en 1e-6 fuerza al sistema a tener ganancia 
%     infinita en DC, eliminando el error de estado estacionario.
W1 = (0.89023 * (s + 1.123)) / (s + 1e-6); 

% W2: Esfuerzo. Penaliza voltajes absurdamente altos.
W2 = 1e-8; 

% W3: Robustez. Rechaza ruido de alta frecuencia e incertidumbre.
W3 = (0.3548 * (s + 49.14)) / (s + 39.03);

fprintf('Calculando controlador K(s)...\n');
[K, CL, GAM] = mixsyn(G, W1, W2, W3);
fprintf('Gamma (Índice de desempeño): %.4f\n', GAM);


%% 4. ANÁLISIS LINEAL (VERIFICACIÓN)
% Antes de simular física real, verificamos la teoría matemática.

S = feedback(1, G*K); % Función de Sensibilidad
T = feedback(G*K, 1); % Sensibilidad Complementaria

figure('Name', 'Validación del Diseño', 'Color', 'w');

% Gráfico de Bode (Criterios H-infinito)
subplot(2,1,1);
sigma(S, 'b', T, 'r', 1/W1, 'g--', 1/W3, 'm--'); grid on;
title('Diagrama de Valores Singulares (Sigma)');
legend('S (Error)', 'T (Robustez)', 'Límite W1', 'Límite W3');

% Respuesta a Escalón Ideal
subplot(2,1,2);
step(T); grid on;
title('Respuesta a Escalón Ideal (Sin perturbaciones)');


%% 5. SIMULACIÓN NO-LINEAL (EL MOTOR FÍSICO)
% Aquí probamos el controlador contra la realidad (ecuaciones no lineales)
% y aplicamos el "Golpe" de masa en el tiempo T_perturbacion.

fprintf('\nIniciando Simulación No-Lineal...\n');

% Condiciones Iniciales: [Corriente_eq, Velocidad_0, Posición_eq]
% Se añaden ceros para los estados internos del controlador.
X0 = [i0; 0; x0; zeros(size(K.A,1),1)];

% Configuración del Solver (Alta precisión requerida para Maglev)
opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-7);

% Ejecución de la simulación
% Pasamos T_perturbacion como parámetro a la función física
[t, X_sim] = ode45(@(t,x) fisica_maglev_con_golpe(t, x, K, x0, u0, m, g, kf, R, L, ka, T_perturbacion), ...
                   [0 T_simulacion], X0, opts);

% Extracción de variables de interés
i_res = X_sim(:,1); % Corriente real
x_res = X_sim(:,3); % Posición real


%% 6. VISUALIZACIÓN DE RESULTADOS FÍSICOS
figure('Name', 'Simulación No-Lineal: Golpe de Masa', 'Color', 'w');

% --- Gráfica de Posición ---
subplot(2,1,1);
plot(t, x_res, 'b', 'LineWidth', 2); hold on;
yline(x0, 'r--', 'Referencia', 'LineWidth', 1.5);
xline(T_perturbacion, 'k:', 'GOLPE (+10% Masa)', 'LineWidth', 1.5); % Marca el evento
grid on; grid minor;
xlim([0 T_visualizacion]); % Usamos tu variable para "Zoom"
title(['Respuesta de Posición (Golpe en t=' num2str(T_perturbacion) 's)']);
ylabel('Posición Absoluta [m]'); 
xlabel('Tiempo [s]');

% --- Gráfica de Corriente ---
subplot(2,1,2);
plot(t, i_res, 'k', 'LineWidth', 2); hold on;
yline(i0, 'g--', 'Nominal', 'LineWidth', 1.5);
xline(T_perturbacion, 'k:', 'GOLPE', 'LineWidth', 1.5);
grid on; grid minor;
xlim([0 T_visualizacion]); % Usamos tu variable para "Zoom"
title('Esfuerzo de Control (Corriente)');
ylabel('Corriente [A]'); 
xlabel('Tiempo [s]');


%% ========================================================================
%% FUNCIÓN AUXILIAR: FÍSICA NO-LINEAL DEL SISTEMA
%% ========================================================================
function dX = fisica_maglev_con_golpe(t, X, K, x0, u0, m_nom, g, kf, R, L, ka, t_golpe)
    % Esta función representa la realidad física del Maglev.
    % Incluye no-linealidades (1/x^2) y la perturbación de masa programada.

    % 1. Desempaquetado de Estados
    i = X(1);      % Corriente
    v = X(2);      % Velocidad
    x = X(3);      % Posición
    x_ctrl = X(4:end); % Estados del Controlador

    % 2. Lógica de la Perturbación (El "Golpe")
    if t >= t_golpe
        m_real = m_nom * 1.1; % Después de t_golpe, la masa aumenta 10%
    else
        m_real = m_nom;       % Antes, masa normal
    end

    % 3. Cálculo del Controlador H-infinito
    % El controlador "ve" el error respecto a la referencia x0
    error = x0 - x; 
    
    % Ecuaciones de estado del controlador lineal (K)
    dX_ctrl   = K.A * x_ctrl + K.B * error;
    u_control = K.C * x_ctrl + K.D * error;
    
    % 4. Actuador (Amplificador)
    u_total = u0 + u_control;  % Voltaje Bias + Acción de Control
    u_total = max(0, u_total); % Saturación física (No voltaje negativo)

    % 5. Dinámica Real (Ecuaciones Diferenciales)
    x_safe = max(x, 1e-5); % Protección contra división por cero
    
    % Fuerza Magnética No-Lineal: Fm = k * (i/x)^2
    Fm = kf * (i / x_safe)^2; 
    
    % Ecuación Eléctrica: V = Ri + L(di/dt)
    di_dt = (1/L) * (ka * u_total - R * i);
    
    % Ecuación Mecánica: F = ma -> a = (mg - Fm)/m
    % Aquí usamos m_real, que cambia en el momento del golpe.
    dv_dt = g - (Fm / m_real); 
    
    % Ecuación Cinemática
    dx_dt = v;

    % Retorno de derivadas
    dX = [di_dt; dv_dt; dx_dt; dX_ctrl];
end

