
r = 0.017;       % Raza roții [m] (34 mm diametru)
L = 0.080;       % Ecartament [m] (80 mm)
ls = 0.110;      % Distanța de la axa punții la senzor [m] (110 mm)
v_baza = 0.5;    % Viteza liniară de bază [m/s]

% Parametri PID
Kp = 20.0; 
Ki = 0.0;   
Kd = 0.3;

% Setări simulare
dt = 0.01;       % Pasul de eșantionare [s] (similar cu timpul buclei Arduino)
T_sim = 5;       % Timpul total de simulare [s]
N = T_sim / dt;  % Numărul de pași

% Inițializare vectori de stare
X = zeros(1, N);
Y = zeros(1, N);
theta = zeros(1, N);
e = zeros(1, N);

% Condiții inițiale: robotul este deviat de la linie cu 5 cm și înclinat
Y(1) = 0.05; 
theta(1) = 0.1; % Radiani
integral = 0;
eroare_ant = 0;


for i = 1:(N-1)
    Y_senzor = Y(i) + ls * sin(theta(i));
    e(i) = 0 - Y_senzor; % Linia este la Y = 0

    % 2. Algoritmul PID
    integral = integral + e(i) * dt;
    derivata = (e(i) - eroare_ant) / dt;
    corectie = Kp * e(i) + Ki * integral + Kd * derivata;
    eroare_ant = e(i);

    % 3. Saturarea comenzii (echivalentul limitei de 255 PWM)
    corectie = max(min(corectie, 0.5), -0.5);

    % 4. Modelul cinematic
    v_L = v_baza - corectie;
    v_R = v_baza + corectie;

    v = (v_R + v_L) / 2;
    omega = (v_R - v_L) / L;

    % 5. Integrarea numerică Euler
    X(i+1) = X(i) + v * cos(theta(i)) * dt;
    Y(i+1) = Y(i) + v * sin(theta(i)) * dt;
    theta(i+1) = theta(i) + omega * dt;
end

% Vizualizarea rezultatelor
figure;
plot(X, Y, 'b', 'LineWidth', 2); hold on;
yline(0, 'r--', 'Linie de referință', 'LineWidth', 2);
xlabel('Poziția X [m]'); ylabel('Poziția Y [m]');
title('Traiectoria Robotului Line-Follower (Vedere de sus)');
grid on; axis equal;