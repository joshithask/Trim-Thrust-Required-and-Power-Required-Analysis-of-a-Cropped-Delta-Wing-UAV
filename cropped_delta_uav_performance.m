%% ========================================================================
%  Trim, Thrust Required and Power Required Analysis
%  Cropped Delta Wing UAV - Steady Level Flight
%  ------------------------------------------------------------------------
%  Phase 1: Model (alpha sweep, trim, CL, V, CD, Tr, Pr)
%  Phase 2: Performance metrics (CL/CD, CL^1.5/CD)
%  Phase 3: Plots
%  ========================================================================
clear; clc; close all;

%% ------------------------- 1. GIVEN DATA --------------------------------
% Geometry
Cr = 0.9;       % root chord [m]
Ct = 0.15;      % tip chord  [m]
b  = 1.5;       % span       [m]
e  = 0.89;      % Oswald efficiency factor

% Aerodynamic coefficients
CD0   = 0.03;
Cm0   = 0.01;
CL0   = 0;      % NOT given in the sheet -> assumed zero (change if needed)
CLa   = 2.92;   % per rad
CLde  = 0.265;  % per rad
Cma   = -0.292; % per rad
Cmde  = -0.4;   % per rad

% Flight conditions
m   = 3.5;      % mass [kg]
rho = 1.225;    % air density [kg/m^3]
g   = 10;       % gravity [m/s^2]
W   = m*g;      % weight [N]

% Numerical settings
alpha_deg = 0:0.5:12;      % angle-of-attack sweep [deg]
CL_min    = 0.05;          % CL below this -> V unrealistically large; point flagged

%% ------------------------- 2. PREPROCESSING -----------------------------
lambda = Ct/Cr;                  % taper ratio
S      = (b/2)*Cr*(1 + lambda);  % planform area [m^2]
AR     = b^2/S;                  % aspect ratio
k      = 1/(pi*e*AR);            % induced drag factor

fprintf('--- Geometry ---\n');
fprintf('Taper ratio  lambda = %.4f\n', lambda);
fprintf('Planform area   S   = %.4f m^2\n', S);
fprintf('Aspect ratio   AR   = %.4f\n', AR);
fprintf('Induced drag    k   = %.4f\n', k);
fprintf('Weight          W   = %.2f N\n\n', W);

%% ------------------------- 3. MAIN LOOP ---------------------------------
alpha = deg2rad(alpha_deg);      % [rad]
N     = numel(alpha);

de_trim = zeros(1,N);  % trim elevator deflection [rad]
CL      = zeros(1,N);
V       = nan(1,N);    % flight velocity [m/s]
CD      = zeros(1,N);
Tr      = nan(1,N);    % thrust required [N]
Pr      = nan(1,N);    % power required [W]
L_D     = nan(1,N);    % CL/CD
E_par   = nan(1,N);    % CL^(3/2)/CD
valid   = false(1,N);  % flag for physically usable points

for i = 1:N
    % (a) Trim: Cm = Cm0 + Cma*alpha + Cmde*de = 0
    de_trim(i) = -(Cm0 + Cma*alpha(i))/Cmde;

    % (b) Lift coefficient at trim
    CL(i) = CL0 + CLa*alpha(i) + CLde*de_trim(i);

    % (c) Velocity from L = W = 0.5*rho*V^2*S*CL  (needs CL > 0)
    if CL(i) > 0
        V(i) = sqrt(2*W/(rho*S*CL(i)));
    else
        continue;   % no level-flight solution
    end

    % (d) Drag coefficient (parabolic polar)
    CD(i) = CD0 + k*CL(i)^2;

    % (e) Thrust required: Tr = D
    Tr(i) = 0.5*rho*V(i)^2*S*CD(i);

    % (f) Power required
    Pr(i) = Tr(i)*V(i);

    % Performance metrics
    L_D(i)   = CL(i)/CD(i);
    E_par(i) = CL(i)^1.5/CD(i);

    valid(i) = CL(i) >= CL_min;
end

%% ------------------------- 4. VERIFICATION ------------------------------
idx = ~isnan(V);
L_check  = 0.5*rho.*V(idx).^2*S.*CL(idx);
fprintf('Max |L - W| over all points = %.3e N (should be ~0)\n', max(abs(L_check - W)));
fprintf('Max |Tr - W*CD/CL|          = %.3e N (should be ~0)\n\n', ...
        max(abs(Tr(idx) - W*CD(idx)./CL(idx))));

%% ------------------------- 5. RESULTS TABLE -----------------------------
de_deg = rad2deg(de_trim);
T = table(alpha_deg(:), de_deg(:), CL(:), V(:), CD(:), Tr(:), Pr(:), ...
          L_D(:), E_par(:), valid(:), ...
    'VariableNames', {'alpha_deg','de_trim_deg','CL','V_mps','CD', ...
                      'Tr_N','Pr_W','CL_CD','CL15_CD','Usable'});
disp(T);
writetable(T, 'uav_performance_results.csv');

%% ------------------------- 6. KEY PERFORMANCE POINTS --------------------
% Only consider points with a usable CL
[LDmax, iLD] = max(L_D.*nan2one(valid));
[Emax,  iE ] = max(E_par.*nan2one(valid));
[Trmin, iT ] = min(Tr + ~valid.*1e9);
[Prmin, iP ] = min(Pr + ~valid.*1e9);

fprintf('\n--- Key performance points (usable range) ---\n');
fprintf('Max CL/CD       = %.3f at alpha = %.1f deg, V = %.2f m/s, Tr = %.2f N\n', ...
        LDmax, alpha_deg(iLD), V(iLD), Tr(iLD));
fprintf('Max CL^1.5/CD   = %.3f at alpha = %.1f deg, V = %.2f m/s, Pr = %.2f W\n', ...
        Emax, alpha_deg(iE), V(iE), Pr(iE));
fprintf('Min Tr          = %.2f N at alpha = %.1f deg, V = %.2f m/s\n', ...
        Trmin, alpha_deg(iT), V(iT));
fprintf('Min Pr          = %.2f W at alpha = %.1f deg, V = %.2f m/s\n', ...
        Prmin, alpha_deg(iP), V(iP));

%% ------------------------- 7. PLOTS -------------------------------------
% Only usable points are plotted (CL >= CL_min); alpha = 0 deg is excluded
% because CL ~ 0 gives an unrealistically high V.
a  = alpha_deg(valid);
Vp = V(valid);

% 1. Trim angle of attack vs velocity
figure; plot(Vp, a, 'b-o', 'LineWidth', 1.5); grid on;
xlabel('Flight velocity V (m/s)'); ylabel('Trim angle of attack \alpha (deg)');
title('Trim Angle of Attack vs Velocity');

% 2. Trim elevator deflection vs alpha
figure; plot(a, de_deg(valid), 'r-o', 'LineWidth', 1.5); grid on;
xlabel('Angle of attack \alpha (deg)'); ylabel('Trim elevator deflection \delta_e (deg)');
title('Trim Elevator Deflection vs Angle of Attack');

% 3. Lift coefficient vs alpha
figure; plot(a, CL(valid), 'k-o', 'LineWidth', 1.5); grid on;
xlabel('Angle of attack \alpha (deg)'); ylabel('Lift coefficient C_L');
title('Lift Coefficient vs Angle of Attack');

% 4. Drag coefficient vs alpha
figure; plot(a, CD(valid), 'm-o', 'LineWidth', 1.5); grid on;
xlabel('Angle of attack \alpha (deg)'); ylabel('Drag coefficient C_D');
title('Drag Coefficient vs Angle of Attack');

% 5. Thrust required vs velocity
figure; plot(Vp, Tr(valid), 'b-o', 'LineWidth', 1.5); hold on;
plot(V(iT), Tr(iT), 'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r'); grid on;
xlabel('Flight velocity V (m/s)'); ylabel('Thrust required T_r (N)');
title('Thrust Required vs Velocity'); legend('T_r', 'Minimum T_r');

% 6. Power required vs velocity
figure; plot(Vp, Pr(valid), 'r-o', 'LineWidth', 1.5); hold on;
plot(V(iP), Pr(iP), 'bp', 'MarkerSize', 12, 'MarkerFaceColor', 'b'); grid on;
xlabel('Flight velocity V (m/s)'); ylabel('Power required P_r (W)');
title('Power Required vs Velocity'); legend('P_r', 'Minimum P_r');

% 7. CL/CD vs alpha
figure; plot(a, L_D(valid), 'g-o', 'LineWidth', 1.5); hold on;
plot(alpha_deg(iLD), LDmax, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'k'); grid on;
xlabel('Angle of attack \alpha (deg)'); ylabel('C_L / C_D');
title('Lift-to-Drag Ratio vs Angle of Attack'); legend('C_L/C_D', 'Maximum');

% 8. CL^1.5/CD vs alpha
figure; plot(a, E_par(valid), 'c-o', 'LineWidth', 1.5); hold on;
plot(alpha_deg(iE), Emax, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'k'); grid on;
xlabel('Angle of attack \alpha (deg)'); ylabel('C_L^{3/2} / C_D');
title('Endurance Parameter vs Angle of Attack'); legend('C_L^{3/2}/C_D', 'Maximum');

%% ------------------------- LOCAL FUNCTION -------------------------------
function out = nan2one(mask)
% Returns 1 where mask is true and 0 elsewhere (used to ignore unusable points)
    out = double(mask);
end
