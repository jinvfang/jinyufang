%% EC417 Project
% December 10, 2026
% Roxy Denenberg, Jinyu Fang, Wilfred Iheukwu, Jiaxing Wang
% 5-Bus DC Power Flow & Reduced State-Space Simulation (x_dot = A_r*x + B_r*u)
% for modeling a 5-bus network with a battery energy storage system (BESS)
% for frequency support.
% This script is created with the assistance of Google Antigravity.
clear; clc; close all;

%% Shared Parameters & Model
V1     = 240e3;
S_base = 100e6;
f0     = 50;
w0     = 2 * pi * f0;
Zb     = V1^2 / S_base;

% Droop law: D = (S_rated/S_base) / (droop_p * w0); LPF inertia: M = D / (2*pi*f_c)
D2 = (200e6 / S_base) / (0.05 * w0);  M2 = D2 / (2 * pi * 50);     % Bus 2 GFM: 5% droop, 50 Hz LPF
D4 = 5.0;  R4 = 10.0;  M4 = 0.01;     tau4 = 0.01;                  % Bus 4 Grid: stiff & fast
D5 = (200e6 / S_base) / (0.01 * w0);  M5 = 1e-3;  eta5 = 1;         % Bus 5 BESS: 2% droop, fast inverter
p  = [M2, D2, M4, D4, R4, tau4, M5, D5, eta5];

TL     = [20, 40, 60, 80, 100];                                         % TL1(1-4), TL2(1-5), TL3(2-5), TL4(1-3), TL5(2-3)
L_seq  = [0.9337e-3, 1.50e-3, 0.9337e-3, 0.9337e-3, 0.9337e-3];         % H/km (H/mi for TL2 in v5.tse)
B0     = Zb ./ (w0 * L_seq .* TL);                                      % [B14, B15, B25, B13, B23]
E_nom5 = 860 * 5000 * 3600 / S_base;                                    % 4.3 MWh in pu*s
SoC0   = 0.80;                                                          % Initial SoC (80%)

% Shared input vectors: u = [Pl1, Pl2, Pl3, Pgfm2_r, Pgfm5_r, Pm4_r] (pu)
u_pre = [0.00, 0.00, 0.00, 0.30,  0.00, -0.30];     % t < 0.7s: GFM 30 MW, Grid -30 MW
u_on  = [0.45, 0.72, 0.54, 0.30,  0.00,  1.41];     % 0.7s: 171 MW loads on, Grid 141 MW
u_35  = [0.45, 0.90, 0.54, 0.30,  0.00,  1.59];     % 3.5s: Load 2 +18 MW, Grid 159 MW
t_end = 5.0; % run simulation for 5 seconds


%% Case 0: Base Case
u_pls = [0.45, 0.72, 0.54, 0.30, -0.06,  1.41];     % 2.0s: BESS switching pulse (~-6 MW)

[t, x, P2, P4, P5] = sim_case( ...
    [0, 0.7, 2.0, 2.1, 3.5, t_end], ...
    [u_pre; u_on; u_pls; u_on; u_35], ...
    repmat({B0}, 1, 5), E_nom5, SoC0, p, S_base, []);
plot_case('Base Case', t, x, P2, P4, P5, f0);


%% Case 1a / 2a: Blackout + BESS
u_bo1 = [0.45, 0.72, 0.54, 0.30, 0, 0];
u_bo2 = [0.45, 0.90, 0.54, 0.30, 0, 0];
B_no4 = B0 .* [0, 1, 1, 1, 1];

[t, x, P2, P4, P5] = sim_case( ...
    [0, 0.7, 2.0, 3.5, t_end], ...
    [u_pre; u_on; u_bo1; u_bo2], ...
    {B0, B0, B_no4, B_no4}, E_nom5, SoC0, p, S_base, []);
plot_case('Case 1a/2a: Blackout + BESS', t, x, P2, P4, P5, f0);


%% Case 1b: Blackout, No BESS
B_no5  = B0 .* [1, 0, 0, 1, 1];
B_no45 = B0 .* [0, 0, 0, 1, 1];

[t, x, P2, P4, P5] = sim_case( ...
    [0, 0.7, 2.0, 3.5, t_end], ...
    [u_pre; u_on; u_bo1; u_bo2], ...
    {B_no5, B_no5, B_no45, B_no45}, E_nom5, SoC0, p, S_base, []);
plot_case('Case 1b: Blackout, No BESS', t, x, P2, P4, P5, f0);


%% Case 1c: Blackout + 250 Ah BESS
E_250 = 860 * 250 * 3600 / S_base;

[t, x, P2, P4, P5] = sim_case( ...
    [0, 0.7, 2.0, 3.5, t_end], ...
    [u_pre; u_on; u_bo1; u_bo2], ...
    {B0, B0, B_no4, B_no4}, E_250, 0.50, p, S_base, 0.10); % 50% initial SoC, 10% cutoff
plot_case('Case 1c: Blackout + 250 Ah BESS', t, x, P2, P4, P5, f0);


%% Case 3: Frequency Event (-0.5 Hz at 3.5-4.9 s)
u_dip    = u_35;
u_dip(6) = u_35(6) - (D4 + R4) * pi;

[t, x, P2, P4, P5] = sim_case( ...
    [0, 0.7, 3.5, 4.9, t_end], ...
    [u_pre; u_on; u_dip; u_35], ...
    repmat({B0}, 1, 4), E_nom5, SoC0, p, S_base, []);
plot_case('Case 3: Frequency Event (-0.5 Hz)', t, x, P2, P4, P5, f0);


%% Case 4: Peak Shaving (55 MW Import Cap)
[Bred, g, Ar, Br] = build_ss(B0, E_nom5, p);
[t1, x1, P2a, P4a, P5a] = sim_case([0, 0.7, 2.0], [u_pre; u_on], {B0, B0}, E_nom5, SoC0, p, S_base, []);

ki  = 5.0;
cap = 0.55;
z0  = [x1(end, :)'; 2.0];    % Pre-charged 2.0 pu (200 MW) PID windup at 2.0s
u_c1 = [0.45; 0.72; 0.54; 0.30; 0; cap];
u_c2 = [0.45; 0.90; 0.54; 0.30; 0; cap];

[t2, z2] = ode45(@(~, z) cap_rhs(z, u_c1, Ar, Br, Bred, g, ki, cap), [2.0, 3.5],   z0);
[t3, z3] = ode45(@(~, z) cap_rhs(z, u_c2, Ar, Br, Bred, g, ki, cap), [3.5, t_end], z2(end, :)');

[P2b, P4b, P5b] = calc_p(z2(:, 1:7), repmat(u_c1', length(t2), 1), Bred, g, S_base);
[P2c, P4c, P5c] = calc_p(z3(:, 1:7), repmat(u_c2', length(t3), 1), Bred, g, S_base);

t  = [t1;  t2(2:end);       t3(2:end)];
x  = [x1;  z2(2:end, 1:7);  z3(2:end, 1:7)];
P2 = [P2a; P2b(2:end);      P2c(2:end)];
P4 = [P4a; P4b(2:end);      P4c(2:end)];
P5 = [P5a; P5b(2:end);      P5c(2:end)];
plot_case('Case 4: Peak Shaving (55 MW Cap)', t, x, P2, P4, P5, f0);


%% Shared Helpers
function [Bred, g, Ar, Br] = build_ss(B, Enom5, p)
    [M2, D2, M4, D4, R4, tau4, M5, D5, eta5] = deal(p(1), p(2), p(3), p(4), p(5), p(6), p(7), p(8), p(9));
    [B14, B15, B25, B13, B23] = deal(B(1), B(2), B(3), B(4), B(5));

    % Kron reduction eliminating load buses 1 and 3
    Dlt = (B14 + B13 + B15) * (B13 + B23) - B13^2;

    Bred = [
        B25 + B23 - B23^2 * (B14 + B13 + B15) / Dlt,   -B23 * B13 * B14 / Dlt,                     -B25 - B23 * B13 * B15 / Dlt;
       -B14 * B13 * B23 / Dlt,                          B14 - B14^2 * (B13 + B23) / Dlt,           -B14 * B15 * (B13 + B23) / Dlt;
       -B25 - B15 * B13 * B23 / Dlt,                   -B15 * B14 * (B13 + B23) / Dlt,              B15 + B25 - B15^2 * (B13 + B23) / Dlt
    ];

    g = [
        B13 * B23,         B23 * (B13 + B14 + B15);
        B14 * (B13 + B23), B13 * B14;
        B15 * (B13 + B23), B13 * B15
    ] / Dlt;

    % Assemble state-space matrices for x = [th2, th5, dw2, dw4, dw5, Pm4, SoC5]'
    a5 = eta5 / Enom5;
    B22  = Bred(1, 1);  B25r = Bred(1, 3);
    B42  = Bred(2, 1);  B45r = Bred(2, 3);
    B52  = Bred(3, 1);  B55r = Bred(3, 3);

    % x = [th2, th5, dw2, dw4, dw5, Pm4, SoC5]' (th2 = d2 - d4, th5 = d5 - d4)
    Ar = [
         0,        0,         1,       -1,        0,        0,       0;
         0,        0,         0,       -1,        1,        0,       0;
        -B22/M2,  -B25r/M2,  -D2/M2,    0,        0,        0,       0;
        -B42/M4,  -B45r/M4,   0,       -D4/M4,    0,        1/M4,    0;
        -B52/M5,  -B55r/M5,   0,        0,       -D5/M5,    0,       0;
         0,        0,         0,       -R4/tau4,  0,       -1/tau4,  0;
        -a5*B52,  -a5*B55r,   0,        0,        0,        0,       0
    ];

    Br = [
         0,           0,      0,           0,     0,     0;
         0,           0,      0,           0,     0,     0;
        -g(1,1)/M2,  -1/M2,  -g(1,2)/M2,   1/M2,  0,     0;
        -g(2,1)/M4,   0,     -g(2,2)/M4,   0,     0,     0;
        -g(3,1)/M5,   0,     -g(3,2)/M5,   0,     1/M5,  0;
         0,           0,      0,           0,     0,     1/tau4;
        -a5*g(3,1),   0,     -a5*g(3,2),   0,     0,     0
    ];
end


function [t, x, P2, P4, P5] = sim_case(t_ev, U_ev, B_ev, Enom5, SoC0, p, S_base, soc_min)
    % Solve initial equilibrium for dynamic states 1..6
    [~, ~, Ar0, Br0] = build_ss(B_ev{1}, Enom5, p);
    xc = [-pinv(Ar0(1:6, 1:6)) * (Br0(1:6, :) * U_ev(1, :)'); SoC0];

    t = []; x = []; P2 = []; P4 = []; P5 = [];
    tripped = false;

    % Enable SoC trip event only when soc_min is specified
    if isempty(soc_min)
        opts = [];
    else
        opts = odeset('Events', @(~, s) soc_ev(s, soc_min));
    end

    % Integrate piecewise across each event interval
    for k = 1:size(U_ev, 1)
        tc = t_ev(k);
        uk = U_ev(k, :)';

        while tc < t_ev(k+1) - 1e-12
            % Disconnect Bus 5 lines (B15, B25) if battery tripped
            Bk = B_ev{k};
            if tripped
                Bk(2:3) = 0;
            end

            [Bred, g, Ar, Br] = build_ss(Bk, Enom5, p);

            if isempty(soc_min) || tripped
                [tk, xk] = ode45(@(~, s) Ar * s + Br * uk, [tc, t_ev(k+1)], xc);
                te = [];
            else
                [tk, xk, te] = ode45(@(~, s) Ar * s + Br * uk, [tc, t_ev(k+1)], xc, opts);
            end

            [p2k, p4k, p5k] = calc_p(xk, repmat(uk', length(tk), 1), Bred, g, S_base);

            % Append without duplicating interval boundary sample
            idx = (~isempty(t)) + 1 : length(tk);
            t   = [t;  tk(idx)];
            x   = [x;  xk(idx, :)];
            P2  = [P2; p2k(idx)];
            P4  = [P4; p4k(idx)];
            P5  = [P5; p5k(idx)];

            xc = xk(end, :)';
            tc = tk(end);

            % Latch trip and clamp SoC when cutoff is hit
            if ~isempty(te)
                tripped = true;
                xc(7)   = soc_min;
            end
        end
    end
end


function [val, term, dir] = soc_ev(x, soc_min)
    % Stop integration on downward crossing of soc_min
    val  = x(7) - soc_min;
    term = 1;
    dir  = -1;
end


function dz = cap_rhs(z, u, Ar, Br, Bred, g, ki, cap)
    % Clamp BESS reference (0..2 pu) and integrate grid cap error
    u(5) = min(max(z(8), 0), 2.0);
    P4   = Bred(2, [1, 3]) * z(1:2) + g(2, :) * u([1, 3]);
    dp   = ki * (P4 - cap);

    % Anti-windup at saturation bounds
    if (z(8) <= 0 && dp < 0) || (z(8) >= 2.0 && dp > 0)
        dp = 0;
    end

    dz = [Ar * z(1:7) + Br * u; dp];
end


function [P2, P4, P5] = calc_p(x, U, Bred, g, S_base)
    % Compute active power injections [MW]; add Load 2 to get total Bus 2 GFM power
    Pn = (x(:, 1:2) * Bred(:, [1, 3])' + U(:, [1, 3]) * g') * (S_base / 1e6);
    P2 = Pn(:, 1) + U(:, 2) * (S_base / 1e6);
    P4 = Pn(:, 2);
    P5 = Pn(:, 3);
end


function plot_case(name, t, x, P2, P4, P5, f0)
    % 2x2 summary figure for angles, frequencies, active powers, and SoC
    figure('Name', name);
    tlo = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tlo, name);

    tm = [0.35, 1.40, 2.80, 4.35];  % Sample times inside each event window

    nexttile;
    y1 = x(:, 1:2) * 180 / pi;
    h = plot(t, y1, 'LineWidth', 1.2); grid on;
    label_pts(h, t, y1, tm, '%.1f°');
    ylabel('\theta (deg)'); legend('\theta_2', '\theta_5', 'Location', 'best'); title('Angles');

    nexttile;
    y2 = f0 + x(:, 3:5) / (2 * pi);
    h = plot(t, y2, 'LineWidth', 1.2); grid on;
    label_pts(h, t, y2, tm, '%.2f');
    ylabel('Frequency (Hz)'); legend('GFM', 'Grid', 'BESS', 'Location', 'best'); title('Frequency');

    nexttile;
    y3 = [P2, P4, P5];
    h = plot(t, y3, 'LineWidth', 1.2); grid on;
    label_pts(h, t, y3, tm, '%.0f');
    ylabel('Power (MW)'); xlabel('Time (s)'); legend('GFM', 'Grid', 'BESS', 'Location', 'best'); title('Power');

    nexttile;
    y4 = x(:, 7) * 100;
    h = plot(t, y4, 'LineWidth', 1.2); grid on;
    label_pts(h, t, y4, [tm, t(end)], '%.1f%%');
    ylabel('SoC (%)'); xlabel('Time (s)'); title('SoC');
end


function label_pts(h, t, Y, tm, fmt)
    % Annotate line values at sample times, skipping duplicates and nudging overlaps
    hold on;
    tm = tm(tm <= t(end));
    yl = ylim;
    dy = max(diff(yl), 1e-6) * 0.12;
    [idx, prev] = deal(arrayfun(@(ti) find(t >= ti, 1), tm), strings(1, size(Y, 2)));
    ymax_lbl = yl(2);

    for k = 1:length(idx)
        ys = Y(idx(k), :);
        ys(abs(ys) < 0.05) = 0;  % Avoid "-0" / "-0.0" labels
        [~, ord] = sort(ys);
        placed = [];
        for c = ord
            s = sprintf(fmt, ys(c));
            if k > 1 && s == prev(c), continue; end
            prev(c) = s;
            plot(t(idx(k)), ys(c), '.', 'Color', h(c).Color, 'MarkerSize', 14, 'HandleVisibility', 'off');
            yp = ys(c);
            while any(abs(yp - placed) < dy), yp = yp + dy; end
            placed(end+1) = yp; %#ok<AGROW>
            ymax_lbl = max(ymax_lbl, yp + dy);
            ha = 'left'; if t(idx(k)) > 0.92 * t(end), ha = 'right'; end
            text(t(idx(k)), yp, [' ' s ' '], 'Color', h(c).Color, 'FontSize', 15, ...
                'FontWeight', 'bold', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', ha);
        end
    end
    ylim([yl(1), ymax_lbl]);
end
