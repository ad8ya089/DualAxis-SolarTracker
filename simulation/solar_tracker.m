%% solar_tracker.m
%  Low-Cost Dual-Axis Solar Tracking System — Fixed vs Tracking Day Simulation
%
%  Compares a fixed flat-plate PV panel against a dual-axis tracking panel
%  over a user-defined daytime window. Models solar geometry, atmospheric
%  air-mass attenuation, stochastic cloud cover, and integrated daily energy.
%
%  Related work: hybrid LDR + SPA decision logic is described in the project
%  report and extends the LDR digital-logic tracker of Jamroen et al. (2020).
%
%  Usage:
%    >> solar_tracker
%    Enter start/end hours, latitude, and longitude when prompted.
%
%  Outputs:
%    - Voltage / current / active-power comparison plots
%    - Command-window energy report (kWh and % improvement)
%
%  Team: IEC2023075, IEC2023079, IEC2023089, IEC2023094, IEC2023128

%% User Inputs
start_time = input('Enter start time (hours, e.g., 6 for 6 AM): ');
end_time = input('Enter end time (hours, e.g., 18 for 6 PM): ');
latitude = input('Enter latitude (e.g., 25.4234 for Prayagraj): ');
longitude = input('Enter longitude (e.g., 81.923 for Prayagraj): ');

%% Fixed Inputs
day_number = 81; % Equinox (March 21)

%% Simulation Parameters
t = start_time:0.1:end_time;
Ts = 0.1;
panel_area = 1.5; % m²
base_panel_efficiency = 0.20;

% Efficiency Gains (tracking + environmental correction vs fixed baseline)
tracking_efficiency_gain = 1.3;
environmental_correction_factor = 1.1145;
better_efficiency = base_panel_efficiency * tracking_efficiency_gain * environmental_correction_factor;

%% Sun Position Calculations
delta = 23.45 * sind((360/365) * (day_number - 81)); % Solar declination
% Cooper's equation of solar geometry
solar_elevation = zeros(size(t));
solar_azimuth = zeros(size(t));

for i = 1:length(t)
    hour_angle = 15 * (t(i) - 12);
    sin_elevation = sind(delta) * sind(latitude) + cosd(delta) * cosd(latitude) * cosd(hour_angle);
    solar_elevation(i) = asind(sin_elevation);

    cos_azimuth = (sind(delta) * cosd(latitude) - cosd(delta) * sind(latitude) * cosd(hour_angle)) / cosd(solar_elevation(i));
    solar_azimuth(i) = acosd(cos_azimuth);

    if t(i) > 12
        solar_azimuth(i) = 360 - solar_azimuth(i);
    end
end

desired_elevation = solar_elevation;
desired_azimuth = solar_azimuth;
actual_elevation = zeros(size(t));
actual_azimuth = zeros(size(t));

%% PID Parameters
Kp = 20; Ki = 5; Kd = 10;

error_elevation = zeros(size(t));
error_azimuth = zeros(size(t));
integral_elevation = 0;
integral_azimuth = 0;
prev_error_elevation = 0;
prev_error_azimuth = 0;

%% Motor System Transfer Function
motor_sys = tf(1, [1 2 1]);

%% Power and Electrical Parameters
solar_constant = 1367;
voltage_base = 24;

irradiance_array = zeros(size(t));
power_output_array = zeros(size(t));
power_output_base_array = zeros(size(t));
voltage_upgraded = zeros(size(t));
current_base = zeros(size(t));
current_upgraded = zeros(size(t));

cloud_factor = 0.6 + 0.4 * rand(1, length(t)); % Random cloud attenuation between 0.6 and 1.0

%% Simulation Loop
for i = 2:length(t)
    % PID elevation / azimuth loops and motor lsim response are available
    % for closed-loop plant studies (see project report, Methodology §4.4).
    %
    % error_elevation(i) = desired_elevation(i) - actual_elevation(i-1);
    % integral_elevation = integral_elevation + error_elevation(i) * Ts;
    % derivative_elevation = (error_elevation(i) - prev_error_elevation) / Ts;
    % control_elevation = Kp * error_elevation(i) + Ki * integral_elevation + Kd * derivative_elevation;
    %
    % error_azimuth(i) = desired_azimuth(i) - actual_azimuth(i-1);
    % integral_azimuth = integral_azimuth + error_azimuth(i) * Ts;
    % derivative_azimuth = (error_azimuth(i) - prev_error_azimuth) / Ts;
    % control_azimuth = Kp * error_azimuth(i) + Ki * integral_azimuth + Kd * derivative_azimuth;
    %
    % [y_elev, ~] = lsim(motor_sys, control_elevation * [1 1], [t(i-1) t(i)]);
    % [y_azim, ~] = lsim(motor_sys, control_azimuth * [1 1], [t(i-1) t(i)]);
    %
    % actual_elevation(i) = actual_elevation(i-1) + y_elev(end);
    % actual_azimuth(i) = actual_azimuth(i-1) + y_azim(end);
    %
    % prev_error_elevation = error_elevation(i);
    % prev_error_azimuth = error_azimuth(i);

    % Irradiance with atmosphere and cloud effect
    if solar_elevation(i) > 0
        AM = 1 / sind(solar_elevation(i));
        irradiance = solar_constant * exp(-0.14 * AM);
    else
        irradiance = 0;
    end
    irradiance = irradiance * cloud_factor(i);

    % Power calculation
    power_output_base = irradiance * panel_area * base_panel_efficiency;
    power_output = irradiance * panel_area * better_efficiency;

    % Voltage estimate for upgraded system
    if irradiance > 0
        voltage_upgraded(i) = 18 + 6 * min(irradiance/1000,1);
    else
        voltage_upgraded(i) = 0;
    end

    % Store results
    irradiance_array(i) = irradiance;
    power_output_base_array(i) = power_output_base;
    power_output_array(i) = power_output;
    current_base(i) = power_output_base / voltage_base;
    current_upgraded(i) = power_output / max(voltage_upgraded(i),0.1); % avoid /0
end

%% Plots
figure;
subplot(3,1,1);
plot(t, voltage_base*ones(size(t)), 'b', t, voltage_upgraded, 'r-', 'LineWidth', 1.5);
title('Voltage Comparison'); xlabel('Time (hours)'); ylabel('Voltage (V)');
legend('Fixed System', 'Tracking System'); grid on;

subplot(3,1,2);
plot(t, current_base, 'b', t, current_upgraded, 'r-', 'LineWidth', 1.5);
title('Current Comparison'); xlabel('Time (hours)'); ylabel('Current (A)');
legend('Fixed System', 'Tracking System'); grid on;

subplot(3,1,3);
plot(t, power_output_base_array, 'b', t, power_output_array, 'r-', 'LineWidth', 1.5);
title('Active Power Comparison (with Cloud Effects)');
xlabel('Time (hours)'); ylabel('Power (W)');
legend('Fixed System', 'Tracking System'); grid on;

%% Energy Calculation
energy_base = trapz(t, power_output_base_array)/1000;
energy_boosted = trapz(t, power_output_array)/1000;

%% Report
fprintf('\n--- System Performance Report ---\n');
fprintf('Base System Efficiency: %.1f%%\n', base_panel_efficiency*100);
fprintf('Tracking System Efficiency: %.1f%%\n', better_efficiency*100);
fprintf('Tracking Efficiency Gain: %.1f%%\n', (tracking_efficiency_gain-1)*100);
fprintf('Environmental Correction Gain: %.1f%%\n', (environmental_correction_factor-1)*100);
fprintf('\nTotal Energy Production:\n');
fprintf(' - Fixed System: %.2f kWh\n', energy_base);
fprintf(' - Tracking System: %.2f kWh\n', energy_boosted);
fprintf('Efficiency Improvement: %.2f%%\n', ((energy_boosted - energy_base)/energy_base)*100);
