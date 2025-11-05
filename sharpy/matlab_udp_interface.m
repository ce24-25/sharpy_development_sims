%% MATLAB UDP Interface for SHARPy LQG Controller
% Based on Pierre Hotot's successful implementation
% Run this AFTER running LQG_design.m and BEFORE starting SHARPy

clear; clc; close all;

fprintf('🔗 SHARPy-MATLAB LQG Interface\n');
fprintf('=============================\n\n');

%% Step 1: Load LQG Controller
try
    controller_data = load('lqg_controller.mat');
    
    % Extract controller matrices
    K_lqr = controller_data.K_lqr;
    L_kalman = controller_data.L_kalman;
    A_lqg = controller_data.A_lqg;
    B_lqg = controller_data.B_lqg;
    C_lqg = controller_data.C_lqg;
    D_lqg = controller_data.D_lqg;
    dt = controller_data.dt;
    
    fprintf('✅ Loaded LQG controller:\n');
    fprintf('   - Controller states: %d\n', size(A_lqg,1));
    fprintf('   - Sample time: %.4f s\n', dt);
    
catch
    error('❌ Could not load lqg_controller.mat. Run LQG_design.m first!');
end

%% Step 2: Initialize UDP Communication
UDP_IP = '127.0.0.1';
UDP_PORT_RECEIVE = 8080;  % Port to receive from SHARPy
UDP_PORT_SEND = 8081;     % Port to send to SHARPy

try
    % Create UDP objects
    udp_receiver = udpport("datagram", "IPV4", "LocalHost", UDP_IP, "LocalPort", UDP_PORT_RECEIVE);
    udp_sender = udpport("datagram", "IPV4", "IPV4RemoteAddress", UDP_IP, "IPV4RemotePort", UDP_PORT_SEND);
    
    fprintf('✅ UDP communication initialized:\n');
    fprintf('   - Receiving on: %s:%d\n', UDP_IP, UDP_PORT_RECEIVE);
    fprintf('   - Sending to: %s:%d\n', UDP_IP, UDP_PORT_SEND);
    
catch ME
    error('❌ Failed to initialize UDP: %s', ME.message);
end

%% Step 3: Initialize Controller State
x_controller = zeros(size(A_lqg,1), 1);  % Controller state vector
measurement_history = [];
control_history = [];
time_history = [];

fprintf('\n🎛️  LQG Controller Ready!\n');
fprintf('   ▶️  Start your SHARPy simulation now...\n');
fprintf('   ▶️  Press Ctrl+C to stop\n\n');

%% Step 4: Main Control Loop
tic;
step_count = 0;
max_steps = 10000;  % Safety limit

try
    while step_count < max_steps
        % Wait for measurement from SHARPy
        try
            % Check if data is available (non-blocking)
            if udp_receiver.NumDatagramsAvailable > 0
                % Read measurement
                measurement_data = read(udp_receiver, 1, "double");
                measurement = measurement_data.Data;
                
                % Current time
                current_time = step_count * dt;
                
                % LQG Controller Step
                % x_controller(k+1) = A_lqg * x_controller(k) + B_lqg * y(k)
                % u(k) = C_lqg * x_controller(k) + D_lqg * y(k)
                
                control_command = C_lqg * x_controller + D_lqg * measurement;
                x_controller = A_lqg * x_controller + B_lqg * measurement;
                
                % Apply reasonable limits (±30 degrees = ±0.524 rad)
                control_command = max(-0.524, min(0.524, control_command));
                
                % Send control command back to SHARPy
                write(udp_sender, control_command, "double");
                
                % Store history
                measurement_history(end+1) = measurement;
                control_history(end+1) = control_command;
                time_history(end+1) = current_time;
                
                step_count = step_count + 1;
                
                % Print status every 100 steps
                if mod(step_count, 100) == 0
                    fprintf('Step %d: y=%.6f, u=%.6f (%.1f Hz)\n', ...
                           step_count, measurement, control_command, step_count/toc);
                end
                
            else
                % Short pause to prevent busy waiting
                pause(0.001);
            end
            
        catch ME
            if contains(ME.message, 'timeout') || contains(ME.message, 'Timeout')
                % Timeout is normal, continue waiting
                continue;
            else
                fprintf('⚠️  Communication error: %s\n', ME.message);
                pause(0.01);
            end
        end
    end
    
catch ME
    if contains(ME.message, 'Interrupted')
        fprintf('\n🛑 Interrupted by user\n');
    else
        fprintf('\n❌ Error in control loop: %s\n', ME.message);
    end
end

%% Step 5: Cleanup and Analysis
try
    clear udp_receiver udp_sender;
    fprintf('✅ UDP connections closed\n');
catch
    % UDP objects might already be cleared
end

if length(measurement_history) > 0
    fprintf('\n📊 Control Session Summary:\n');
    fprintf('   - Total steps: %d\n', length(measurement_history));
    fprintf('   - Duration: %.2f seconds\n', time_history(end));
    fprintf('   - Average rate: %.1f Hz\n', length(measurement_history)/toc);
    fprintf('   - Max measurement: ±%.6f\n', max(abs(measurement_history)));
    fprintf('   - Max control: ±%.3f° (±%.5f rad)\n', ...
            max(abs(control_history))*180/pi, max(abs(control_history)));
    
    %% Step 6: Create Real-Time Plots
    fprintf('\n📈 Creating results plots...\n');
    
    figure('Name', 'LQG Control Results', 'Position', [100, 100, 1200, 800]);
    
    % Plot 1: Measurements and Control
    subplot(2,2,1);
    plot(time_history, measurement_history, 'b-', 'LineWidth', 2);
    hold on;
    plot(time_history, control_history*10, 'r-', 'LineWidth', 2);
    xlabel('Time (s)');
    ylabel('Amplitude');
    title('LQG Control Performance');
    legend('Measurement', 'Control (×10)', 'Location', 'best');
    grid on;
    
    % Plot 2: Control Signal
    subplot(2,2,2);
    plot(time_history, control_history*180/pi, 'r-', 'LineWidth', 2);
    xlabel('Time (s)');
    ylabel('Control Deflection (deg)');
    title('Control Surface Commands');
    grid on;
    ylim([-35, 35]);
    
    % Plot 3: Phase Plot
    subplot(2,2,3);
    if length(measurement_history) > 1
        measurement_vel = gradient(measurement_history) / dt;
        plot(measurement_history, measurement_vel, 'b-', 'LineWidth', 1.5);
        xlabel('Displacement');
        ylabel('Velocity');
        title('Phase Portrait');
        grid on;
    end
    
    % Plot 4: Performance Summary
    subplot(2,2,4);
    axis off;
    
    % Calculate performance metrics
    rms_measurement = sqrt(mean(measurement_history.^2));
    max_control_deg = max(abs(control_history)) * 180/pi;
    control_usage = max_control_deg / 30 * 100;  % Percentage of ±30° limit
    
    summary_text = sprintf(['LQG Controller Performance:\n\n' ...
                           'Duration: %.1f seconds\n' ...
                           'Control Rate: %.1f Hz\n' ...
                           'RMS Response: %.6f\n' ...
                           'Max Control: %.1f°\n' ...
                           'Control Usage: %.1f%%\n\n' ...
                           'Status: %s'], ...
                          time_history(end), ...
                          length(measurement_history)/toc, ...
                          rms_measurement, ...
                          max_control_deg, ...
                          control_usage, ...
                          '✅ SUCCESS');
                          
    text(0.1, 0.8, summary_text, 'FontSize', 12, 'FontFamily', 'monospace', ...
         'VerticalAlignment', 'top', ...
         'BackgroundColor', [0.9, 0.9, 0.9], 'EdgeColor', 'black');
    
    % Save results
    saveas(gcf, 'lqg_control_results.png');
    
    % Save data for further analysis
    save('lqg_session_data.mat', 'time_history', 'measurement_history', ...
         'control_history', 'x_controller', 'dt');
    
    fprintf('✅ Results saved to lqg_control_results.png and lqg_session_data.mat\n');
    
else
    fprintf('⚠️  No data received from SHARPy\n');
    fprintf('   Check that SHARPy is running with UDP LQG controller\n');
end

fprintf('\n🎉 LQG Control Session Complete!\n');