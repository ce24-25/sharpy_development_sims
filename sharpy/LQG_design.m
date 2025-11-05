%% Matlab LQG Controller Design Script
% Based on Pierre Hotot's successful implementation
% Designs LQG controller from SHARPy linearized system

clear; clc; close all;

fprintf('🎛️  LQG Controller Design for SHARPy System\n');
fprintf('==========================================\n\n');

%% Step 1: Load System Matrices from SHARPy
try
    system_data = load('system_matrices.mat');
    A = system_data.A;
    B = system_data.B;
    C = system_data.C;
    D = system_data.D;
    dt = system_data.dt;
    
    fprintf('✅ Loaded system matrices:\n');
    fprintf('   - States: %d\n', size(A,1));
    fprintf('   - Inputs: %d\n', size(B,2));
    fprintf('   - Outputs: %d\n', size(C,1));
    fprintf('   - Sample time: %.3f s\n', dt);
    
catch
    error('❌ Could not load system_matrices.mat. Run SHARPy linearization first!');
end

%% Step 2: Load LQG Design Matrices
try
    design_data = load('lqg_design_matrices.mat');
    Q = design_data.Q;
    R = design_data.R;
    Q_noise = design_data.Q_noise;
    R_noise = design_data.R_noise;
    
    fprintf('✅ Loaded LQG design matrices\n\n');
    
catch
    error('❌ Could not load lqg_design_matrices.mat. Run Python script first!');
end

%% Step 3: System Analysis
fprintf('📊 System Analysis:\n');

% Check eigenvalues
eig_continuous = eig(A);
eig_discrete = exp(eig_continuous * dt);

unstable_modes = sum(real(eig_continuous) > 0);
fprintf('   - Unstable modes: %d\n', unstable_modes);

if unstable_modes > 0
    fprintf('   - System is unstable (suitable for flutter suppression)\n');
    fprintf('   - Most unstable eigenvalue: %.4f\n', max(real(eig_continuous)));
else
    fprintf('   - System is stable\n');
end

% Check controllability and observability
Co = ctrb(A, B);
Ob = obsv(A, C);

controllable = rank(Co) == size(A,1);
observable = rank(Ob) == size(A,1);

fprintf('   - Controllability: %s (rank %d/%d)\n', ...
        controllable ? '✅ Full' : '❌ Deficient', rank(Co), size(A,1));
fprintf('   - Observability: %s (rank %d/%d)\n', ...
        observable ? '✅ Full' : '❌ Deficient', rank(Ob), size(A,1));

if ~controllable || ~observable
    warning('⚠️  System not fully controllable/observable. LQG may not work well.');
end

%% Step 4: LQR Controller Design
fprintf('\n🎯 Designing LQR Controller...\n');

% Solve discrete-time algebraic Riccati equation
try
    [K_lqr, S_lqr, e_lqr] = dlqr(A, B, Q, R);
    
    fprintf('✅ LQR controller designed successfully\n');
    fprintf('   - Control gain matrix: %dx%d\n', size(K_lqr,1), size(K_lqr,2));
    fprintf('   - Closed-loop eigenvalues: ');
    fprintf('%.4f ', abs(e_lqr));
    fprintf('\n');
    
    % Check stability margins
    closed_loop_eigs = eig(A - B*K_lqr);
    if all(abs(closed_loop_eigs) < 1.0)
        fprintf('   - Closed-loop system is stable ✅\n');
    else
        fprintf('   - Closed-loop system is unstable ❌\n');
    end
    
catch ME
    error('❌ LQR design failed: %s', ME.message);
end

%% Step 5: Kalman Filter Design
fprintf('\n🔍 Designing Kalman Filter...\n');

% Solve discrete-time filter algebraic Riccati equation
try
    [L_kalman, P_kalman, e_kalman] = dlqe(A, eye(size(A)), C, Q_noise, R_noise);
    
    fprintf('✅ Kalman filter designed successfully\n');
    fprintf('   - Observer gain matrix: %dx%d\n', size(L_kalman,1), size(L_kalman,2));
    fprintf('   - Observer eigenvalues: ');
    fprintf('%.4f ', abs(e_kalman));
    fprintf('\n');
    
    % Check observer stability
    observer_eigs = eig(A - L_kalman*C);
    if all(abs(observer_eigs) < 1.0)
        fprintf('   - Observer is stable ✅\n');
    else
        fprintf('   - Observer is unstable ❌\n');
    end
    
catch ME
    error('❌ Kalman filter design failed: %s', ME.message);
end

%% Step 6: LQG Controller Assembly
fprintf('\n🔗 Assembling LQG Controller...\n');

% LQG controller state-space form
% x_hat(k+1) = (A - L*C - B*K)*x_hat(k) + L*y(k)
% u(k) = -K*x_hat(k)

A_lqg = A - L_kalman*C - B*K_lqr;
B_lqg = L_kalman;
C_lqg = -K_lqr;
D_lqg = 0;

% Create LQG controller as state-space system
LQG_controller = ss(A_lqg, B_lqg, C_lqg, D_lqg, dt);

fprintf('✅ LQG controller assembled\n');
fprintf('   - Controller states: %d\n', size(A_lqg,1));

%% Step 7: Closed-Loop Analysis
fprintf('\n📈 Closed-Loop Analysis...\n');

% Form closed-loop system
% Plant: x(k+1) = A*x(k) + B*u(k), y(k) = C*x(k)
% Controller: u(k) = LQG_controller * y(k)

% Closed-loop A matrix
A_cl = [A + B*D_lqg*C, B*C_lqg;
        B_lqg*C, A_lqg];

% Check closed-loop stability
cl_eigs = eig(A_cl);
stable_cl = all(abs(cl_eigs) < 1.0);

fprintf('   - Closed-loop eigenvalues: ');
fprintf('%.4f ', abs(cl_eigs));
fprintf('\n');

if stable_cl
    fprintf('   - Closed-loop system is stable ✅\n');
else
    fprintf('   - Closed-loop system is unstable ❌\n');
    warning('⚠️  LQG controller may not stabilize the system!');
end

%% Step 8: Save Controller Gains
fprintf('\n💾 Saving Controller Data...\n');

% Save all controller data
lqg_controller_data = struct();
lqg_controller_data.K_lqr = K_lqr;
lqg_controller_data.L_kalman = L_kalman;
lqg_controller_data.A_lqg = A_lqg;
lqg_controller_data.B_lqg = B_lqg;
lqg_controller_data.C_lqg = C_lqg;
lqg_controller_data.D_lqg = D_lqg;
lqg_controller_data.dt = dt;
lqg_controller_data.design_info = struct(...
    'Q', Q, 'R', R, 'Q_noise', Q_noise, 'R_noise', R_noise, ...
    'lqr_eigenvalues', e_lqr, 'kalman_eigenvalues', e_kalman, ...
    'closed_loop_stable', stable_cl);

save('lqg_controller.mat', '-struct', 'lqg_controller_data');
fprintf('✅ Controller saved to lqg_controller.mat\n');

%% Step 9: Create Frequency Response Plots
fprintf('\n📊 Creating Analysis Plots...\n');

figure('Name', 'LQG Controller Analysis', 'Position', [100, 100, 1200, 800]);

% Plot 1: Open-loop vs Closed-loop eigenvalues
subplot(2,3,1);
plot(real(eig_continuous), imag(eig_continuous), 'ro', 'MarkerSize', 8, 'LineWidth', 2);
hold on;
plot(real(log(cl_eigs)/dt), imag(log(cl_eigs)/dt), 'bx', 'MarkerSize', 8, 'LineWidth', 2);
plot([0, 0], ylim, 'k--', 'LineWidth', 1);
xlabel('Real Part');
ylabel('Imaginary Part');
title('Eigenvalue Locations');
legend('Open-loop', 'Closed-loop', 'Stability boundary', 'Location', 'best');
grid on;

% Plot 2: Singular values of loop transfer function
subplot(2,3,2);
Plant = ss(A, B, C, D, dt);
Loop = series(LQG_controller, Plant);
sigma(Loop);
title('Loop Transfer Function');
grid on;

% Plot 3: Closed-loop step response
subplot(2,3,3);
ClosedLoop = feedback(Plant, LQG_controller);
step(ClosedLoop);
title('Closed-Loop Step Response');
grid on;

% Plot 4: Controller gains
subplot(2,3,4);
plot(K_lqr, 'o-', 'LineWidth', 2);
xlabel('State Index');
ylabel('LQR Gain');
title('LQR Controller Gains');
grid on;

% Plot 5: Observer gains
subplot(2,3,5);
plot(L_kalman, 's-', 'LineWidth', 2);
xlabel('State Index');
ylabel('Kalman Gain');
title('Kalman Filter Gains');
grid on;

% Plot 6: Stability margins
subplot(2,3,6);
try
    [Gm, Pm, Wcg, Wcp] = margin(Loop);
    margin(Loop);
    title(sprintf('Stability Margins\nGM: %.1f dB, PM: %.1f°', 20*log10(Gm), Pm));
catch
    text(0.5, 0.5, 'Margin analysis\nnot available', ...
         'HorizontalAlignment', 'center', 'FontSize', 12);
    title('Stability Margins');
end

% Save plots
saveas(gcf, 'lqg_analysis.png');
fprintf('✅ Analysis plots saved to lqg_analysis.png\n');

%% Step 10: Performance Summary
fprintf('\n🎉 LQG Controller Design Complete!\n');
fprintf('=====================================\n');
fprintf('Files created:\n');
fprintf('  - lqg_controller.mat (controller gains)\n');
fprintf('  - lqg_analysis.png (analysis plots)\n\n');

fprintf('Controller Summary:\n');
fprintf('  - LQR gains: %dx%d matrix\n', size(K_lqr,1), size(K_lqr,2));
fprintf('  - Kalman gains: %dx%d matrix\n', size(L_kalman,1), size(L_kalman,2));
fprintf('  - Closed-loop stable: %s\n', stable_cl ? 'Yes ✅' : 'No ❌');

if stable_cl
    fprintf('\n✅ Controller is ready for SHARPy integration!\n');
    fprintf('Next step: Use the Simulink interface script with SHARPy\n');
else
    fprintf('\n⚠️  Controller needs tuning. Try adjusting Q and R matrices.\n');
    fprintf('Suggestions:\n');
    fprintf('  - Increase Q penalties on unstable modes\n');
    fprintf('  - Decrease R to allow more control effort\n');
    fprintf('  - Check system controllability/observability\n');
end