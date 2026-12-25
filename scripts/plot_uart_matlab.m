% plot_uart_matlab.m
% Ve do thi du lieu UART thuc nghiem bang MATLAB R2025a cho Bao cao V1 MPU-6500

script_dir = fileparts(mfilename('fullpath'));
img_dir = fullfile(script_dir, '..', 'latex', 'images');

% 51 mau dat yen truoc hieu chuan (truyen tu vitis_10_static.png): [RR, RF, PR, PF]
static_pre = [
     0.09,  0.09, 3.01, 2.93; -0.20,  0.22, 3.09, 2.96; -0.02,  0.33, 2.91, 2.98;
    -0.11,  0.39, 2.92, 3.00; -0.09,  0.43, 2.95, 3.00; -0.30,  0.46, 2.79, 3.00;
    -0.09,  0.50, 2.95, 3.02; -0.13,  0.53, 2.88, 3.02; -0.09,  0.56, 2.96, 3.04;
    -0.15,  0.57, 2.93, 3.02; -0.07,  0.59, 2.86, 3.05; -0.13,  0.59, 2.88, 3.05;
    -0.20,  0.58, 2.77, 3.04; -0.02,  0.59, 2.95, 3.05; -0.23,  0.59, 2.93, 3.05;
    -0.26,  0.59, 2.86, 3.05; -0.24,  0.59, 2.84, 3.05; -0.13,  0.59, 2.90, 3.04;
     0.05,  0.59, 2.73, 3.05; -0.02,  0.60, 2.95, 3.05; -0.07,  0.59, 3.09, 3.06;
    -0.20,  0.58, 2.85, 3.05;  0.07,  0.57, 2.94, 3.06;  0.10,  0.59, 2.75, 3.05;
     0.00,  0.60, 2.76, 3.04; -0.11,  0.58, 2.88, 3.05; -0.02,  0.59, 2.96, 3.04;
    -0.18,  0.59, 2.72, 3.05;  0.00,  0.61, 2.80, 3.04; -0.27,  0.61, 2.80, 3.04;
    -0.33,  0.60, 3.05, 3.02; -0.07,  0.61, 2.72, 3.02; -0.07,  0.60, 2.94, 3.01;
     0.00,  0.61, 2.97, 3.02;  0.07,  0.60, 2.71, 3.01; -0.04,  0.59, 2.73, 3.02;
    -0.02,  0.59, 2.93, 3.03; -0.42,  0.57, 2.73, 3.02; -0.13,  0.59, 2.77, 3.02;
    -0.19,  0.57, 2.64, 3.02; -0.19,  0.58, 2.94, 3.00;  0.04,  0.58, 2.91, 2.98;
    -0.04,  0.58, 2.63, 2.97; -0.07,  0.58, 2.93, 2.96; -0.05,  0.58, 2.84, 2.98;
    -0.04,  0.59, 2.70, 2.98; -0.33,  0.59, 2.92, 3.01; -0.20,  0.59, 2.62, 2.96;
     0.09,  0.59, 2.83, 2.98; -0.09,  0.59, 2.73, 2.98; -0.25,  0.59, 2.71, 2.98
];

% 15 mau dat yen sau hieu chuan 256 mau qua COM12: [RR, RF, PR, PF]
static_post = [
    -0.58, -0.54, 5.89, 5.99; -0.42, -0.55, 5.91, 5.98; -0.51, -0.54, 6.14, 5.97;
    -0.67, -0.55, 6.03, 5.98; -0.49, -0.52, 6.09, 5.98; -0.51, -0.54, 6.04, 5.98;
    -0.61, -0.53, 6.23, 5.97; -0.48, -0.54, 5.97, 5.98; -0.76, -0.54, 6.04, 5.98;
    -0.40, -0.54, 5.89, 5.99; -0.60, -0.54, 6.15, 5.98; -0.49, -0.53, 6.13, 5.98;
    -0.87, -0.55, 5.81, 5.97; -0.69, -0.54, 6.14, 5.98; -0.59, -0.55, 6.02, 5.98
];

% 51 mau go rung mat ban (truyen tu vitis_11_shake.png): [RR, RF, PR, PF]
shake = [
     -0.13,   0.11,  2.78,  2.87;   0.48,   0.30, -0.78,  2.93;   1.34, -0.09,  3.45,  3.24;
      8.76,   5.10,  1.38,  7.02; -11.84,   3.85,  8.98,  6.34;  -0.29,  0.61,  2.41,  6.15;
    -30.62,   2.94, 34.14,  8.50;  -3.69,   2.72,  8.16,  7.34;  -2.31,  1.29,  3.77,  6.20;
    -11.41,   1.33, 15.10,  6.15;  -7.88,   0.83, 13.97,  5.31;  -0.88,  0.36,  3.70,  4.59;
      4.85,   0.42,  2.20,  4.39;   2.82,   1.38,  1.27,  5.70;   1.09, -3.28,  3.28,  7.52;
      4.41,  -5.48,  9.70,  9.34;  -7.58,  -5.12, -2.97,  7.79;   2.62, -4.64,  2.66,  6.98;
      3.52,  -0.48,  2.16,  8.26; 171.52,   4.74, 65.48,  9.04;  -2.34,  2.13,  3.01,  8.29;
    -11.52,   0.26, 10.41,  7.12;   1.17,   0.40, -0.34,  6.09; -15.21, -11.01, 0.20,  7.76;
    -10.08,  -4.05,  2.54,  9.70; -12.45,  -4.55,  3.63,  8.00;  -1.93, -2.95,  0.32,  8.70;
     -1.60,   7.72,  1.86,  9.28;  -5.98,   3.48, -1.20,  7.98;  -1.37,  0.01,  3.34,  7.81;
    -10.62,  -1.54, 15.85,  8.75;   2.29,  -1.10,  1.00,  7.24;  -2.84, -0.95,  2.05,  9.02;
     -4.25,  -3.52, -0.63,  7.93;   4.00,  -3.16,  0.76,  8.06; -14.00, -0.64,  3.75,  9.15;
      0.51,   0.04,  2.60,  9.26; 169.51,   3.78, 59.16, 10.34;   0.30,  4.70, -0.99, 10.63;
    -40.83,   4.26, 34.08, 11.59;   2.88,   1.64,  1.95, 10.10;   7.09,  1.45,  4.32, 11.70;
      7.34,   0.93, -1.08, 10.48;  -0.71,   0.52,  3.77,  8.82;   2.32,  3.92,  4.92,  9.19;
     -3.52,   3.03,  4.79,  7.23;  14.74,   5.19, -3.06,  8.47;   5.04,  3.80,  5.60,  7.52;
     -0.87,   7.00,  2.42,  7.02;   3.75,   2.52,  7.59,  8.19;  11.04,  0.58,  5.78,  8.09
];

% 52 mau xoay nghieng dong (truyen tu vitis_12_tilt.png): [RR, RF, PR, PF]
tilt = [
    -37.29, -36.83,  8.03,  7.73; -37.60, -36.17,  6.76,  7.34; -36.61, -36.06,  6.82,  7.14;
    -36.37, -35.91,  5.35,  7.09; -37.84, -35.72,  5.73,  7.08; -35.80, -34.84,  7.43,  6.67;
    -34.52, -34.77,  4.09,  6.15; -37.41, -34.93,  5.71,  5.96; -37.55, -34.42,  7.88,  5.96;
    -36.63, -34.19,  5.29,  5.61; -36.54, -33.02,  6.60,  5.23; -29.30, -29.21,  1.54,  4.66;
    -17.24, -20.27,  5.99,  5.11;  -6.21,  -9.06,  2.50,  3.73;  -0.15,   0.16,  0.82,  2.42;
      3.36,   6.75,  1.89,  2.80;  10.39,  13.16, -2.38,  2.55;  18.84,  20.28, -4.38,  2.59;
     25.55,  26.63, -0.11,  2.14;  29.80,  32.07, -0.61,  0.67;  33.89,  36.98,  0.66, -0.31;
     38.23,  41.44,  1.48, -1.02;  47.77,  44.52, -3.11, -1.09;  46.98,  47.74,  0.45, -1.75;
     48.14,  49.66, -0.16, -2.62;  48.84,  50.23, -3.51, -3.24;  47.53,  49.51, -1.47, -3.01;
     44.89,  47.77, -1.79, -3.25;  43.53,  43.27, -1.59, -2.47;  35.18,  35.81, -2.24, -1.59;
     22.23,  26.10,  0.63,  0.56;  16.99,  20.05,  1.40,  2.95;  17.97,  18.26,  2.50,  4.07;
     17.24,  18.55,  4.68,  3.23;  19.44,  19.42,  2.23,  2.70;  18.34,  19.55,  3.71,  2.48;
     19.01,  19.79,  1.27,  2.37;  21.04,  20.33,  1.93,  2.19;  18.94,  20.93,  1.63,  2.20;
     18.65,  20.86,  0.59,  2.01;  21.59,  21.35, -0.41,  1.66;  21.85,  21.56,  1.42,  1.68;
     19.91,  21.52,  2.50,  1.77;  20.52,  21.66,  0.59,  1.48;  20.97,  21.51,  0.23,  1.45;
     21.10,  21.74,  1.33,  1.42;  21.38,  21.85,  2.33,  1.39;  20.87,  21.84,  1.52,  1.45;
     21.62,  21.74,  1.34,  1.55;  21.16,  21.98,  1.87,  1.53;  21.15,  21.95,  2.24,  1.60;
     21.88,  22.02,  1.33,  1.53
];

% In nhanh thong ke kiem tra khop so lieu bao cao
fprintf('PRE_STEADY (11..51): RR=%.3f, RF=%.3f, PR=%.3f, PF=%.3f\n', ...
    mean(static_pre(11:end,1)), mean(static_pre(11:end,2)), ...
    mean(static_pre(11:end,3)), mean(static_pre(11:end,4)));
fprintf('POST_COM12 (n=%d):  RR=%.3f, RF=%.3f, PR=%.3f, PF=%.3f\n', ...
    size(static_post,1), mean(static_post(:,1)), mean(static_post(:,2)), ...
    mean(static_post(:,3)), mean(static_post(:,4)));
fprintf('SHAKE: max_RR=%.2f, min_RF=%.2f, max_PR=%.2f\n', ...
    max(shake(:,1)), min(shake(:,2)), max(shake(:,3)));
fprintf('TILT: min_RR=%.2f, max_RR=%.2f, min_RF=%.2f, max_RF=%.2f\n', ...
    min(tilt(:,1)), max(tilt(:,1)), min(tilt(:,2)), max(tilt(:,2)));

% =========================================================================
% Hinh 4.5: Go rung mat ban & Nghieng cam bien hai chieu
% =========================================================================
fig1 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1060, 410]);

ax1 = subplot(1, 2, 1);
n1 = 1:size(shake, 1);
plot(n1, shake(:,1), 'b--', 'LineWidth', 0.9); hold on;
plot(n1, shake(:,2), 'b-',  'LineWidth', 1.4);
plot(n1, shake(:,3), 'r:',  'LineWidth', 1.1);
plot(n1, shake(:,4), 'r-',  'LineWidth', 1.3);
grid on; box on;
xlim([1, 51]); ylim([-50, 190]);
set(ax1, 'FontName', 'Times New Roman', 'FontSize', 10);
title('Gõ rung mặt bàn (51 mẫu)', 'FontName', 'Times New Roman', 'FontSize', 11);
xlabel('Mẫu (10 Hz)', 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('Góc nghiêng (độ)', 'FontName', 'Times New Roman', 'FontSize', 10);
legend({'RR (Roll thô)', 'RF (Roll lọc)', 'PR (Pitch thô)', 'PF (Pitch lọc)'}, ...
    'Location', 'northwest', 'FontName', 'Times New Roman', 'FontSize', 8.5);

ax2 = subplot(1, 2, 2);
n2 = 1:size(tilt, 1);
plot(n2, tilt(:,1), 'b--', 'LineWidth', 0.9); hold on;
plot(n2, tilt(:,2), 'b-',  'LineWidth', 1.4);
plot(n2, tilt(:,3), 'r:',  'LineWidth', 1.1);
plot(n2, tilt(:,4), 'r-',  'LineWidth', 1.3);
yline(15,  'k:', '+15\circ', 'FontName', 'Times New Roman', 'FontSize', 8.5, 'LabelHorizontalAlignment', 'left');
yline(-15, 'k:', '-15\circ', 'FontName', 'Times New Roman', 'FontSize', 8.5, 'LabelHorizontalAlignment', 'left');
grid on; box on;
xlim([1, 52]); ylim([-45, 58]);
set(ax2, 'FontName', 'Times New Roman', 'FontSize', 10);
title('Nghiêng cảm biến hai chiều (52 mẫu)', 'FontName', 'Times New Roman', 'FontSize', 11);
xlabel('Mẫu (10 Hz)', 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('Góc nghiêng (độ)', 'FontName', 'Times New Roman', 'FontSize', 10);
legend({'RR (Roll thô)', 'RF (Roll lọc)', 'PR (Pitch thô)', 'PF (Pitch lọc)'}, ...
    'Location', 'southeast', 'FontName', 'Times New Roman', 'FontSize', 8.5);

out1 = fullfile(img_dir, 'fig_4_uart_shake_tilt.png');
exportgraphics(fig1, out1, 'Resolution', 300);
close(fig1);

% =========================================================================
% Hinh 4.6: So sanh trang thai tinh truoc va sau hieu chuan 256 mau
% =========================================================================
fig2 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1060, 390]);

ax3 = subplot(1, 2, 1);
n3 = 1:size(static_pre, 1);
plot(n3, static_pre(:,1), 'b--', 'LineWidth', 0.9); hold on;
plot(n3, static_pre(:,2), 'b-',  'LineWidth', 1.4);
plot(n3, static_pre(:,3), 'r:',  'LineWidth', 1.1);
plot(n3, static_pre(:,4), 'r-',  'LineWidth', 1.3);
grid on; box on;
xlim([1, 51]); ylim([-1.0, 3.8]);
set(ax3, 'FontName', 'Times New Roman', 'FontSize', 10);
title('Trước hiệu chuẩn (51 mẫu)', 'FontName', 'Times New Roman', 'FontSize', 11);
xlabel('Mẫu (10 Hz)', 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('Góc nghiêng (độ)', 'FontName', 'Times New Roman', 'FontSize', 10);
legend({'RR (Roll thô)', 'RF (Roll lọc)', 'PR (Pitch thô)', 'PF (Pitch lọc)'}, ...
    'Location', 'east', 'FontName', 'Times New Roman', 'FontSize', 8.5);

ax4 = subplot(1, 2, 2);
n4 = 1:size(static_post, 1);
plot(n4, static_post(:,1), 'b--o', 'LineWidth', 0.9, 'MarkerSize', 3.5); hold on;
plot(n4, static_post(:,2), 'b-s',  'LineWidth', 1.4, 'MarkerSize', 3.5);
plot(n4, static_post(:,3), 'r:o',  'LineWidth', 1.1, 'MarkerSize', 3.5);
plot(n4, static_post(:,4), 'r-s',  'LineWidth', 1.3, 'MarkerSize', 3.5);
grid on; box on;
xlim([1, 15]); xticks(1:2:15); ylim([-1.5, 6.8]);
set(ax4, 'FontName', 'Times New Roman', 'FontSize', 10);
title('Sau hiệu chuẩn 256 mẫu (15 mẫu COM12)', 'FontName', 'Times New Roman', 'FontSize', 11);
xlabel('Mẫu (10 Hz)', 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('Góc nghiêng (độ)', 'FontName', 'Times New Roman', 'FontSize', 10);
legend({'RR (Roll thô)', 'RF (Roll lọc)', 'PR (Pitch thô)', 'PF (Pitch lọc)'}, ...
    'Location', 'east', 'FontName', 'Times New Roman', 'FontSize', 8.5);

out2 = fullfile(img_dir, 'fig_4_uart_static_cal.png');
exportgraphics(fig2, out2, 'Resolution', 300);
close(fig2);

fprintf('MATLAB_PLOTS_SAVED:\n  %s\n  %s\n', out1, out2);
