% RUN_STEP_HIL  Hardware-in-the-Loop unit-step test of the ATmega328P filter
%
% MATLAB sends one input sample every Ts = 20 ms, the microcontroller
% filters it and returns y[n]. The result is plotted live, compared with the
% ideal continuous-time response (lsim), recorded to video and saved.
%
% Requirements: MATLAB R2019b+ (serialport), firmware/lowpass_filter flashed.
% Edit PORT below to match your system (e.g. "COM4", "/dev/ttyUSB0").

clear; clc; close all;

PORT = "COM4";
BAUD = 250000;

fs = 50;  Ts = 1/fs;
duration = 16;                    % [s] ~ 2x settling time
N = fs*duration;
t = (0:N-1)*Ts;

outDir = fullfile(fileparts(mfilename('fullpath')), '..', 'media');
if ~exist(outDir, 'dir'), mkdir(outDir); end

x_total = ones(1, N, 'single');   % unit step

H_ideal = tf(2, [1 1 1]);
y_ideal = lsim(H_ideal, double(x_total), t)';
y_ard   = zeros(1, N, 'single');

s = serialport(PORT, BAUD);
s.Timeout = 2;                    % do not hang forever if a packet is lost
cleanupPort = onCleanup(@() delete(serialportfind));
pause(2);                         % wait for the board to reset after opening the port
flush(s);
write(s, uint8([170, 0]), "uint8");   % [0xAA, 0x00] -> reset filter state

fig = figure('Name', 'Unit-step response on ATmega328P', ...
             'Color', 'w', 'Position', [100, 100, 1100, 600], 'Resize', 'off');

hIn  = animatedline('Color', [0.78 0.78 0.78], 'LineWidth', 1.4, 'DisplayName', 'Step input u(t) = 1');
hOut = animatedline('Color', [0.1 0.4 0.9],    'LineWidth', 2.2, 'DisplayName', 'Arduino output (ATmega328P)');
hRef = animatedline('Color', 'r', 'LineStyle', '--', 'LineWidth', 1.4, 'DisplayName', 'Ideal continuous H(s)');
hold on;
yline(2, 'DisplayName', 'Steady state');

grid on; xlim([0 duration]); ylim([0 2.6]);
xlabel('Time [s]'); ylabel('Amplitude');
title('Step response of H(s) = 2 / (s^2 + s + 1)');
legend('Location', 'southeast');

videoName = fullfile(outDir, 'step_response_hil.mp4');
v = VideoWriter(videoName, 'MPEG-4');
v.FrameRate = 25;
v.Quality = 95;
open(v);
cleanupVideo = onCleanup(@() close(v));

fprintf('Recording step response (%d s)... Do not cover the figure window.\n', duration);
tStart = tic;

for n = 1:N
    % Send sample: [0xAA, 0x55, float x]
    x_bytes = typecast(x_total(n), 'uint8');
    write(s, [uint8([170, 85]), x_bytes], "uint8");

    % Read reply: [0xAA, 0x55, float x, float y] -> y is bytes 7..10
    rxRaw = read(s, 10, "uint8");
    y_val = typecast(uint8(rxRaw(7:10)), 'single');
    y_ard(n) = y_val;

    addpoints(hIn,  t(n), double(x_total(n)));
    addpoints(hOut, t(n), double(y_val));
    addpoints(hRef, t(n), y_ideal(n));

    % One video frame every 2 samples (40 ms -> 25 FPS, real time)
    if mod(n, 2) == 0
        drawnow;
        writeVideo(v, getframe(fig));
    end

    % Pace the loop on the absolute clock -> fixed Ts
    while toc(tStart) < n*Ts
        pause(0.001);
    end
end

clear s cleanupPort;
close(v);
clear cleanupVideo;

exportgraphics(fig, fullfile(outDir, 'step_response_hil.png'), 'Resolution', 300);
save(fullfile(outDir, 'step_data.mat'), 't', 'x_total', 'y_ard', 'y_ideal', 'fs', 'Ts');

fprintf('\nMax error, Arduino vs ideal continuous: %.2e\n', max(abs(double(y_ard) - y_ideal)));
