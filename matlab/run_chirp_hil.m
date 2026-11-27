% RUN_CHIRP_HIL  Hardware-in-the-Loop frequency-sweep (chirp) test
%
% A logarithmic chirp 0.04 -> 2 Hz (80 s) is streamed to the ATmega328P
% low-pass filter at fs = 50 Hz. The output is compared live with the ideal
% continuous-time response, recorded to video and saved.
%
% Requirements: MATLAB R2019b+ (serialport), firmware/lowpass_filter flashed.
% Edit PORT below to match your system (e.g. "COM4", "/dev/ttyUSB0").

clear; clc; close all;

PORT = "COM4";
BAUD = 250000;

fs = 50;  Ts = 1/fs;
duration = 80;                    % [s]
N = fs*duration;
t = (0:N-1)*Ts;

outDir = fullfile(fileparts(mfilename('fullpath')), '..', 'media');
if ~exist(outDir, 'dir'), mkdir(outDir); end

% Logarithmic chirp: f(t) = f0*r^(t/T),  phase = 2*pi*f0*T*(r^(t/T) - 1)/ln(r)
f0 = 0.04;
f1 = 2.0;
r  = f1/f0;
f_inst  = f0*(r.^(t/duration));
phase   = 2*pi*f0*duration*((r.^(t/duration)) - 1)/log(r);
x_total = single(1.0*sin(phase));

H_ideal = tf(2, [1 1 1]);
y_ideal = lsim(H_ideal, double(x_total), t)';
y_ard   = zeros(1, N, 'single');

s = serialport(PORT, BAUD);
s.Timeout = 2;                    % do not hang forever if a packet is lost
cleanupPort = onCleanup(@() delete(serialportfind));
pause(2);                         % wait for the board to reset after opening the port
flush(s);
write(s, uint8([170, 0]), "uint8");   % [0xAA, 0x00] -> reset filter state

fig = figure('Name', 'Frequency sweep (chirp) on ATmega328P', ...
             'Color', 'w', 'Position', [100, 100, 1150, 680], 'Resize', 'off');

subplot(3, 1, [1 2]);
hIn  = animatedline('Color', [0.78 0.78 0.78], 'LineWidth', 1.1, 'DisplayName', 'Chirp input');
hOut = animatedline('Color', [0.1 0.4 0.9],    'LineWidth', 2.0, 'DisplayName', 'Arduino output (ATmega328P)');
hRef = animatedline('Color', 'r', 'LineStyle', '--', 'LineWidth', 1.3, 'DisplayName', 'Ideal continuous H(s)');
grid on; xlim([0 duration]); ylim([-2.5 2.5]);
ylabel('Amplitude');
title('Response of H(s) = 2 / (s^2 + s + 1) to a swept-frequency input, 0.04 Hz \rightarrow 2.0 Hz');
legend('Location', 'northeast');

ax2 = subplot(3, 1, 3);
hFreq = animatedline('Color', [0.1 0.6 0.3], 'LineWidth', 1.8, 'DisplayName', 'Instantaneous frequency f(t)');
hold on;
yline(0.1125, 'k:',  'LineWidth', 1.2, 'DisplayName', 'Resonance (f_r \approx 0.11 Hz)');
yline(0.2025, 'r--', 'LineWidth', 1.2, 'DisplayName', '-3 dB cutoff (f_c \approx 0.20 Hz)');
set(ax2, 'YScale', 'log');
grid on; xlim([0 duration]); ylim([0.03 2.5]);
yticks([0.05 0.1 0.2 0.5 1 2]);
yticklabels({'0.05', '0.1', '0.2', '0.5', '1', '2'});
xlabel('Time [s]'); ylabel('Frequency [Hz]');
legend('Location', 'northwest');

videoName = fullfile(outDir, 'chirp_response_hil.mp4');
v = VideoWriter(videoName, 'MPEG-4');
v.FrameRate = 25;
v.Quality = 95;
open(v);
cleanupVideo = onCleanup(@() close(v));

fprintf('Recording in progress (%d s)... Do not minimise the figure window.\n', duration);
tStart = tic;

for n = 1:N
    % Send sample: [0xAA, 0x55, float x]
    x_bytes = typecast(x_total(n), 'uint8');
    write(s, [uint8([170, 85]), x_bytes], "uint8");

    % Read reply: [0xAA, 0x55, float x, float y] -> y is bytes 7..10
    rxRaw = read(s, 10, "uint8");
    y_val = typecast(uint8(rxRaw(7:10)), 'single');
    y_ard(n) = y_val;

    addpoints(hIn,   t(n), double(x_total(n)));
    addpoints(hOut,  t(n), double(y_val));
    addpoints(hRef,  t(n), y_ideal(n));
    addpoints(hFreq, t(n), f_inst(n));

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

exportgraphics(fig, fullfile(outDir, 'chirp_response_hil.png'), 'Resolution', 300);
save(fullfile(outDir, 'chirp_data.mat'), 't', 'x_total', 'y_ard', 'y_ideal', 'f_inst', 'fs', 'Ts');

fprintf('\nMax error, Arduino vs ideal continuous: %.2e\n', max(abs(double(y_ard) - y_ideal)));
