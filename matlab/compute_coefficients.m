% COMPUTE_COEFFICIENTS  Tustin discretisation of H(s) = 2/(s^2 + s + 1)
% Prints the difference-equation coefficients used in the firmware and
% verifies stability and DC gain.

clear; clc;

Ts = 0.02;                       % sampling period [s] (fs = 50 Hz)
H  = tf(2, [1 1 1]);
Hd = c2d(H, Ts, 'tustin');

[num, den] = tfdata(Hd, 'v');
b = num / den(1);
a = den / den(1);

fprintf('b0 = %.11f\nb1 = %.11f\nb2 = %.11f\n', b);
fprintf('a1 = %.8f\na2 = %.8f\n', a(2), a(3));

p = roots(a);
fprintf('\nPoles: %.4f %+.4fj  |p| = %.5f  (exp(-zeta*wn*Ts) = %.5f)\n', ...
        real(p(1)), imag(p(1)), abs(p(1)), exp(-0.5*1*Ts));
fprintf('DC gain H(z=1) = %.6f (continuous: 2)\n', sum(b)/sum(a));
