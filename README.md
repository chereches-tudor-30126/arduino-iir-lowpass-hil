# Second-Order Low-Pass Filter on ATmega328P — Hardware-in-the-Loop Validation

A 2nd-order low-pass filter, `H(s) = 2 / (s² + s + 1)`, discretised with the **Tustin (bilinear) transform** and implemented in **bare-metal C on an ATmega328P (Arduino)**. The filter runs on the microcontroller; MATLAB acts as the signal generator and the measuring instrument over a custom **interrupt-driven UART protocol** (Hardware-in-the-Loop). Step and frequency-sweep experiments are compared live against the ideal continuous-time system.

**Result:** the microcontroller output matches the continuous-time reference to a maximum error of **4.2·10⁻⁴** on the chirp test (< 0.025 % of the steady-state value).

![Chirp response](media/chirp_response_hil.png)

| Experiment | Video |
|---|---|
| Frequency sweep, 0.04 → 2 Hz, 80 s | [`media/chirp_response_hil.mp4`](media/chirp_response_hil.mp4) |
| Unit step, 16 s | [`media/step_response_hil.mp4`](media/step_response_hil.mp4) |

![Step response](media/step_response_hil.png)

---

## Highlights

- **Control theory → embedded code:** analytical reference values (resonance, −3 dB cutoff, overshoot, settling time) derived by hand, then verified experimentally on hardware.
- **Register-level UART** (no `Serial` library): 250 000 baud, 0 % baud-rate error, RX and TX interrupts.
- **Lock-free circular buffers** (RX 128 B, TX 256 B), one writer per index, power-of-two sizes with mask wrap-around.
- **3-state receive state machine** with header-based resynchronisation.
- **Bit-exact float exchange:** IEEE-754 single precision on both sides (AVR `float` = MATLAB `single`), so bytes are sent without conversion.
- **Real-time HIL loop** paced on an absolute clock, with automatic live plotting and video recording.

## System overview

```
┌──────────────┐   x[n]  (6 bytes)      ┌──────────────────┐
│  MATLAB (PC) │ ─────────────────────► │   ATmega328P     │
│  generates   │   USB-serial, 250 kbd  │   computes y[n]  │
│  x[n], plots │ ◄───────────────────── │   from H(z)      │
│  y[n]        │   x[n], y[n] (10 bytes)└──────────────────┘
└──────────────┘
```

Every `Ts = 20 ms` MATLAB sends one sample and waits for the reply. A full exchange (6 bytes in, 10 bytes out, 10 bits per byte on the wire) takes 16 · 40 µs = 0.64 ms, i.e. 3.2 % of the sampling period.

## Theory: reference values for H(s) = 2 / (s² + s + 1)

`K = 2`, `ωn = 1 rad/s`, `ζ = 0.5`.

| Quantity | Formula | Value |
|---|---|---|
| Resonant frequency | `ωr = ωn·√(1 − 2ζ²)` | 0.707 rad/s (≈ 0.1125 Hz) |
| Resonant peak | `Mr = K / (2ζ·√(1 − ζ²))` | ≈ 2.31 |
| −3 dB cutoff (re. DC gain) | `ωt⁴ − ωt² − 1 = 0` | 1.272 rad/s (≈ 0.2025 Hz) |
| Steady-state (step) | `y(∞) = K` | 2 |
| Overshoot | `σ = exp(−πζ / √(1 − ζ²))` | ≈ 16.3 % |
| Peak time | `tp = π / (ωn·√(1 − ζ²))` | ≈ 3.63 s |
| Settling time (2 %) | `tr ≈ 4 / (ζ·ωn)` | ≈ 8 s |

## Design choices

| Parameter | Value | Rationale |
|---|---|---|
| Sampling rate | `fs = 50 Hz` (`Ts = 20 ms`) | Highest frequency of interest is 2 Hz (|H| ≈ 0.013 there), so `fs` is 25× higher. 20 ms leaves ample margin over the 0.64 ms communication time. |
| Discretisation | Tustin (bilinear) | Maps the left half-plane into the unit disc, so stability is preserved. Frequency warping is ≈ 0.5 % at 2 Hz and negligible near the cutoff, so no pre-warping is needed. |
| Number format | 32-bit `float` | Identical to MATLAB `single`; bytes are exchanged without conversion. |
| UART | 250 000 baud | `UBRR = 16·10⁶ / (16·250000) − 1 = 3` exactly → 0 % baud error at 16 MHz. |
| Chirp | 0.04 → 2 Hz, 80 s, logarithmic | Starts below resonance and ends far above cutoff; log sweep covers decades uniformly and is slow compared to the system time constant (1/(ζωn) = 2 s). |
| Step | amplitude 1, 16 s | Twice the settling time, so the steady state is clearly visible. |

## Discretisation

Substituting `s → (2/Ts)·(z − 1)/(z + 1)` with `c = 2/Ts = 100` and multiplying by `(z + 1)²`:

```
                     2 (z + 1)²
H(z) = ─────────────────────────────────────────────
        c²(z − 1)² + c(z² − 1) + (z + 1)²

        2z² + 4z + 2
     = ─────────────────────────────      (c = 100)
        10101 z² − 19998 z + 9901
```

Normalising to the `z⁻¹` form:

```
H(z) = (b0 + b1·z⁻¹ + b2·z⁻²) / (1 + a1·z⁻¹ + a2·z⁻²)

b0 = b2 = 2/10101     ≈ 1.98·10⁻⁴      b1 = 2·b0
a1 = −19998/10101     ≈ −1.9798         a2 = 9901/10101 ≈ 0.9802
```

Direct Form I difference equation (this is what runs on the MCU):

```
y[n] = b0·x[n] + b1·x[n−1] + b2·x[n−2] − a1·y[n−1] − a2·y[n−2]
```

**Sanity checks**

- DC gain: `H(z=1) = 8/10101 ÷ 4/10101 = 2`, same as `H(s=0)`.
- Poles: `z = 0.9899 ± 0.0171j`, `|z| = 0.99005 = exp(−ζ·ωn·Ts) < 1` → stable, and they correspond to the continuous poles `−0.5 ± 0.866j` through `z = e^{sTs}`.
- The same coefficients come out of `c2d(tf(2,[1 1 1]), 0.02, 'tustin')` — see [`matlab/compute_coefficients.m`](matlab/compute_coefficients.m).

## Communication protocol

Floats are 4 bytes, least-significant byte first (native for both AVR and MATLAB `single`). Header byte `0xAA` allows resynchronisation.

| Direction | Content | Bytes | Purpose |
|---|---|---|---|
| PC → MCU | `0xAA 0x55 <x>` | 6 | input sample |
| PC → MCU | `0xAA 0x00` | 2 | reset filter state to zero |
| MCU → PC | `0xAA 0x55 <x> <y>` | 10 | echoed input and filter output |

The reset command is sent at the start of each experiment, because the difference equation assumes zero initial conditions (as does `lsim`).

## Firmware design

UART is configured directly through registers:

```c
UBRR0H = 0; UBRR0L = 3;                                  // 250000 baud
UCSR0A = 0;                                              // normal speed
UCSR0B = (1 << RXCIE0) | (1 << RXEN0) | (1 << TXEN0);    // RX interrupt, RX+TX enabled
UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);                  // 8N1
```

- **Receive ISR** (`USART_RX_vect`): pushes each byte into `rxBuf[128]`; the byte is dropped if the buffer is full.
- **Transmit ISR** (`USART_UDRE_vect`): sends the next byte from `txBuf[256]` and disables itself when the buffer is empty (otherwise it would fire continuously). `uart_queue_byte()` enqueues a byte and re-enables the interrupt. 256 bytes hold 25 response packets.
- **Shared variables are `volatile`**, and each index has a single writer, so no critical sections are needed.
- **Receive state machine** in `loop()`: state 0 waits for `0xAA`, state 1 reads the packet type, state 2 collects the 4 payload bytes (taken unconditionally, since a float may contain any byte value, including `0xAA`).

```
         0xAA            0x55
   (0) ───────► (1) ───────────► (2) ──4 bytes──► compute y[n], send reply, back to (0)
                 │ 0x00: reset state, back to (0)
                 │ 0xAA: stay in (1)
                 └ other: back to (0)
```

## Experimental validation

Both MATLAB scripts follow the same structure: (1) generate the input (`single`) and the ideal response with `lsim`; (2) open the serial port, flush, send the reset command; (3) for each `n`, send `[170, 85, x]`, read 10 bytes and convert bytes 7–10 to `y[n]` with `typecast`; (4) update the live plot, save one video frame every 2 samples (25 FPS, real time) and wait until `n·Ts` on the absolute clock (`toc`); (5) save image, data, and print the maximum error versus the ideal system.

### Frequency sweep

Logarithmic chirp of amplitude 1, `r = f1/f0 = 50`:

```
f(t) = f0 · r^(t/T),      x(t) = sin φ(t),      φ(t) = 2π·f0·T / ln r · (r^(t/T) − 1)
```

The sweep passes the resonance at `t = T·ln(fr/f0)/ln r ≈ 21 s` and the cutoff at ≈ 33 s. Expected: gain ≈ 2 at the start, a peak of ≈ 2.31 around 21 s, then −40 dB/decade roll-off (|H| ≈ 0.013 at 2 Hz).

### Unit step

Input `ones(1, N, 'single')`, `N = 800` (16 s). Expected: output rises from 0 to `y(∞) = 2` with a peak of ≈ 2.33 at `t ≈ 3.6 s`.

### Results

- Maximum error vs. the ideal continuous model on the chirp test: **4.2·10⁻⁴** (< 0.025 % of the steady-state value). Sources: Tustin approximation, 32-bit arithmetic, and `lsim` signal interpolation.
- The step test shows a larger absolute deviation than the chirp (on the order of 10⁻², mostly during the transient), because the Tustin step response is slightly delayed relative to the continuous one (≈ half a sample). The exact figure is printed by `run_step_hil.m`.

## Repository structure

```
.
├── firmware/lowpass_filter/lowpass_filter.ino   # ATmega328P firmware (bare-metal UART + filter)
├── matlab/
│   ├── compute_coefficients.m                    # Tustin discretisation, prints coefficients
│   ├── run_step_hil.m                            # HIL step-response test
│   └── run_chirp_hil.m                           # HIL frequency-sweep test
├── media/                                        # result plots and recordings
├── LICENSE
└── README.md
```

## How to run

**Hardware:** an Arduino Uno/Nano (ATmega328P @ 16 MHz) connected over USB.
**Software:** Arduino IDE (or `arduino-cli`), MATLAB R2019b or newer (`serialport`, Control System Toolbox for `tf`/`lsim`/`c2d`).

1. Open `firmware/lowpass_filter/lowpass_filter.ino` and upload it to the board.
2. Close the Arduino Serial Monitor (it would hold the port).
3. In `matlab/run_step_hil.m` and `matlab/run_chirp_hil.m`, set `PORT` to your serial port (e.g. `"COM4"` or `"/dev/ttyUSB0"`).
4. Run `run_step_hil.m` (16 s) or `run_chirp_hil.m` (80 s) and keep the figure window visible and un-minimised while it records.
5. Results are written to `media/`.

## Limitations and possible extensions

- **Sampling is paced by the PC**, so it has a small jitter. A standalone implementation would sample on the microcontroller with a 50 Hz timer interrupt, taking the input from the ADC and driving the output through PWM or an external DAC.
- `read` in MATLAB is blocking: if a packet is lost the script waits until the serial timeout (set to 2 s in the scripts).
- Direct Form I with `float` is fine at this pole location (`|z| ≈ 0.99`); a fixed-point (Q15/Q31) implementation would be faster on an 8-bit AVR without an FPU, and a biquad in transposed form II would improve numerical robustness for poles closer to the unit circle.
- Possible next steps: closed-loop control with this filter in the loop, measuring the real execution time per sample, comparing against other discretisation methods (ZOH, matched pole-zero).

## About

Developed as coursework for *Systems Theory 2* — Automation and Applied Informatics, Technical University of Cluj-Napoca (TUC-N).

Author: **Tudor-Mihai Chereches** · [GitHub](https://github.com/chereches-tudor-30126) · [LinkedIn](linkedin.com/in/tudor-mihai-chereches)

Licensed under the [MIT License](LICENSE).
