/*
 * Second-order low-pass filter on an ATmega328P (Arduino Uno / Nano)
 *
 *   H(s) = 2 / (s^2 + s + 1)      K = 2, wn = 1 rad/s, zeta = 0.5
 *
 * Discretised with the Tustin (bilinear) transform at Ts = 20 ms (fs = 50 Hz)
 * and implemented as a Direct Form I difference equation:
 *
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *
 * The PC (MATLAB) acts as signal generator and measurement instrument
 * (Hardware-in-the-Loop). Communication runs over the USB-serial link at
 * 250 000 baud, 8N1. UART is configured directly through registers and is
 * interrupt-driven, using two circular buffers (RX 128 B, TX 256 B).
 *
 * Protocol (all floats are IEEE-754 single precision, little-endian,
 * i.e. the native AVR / MATLAB single byte order):
 *   PC  -> MCU : 0xAA 0x55 <x: 4 bytes>            input sample      (6 bytes)
 *   PC  -> MCU : 0xAA 0x00                          reset filter state (2 bytes)
 *   MCU -> PC  : 0xAA 0x55 <x: 4 bytes> <y: 4 bytes> echoed x and y  (10 bytes)
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <stdbool.h>

// ---------------------------------------------------------------------------
// Filter coefficients (Tustin, Ts = 0.02 s). Same as MATLAB:
//   c2d(tf(2,[1 1 1]), 0.02, 'tustin')
// ---------------------------------------------------------------------------
const float b0 =  0.00019800020f;
const float b1 =  0.00039600040f;
const float b2 =  0.00019800020f;
const float a1 = -1.97980398f;
const float a2 =  0.98019998f;

// ---------------------------------------------------------------------------
// Circular buffers. Each index has exactly one writer (ISR or loop()),
// so no locking is required. Size is a power of two -> wrap with a mask.
// ---------------------------------------------------------------------------
volatile uint8_t rxBuf[128];
volatile uint8_t rxHead = 0;   // written by RX ISR
volatile uint8_t rxTail = 0;   // written by loop()

volatile uint8_t txBuf[256];   // uint8_t index wraps naturally at 256
volatile uint8_t txHead = 0;   // written by loop()
volatile uint8_t txTail = 0;   // written by UDRE ISR

// Filter memory (global to persist between samples)
float x1 = 0.0f, x2 = 0.0f;    // x[n-1], x[n-2]
float y1 = 0.0f, y2 = 0.0f;    // y[n-1], y[n-2]

// ---------------------------------------------------------------------------
// UART receive interrupt: push the incoming byte into rxBuf (drop if full)
// ---------------------------------------------------------------------------
ISR(USART_RX_vect) {
  uint8_t data = UDR0;
  uint8_t nextHead = (rxHead + 1) & 0x7F;
  if (nextHead != rxTail) {
    rxBuf[rxHead] = data;
    rxHead = nextHead;
  }
}

// ---------------------------------------------------------------------------
// UART data-register-empty interrupt: send the next byte from txBuf.
// When the buffer is empty, disable the interrupt (otherwise it would fire
// continuously).
// ---------------------------------------------------------------------------
ISR(USART_UDRE_vect) {
  if (txHead == txTail) {
    UCSR0B &= ~(1 << UDRIE0);
  } else {
    UDR0 = txBuf[txTail++];
  }
}

// Queue one byte for transmission and (re-)enable the UDRE interrupt
static inline void uart_queue_byte(uint8_t data) {
  uint8_t nextHead = txHead + 1;
  while (nextHead == txTail) {}          // wait if the buffer is full
  txBuf[txHead] = data;
  txHead = nextHead;
  UCSR0B |= (1 << UDRIE0);
}

// Queue a response packet: 0xAA 0x55 <x> <y>
static inline void uart_queue_packet(float x, float y) {
  const uint8_t* px = (const uint8_t*)&x;
  const uint8_t* py = (const uint8_t*)&y;

  uart_queue_byte(0xAA);
  uart_queue_byte(0x55);

  uart_queue_byte(px[0]); uart_queue_byte(px[1]);
  uart_queue_byte(px[2]); uart_queue_byte(px[3]);

  uart_queue_byte(py[0]); uart_queue_byte(py[1]);
  uart_queue_byte(py[2]); uart_queue_byte(py[3]);
}

void setup() {
  cli();

  // UART: 250 000 baud @ 16 MHz -> UBRR = 16e6 / (16 * 250000) - 1 = 3 (0 % error)
  UBRR0H = 0;
  UBRR0L = 3;
  UCSR0A = 0;                                            // normal speed
  UCSR0B = (1 << RXCIE0) | (1 << RXEN0) | (1 << TXEN0);  // RX interrupt, RX + TX on
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);                // 8 data bits, no parity, 1 stop

  sei();
}

void loop() {
  // Receive state machine
  //   0: wait for header 0xAA
  //   1: read packet type (0x55 = sample, 0x00 = reset)
  //   2: collect the 4 bytes of x
  static uint8_t state = 0;
  static uint8_t rawX[4];
  static uint8_t byteIdx = 0;

  while (rxHead != rxTail) {
    uint8_t b = rxBuf[rxTail];
    rxTail = (rxTail + 1) & 0x7F;

    if (state == 0) {
      if (b == 0xAA) state = 1;
    }
    else if (state == 1) {
      if (b == 0x55) {
        byteIdx = 0;
        state = 2;
      } else if (b == 0x00) {
        // Command [0xAA, 0x00]: reset initial conditions to zero
        x1 = 0.0f; x2 = 0.0f;
        y1 = 0.0f; y2 = 0.0f;
        state = 0;
      } else if (b != 0xAA) {
        state = 0;                 // unknown type -> resynchronise
      }                            // (b == 0xAA: stay in state 1)
    }
    else if (state == 2) {
      // Payload bytes are taken unconditionally: a float can contain any byte value
      rawX[byteIdx++] = b;
      if (byteIdx == 4) {
        float x0;
        uint8_t* px = (uint8_t*)&x0;
        px[0] = rawX[0]; px[1] = rawX[1];
        px[2] = rawX[2]; px[3] = rawX[3];

        // Difference equation (Direct Form I)
        float y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;

        // Shift the filter memory (oldest value first)
        x2 = x1;
        x1 = x0;
        y2 = y1;
        y1 = y0;

        uart_queue_packet(x0, y0);
        state = 0;
      }
    }
  }
}
