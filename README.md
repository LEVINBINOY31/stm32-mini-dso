# Mini DSO + Variable Square Wave Generator

A low-cost digital storage oscilloscope built on the **STM32F411 “Black Pill”**, paired with a **TL072 square wave generator** that provides its own test signal. Hand-wired on perfboard.

![Complete setup](images/full_setup.jpg)

## Features

- ADC sampling driven by a hardware timer and DMA, up to **500 kSa/s**
- 320 × 240 colour TFT, 8 × 6 division grid, DMA strip rendering
- 0.1–10 V/div and 20 µs–100 ms/div
- Live Vpp, average and frequency readout
- Software trigger with hysteresis, interpolation and 1-division pre-trigger
- Autoscale, run/stop, single-shot capture
- Two time cursors with ΔT and 1/ΔT
- Filters: off, 4-point and 16-point moving average, 3-point median
- Auto / Analog / Digital signal modes
- Supply voltage measured from the internal reference for better accuracy

![Scope showing a 1.12 kHz square wave](images/scope_closeup.jpg)

## Hardware

| Part | Qty | Purpose |
|---|---|---|
| STM32F411 Black Pill | 1 | Sampling, processing, display control |
| 2.4″ SPI TFT, 320 × 240 (ILI9341-type) | 1 | Waveform display |
| Tactile push buttons | 4 | Menu control |
| Divider resistors (≈97.1 kΩ and ≈9.8 kΩ measured) | — | Input attenuator |
| TL072 dual JFET op-amp | 1 | Relaxation oscillator |
| Potentiometers | 3 | Signal generator adjustment |
| Timing capacitor and feedback resistors | — | Oscillator network |
| BNC connectors | 2 | Scope input, generator output |
| 9 V batteries | 2 | Dual supply for the op-amp |
| USB-C cable | 1 | Power and programming for the Black Pill |
| Perfboards | 2 | One for the scope, one for the generator |

## Circuit overview

![Circuit diagram](images/circuit_diagram.png)

```mermaid
flowchart LR
    B1[9 V batteries x2] --> G[TL072 oscillator]
    G --> O[BNC out]
    O -. test lead .-> I[BNC in]
    I --> D[Resistor divider]
    D --> A[PA3 / ADC1]
    A --> M[STM32F411]
    K[4 buttons] --> M
    M -->|SPI1| T[TFT display]
    U[USB-C] --> M
```

### Pin connections

| STM32 pin | Connects to |
|---|---|
| PA5 | TFT SCK |
| PA7 | TFT MOSI (SDI) |
| PB0 | TFT DC |
| PB1 | TFT CS |
| 3V3 | TFT RESET |
| 5V | TFT VCC and LED |
| GND | TFT GND, buttons, divider, BNC shell |
| PA3 | Input divider midpoint |
| PA1 | OK button |
| PA2 | PLUS button |
| PA6 | MINUS button |
| PA4 | BACK button |

Each button connects its pin to GND. Internal pull-ups are used, so no external resistors are needed.

### Input stage

```
BNC centre ──[ 97.1 kΩ ]──┬── PA3
                          │
                        [ 9.8 kΩ ]
                          │
BNC shell ────────────────┴── GND
```

- Attenuation: (97.1 + 9.8) / 9.8 = **10.91 : 1**
- Theoretical full scale: 3.3 V × 10.91 ≈ **36 V**
- Input resistance: ≈ 107 kΩ
- Resolution: ≈ 8.8 mV per ADC count

The input is **DC-coupled and positive-only**. The series resistor limits current, but there are no dedicated clamp diodes. Voltages below 0 V are not measured.

### Square wave generator

The TL072 is wired as a relaxation (astable) oscillator. A capacitor on the inverting input charges and discharges through a timing resistance, and the output flips each time it crosses the threshold set by the feedback divider.

```
                 ┌──────[ R ]──────┐
                 │     |\          │
                 ├─────|- \        │
                 │     |   >───────┴──┬── OUT (BNC)
               [ C ]  ┌|+ /           │
                 │    ||/           [ R1 ]
                GND   └───────────────┤
                                    [ R2 ]
                                      │
                                     GND
```

The op-amp is powered from the two batteries in series: the junction is ground, giving about ±9 V.

Frequency:

    β = R2 / (R1 + R2)
    f = 1 / (2 · R · C · ln((1 + β) / (1 − β)))

Reference design values: R1 = 35 kΩ, R2 = 30 kΩ, R = 50 kΩ, C = 0.01 µF. This gives β = 0.462 and f ≈ 1 kHz. The values on the built board may differ. Frequency is inversely proportional to R.

## Firmware

Source: [`stm32_scope/stm32_scope.ino`](stm32_scope/stm32_scope.ino)

### Data path

1. **TIM2** triggers **ADC1** at an exact sample rate.
2. **DMA2 Stream0** moves samples into one of two buffers, without CPU involvement.
3. The CPU filters, measures and finds the trigger point.
4. The next capture runs in the other buffer while the current frame is drawn.
5. The plot is rendered in 30-row strips and sent by **DMA2 Stream3** over SPI1 in 16-bit mode.

```mermaid
flowchart TD
    S[Setup: LCD, ADC, VDDA, buttons] --> B[Handle buttons]
    B --> C{Capture finished?}
    C -->|Yes| P[Filter, analyse, trigger]
    C -->|No| N[Start capture if idle and running]
    P --> N
    N --> R{Anything new?}
    R -->|Yes| D[Draw plot, header, footer]
    R -->|No| B
    D --> B
```

The DMA and timer are configured directly through registers. For example, this starts a capture stream:

```cpp
// CH0, prio high, 16-bit both sides, MINC, periph->mem, EN
DMA2_Stream0->CR = (2u << 16) | (1u << 13) | (1u << 11) | (1u << 10) | 1u;
```

### Signal processing

- **Frequency:** timed between rising crossings of the mid-level, with 12% hysteresis and interpolation between samples.
- **Trigger:** automatic mid-level with 10% hysteresis. Rising edge in analog mode, either edge in digital mode.
- **Digital detection:** a signal counts as digital when at least 90% of samples sit near its minimum or maximum.
- **Autoscale:** tries 500 k, 20 k and 2 kSa/s, then picks V/div, time/div and offset.

## Controls

| Button | Action |
|---|---|
| OK | Next menu option |
| PLUS / MINUS | Change the selected option |
| BACK | Jump to RUN/STOP |

Menu options: Autoscale, V/div, S/div, Offset, T-Offset, Filter, Run/Stop, Mode, Single, Clear cursors, Reset, Probe (1× / 10.91×), Update rate (Fast / 100 ms / 300 ms), Cursor 1, Cursor 2.

## Build and upload

1. Install the Arduino IDE and add the **STM32duino** (STM32 by STMicroelectronics) core.
2. Install the **Adafruit GFX** library (used only for text).
3. Select **Generic STM32F4 series → BlackPill F411CE**.
4. Choose **STM32CubeProgrammer (DFU)** as the upload method.
5. Hold **BOOT0**, tap **NRST**, release BOOT0, then upload.

If you use different divider resistors, update `R_SERIES_OHM` and `R_SHUNT_OHM`.

## Testing

1. Connect the generator BNC output to the scope input.
2. Select **Autoscale** and press PLUS.
3. A square wave should appear. The build in the photos reads about 1.12 kHz.

## Limitations

- **Negative voltages are clipped.** The generator runs from a dual supply, so its output is expected to swing both sides of 0 V. The scope shows only the positive part, so the Vpp reading would be about half the true value.
- Usable up to a few tens of kHz. At 500 kSa/s, 50 kHz gives only 10 samples per cycle.
- Faster time bases are interpolated between samples.
- The low input resistance does not suit standard 10× probes.
- **Never connect mains or high-voltage circuits.**

## Future scope

- Level shifting for negative voltages, and input clamp diodes
- Buffered input stage for higher sample rates
- FFT view
- Triangle and sine outputs
- PCB, enclosure and battery operation
- Waveform export over USB

## Project report

The full academic report, with the design background, calculations and testing, is in [`docs/Mini_DSO_Project_Report.pdf`](docs/Mini_DSO_Project_Report.pdf).

## Team

Levin Binoy, Nandhana Sujith N.P, Prakasini C.K, Sachin P Mathew

Department of Electronics & Communication Engineering, Amal Jyothi College of Engineering (Autonomous), November 2026.

Guided by Mr. Agi Joseph George, Ms. Indu Reena Varughese and Dr. Godwinraj D.
