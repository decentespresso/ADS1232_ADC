# ADS1232_ADC

Thread-safe Arduino/ESP32 library for the [ADS1232](https://www.ti.com/product/ADS1232) 24-bit analog-to-digital converter, designed for load cell and weight scale applications.

Features:

- FreeRTOS background sampling task (no polling needed)
- Mutex-protected data access — safe to read from any task/core
- Ring buffer with configurable averaging window and outlier rejection
- Multi-instance support (multiple load cells on one ESP32)
- Calibration and tare helpers
- Power-down / power-up control
- Debug callback with structured snapshot info
- Signal timeout detection for ADC fault monitoring
- Conversion timing diagnostics (SPS, settling time)
- Reverse output for flexible load-cell wiring

Based on [HX711_ADC](https://github.com/olkal/HX711_ADC) by Olav Kallhovd. Original ADS1232 port by Sofronio Chen.

## Installation

### PlatformIO

Add to `platformio.ini`:

```ini
lib_deps =
    https://github.com/decentespresso/ADS1232_ADC.git
```

### Arduino IDE

Download this repository as a ZIP and install via **Sketch > Include Library > Add .ZIP Library**.

## Wiring

| ADS1232 Pin | ESP32 GPIO | Description |
|-------------|------------|-------------|
| DOUT        | any input  | Data output (active low when ready) |
| SCLK        | any output | Serial clock |
| PDWN        | any output | Power down (HIGH = on, LOW = off) |
| A0          | any output | Channel select (optional, pass `255` to skip) |

Connect load cell excitation and signal lines to the ADS1232 analog inputs per the [datasheet](https://www.ti.com/lit/ds/symlink/ads1232.pdf).

ADS1232 gain is set by the GAIN0/GAIN1 pins. The A0 pin selects the input channel when it is wired; SCLK pulses do not select gain or channel.

## Quick Start

### Background Sampling (recommended)

```cpp
#include <ADS1232_ADC.h>

// ADS1232_ADC(dout, sck, pdwn, a0, samples, ignoreHighest, ignoreLowest)
ADS1232_ADC scale(11, 12, 13, 255, 16, true, true);

void setup() {
    Serial.begin(115200);

    scale.begin();                    // Initialize pins, power up
    scale.start(2000, true);          // 2s stabilization + tare
    scale.setCalFactor(1234.56);      // Set calibration factor
    scale.beginTask(100);             // Background sampling every 100ms
}

void loop() {
    float weight = scale.getData();
    if (isfinite(weight)) Serial.printf("Weight: %.2f g\n", weight);
    delay(200);
}
```

### Polling Mode

Use polling for OpenScale. Do not start a background sampling task as well.

```cpp
#include <ADS1232_ADC.h>

ADS1232_ADC scale(11, 12, 13, 255, 16, true, true);

void setup() {
    Serial.begin(115200);

    scale.begin();
    scale.start(2000, true);
    scale.setCalFactor(1234.56);
}

void loop() {
    float weight;
    ADS1232DebugInfo info;
    if (scale.update() && scale.getReading(weight, info)) {
        Serial.printf("Weight: %.2f g\n", weight);
    }
}
```

### Dual Load Cells

```cpp
ADS1232_ADC scale1(11, 12, 13, 255, 16, true, true);
ADS1232_ADC scale2(47, 48,  9, 255, 16, true, true);

void setup() {
    scale1.begin();
    scale1.start(2000, true);
    scale1.setCalFactor(1234.56);
    scale1.beginTask(100);

    scale2.begin();
    scale2.start(2000, true);
    scale2.setCalFactor(2345.67);
    scale2.beginTask(100);
}

void loop() {
    float w1 = scale1.getData();
    float w2 = scale2.getData();
    if (isfinite(w1) && isfinite(w2)) {
        Serial.printf("Scale 1: %.2f g  Scale 2: %.2f g\n", w1, w2);
    }
    delay(200);
}
```

## Calibration

1. Start with no load on the scale and collect a fresh tare
2. Place a known mass on the scale and wait for it to settle
3. Call `getNewCalibration(known_mass)` — returns and applies the new factor
4. Store the calibration factor (e.g. in NVS/EEPROM) and restore with `setCalFactor()` on boot

```cpp
// During calibration in polling mode:
scale.tareFresh();
if (scale.getSignalTimeoutFlag()) return;
// ... place known weight and allow it to settle ...
if (!scale.refreshDataSet()) return;
float cal = scale.getNewCalibration(100.0);  // 100g reference weight
if (!isfinite(cal)) return;
Serial.printf("Calibration factor: %.2f\n", cal);

// On subsequent boots:
scale.setCalFactor(cal);
```

## API Reference

### Constructor

```cpp
ADS1232_ADC(uint8_t dout, uint8_t sck, uint8_t pdwn,
            uint8_t a0 = 255,       // Channel select pin (255 = unused)
            int samples = 64,        // Averaging window size (max 256)
            bool ignHigh = true,     // Reject highest sample in average
            bool ignLow = true);     // Reject lowest sample in average
```

### Lifecycle

| Method | Description |
|--------|-------------|
| `begin()` | Initialize GPIO pins, power up the ADC |
| `begin(uint8_t gain)` | Compatibility overload; gain argument is ignored |
| `start(unsigned long t)` | Stabilize for `t` ms + tare |
| `start(unsigned long t, bool dotare)` | Stabilize, optionally tare |
| `beginTask(uint32_t intervalMs)` | Start FreeRTOS background sampling task |
| `end()` | Stop background task, release resources |

### Data Access (thread-safe)

| Method | Description |
|--------|-------------|
| `getData()` | Smoothed, calibrated weight. Returns zero for a clean, empty buffer and NaN on a signal, range or lock failure. |
| `getReading(float& weight, ADS1232DebugInfo& info)` | Read weight and diagnostics under one lock. Returns false and NaN for the weight if no usable sample is available. |
| `tare()` | Capture the current average or wait up to 2 seconds for a usable sample. |
| `tareNoDelay()` | Capture the available average immediately, only if still fresh. |
| `tareFresh()` / `tareFreshNoDelay()` | Start a new window and tare only after a complete set of fresh samples. The nonblocking version requires continued sampling. |
| `getTareStatus()` | Consume a completed nonblocking tare once. |
| `setCalFactor(float cal)` | Set calibration factor |
| `getCalFactor()` | Get current calibration factor |
| `getNewCalibration(float known_mass)` | Calculate and apply a factor under one lock. Returns the unchanged factor on invalid input or stale data, and NaN on lock failure. |

### Sampling Control

| Method | Description |
|--------|-------------|
| `setSamplesInUse(int samples)` | Change averaging window (resets buffer) |
| `update()` | Poll once: 0 = no usable frame, 1 = sample committed, 2 = clipped frame (diagnostic only). No-op while the background task runs. |
| `refreshDataSet()` | Block for one full fresh window. Returns false on an invalid frame, lock failure, timeout, or while the background task runs. |

Clock 25 must return DOUT high. A failed handshake sets `frameError`; a saturated code sets `dataOutOfRange` and remains visible in `rawValue`. Clipping returns a nonzero event so existing fault handlers can respond immediately. Check `update() == 1` or use `getReading()` before using a weight. A genuine zero code is valid.

Neither fault advances the conversion sequence or completes a tare. Both restart the averaging window, as does a gap longer than the signal timeout. The previous tare offset and calibration are retained. For a full window, check `validSamples == samplesInUse` on a successful reading. The blocking refresh budget allows for 10 SPS and startup time, independently of polling jitter.

An intentional pause in polling does not by itself report an ADC fault. The last sample remains in `getDebugInfo()` for OpenScale's wake-on-weight baseline. Weight reads and tare reject stale samples even during a pause. A failed poll after the timeout sets `signalTimeout`; a new valid conversion clears it.

### Hardware Control

| Method | Description |
|--------|-------------|
| `powerDown()` | Power down the ADC |
| `powerUp()` | Power up the ADC |
| `setGain(uint8_t gain)` | Compatibility no-op; ADS1232 gain is hardware-controlled |
| `setChannelInUse(int channel)` | Select ADC channel (0 or 1) |
| `getChannelInUse()` | Get current channel |
| `setReverseOutput()` | Flip output sign (for inverted load-cell wiring) |

### Debug & Diagnostics

| Method | Description |
|--------|-------------|
| `setDebugCallback(cb)` | Register the callback for successful reads |
| `setDebugEnabled(bool)` | Enable or disable callback delivery |
| `getDebugEnabled()` | Return whether callback delivery is enabled |
| `getDebugInfo()` | Snapshot of current internal state |
| `setSignalTimeoutMs(uint32_t)` | Override DOUT timeout (default 300ms) |
| `getSignalTimeoutFlag()` | True when sampling or a blocking operation timed out, or the state lock was unavailable. |
| `getConversionTime()` | Latest interval between successful samples in ms |
| `getSPS()` | Sample rate calculated from the latest sample interval |
| `getSettlingTime()` | Estimated settling time = conversionTime × samplesInUse |
| `getTareOffset()` | Get raw tare offset (for calibration tools) |
| `setTareOffset(long)` | Set raw tare offset directly |

**Debug callback notes:** After a callback is registered and debugging is enabled, it runs synchronously after each successful read. With `update()` or `refreshDataSet()`, it runs in the calling task; with background sampling, it runs in the FreeRTOS sampling task. The state mutex is released before invocation, so calling `getData()` is safe, but the ADC I/O transaction remains locked until the callback returns. Do not call `powerDown()`, `powerUp()`, or `setChannelInUse()` from the callback. Keep the callback short because it delays the caller or the next background sample. See `ADS1232DebugInfo` in the header for available fields.

## Host tests

Run `python -m unittest discover -s tests` from the repository root with a C++11 compiler (`g++` or `CXX`). The host tests exercise the driver against simulated GPIO, time and mutex failures. Use `examples/verify_pulse_count` with a logic analyzer to verify physical signals.

## License

GPL-3.0-or-later — see [LICENSE](LICENSE).
