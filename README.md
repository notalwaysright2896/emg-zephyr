# EMG + IMU gesture classification on Zephyr (nRF52840)

Port of my master's thesis firmware from Arduino Nano 33 BLE Sense / Mbed OS to
**Zephyr RTOS (nRF Connect SDK 3.4) on the nRF52840 DK**. The device samples
three surface-EMG channels and an IMU at 2 kHz, extracts 72 features per window
and runs a Random Forest classifier on-device.

The original Arduino firmware, capture sketch and training pipeline live in
[emg-imu-arduino](https://github.com/notalwaysright2896/emg-imu-arduino).

The project is also a deliberate exercise in learning Zephyr in depth:
devicetree, Kconfig, the kernel's scheduling model and Nordic's nrfx drivers.

> Status: work in progress. The EMG, IMU and BLE paths run on hardware; the
> end-to-end comparison against the original Arduino firmware is pending.

## Signal chain

```
TIMER2 (1 MHz, HFXO) ──► T1  emg_imu_task      prio 5   every 500 µs
                              SAADC: 3 EMG channels (blocking, ratiometric)
                              notch 50 Hz + band-pass 30–800 Hz (biquads)
                              LSM9DS1 over SPI, 1 of every 19 cycles (~105 Hz)
                              push frame into ring buffer
                                   │  every 288 samples (144 ms), window = 768
                                   ▼
                         T2  classifier_task   prio 7
                              72 features (6 per EMG channel + 54 IMU)
                              Random Forest, 40 trees, 5 classes
                                   │
                         telemetry_task        prio 8   BLE notify, 1 Hz
```

Priorities follow rate-monotonic assignment: the higher the rate, the higher
the priority.

### T1 → T2 handoff

Two semaphores move a single token between the tasks. T1 has a hard 500 µs
deadline, so it never blocks: if T2 still owns the window, T1 drops it and
counts it in `discarded_windows`.

```c
if (k_sem_take(&win_free, K_NO_WAIT) == 0) {
    get_emg_imu_buffer(window_out);
    k_sem_give(&win_ready);
} else {
    discarded_windows++;
}
```

## Hardware

| Part | Connection |
|---|---|
| nRF52840 DK | `nrf52840dk/nrf52840` |
| EMG front-ends (×3) | AIN0 / AIN1 / AIN2 = P0.02 / P0.03 / P0.04 |
| LSM9DS1 breakout (accel + gyro die) | SPIM3 (`arduino_spi`), mode 3, 4 MHz, CS on P1.12 |

The Zephyr `st,lsm9ds1` driver is I2C-only, so the IMU uses a small custom
binding (`dts/bindings/sensor/st,lsm9ds1-ag.yaml`) and raw SPI transfers.

## Measured results

| Metric | Value |
|---|---|
| Sample rate | 2000 samples in 1000 ms (±1 ms) |
| Lost samples / dropped windows | 0 / 0, with and without an active BLE connection |
| Classification period | 144 ms |
| Classifier CPU time | ~11.9 ms per window |
| DSP vs. Python reference | features within 1–3.4 % on three test vectors |
| IMU read (SPI, 4 MHz) | 214–275 µs worst case per second; isolated peaks up to 519 µs with BLE connected |

### Things measurement caught

- **Kernel tick quantisation.** `k_timer` at 500 µs gave 1037 ms per 2000
  samples: the RTC-based tick is 30.5 µs and 500 µs is not a whole number of
  ticks. Fixed with a hardware TIMER at 1 MHz.
- **Oscillator accuracy.** The TIMER then gave 986 ms because HFCLK starts on
  the internal RC oscillator (±1.5 %). Requesting the HFXO crystal fixed it.
- **Single-thread overrun.** Running the whole pipeline in one thread lost
  7.1 % of samples in 11 ms bursts. Splitting into T1/T2 brought it to zero.
- **Gyroscope overflow in the training data.** The capture sketch sent the gyro
  as `int16_t (dps × 1000)`, which wraps above ±32.767 dps. About a third of
  the recorded gyro values are wrapped; the live firmware does not wrap.
  Retraining with reconstructed data is an open item.

## Build and flash

```bash
west build -b nrf52840dk/nrf52840
west flash -r jlink
```

Logs go over RTT (`JLinkRTTClient`, or `JLinkRTTLogger` to a file).
`gatt.py`, `scan.py` and `telemetry.py` are host-side BLE tools (Python + bleak).

At boot the firmware runs the full DSP + classifier pipeline on three recorded
test vectors (`src/test_vectors.h`) and logs the deviation from the Python
reference. `src/validacion_modelos_fw_sw.py` regenerates those vectors.

## Repository layout

```
src/main.c                    tasks, SAADC, TIMER, IMU over SPI
src/dsp.c, dsp.h              filters, feature extraction, ring buffer
src/rf_model.c, rf_model.h    exported Random Forest
src/ble.c, emg_proto.h        GATT service and telemetry payload
src/test_vectors.h            boot-time validation data
app.overlay, dts/             devicetree overlay and custom binding
prj.conf                      Kconfig
```

## Next steps

- Move the IMU read out of T1 into its own task, so a slow SPI transfer during
  BLE activity cannot delay the ADC.
- End-to-end test with electrodes against the original Arduino firmware.
- Stage B: SAADC triggered from TIMER2 through PPI, with DMA blocks.
- Motor control task (TB6612FNG, trapezoidal ramp, watchdog).
