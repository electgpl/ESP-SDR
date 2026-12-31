# C5 SDR Spectrum

RF spectrum and waterfall on the **Waveshare ESP32-C5-Touch-LCD-3.5**, using the ESP32-C5's own
Wi-Fi radio as a receive-only SDR. No extra RF hardware. Covers 2.4 GHz and 5 GHz.

> **Status: experimental, not yet verified on hardware.**
> The sketch compiles cleanly (esp32 core 3.3.10) and its signal processing and user interface were
> tested on a PC with synthetic I/Q. The capture path relies on undocumented chip behaviour and has not
> been run on a board yet. Expect to debug. See [First boot](#first-boot).

![Simulated screens](docs/simulation.png)

*The image is a PC simulation with synthetic signals, not a capture from the board. Sweep rates shown
in it are not real.*

## What it does

| View | Range | How |
| --- | --- | --- |
| **2.4G** | 2400–2496 MHz | sweep, 3 captures of 32 MHz |
| **5.8G** | 5650–5938 MHz | sweep, 9 captures (DJI / FPV band) |
| **5G** | 5150–5918 MHz | sweep, 24 captures |
| **ZOOM** | any centre in 2.2–2.7 / 4.8–6.0 GHz | one capture, 32 or 16 MHz wide |

Each capture is a short snapshot (100–400 µs of RF), turned into 512-point FFTs with max-hold.

## Controls

- **Tap the spectrum or waterfall**: ZOOM at that frequency.
- **ZOOM** (when already in ZOOM): switch between 32 and 16 MHz span.
- **`<` `>`**: retune in ZOOM, or previous / next view.
- **AGC**: hardware AGC → manual gain index (max, max−8, …) → back to AGC.
- **HOLD**: freeze the picture.
- **BOOT button**: next view.

## Reading the screen

- **Info row**: view, sample rate, `g lo-hi` (RX gain indices seen in the last capture), `err` (failed captures).
- **Spectrum**: strongest level per column during the sweep. White dots are a peak hold that falls 10 dB/s.
- **Scale**: dBFS (0 = ADC full scale), re-centred on the noise floor. It is **not** calibrated dBm.
- **Status row**: strongest column, its level, dB above the floor, sweeps per second.

## Build

- Arduino IDE, **esp32 by Espressif 3.3.10** (ESP-IDF v5.5.4), board **ESP32C5 Dev Module**.
- **USB CDC On Boot = Enabled**, **PSRAM = Enabled** (required), partition **Huge APP** (any scheme with ≥ 1.2 MB app).
- Files: `C5_SDR_Spectrum.ino` and `font8x13.h` in a folder named `C5_SDR_Spectrum`.

The capture code depends on the exact PHY library shipped with core 3.3.10. Other core versions may
need the register sequence checked again.

## First boot

Open the Serial Monitor at 115200. A healthy start prints:

```
SRAM bank: reserved  block 0x4082....  internal heap left ..... B
Radio up. Gain index max ..
Test capture 1024 @ 40 MS/s: OK in ... us, gain idx ..
```

followed by eight raw I/Q words, then one status line per second.

| Symptom | Meaning |
| --- | --- |
| Screen says **SDR RAM bank busy**, serial shows `RAM xxxx-xxxx` | The capture memory could not be reserved (see below). |
| Screen says **Radio start failed** | Wi-Fi/PHY init failed, usually for lack of internal RAM. |
| `Test capture ... FAILED`, `err` keeps counting | The dump engine did not complete or returned too few samples. |

## How it works

The ESP32 family contains a small debug block that Espressif's RF test code uses to record what the
receiver sees. It copies ADC samples into ordinary on-chip SRAM, one 32-bit word per sample
(I in bits 0–9, −Q in bits 10–19, RX gain index in bits 20–27). The modems are bypassed, so any signal
in the receiver passband is visible, not just Wi-Fi.

1. Wi-Fi is started only to power and calibrate the PHY (mode NULL, promiscuous).
2. `phy_set_chanfreq()` tunes the LO to the wanted MHz.
3. The dump engine is armed and triggered; it writes into a **fixed** SRAM bank
   (`0x40820000`–`0x4083FFFF`, data at `0x40830000`).
4. The samples are read back, windowed, transformed and drawn.

The Arduino core does not ship `librftest.a`, so the trigger sequence of its `adctrig()` routine is
written out here as plain register writes.

### Why this is a separate sketch

While the dump engine owns that SRAM bank, the CPU cannot use any byte of it. Two measures deal with that:

- At boot, before anything else allocates, the heap part of the bank is taken with one `malloc` and
  never freed, so nothing with DMA (Wi-Fi buffers, for example) can land there.
- The capture itself runs with interrupts globally disabled inside a short assembly routine that
  touches registers only, because the sketch's own static data reaches into the lower half of the bank.

A large firmware does not fit this scheme: in the 23-app
[PocketMultiTools](https://github.com/electgpl/PocketMultiTools) launcher the static data ends at
`0x4083E260`, on top of the capture buffer.

## Limitations

- **Not continuous.** Bursty signals (Wi-Fi, Bluetooth, drone links) come and go between sweeps.
- **Relative levels only.** Gain indices are PHY table entries, not dB.
- **No per-frequency DC recalibration.** ESP-SDR does it with linker `--wrap` options that the
  Arduino IDE does not expose. The mean is removed in software; a small spur can remain at the centre
  of each 32 MHz step.
- **Tight internal RAM.** About 58 KB is left for Wi-Fi after the bank is reserved.
- **Receive only.** The sketch never transmits on purpose. The PHY's own start-up calibration can
  emit a short tone, as in any Wi-Fi start. Transmitting through the raw I/Q path would take the
  module outside the modes it was certified for; this project does not do it.

## This is not new technology

Part of the use of this technology was known before 2020 (in my case) when electromagnetic compatibility 
tests were performed on custom ESP32s without WROOM, where FCC certification was required. 
To achieve this, changes were made to the IQ control files to force the frontend to generate special, 
continuous signals to meet the test requirements included in ESP-IDF. 
What is new is the public disclosure of this scenario and, with the help of artificial intelligence, 
the creation of complete modulation and demodulation systems based on the concept of 
software-defined radio controlling the IQ. NOTE: The ESP already performs 
this process when you choose to change the modulation type (WiFi, BLE, ESPNow, Zigbee, etc.). 
However, in these cases, the table is hardcoded into the silicon, depending on the version, 
but the method is similar, 
and the ability to control the files to modify this functionality has existed for a long time.

## Credits

- **[ESP-SDR](https://github.com/ESPARGOS/esp-sdr)** by the ESPARGOS team (GPL-3.0): the capture
  method, register roles, sample format and the receiver preparation sequence.
- **[esp-phy-lib](https://github.com/espressif/esp-phy-lib)** (Espressif): the PHY binaries the
  register sequence was checked against.
- **Font**: X11 "Misc Fixed" 8x13, public domain.
- Board bring-up (ST7796, FT6336, AXP2101, CH32V006) from
  [PocketMultiTools](https://github.com/electgpl/PocketMultiTools).

## License

GPL-3.0-or-later. See [LICENSE](LICENSE). The capture method and constants derive from ESP-SDR, which
is GPL-3.0.

This project is not affiliated with or endorsed by Espressif Systems or ESPARGOS.
