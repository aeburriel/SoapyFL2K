# SoapyFL2K

**SoapyFL2K** is a [SoapySDR](https://github.com/pothosware/SoapySDR) transmitter plugin for inexpensive USB 3.0 to VGA adapters based on the **Fresco Logic FL2000** chipset, powered by [Osmocom `osmo-fl2k`](https://osmocom.org/projects/osmo-fl2k/wiki).

By driving the FL2000's triple 8-bit high-speed video DACs (**Red**, **Green**, **Blue**) continuously without HSYNC/VSYNC blanking intervals, SoapyFL2K turns a standard USB 3.0 VGA dongle into a wide-band, multi-channel Software-Defined Radio transmitter covering **VLF to L-Band (DC up to 1.8 GHz)** across multiple Nyquist zones, ready for **SDRangel**, **GNU Radio**, **Pothos**, **On Air**, and **Python/C++** applications.

---

## Key Features

- **3 Independent Transmitters on a Single Dongle (`Fl2kSharedCore`):**
  - **Asynchronous Virtual Devices (default, SDRangel-ready):** Enumerates each physical FL2000 adapter as three independent SoapySDR TX devices (`[VGA_R (Red / RGB)]`, `[VGA_G (Green / I+Q)]`, `[VGA_B (Blue / Q+I)]`) backed by a reference-counted shared USB DMA engine. You can open three independent TX tabs (`T1`, `T2`, `T3`) in **SDRangel** and start/stop or retune each channel asynchronously without interrupting the other two.
  - **Synchronous 3-Channel Mode (`channels=3`):** Exposes all 3 DACs in a single 3-channel SoapySDR stream for phase-coherent multi-channel transmission in Python or GNU Radio.
- **Resilient DMA Ring, `PREBUFFER` / `DRAINING` & Click-Free TX Soft-Ramp:** Per-pin ring buffers use `PREBUFFER` (`PREFILL_BLOCKS`) before consuming USB buffers, bounded `DRAINING` on stop, linear Q16 fade-in / fade-out envelope ramping (`65,536` DAC samples, ~`0.44 ms` @ `150 MS/s`) across stream activation and partial tail flush to suppress wideband key-click transients, and keep-alive zero-output USB streaming across hot sample-rate changes.
- **`osmo-fl2k`-Compatible VGA Pinout, Push-Pull Differential RF & Flexible Baseband `dual_iq`:**
  - **Pin 1 (Red):** Dedicated to classic Direct-RF output (100% wiring-compatible with `fl2k_fm`, `fl2k_file`, and `fl2k_tcp`), parallel 3-DAC in-phase drive (`VGA_RGB`), or **push-pull differential RF drive (`VGA_RG_DIFF`)** pairing `Red (+0°)` and `Green (-180°)` into an external balun/dipole (+6 dB theoretical voltage swing while leaving `Blue` free).
  - **Pin 2 (Green) + Pin 3 (Blue):** Used as independent RF channels 1 & 2, or paired for external quadrature I/Q mixers via `vga_mode=dual_iq` (leaving Red completely free for simultaneous Direct-RF transmission):
    - **`VGA_G` (`vchan=1`):** **`I -> Green`**, **`Q -> Blue`**
    - **`VGA_B` (`vchan=2`):** **`I -> Blue`**, **`Q -> Green`** (hardware-free I/Q swap without crossing cables)
- **Stream Formats, TPDF Dither & Adaptive 8-Bit Noise Shaping (`CS8`, `CS16`, `CF32`, `S8`, `F32`):** Supports `CS16` complex integer input converted via AVX2/scalar into normalized `CF32` scratch buffers without losing 16-bit resolution, runtime-dispatched **AVX2** (x86_64, 8 samples/cycle) and **NEON** (ARM64, 4 samples/cycle) Q15 polynomial NCO kernels (>60 dB internal SNR), plus selectable **AVX2 TPDF Dither** (default) and **Adaptive NCO-Tracked Error-Feedback Noise Shaping** (`quant_mode=noise_shaping`) to suppress 8-bit quantization spurs and carve an extra 6–10 dB in-band SNR trench around the carrier.
- **Hybrid Polyphase Half-Band (`x2` / `x4`) + Fast-Path AVX2 Linear DUC:** Accepts lightweight host baseband sample rates (`250 kS/s` – `20 MS/s`) and automatically engages a zero-allocation, stateful 11-tap polyphase Half-Band FIR cascade (`x1` / `x2` / `x4`, > 56 dB stopband rejection) based on the active `Bandwidth` and `SampleRate` (`interp_mode`), followed by a single-segment vectorized AVX2 linear resampler up to `185 MS/s` DAC clock in both Direct-RF and `dual_iq` modes.
- **Master Clock API & Native High-Speed Direct Mode:** Exposes `setMasterClockRate()`, `getMasterClockRate()`, `getMasterClockRates()`, and `listSampleRates()`, and supports direct 1:1 streaming above `20 MS/s` up to `185 MS/s` when `direct_sr=true` is enabled (and `250 kS/s` – `20 MS/s` in real waveform mode when `direct_sr=true`), with bounded inverse-`sinc` compensation (up to `+6.0 dB`) and `sinc` null/Nyquist boundary warnings.
- **VLF to L-Band Multi-Nyquist Zone Support & `auto_dac_rate` (Enabled by Default on Single-Channel):** Automatically folds RF frequencies above `dac_rate / 2` up to `1.8 GHz`, conjugates the `Q` branch in even Nyquist zones (2nd, 4th, ...) to preserve sideband orientation, and enables `auto_dac_rate` by default on single-channel virtual devices using hardware-verified PLL steps (`120–158 MS/s`) to avoid `sinc` nulls without risking `>= 160 MS/s` PLL unlock stalls.
- **Configurable RF Drive & Soft-Clipper (`rf_drive_db`, `soft_clip`):** Adds up to `+12.0 dB` of pre-quantization drive boost and an optional cubic Q15 soft-clipper (`soft_clip=true`) to increase average power on variable-envelope signals (SSB, AM, wideband bursts) while reducing hard-clipping splatter.
- **Built-In RF Test Signal Generator (`test_signal`, `test_tone_hz`):** Synthesizes an in-stream unmodulated `CW Carrier`, offset `Single Tone` (`-200` to `+200 kHz` USB/LSB), or `Two-Tone` (`+1.2 kHz` spacing, `3 dB` PAPR) signal directly inside `writeStream()` for instant PPM calibration, filter tuning, sideband/I-Q balance checks, and PA IMD3 / soft-clipper linearity testing in SDRangel without adding modulator channels.
- **Live SoapySDR Telemetry Sensors (`readSensor`):** Exposes lock-free global device sensors (`dac_clock_mhz`, `dac_effective_mhz`, `usb_callbacks`, `usb_underflows`, `device_health`) and per-channel TX RF sensors (`nyquist_zone`, `nco_alias_mhz`, `sinc_loss_db`, `spectral_inversion`) for real-time monitoring in `SoapySDRUtil --probe`, SDRangel, Pothos, and Python.

---

## Hardware & RF Filtering Notice

The FL2000 is an unfiltered 8-bit video DAC with a native **75 Ohm** output impedance.

| VGA Pin | Signal | Impedance | Default Role in SoapyFL2K |
|---|---|---|---|
| **Pin 1** (Pin 6 GND) | **Red** | 75 Ohm | Classic Direct-RF output (compatible with `fl2k_fm` / `fl2k_file`) / Virtual Ch 0 (`VGA_R`, `VGA_RGB`, or `+RF 0°` in `VGA_RG_DIFF`) |
| **Pin 2** (Pin 7 GND) | **Green** | 75 Ohm | Independent RF Virtual Ch 1 / `-RF 180°` in `VGA_RG_DIFF` / Baseband **I** on `VGA_G` or **Q** on `VGA_B` (`dual_iq` mode) |
| **Pin 3** (Pin 8 GND) | **Blue** | 75 Ohm | Independent RF Virtual Ch 2 (remains free in `VGA_RG_DIFF`) / Baseband **Q** on `VGA_G` or **I** on `VGA_B` (`dual_iq` mode) |

> **Warning:** Because there is no internal reconstruction filter, the DAC simultaneously emits the fundamental signal and Nyquist alias images at `k * dac_rate +/- f_RF`. **Always** use an appropriate analog low-pass filter (for VLF/HF) or band-pass filter (for VHF) and proper attenuation/shielding before connecting an antenna or power amplifier. Comply with all local radio spectrum regulations.

| Band | Frequency Range | Recommended `dac_rate` | Nyquist Zone | Approx. `sinc` Loss | Required External Filter |
|---|---|---|---|---|---|
| **VLF / LF / MF** | 3 kHz – 3 MHz | 20 – 80 MS/s | 1st (fundamental) | < 0.1 dB | Low-pass filter |
| **HF / 6m** | 3 MHz – 60 MHz | 130 – 150 MS/s | 1st (fundamental) | 0.1 – 2.2 dB | Band-specific low-pass filter |
| **FM / Airband / 2m** | 88 MHz – 146 MHz | `auto_dac_rate` (120–158 MS/s) | 2nd (auto Q-inverted) | 4.5 – 11 dB | Band-pass filter (rejects `dac_rate - f_RF`) |
| **High VHF / DAB** | 174 MHz – 240 MHz | `auto_dac_rate` (120–158 MS/s) | 3rd | 11 – 16 dB | High-Q band-pass filter |
| **UHF (70 cm / ISM)** | 430 – 915 MHz | `auto_dac_rate` (120–158 MS/s) | 6th – 12th | 18 – 25 dB | Narrow band-pass filter + LNA/PA |
| **L-Band (ADS-B / 23 cm / GPS)** | 1090 – 1800 MHz | `auto_dac_rate` (120–158 MS/s) | 14th – 23rd | 26 – 32 dB | High-Q band-pass filter + amplification |

---

## Requirements & Prerequisites (Debian 13 "Trixie" / Ubuntu)

1. **USB 3.0 SuperSpeed port (`5000M`):**
   The FL2000 disables its high-speed bulk streaming endpoint when enumerated on USB 2.0 (`480M`). Verify with `lsusb -t` that the device negotiates `5000M`.

2. **`libosmo-fl2k0` (`>= 0.2.1`) Debian packages (Linux >= 5.5 USB endpoint fix):**
   Older `0.1.1` packages predate the Linux 5.5 USB alternate-setting fix (`commit 197f421`) and fail with `submiturb failed, errno=2`. Build and install the updated `osmo-fl2k` (`>= 0.2.1`) native `.deb` packages first:

```bash
sudo apt update
sudo apt install -y build-essential cmake pkgconf git dpkg-dev debhelper devscripts \
    libusb-1.0-0-dev libsoapysdr-dev soapysdr-tools python3-soapysdr

git clone https://gitea.osmocom.org/sdr/osmo-fl2k.git /tmp/osmo-fl2k
cd /tmp/osmo-fl2k

# Ensure the Debian changelog reflects >= 0.2.1 if building from upstream git master
dch -v 0.2.1-1 --distribution trixie "Update upstream snapshot with Linux >= 5.5 USB endpoint fix."

dpkg-buildpackage -us -uc -b
sudo apt install ../libosmo-fl2k0_0.2.1*.deb ../libosmo-fl2k-dev_0.2.1*.deb ../osmo-fl2k_0.2.1*.deb
sudo udevadm control -R && sudo udevadm trigger
```

3. **Zero-copy `usbfs` DMA memory limit:**
   High-speed USB 3.0 zero-copy transfers require more than the default 16 MB kernel limit. Installing the `soapysdr0.8-module-fl2k` `.deb` package configures this automatically via `tmpfiles.d`; to apply it manually in the current session:

```bash
echo 0 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb
```

---

## Building and Installing SoapyFL2K

### Option A: Native Debian Package (`.deb`) for Debian 13 (Trixie)

```bash
chmod +x debian/rules
dpkg-buildpackage -us -uc -b
sudo apt install ../soapysdr0.8-module-fl2k_*.deb ../soapysdr-module-fl2k_*.deb
```

### Option B: Standard CMake Build

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig
```

Verify detection of the three virtual RGB channels and live telemetry sensors with:

```bash
SoapySDRUtil --find="driver=fl2k"
SoapySDRUtil --probe="driver=fl2k,vchan=0"
```

---

## Usage Guide

### 1. SDRangel (1, 2, or 3 Independent Simultaneous Channels)

Start SDRangel with SoapySDR support enabled:

```bash
sdrangel --soapy
```

1. Open **Device Sets -> Add Tx device set** to create `T1` (and optionally `T2` and `T3` for simultaneous multi-band transmission).
2. Select any of the three independent virtual transmitters:
  - `SoapySDR ... FL2000 #0 [VGA_R (Red / RGB)]`
  - `SoapySDR ... FL2000 #0 [VGA_G (Green / I+Q)]`
  - `SoapySDR ... FL2000 #0 [VGA_B (Blue / Q+I)]`
3. Set **SR** (baseband sample rate) on each tab within **`250000` – `20000000`** (`250 kS/s` – `20 MS/s`, default cap for stability; e.g., `1–3.26 MS/s` for typical modulations). Each tab can run at a different baseband rate and modulation (e.g., AM on Red, SSB on Green, WFM on Blue).
4. Live device settings (`Physical DAC Clock (Hz)`, `Auto-Optimize DAC Clock`, `Resampler Filter Cascade`, `8-Bit DAC Quantizer`, `Soft Clipper`, `RF Drive Boost (dB)`, `RF Test Signal Generator`, `Test Tone Offset (Hz)`, `Even Nyquist Q-Inversion`, and `VGA Output Mapping` on `G`/`B`) are exposed directly in the device settings panel and apply immediately even while streaming. `Auto-Optimize DAC Clock` is enabled by default on single-channel devices; uncheck it if you want to pin a manual `dac_rate` (such as `150000000`). Set **8-Bit DAC Quantizer** to `Adaptive Noise Shaping` for maximum in-band SNR on weak signals, enable **Soft Clipper** with a modest **RF Drive Boost (dB)** when transmitting high-PAPR modes such as SSB or AM, or select **RF Test Signal Generator** (`CW Carrier`, `Single Tone`, or `Two-Tone IMD`) while TX is running to calibrate PPM, filters, or PA linearity without adding any modulator channels.
5. Set **DIGITAL** gain to `46–48` for constant-envelope modes (FM, WFM, FSK, CW) or `40–42` (`-6 dBFS` headroom) for full-carrier **AM**. *(Note: `0 dB` represents `-48 dBFS` minimum output amplitude).*
6. Adjust **LO ppm** in SDRangel to calibrate any frequency offset from the FL2000 PLL.
7. **Pin routing (`RF out`) and conflict protection:**
  - `[VGA_R (Red / RGB)]` defaults to `VGA_R`, and also offers `VGA_RGB` (clones the signal in-phase across all 3 pins when Green and Blue are idle) and `VGA_RG_DIFF` (drives `Red` at `0°` and `Green` at `180°` for push-pull differential balun or dipole feed, doubling peak-to-peak RF swing while leaving `Blue` free).
  - `[VGA_G (Green / I+Q)]` and `[VGA_B (Blue / Q+I)]` default to Direct-RF on their respective physical DAC pins (`vga_mode=auto`).
  - Both `[VGA_G (Green / I+Q)]` (`vchan=1`) and `[VGA_B (Blue / Q+I)]` (`vchan=2`) expose `vga_mode=dual_iq`, claiming the physical Green + Blue pair (`0x06`) while leaving `[VGA_R (Red / RGB)]` (`0x01`) completely free for simultaneous Direct-RF transmission:
    - Selecting `vga_mode=dual_iq` on **`VGA_G`** routes **`I -> Green, Q -> Blue`**.
    - Selecting `vga_mode=dual_iq` on **`VGA_B`** routes **`I -> Blue, Q -> Green`** (allowing instant sideband/quadrature swap without rewiring BNC/SMA cables).

### 2. Multi-Channel Python Example (Synchronous 3-Channel VLF + HF + VHF)

Pass `channels=3` in the device arguments to drive Red, Green, and Blue synchronously from a single multi-channel SoapySDR stream (`SOAPY_SDR_CS8`, `SOAPY_SDR_CS16`, or `SOAPY_SDR_CF32` are supported for complex streams):

```python
import numpy as np
import SoapySDR
from SoapySDR import SOAPY_SDR_TX, SOAPY_SDR_CF32

sdr = SoapySDR.Device({"driver": "fl2k", "channels": "3", "direct_sr": "true"})
sdr.setSampleRate(SOAPY_SDR_TX, 0, 2e6)          # 2 MS/s host rate -> upsampled to 150 MS/s DAC
sdr.setFrequencyCorrection(SOAPY_SDR_TX, 0, 0.0) # Optional clock calibration in PPM

# Ch 0 (Red): 45 kHz VLF | Ch 1 (Green): 14.074 MHz HF | Ch 2 (Blue): 144.800 MHz VHF (2nd Nyquist zone)
for ch, freq in enumerate([45e3, 14.074e6, 144.800e6]):
    sdr.setFrequency(SOAPY_SDR_TX, ch, freq)
    sdr.setGain(SOAPY_SDR_TX, ch, "DIGITAL", 45.0)

tx = sdr.setupStream(SOAPY_SDR_TX, SOAPY_SDR_CF32, [0, 1, 2], {"dac_rate": "150000000"})
sdr.activateStream(tx)

N = 16384
t = np.arange(N, dtype=np.float32) / 2e6
tone = np.exp(1j * 2 * np.pi * 1e3 * t).astype(np.complex64)  # +1 kHz USB tone on all 3 bands

try:
    while True:
        sdr.writeStream(tx, [tone, tone, tone], N)
except KeyboardInterrupt:
    pass
finally:
    sdr.deactivateStream(tx)
    sdr.closeStream(tx)
```

### 3. Direct High-Speed Real Waveform Mode (Arbitrary 3-Channel DAC)

For direct arbitrary waveform generation at sample rates above `20 MS/s` (up to `185 MS/s`), pass `direct_sr=true` in the device arguments, open the stream with `SOAPY_SDR_S8` or `SOAPY_SDR_F32`, and set `setFrequency(SOAPY_SDR_TX, ch, 0.0)`:

```python
import numpy as np
import SoapySDR
from SoapySDR import SOAPY_SDR_TX, SOAPY_SDR_S8

fs = 100e6
sdr = SoapySDR.Device({"driver": "fl2k", "channels": "3", "direct_sr": "true"})
sdr.setSampleRate(SOAPY_SDR_TX, 0, fs)

for ch in range(3):
    sdr.setFrequency(SOAPY_SDR_TX, ch, 0.0)  # 0 Hz = direct baseband to VGA pin
    sdr.setGain(SOAPY_SDR_TX, ch, "DIGITAL", 48.0)

tx = sdr.setupStream(SOAPY_SDR_TX, SOAPY_SDR_S8, [0, 1, 2])
sdr.activateStream(tx)

N = 100000
t = np.arange(N, dtype=np.float64) / fs
ch_r = (127 * np.sin(2 * np.pi * 100e3 * t)).astype(np.int8)  # 100 kHz on Red
ch_g = (127 * np.sin(2 * np.pi * 500e3 * t)).astype(np.int8)  # 500 kHz on Green
ch_b = (127 * np.sin(2 * np.pi * 1.0e6 * t)).astype(np.int8)  # 1.0 MHz on Blue

try:
    while True:
        sdr.writeStream(tx, [ch_r, ch_g, ch_b], N)
except KeyboardInterrupt:
    pass
finally:
    sdr.deactivateStream(tx)
    sdr.closeStream(tx)
```

### 4. Calibrating PPM Frequency Correction

Run `fl2k_test -s 150e6` to measure your adapter's crystal + PLL error in PPM, or measure a transmitted unmodulated carrier (`test_signal=carrier`) at `f_target` with a calibrated receiver:

```text
PPM = ((f_measured - f_target) / f_target) * 1e6
```

Enter that value into SDRangel's **LO ppm** spinbox, pass `ppm=<value>` in the SoapySDR device arguments (`driver=fl2k,ppm=-32.5`), or call `sdr.setFrequencyCorrection(SOAPY_SDR_TX, 0, ppm_value)` at runtime.

---

## Device & Runtime Settings Reference

| Key | Scope | Default | Description |
|---|---|---|---|
| `driver` | Device arg | `fl2k` | Selects the SoapyFL2K driver |
| `index` | Device arg | `0` | FL2000 USB hardware device index (`0`, `1`, ...) |
| `vchan` | Device arg | `0` | Virtual single-channel pin (`0` = Red, `1` = Green, `2` = Blue) |
| `serial` | Device arg | `fl2k-0-R` | Virtual device serial (`fl2k-<idx>-R\|G\|B` or `fl2k-<idx>-multi`) |
| `channels` | Device arg | `1` | Exposed TX channels per device (`1` for independent virtual devices, `3` for synchronous R/G/B) |
| `ppm` | Device arg | `0.0` | Initial clock frequency correction in PPM (`-2000` to `+2000`) |
| `direct_sr` | Device arg | `false` | Allow host sample rates above `20 MS/s` (up to `185 MS/s`); capped at `20 MS/s` by default for stability |
| `dac_rate` | Setting / Arg | `150000000` | Preferred physical FL2000 DAC clock in Hz (`10–185 MS/s`) when host `SR <= 20 MS/s` |
| `auto_dac_rate` | Setting (single-ch) | `true` | Automatically select PLL clock (`120–158 MS/s`) on single-channel active streams to avoid `sinc` nulls up to `1.8 GHz` |
| `interp_mode` | Setting / Arg | `auto` | Baseband DUC filter cascade for `SR <= 20 MS/s`: `auto` (adapts `x1` / `x2` / `x4` by `Bandwidth` & `SR`), `fast` (Linear Fast-Path AVX2 only), `wideband_2x` (Half-Band `2x` + Linear), or `wideband_4x` (cascaded Half-Band `4x` + Linear) |
| `quant_mode` | Setting / Arg | `tpdf` | 8-bit DAC quantizer for `SR <= 20 MS/s`: `tpdf` (AVX2 Triangular PDF dither, spur-free floor), `noise_shaping` (adaptive NCO-tracked 1st/2nd-order error feedback for max in-band SNR), or `trunc` (raw 8-bit truncation) |
| `soft_clip` | Setting / Arg | `false` | Enables cubic Q15 soft-clipping before 8-bit quantization to smooth peaks and reduce adjacent-channel splatter |
| `rf_drive_db` | Setting / Arg | `0.0` | Additional pre-quantization drive gain in dB (`0.0` to `12.0 dB`) for boosting average power on high-PAPR signals |
| `test_signal` | Setting / Arg | `off` | In-stream calibration generator while TX is active: `off`, `carrier` (LO center CW), `single_tone` (LO + `test_tone_hz`), or `two_tone` (`test_tone_hz` and `+/- 1200 Hz` pair for IMD3 testing) |
| `test_tone_hz` | Setting / Arg | `1000.0` | Baseband frequency offset in Hz (`-200000` to `+200000`, step `100 Hz`) for `single_tone` and `two_tone` modes (positive = USB, negative = LSB) |
| `vga_mode` | Setting (`vchan=1,2`) | `auto` | `auto` (Direct-RF/DC on selected VGA pin) or `dual_iq` (baseband `I -> Green, Q -> Blue` on `VGA_G`; swapped `I -> Blue, Q -> Green` on `VGA_B`; leaves `Red` free) |
| `nyquist_conjugate` | Setting / Arg | `true` | Automatically invert `Q` in even Nyquist zones to preserve sideband order |

> **Tip — Bandwidth-Driven Reconstruction Filtering (`interp_mode=auto`):** Setting an explicit baseband `Bandwidth` in SDRangel, GNU Radio, or via `setBandwidth()` dynamically controls the digital anti-imaging cascade when `SR <= 20 MS/s`: narrowband signals (`BW <= 18%` of `SR`) run on the ultra-low-CPU **Linear Fast-Path AVX2** engine, medium-wide signals (`BW > 18%` of `SR` or `SR <= 650 kS/s`) engage **11-tap Half-Band `2x`**, and wideband signals (`BW > 35%` of `SR` or `SR <= 350 kS/s`) engage the **cascaded Half-Band `4x`** stage to flatten `sinc^2` passband droop and push close-in sampling images below `-56 dBc`.

---

## Live Telemetry Sensors Reference

Query global sensors via `sdr.readSensor(key)` and per-channel TX sensors via `sdr.readSensor(SOAPY_SDR_TX, ch, key)` (also visible in `SoapySDRUtil --probe="driver=fl2k"`):

| Sensor Key | Scope | Type / Units | Description |
|---|---|---|---|
| `dac_clock_mhz` | Global | `FLOAT` (`MHz`) | Actual physical FL2000 PLL DAC clock frequency |
| `dac_effective_mhz` | Global | `FLOAT` (`MHz`) | Effective PPM-compensated DAC clock frequency |
| `usb_callbacks` | Global | `INT` | Cumulative completed USB 3.0 bulk DMA callbacks |
| `usb_underflows` | Global | `INT` | Non-destructive cumulative TX ring-buffer underflow counter |
| `device_health` | Global | `BOOL` | `true` when USB streaming engine is healthy (`!hasDeviceError()`) |
| `nyquist_zone` | TX Channel | `INT` | Active Nyquist zone (`1` = fundamental, `>= 2` = harmonic alias) |
| `nco_alias_mhz` | TX Channel | `FLOAT` (`MHz`) | Folded 1st-Nyquist digital NCO carrier frequency (`0` to `dac_rate / 2`) |
| `sinc_loss_db` | TX Channel | `FLOAT` (`dB`) | Theoretical zero-order-hold `sinc` attenuation at target RF frequency |
| `spectral_inversion` | TX Channel | `BOOL` | `true` when `Q` is conjugated to compensate even Nyquist zone inversion |

---

## Author & Credits

- **Author:** Antonio Eugenio Burriel `<aeburriel@gmail.com>`
- **Credits & Acknowledgements:**
  - **AI Disclosure**: Parts of this codebase were developed and debugged with the assistance of AI coding tools.
  - [**Osmocom `osmo-fl2k`**](https://osmocom.org/projects/osmo-fl2k/wiki) by Steve Markgraf (`steve-m`) and the Osmocom SDR team, who discovered and implemented continuous SDR DAC streaming on the Fresco Logic FL2000 hardware.
  - [**Pothosware `SoapySDR`**](https://github.com/pothosware/SoapySDR) by Josh Blum and contributors for the vendor-neutral SDR abstraction framework.
  - [**SDRangel**](https://github.com/f4exb/sdrangel) by Edouard Griffiths (`F4EXB`) and contributors.

---

## License

Copyright (C) 2026 Antonio Eugenio Burriel `<aeburriel@gmail.com>`

This project is free software distributed under the terms of the **GNU General Public License v3.0 or (at your option) any later version** (`GPL-3.0-or-later`).

It links against `libosmo-fl2k` (`GPL-2.0-or-later`, upgraded to GPLv3 compatibility under section 9 of GPLv2) and `SoapySDR` (`BSL-1.0`). See [LICENSE](LICENSE) for full details.
