# Dual ESP32 Wireless FFT Spectrum Analyzer

![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.x%20%2F%20v6.x-red?logo=espressif)
![Target](https://img.shields.io/badge/Target-Dual%20ESP32-blue?logo=espressif)
![DSP](https://img.shields.io/badge/FFT-512--pt%20ESP--DSP-green)
![License](https://img.shields.io/badge/License-MIT-yellow)

A real-time wireless spectrum analyzer built on **two ESP32 microcontrollers**. **ESP32 #1 (FFT Master)** samples an analog signal at 80 kHz via continuous DMA ADC, computes a 512-point FFT using ESP-DSP, and streams spectrum frames over SPI. **ESP32 #2 (Web Slave)** receives the packets, hosts a standalone Wi-Fi Access Point, and serves a live Canvas 2D spectrum display to any browser—with no PC, router, or internet connection required.

---

## System Architecture

```mermaid
flowchart LR
    A["Analog Signal\n(GPIO34 / ADC1_CH6)"] --> B["ESP32 #1: FFT Master\n80 kHz DMA ADC\nPing-Pong Buffer\nHann Window + 512-pt FFT"]
    B -->|"VSPI (SPI3_HOST)\n2 MHz • 1060-byte packets"| C["ESP32 #2: Web Slave\nSPI Slave Validation\nWi-Fi AP (192.168.4.1)\nHTTP Server (/ & /data)"]
    C -->|"Wi-Fi AP\nJSON polling (150 ms)"| D["Browser UI\nPure HTML5 Canvas 2D\nZero Dependencies"]
```

### Key Features

- **512-Point Hardware-Accelerated FFT** via `esp-dsp` (`dsps_fft2r_fc32`)
- **80 kHz Sample Rate** → 40 kHz Nyquist bandwidth, ~156 Hz/bin resolution (256 bins)
- **Zero-Drop Ping-Pong Buffering** with a 3-task FreeRTOS pipeline pinned across both cores (ADC sampling on Core 0, FFT + SPI transmission on Core 1)
- **Signal Conditioning**: DC offset removal and Hann windowing to minimize spectral leakage
- **Validated Inter-MCU SPI Link**: 2 MHz VSPI transfer of 1060-byte packed frames with magic-word (`0xE5FF1234`) and packet-length validation
- **Standalone Wi-Fi Access Point**: ESP32 #2 creates its own WPA2 network (`ESP32-Spectrum`) with no router required
- **Offline Browser UI**: Pure HTML5 Canvas 2D dark-mode interface served directly from flash—zero CDN or internet dependencies
- **Live Telemetry**: Real-time peak frequency, peak magnitude (dBFS), ADC min/max/mean, sample rate, and frame counter

---

## Repository Structure

```text
spectrum_analyzer_esp32/
├── firmware/
│   ├── fft_master/                 # ESP32 #1: ADC → FFT → SPI Master
│   │   ├── CMakeLists.txt
│   │   ├── sdkconfig.defaults      # 240 MHz CPU + optimized ESP-DSP
│   │   ├── dependencies.lock
│   │   ├── components/
│   │   │   └── esp-dsp/            # ESP-DSP git submodule
│   │   └── main/
│   │       ├── CMakeLists.txt
│   │       └── fft_master.c
│   └── web_slave/                  # ESP32 #2: SPI Slave → Wi-Fi AP → Web UI
│       ├── CMakeLists.txt
│       └── main/
│           ├── CMakeLists.txt
│           └── web_slave.c
├── .gitignore
├── .gitmodules
├── LICENSE
└── README.md
```

---

## Hardware Wiring

Connect the two ESP32 boards using **VSPI (`SPI3_HOST`)** and tie their grounds together:

| Signal | ESP32 #1 (`fft_master`) | Direction | ESP32 #2 (`web_slave`) | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Analog Input** | `GPIO34` (`ADC1_CH6`) | Input | — | 0–3.3 V (12 dB attenuation) |
| **MOSI** | `GPIO23` | `───►` | `GPIO23` | Master Out, Slave In |
| **MISO** | `GPIO19` | `◄───` | `GPIO19` | Master In, Slave Out |
| **CLK** | `GPIO18` | `───►` | `GPIO18` | 2 MHz SPI Clock (Mode 0) |
| **CS** | `GPIO15` | `───►` | `GPIO15` | Chip Select |
| **GND** | `GND` | `────` | `GND` | **Required** common ground |

> **Warning:** ESP32 ADC inputs are not 5 V tolerant. Ensure your analog input signal is biased and clamped within **0 V – 3.3 V**.

---

## Technical Specifications

| Parameter | Value |
| :--- | :--- |
| **Sample Rate** | 80,000 Hz (`ADC_UNIT_1`, 12-bit continuous DMA) |
| **FFT Size / Bins** | 512 points / 256 positive-frequency bins |
| **Frequency Range** | 0 – 40 kHz (156.25 Hz/bin) |
| **Window Function** | Hann (`dsps_wind_hann_f32`) |
| **SPI Bus** | VSPI (`SPI3_HOST`), Mode 0, 2 MHz, DMA enabled |
| **SPI Packet Size** | 1060 bytes (sent every 4th FFT frame) |
| **Web UI Polling** | 150 ms (`GET /data` JSON endpoint) |

<details>
<summary><strong>SPI Packet Format (<code>spi_fft_packet_t</code> — 1060 bytes packed)</strong></summary>

| Field | Type | Size (bytes) | Description |
| :--- | :--- | :---: | :--- |
| `magic` | `uint32_t` | 4 | Sync header (`0xE5FF1234U`) |
| `fft_num` | `uint32_t` | 4 | Monotonic FFT frame number |
| `adc_min` | `uint32_t` | 4 | Minimum raw 12-bit ADC sample |
| `adc_max` | `uint32_t` | 4 | Maximum raw 12-bit ADC sample |
| `adc_mean` | `float` | 4 | Mean raw ADC value (DC offset) |
| `peak_freq` | `float` | 4 | Dominant frequency in Hz (excluding DC) |
| `peak_mag` | `float` | 4 | Dominant peak magnitude in dBFS |
| `sample_rate` | `uint32_t` | 4 | ADC sample rate in Hz (`80000`) |
| `num_bins` | `uint16_t` | 2 | Number of FFT magnitude bins (`256`) |
| `_pad` | `uint16_t` | 2 | Alignment padding (`0`) |
| `magnitudes[256]` | `float[256]` | 1024 | Spectrum magnitudes in dBFS |

</details>

---

## Getting Started

### Prerequisites

- **2× ESP32** development boards
- **ESP-IDF** (v5.x / v6.x) installed and exported in your shell (`idf.py` on `PATH`)

### 1. Clone the Repository (with `esp-dsp` submodule)

```bash
git clone --recurse-submodules https://github.com/VaradPWR/spectrum_analyzer_esp32.git
cd spectrum_analyzer_esp32
```

If you already cloned without `--recurse-submodules`:

```bash
git submodule update --init --recursive
```

### 2. Build & Flash ESP32 #1 (`fft_master`)

```bash
cd firmware/fft_master
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### 3. Build & Flash ESP32 #2 (`web_slave`)

```bash
cd firmware/web_slave
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB1 flash monitor
```

*(Replace `/dev/ttyUSB0` / `/dev/ttyUSB1` with your serial ports, e.g., `COM3` / `COM4` on Windows.)*

---

## Usage

1. Power both ESP32 boards (ensuring the SPI wires and common `GND` are connected).
2. Connect your phone or laptop to the Wi-Fi network hosted by ESP32 #2:
   - **SSID:** `ESP32-Spectrum`
   - **Password:** `spectrum1`
3. Open a browser and navigate to:
   - **`http://192.168.4.1`**
4. Apply an analog signal (0–3.3 V) to `GPIO34` on ESP32 #1 and observe the live spectrum and peak readout.

---

## Screenshots & Demo

*Coming soon — hardware setup photos and live spectrum captures will be added here.*

---

## License

This project is licensed under the [MIT License](LICENSE).
