# `rc_car_platoon_remoter` — Hand-Held RC Remote Controller

> **Companion project to `rc_car_platoon`.**  
> An ESP32-S3 acting as a 2-axis joystick transmitter using NRF24L01+.  
> Same hardware platform as the car — just different firmware and wiring.

---

## Table of Contents

1. [What This Does](#1-what-this-does)
2. [Hardware You Need](#2-hardware-you-need)
3. [Theory Background](#3-theory-background)
   - 3.1 [NRF24L01+ Radio Module](#31-nrf24l01-radio-module)
   - 3.2 [ADC Joystick](#32-adc-joystick)
   - 3.3 [SSD1306 OLED Display](#33-ssd1306-oled-display)
4. [Pin Connections](#4-pin-connections)
   - 4.1 [NRF24L01+ Wiring](#41-nrf24l01-wiring)
   - 4.2 [Joystick Wiring](#42-joystick-wiring)
   - 4.3 [OLED Wiring](#43-oled-wiring)
   - 4.4 [Complete Wiring Diagram](#44-complete-wiring-diagram)
5. [OLED Display Explained](#5-oled-display-explained)
6. [Calibration & Dead-Zone](#6-calibration--dead-zone)
7. [Building and Flashing](#7-building-and-flashing)
8. [Changing Pins](#8-changing-pins)
9. [Troubleshooting](#9-troubleshooting)

---

## 1. What This Does

```
 ┌────────────────────────────────────────────────────────┐
 │                 RC Car Platoon REMOTER                  │
 │                                                        │
 │   Joystick VX ──► ADC CH2 (GPIO3) ─┐                  │
 │   Joystick VY ──► ADC CH3 (GPIO4) ─┤                  │
 │                                    ▼                   │
 │                            Normalise [-1,+1]           │
 │                            Apply dead-zone             │
 │                                    │                   │
 │                                    ▼                   │
 │                            Pack rc_cmd_t              │
 │                            { vx, vy, seq }            │
 │                            12 bytes                   │
 │                                    │                   │
 │                                    ▼                   │
 │                         NRF24L01+ SPI TX ──────────── │──►  2.4GHz RF
 │                         CH76, 1Mbps, ESB              │
 │                                    │                   │
 │                             10Hz OLED update           │
 │                                    ▼                   │
 │                        ┌─────────────────┐             │
 │                        │ CODEBASE REMOTER│             │
 │                        │ VX: +0.85       │             │
 │                        │ VY: +0.42       │             │
 │                        │ SEQ: 00001234   │             │
 │                        │ OK:NNN MISS:NNN │             │
 │                        └─────────────────┘             │
 └────────────────────────────────────────────────────────┘
                                │
                          2.4 GHz RF
                       NRF24L01+ Channel 76
                                │
                                ▼
              ┌─────────────────────────────┐
              │      rc_car_platoon (CAR)   │
              │    NRF24L01+ RX  + ESB      │
              │    → input_mux → ctrl loop  │
              └─────────────────────────────┘
```

- Transmits at **50 Hz** (one `rc_cmd_t` packet every 20 ms)
- Uses **Enhanced ShockBurst** (auto-ack) — same mode as the car receiver
- OLED shows live VX, VY, sequence counter, OK/MISS packet statistics
- If the car is not powered, `MISS` counter increments — no crash, just keeps trying

---

## 2. Hardware You Need

| Component | Qty | Notes |
|-----------|-----|-------|
| ESP32-S3 dev board | 1 | Same board used by the car |
| NRF24L01+ module | 1 | 2.4GHz, 8-pin SPI module |
| 100 µF capacitor | 1 | Across NRF VCC–GND (stability) |
| Dual-axis joystick module | 1 | KY-023 or similar, VRx/VRy/GND/VCC |
| SSD1306 OLED 128×64 | 1 | I2C version, 4 pins |
| Breadboard + wires | — | |
| USB cable | 1 | For flashing |

> **Power note:** The NRF24L01+ runs on **3.3 V only**. The ESP32-S3 dev board has a 3.3 V pin — use that. Never connect VCC to 5 V or the module will be destroyed.

---

## 3. Theory Background

### 3.1 NRF24L01+ Radio Module

The NRF24L01+ is a 2.4 GHz transceiver IC made by Nordic Semiconductor.

```
RF Spectrum view (2.4 GHz band):
 2400           2450           2500 MHz
   |──────────────────────────────|
   ^    ^    ^              ^
  CH0  CH10 CH20   ...    CH125
   (2400)(2410)(2420)     (2525)
                   ^
                 CH76 = 2476 MHz  ← this project uses CH76
```

**Key specs:**
- Frequency: 2.400 – 2.525 GHz (126 channels, 1 MHz spacing)
- Data rates: 250 kbps, 1 Mbps (default), 2 Mbps
- TX power: 0 dBm (1 mW) default — range ~30 m indoors
- Payload: 1–32 bytes fixed or dynamic
- Supply voltage: **1.9 V – 3.6 V** (use 3.3 V)
- Interface: SPI (MOSI, MISO, SCK, CSN, CE)

**SPI vs CE vs CSN:**
- `CSN` (Chip Select Not): standard SPI chip select — LOW during SPI transaction
- `CE` (Chip Enable): separate control pin
  - RX mode: CE HIGH = receiver active, CE LOW = standby
  - TX mode: pulse CE HIGH ≥ 10 µs to fire one packet

**Enhanced ShockBurst (ESB) protocol:**

```
Packet on-air format:
┌──────────┬─────────┬─────────────────────┬──────────┐
│ Preamble │ Address │    Payload (12B)     │  CRC-16  │
│  1 byte  │ 5 bytes │    variable          │  2 bytes │
└──────────┴─────────┴─────────────────────┴──────────┘
   ~8µs      ~40µs          ~96µs            ~16µs
            Total on-air time ≈ 160 µs at 1 Mbps

After TX sends packet:
  TX ──────packet──────► RX
  TX ◄────ACK (empty)─── RX  (auto-ack, ~130µs later)

If no ACK received:
  TX retransmits (configured: 1 retry, 500µs wait)
```

**Why both sides must use the same mode (EN_AA setting):**

The ESB packet format includes a 2-bit control field (PID + NO_ACK) that is only present in ESB packets, not in legacy ShockBurst. If one side uses ESB and the other uses legacy, the control field alignment is wrong and the RX cannot decode the payload correctly. This project sets `EN_AA=1` on both TX (remoter) and RX (car).

**RF Channel selection:**
- Channel 76 (2476 MHz) is chosen because it is above the main 802.11 b/g WiFi channels (1-13 occupy 2401–2483 MHz mostly), but channel 76 is relatively clear of common WiFi traffic.
- If you experience interference, try channel 100–125 (2500–2525 MHz, above all WiFi).

---

### 3.2 ADC Joystick

A typical thumb joystick module (KY-023) contains two 10 kΩ potentiometers and a pushbutton.

```
Joystick internals:

  VCC (3.3V)
     │
     ├─── 10kΩ pot (X axis) ─── GND
     │        │
     │      VRx out  ─────► ESP32-S3 ADC GPIO3
     │
     └─── 10kΩ pot (Y axis) ─── GND
              │
            VRy out  ─────► ESP32-S3 ADC GPIO4

When stick is centred: VRx = VRy ≈ VCC/2 = 1.65 V
When pushed full left:  VRx ≈ 0 V
When pushed full right: VRx ≈ VCC = 3.3 V
```

**ADC reading and normalisation:**

```
Step 1 — Read raw 12-bit value:
   raw ∈ [0, 4095]
   at 3.3V, 12-bit: 1 LSB = 3300mV / 4096 ≈ 0.8 mV

Step 2 — Calibrated millivolt conversion (IDF adc_cali):
   Curve-fitting calibration compensates for ADC non-linearity.
   raw → millivolts  (more accurate than raw/4095 × 3300)

Step 3 — Centre calibration at power-on:
   At startup, sample 16 times and average:
   centre_mv = average(mv[0..15])
   This removes module-to-module variation (±5% typ.)

Step 4 — Normalise to [-1.0, +1.0]:
   v_norm = (mv - centre_mv) / centre_mv

Step 5 — Apply dead-zone (±8%):
   if |v_norm| < 0.08 → v_norm = 0.0
   This prevents tiny tremors from generating non-zero commands.

Final result:
  Left/Forward  = -1.0
  Centre        =  0.0
  Right/Backward = +1.0
```

**Why ADC_ATTEN_DB_12?**  
Without attenuation (DB_0), the ADC input range is only 0–1.1 V — the joystick output (0–3.3 V) would saturate. With 12 dB attenuation, the full-scale range extends to 0–3.1 V, covering the joystick's full range.

---

### 3.3 SSD1306 OLED Display

The SSD1306 is a 128×64 pixel monochrome OLED controller. It communicates via I2C at up to 400 kHz.

```
Display coordinate system:
  (0,0) ──────────────────── (127,0)
    │                           │
    │  row 0 (pixels 0-7)       │
    │  row 1 (pixels 8-15)      │
    │  ...                      │
    │  row 7 (pixels 56-63)     │
  (0,63) ─────────────────── (127,63)

Each "row" in our driver = 8 pixels tall (one "page").
One character = 5 pixels wide + 1 space = 6 pixels total.
Maximum chars per row: 128 / 6 = 21 characters.
Maximum rows: 8.
```

**I2C address:** 0x3C (default) or 0x3D (if ADDR pin is pulled high).  
**I2C speed:** 400 kHz (Fast mode).

**Framebuffer approach:**
- All drawing operations write to an in-RAM buffer (128 × 8 bytes = 1024 bytes)
- `oled_flush()` sends the entire buffer to hardware in one burst
- This prevents partial screen updates from being visible

---

## 4. Pin Connections

### 4.1 NRF24L01+ Wiring

The NRF24L01+ module has a 2×4 pin header:

```
NRF24L01+ Module (top view):
  ┌─────────────────────────┐
  │  ┌───┐                  │
  │  │ANT│  (antenna)       │
  │  └───┘                  │
  │                         │
  │  [1]GND  [2]VCC(3.3V)   │
  │  [3]CE   [4]CSN         │
  │  [5]SCK  [6]MOSI        │
  │  [7]MISO [8]IRQ         │
  └─────────────────────────┘
     pin 1 is the corner near the antenna
```

> **⚠️ IRQ pin is NOT used in TX-only mode.** Leave it unconnected (or connect to GND via 10kΩ to keep it quiet).

| NRF24 Pin | NRF24 Function | ESP32-S3 GPIO |
|-----------|---------------|---------------|
| 1 | GND | GND |
| 2 | VCC | 3.3V |
| 3 | CE | **GPIO 10** |
| 4 | CSN | **GPIO 11** |
| 5 | SCK | **GPIO 12** |
| 6 | MOSI | **GPIO 13** |
| 7 | MISO | **GPIO 14** |
| 8 | IRQ | Not connected |

**Decoupling capacitor:** Place a 100 µF electrolytic capacitor between pin 2 (VCC) and pin 1 (GND) of the NRF module, as close to the module as possible. The NRF24L01+ draws bursts of up to 15 mA during TX — without the cap, the voltage dips can cause SPI errors or missed packets.

```
 ESP32-S3 3.3V ──┬──── NRF24 VCC (pin 2)
                 │
               100µF
               (+ to VCC)
                 │
 ESP32-S3 GND ──┴──── NRF24 GND (pin 1)
```

---

### 4.2 Joystick Wiring

```
KY-023 Joystick Module:
  ┌──────────────┐
  │   ▓▓▓▓▓▓     │  ← joystick cap
  │   ▓    ▓     │
  │   ▓▓▓▓▓▓     │
  │              │
  │ [GND]        │
  │ [+5V/3.3V]   │  ← use 3.3V for ESP32 ADC compatibility
  │ [VRx]        │  ← X-axis analogue output
  │ [VRy]        │  ← Y-axis analogue output
  │ [SW]         │  ← pushbutton (not used in this project)
  └──────────────┘
```

| Joystick Pin | Function | ESP32-S3 GPIO |
|-------------|----------|---------------|
| GND | Ground | GND |
| +5V / VCC | Power | **3.3V** (use 3.3V not 5V!) |
| VRx | X-axis (steering) | **GPIO 3** (ADC1_CH2) |
| VRy | Y-axis (throttle) | **GPIO 4** (ADC1_CH3) |
| SW | Push button | Not used |

> **⚠️ Use 3.3 V for joystick VCC, not 5 V.** If you power the joystick from 5 V, its VRx/VRy outputs can reach 5 V and exceed the ESP32-S3 ADC input limit (max 3.3 V). This damages the ADC.

---

### 4.3 OLED Wiring

```
SSD1306 OLED Module (4-pin I2C):
  ┌─────────────────────┐
  │  ████████████████   │  ← display area
  │  ████████████████   │
  │                     │
  │ [GND][VCC][SCL][SDA]│
  └─────────────────────┘
```

| OLED Pin | Function | ESP32-S3 GPIO |
|----------|----------|---------------|
| GND | Ground | GND |
| VCC | Power | **3.3V** |
| SCL | I2C Clock | **GPIO 40** |
| SDA | I2C Data | **GPIO 39** |

> Some OLED modules are labelled VCC/GND in reverse — check your module! If the screen flickers or shows garbage, swap VCC and GND.

---

### 4.4 Complete Wiring Diagram

```
                    ESP32-S3 Dev Board
        ┌─────────────────────────────────────┐
        │                                     │
3.3V ───┤ 3V3 ─────┬──────────────────────── │
GND  ───┤ GND ─────┼─────┬───────────────── │
        │          │     │                   │
        │  GPIO3 ──│─────│──► VRx (joy X)   │
        │  GPIO4 ──│─────│──► VRy (joy Y)   │
        │          │     │   [3.3V → Joy+]   │
        │          │     │   [GND  → Joy GND]│
        │          │     │                   │
        │  GPIO10 ─│─────│──► CE  (nrf24)    │
        │  GPIO11 ─│─────│──► CSN (nrf24)    │
        │  GPIO12 ─│─────│──► SCK (nrf24)    │
        │  GPIO13 ─│─────│──► MOSI(nrf24)    │
        │  GPIO14 ─│─────│──► MISO(nrf24)    │
        │          │     │   [3.3V ──100µF── │──► VCC (nrf24)]
        │          │     │   [GND  → GND nrf]│
        │          │     │                   │
        │  GPIO39 ─│─────│──► SDA (oled)     │
        │  GPIO40 ─│─────│──► SCL (oled)     │
        │          │     │   [3.3V → VCC oled│
        │          │     │   [GND  → GND oled│
        └─────────────────────────────────────┘

Full connection table:
┌─────────────┬──────────────┬────────────────┐
│ ESP32-S3    │ Connected to │ Notes          │
├─────────────┼──────────────┼────────────────┤
│ 3.3V        │ NRF VCC      │ + 100µF cap    │
│ 3.3V        │ Joy VCC      │ NOT 5V!        │
│ 3.3V        │ OLED VCC     │                │
│ GND         │ NRF GND      │                │
│ GND         │ Joy GND      │                │
│ GND         │ OLED GND     │                │
│ GPIO 3      │ Joy VRx      │ ADC1_CH2       │
│ GPIO 4      │ Joy VRy      │ ADC1_CH3       │
│ GPIO 10     │ NRF CE       │                │
│ GPIO 11     │ NRF CSN      │                │
│ GPIO 12     │ NRF SCK      │                │
│ GPIO 13     │ NRF MOSI     │                │
│ GPIO 14     │ NRF MISO     │                │
│ GPIO 39     │ OLED SDA     │ I2C data       │
│ GPIO 40     │ OLED SCL     │ I2C clock      │
└─────────────┴──────────────┴────────────────┘
```

---

## 5. OLED Display Explained

At runtime the OLED shows (updated 10 times per second):

```
┌────────────────────┐
│REMOTER  CH:76      │  ← project name + RF channel
│VX: +0.85           │  ← steering command being sent
│VY: +0.42           │  ← throttle command being sent
│SEQ: 00001234       │  ← packet sequence counter
│OK:245  MISS:3      │  ← successful TX count vs no-ACK count
│50Hz NRF24 TX       │  ← reminder of TX rate
└────────────────────┘
```

**VX**: steering. Positive = right, negative = left.  
**VY**: throttle. Positive = forward, negative = reverse.  
**SEQ**: increments every packet (50/second). After 1 minute: SEQ ≈ 3000.  
**OK**: packets acknowledged by the car (car received them).  
**MISS**: packets where the car did not respond (car off, out of range, interference).  
A MISS rate > 10% means check wiring or RF channel.

---

## 6. Calibration & Dead-Zone

**Auto-calibration at power-on:**  
At startup, the firmware samples each joystick axis 16 times and averages the results to find the true electrical centre. This means you do NOT need to manually set a centre value — just make sure the joystick is at rest (not being touched) when you power on.

```
Power-on sequence:
  1. Power applied
  2. OLED shows splash screen for 1 second
  3. During this 1 second: ADC samples 16× per axis
  4. Centre voltage recorded: e.g. ctr_vx = 1612 mV, ctr_vy = 1680 mV
  5. Main loop starts
```

**Dead-zone (±8%):**  
Even at rest, the joystick pot has noise (±30 mV typ.). After normalisation that becomes ±1.8%. The dead-zone threshold is 8%, so any value within ±8% of centre is forced to exactly 0.0. This prevents the car from slowly creeping when you release the stick.

```
  -1.0     -0.08   0   +0.08     +1.0
    │────────[  0.0  ]────────│
              dead-zone
```

**Adjusting the dead-zone:**  
In `main/app_config.h`:
```c
#define JS_DEADZONE  0.08f   // ← change this (0.0 = none, 0.15 = larger)
```

---

## 7. Building and Flashing

```bash
# Navigate to project
cd ~/esp_ws/s3/basic_tutorial/rc_car_platoon_remoter

# Build
idf.py build

# Flash (replace /dev/ttyUSB0 with your port)
idf.py -p /dev/ttyUSB0 flash monitor
```

**Expected startup log:**
```
I (xxx) remoter: RC Platoon Remoter booting...
I (xxx) oled: OLED ready 0x3C
I (xxx) nrf_tx: NRF24 TX ready  ch=76 payload=12 CONFIG=0x0E
I (xxx) joy: joystick init OK  ctr_vx=1651mV ctr_vy=1638mV
I (xxx) remoter: transmit loop started
```

**Expected CONFIG value:**  
CONFIG = `0x0E` = binary `0000 1110`:
- Bit 3 (EN_CRC) = 1 ✓
- Bit 2 (CRCO) = 1 ✓ (2-byte CRC)
- Bit 1 (PWR_UP) = 1 ✓
- Bit 0 (PRIM_RX) = 0 ✓ (transmitter mode)

If CONFIG shows `0x00`, the SPI connection is wrong (MOSI/MISO/SCK/CSN check).

---

## 8. Changing Pins

All pin assignments live in one file: `main/app_config.h`.

```c
/* Change NRF24 pins here */
#define NRF_GPIO_MOSI   13   // ← your MOSI GPIO
#define NRF_GPIO_MISO   14   // ← your MISO GPIO
#define NRF_GPIO_SCK    12   // ← your SCK GPIO
#define NRF_GPIO_CSN    11   // ← your CSN GPIO
#define NRF_GPIO_CE     10   // ← your CE GPIO
#define NRF_RF_CHANNEL  76   // ← must match the car!

/* Change joystick ADC pins here */
// ESP32-S3 ADC1 channel → GPIO mapping:
// CH0=GPIO1, CH1=GPIO2, CH2=GPIO3, CH3=GPIO4,
// CH4=GPIO5, CH5=GPIO6, CH6=GPIO7
#define JS_VX_ADC_CHAN  ADC_CHANNEL_2   // GPIO3
#define JS_VY_ADC_CHAN  ADC_CHANNEL_3   // GPIO4

/* Change OLED I2C pins here */
#define I2C_SDA_GPIO    39
#define I2C_SCL_GPIO    40
```

**RF Channel rule:** `NRF_RF_CHANNEL` in the remoter MUST equal `APP_NRF_CHANNEL` in the car's `rc_car_platoon/main/app_config.h`. Both are set to 76 by default.

---

## 9. Troubleshooting

### NRF24 CONFIG reads 0x00 or 0xFF
- SPI wiring error. Check MOSI, MISO, SCK, CSN connections.
- CSN must be pulled HIGH when idle — check GPIO 11 is connected to NRF pin 4.
- Make sure NRF VCC is at 3.3V (measure with multimeter).

### MISS counter increases rapidly (>50% miss rate)
1. **Car not powered** — normal, just start the car first.
2. **Wrong RF channel** — both must be `NRF_RF_CHANNEL=76`.
3. **Too far away** — NRF24 at 0 dBm has ~30m indoor range.
4. **Bad decoupling cap** — add or replace the 100 µF cap on NRF VCC.
5. **Both in TX mode** — the car must be loaded with `rc_car_platoon` firmware (RX mode).

### Joystick VX or VY stuck at +1.0 or -1.0
- Joystick powered from 5V instead of 3.3V — the output exceeds ADC range.
- Check VCC connection on joystick module.

### OLED stays blank
- I2C address mismatch. Try address 0x3D: change `OLED_I2C_ADDR 0x3C` to `0x3D`.
- SDA/SCL swapped — swap GPIO 39 and GPIO 40.
- VCC not connected or wrong voltage.

### Car steers in wrong direction
- Swap VRx and VRy: change `JS_VX_ADC_CHAN ↔ JS_VY_ADC_CHAN`.
- Or negate in code: `cmd.vx = -joy.vx;`

---

*Built with ESP-IDF v6.0.1 · Target: ESP32-S3 · Companion: `rc_car_platoon`*
