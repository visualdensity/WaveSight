# WaveSight
ESP32 Wi‑Fi CSI radar for human presence &amp; movement detection. Privacy‑first — no cameras, no sensors, just Wi-Fi signal jitter. Real‑time WEB UI dashboard with live RSSI/jitter charts, auto‑calibration, GPIO/LED outputs.

<img width="1147" height="640" alt="wavesight" src="https://github.com/user-attachments/assets/f3ab63c1-5609-4376-8413-d078138ca28c" />

# Table of Contents

- [Features](#features)
- [Prerequisites](#prerequisites)
- [Getting Started](#getting-started)
  - [1. Clone the Repository](#1-clone-the-repository)
  - [2. Configure the Project](#2-configure-the-project)
  - [3. Build and Flash Firmware](#3-build-and-flash-firmware)
  - [4. First Boot](#4-first-boot)
- [Web Dashboard Overview](#web-dashboard-overview)
- [Configuration](#configuration)
- [Button Functions](#button-functions)
- [RGB LED indicator](#rgb-led-indicator)
- [Onboard LED indicator](#onboard-led-indicator)
- [Auto Calibration](#auto-calibration)
- [Troubleshooting](#troubleshooting)
- [Misc](#misc)

## Features
## ✨ Full Feature List

### 🧠 Core Radar & Sensing
- **Wi‑Fi CSI‑based human detection** – uses channel state information jitter, no cameras or additional sensors.
- **Presence detection** – determines if someone is in the room (configurable timeout).
- **Movement detection** – real‑time motion sensing with moving‑window filtering.
- **Auto‑calibration** – learns the empty‑room threshold automatically; takes ~60s.
- **GPIO output** – dedicated pins for `someone` and `move` status to trigger external devices.

### 🖥️ Web Dashboard
- **WEB UI** – modern WEB UI interface.
- **Live charts** – rolling RSSI and Jitter graphs with live numeric values.
- **Status tiles** – someone presence, movement, RSSI, calibration state.
- **Full settings control** – Wi‑Fi connection, radar parameters, pin config, LED toggle.
- **Responsive design** – works on desktop, tablet, and mobile.

### 🔐 Security & Authentication
- **Session‑based login** – secure with password (default `admin/admin`).
- **All endpoints protected** – denying unauthorised access.

### 📶 Wi‑Fi Management
- **STA mode** – connect to your home router with stored credentials.
- **Wi‑Fi scan** – scan and select networks from the dashboard.
- **Auto‑reconnect** – background reconnection loop with configurable interval.
- **SoftAP fallback** – automatically starts a configuration hotspot when no credentials are saved.
- **Button‑triggered SoftAP** – short button press toggles config mode.

### 💡 LED & Physical Feedback
- **WS2812 RGB LED** – visual feedback for different states:
  - Breathing blue – SoftAP/config mode.
  - Breathing purple – no config.
  - Breathing red – disconnected / trying to reconnect.
  - Yellow blink – calibration in progress.
  - Green – movement detected.
  - White – someone present.
- **LED on/off control** – enable/disable LED.

### ⚙️ Device Management
- **Reboot** – from web UI.
- **Factory reset** – clears all settings (also accessible via long button press).
- **Wi‑Fi reset** – clears stored credentials only (medium‑long button press).
- **Pin configuration** – change WS2812, someone, and move GPIOs via UI.

## Prerequisites
## 🪄 Prerequisites Hardware & Software
### Hardware
- **ESP32** or **ESP32‑S2** or **ESP32‑S3** or **ESP32‑C3** board (tested on ESP32‑S3‑DevKitC‑1)
- Wi‑Fi router (2.4 GHz) – the radar monitors the connection to your access point
- WS2812 (NeoPixel) RGB LED (optional, for status feedback)
  > ❗ **Notice:** Many ESP32 dev boards have a built‑in WS2812 RGB LED.  
  > you can configure WS2812 on ESP-IDF with `idf.py menuconfig` command, Component config -> WS2812 RGB LED.
  
  > or edit sdkconfig file with notepad and change WS2812 LED pin `CONFIG_WS2812_LED_GPIO=`
- Two jumper wire for GPIO outputs (optional, for `someone` / `move` external triggers)

### Software & Tools
- **ESP‑IDF v5.4.4** (recommended) or later  
- **Python 3.8+** (used by ESP‑IDF build system)
- **CMake** and **Ninja** – on macOS, install them with `brew install cmake ninja`

## Getting Started
## ⚙️ Getting Started, Build and Flash
- Install python 3.8+ and ESP‑IDF v5.4.4
- Open ESP‑IDF PowerShell or Command Prompt
<img width="1115" height="628" alt="Screenshot 2026-05-10 131913" src="https://github.com/user-attachments/assets/d9f2d7fa-b9b0-4672-9e0b-d69677974a7c" />

### 1. Clone the Repository
```bash
git clone https://github.com/ErfanDL/WaveSight.git
```
- CD to cloned git
```bash
cd WaveSight
```
### 2. Configure the Project

**Set the chip target** – pick the command that matches your board:  

   | Your Board          | Command                     |
   |---------------------|-----------------------------|
   | ESP32               | `idf.py set-target esp32`   |
   | ESP32‑S3            | `idf.py set-target esp32s3` |
   | ESP32‑C3            | `idf.py set-target esp32c3` |
   | ESP32‑S2            | `idf.py set-target esp32s2` |

> ❗ **Notice:** The project targets **ESP32‑S3** by default. For any other board, run `set-target` before the first build. This regenerates `sdkconfig`, so leave that change out of your commits unless you mean to change the default target.

### 3. Build and Flash Firmware
- Connect the ESP32 board to the PC using the USB cable then enter the below command:
```bash
idf.py build flash
```
> ❗ **Before you commit:** ESP‑IDF may write the full path of your local project folder into `dependencies.lock` when it builds. Committing that path breaks the build for everyone else. Undo it with:
> ```bash
> git restore dependencies.lock
> ```

### 4. First Boot

the device will start a **SoftAP** hotspot:
- **SSID:** `WaveSight`  
- **Password:** `configureme`

1. Connect your phone or PC to this Wi‑Fi network.
2. Open a browser and go to **`http://192.168.4.1`**.
3. Log in with:
   - **Username:** `admin`
   - **Password:** `admin`
     
📶 Connect to Your Home Router

- Still in Settings, click on Scan and select your Wi-Fi router and enter Password.
- Click Connect to Wi‑Fi.
- The device will save the credentials, reboot, and connect to your router.
- After the reboot, find the device’s new IP (from the serial monitor or your router’s client list), open it in a browser, and log in again – you’re all set 🎉

## Web Dashboard Overview
### 📷 Screenshots

<div align="center">
  <img width="400" alt="Untitled-2" src="https://github.com/user-attachments/assets/3148bb95-afc3-4957-b2bc-19dd7d6bb5ab" />&nbsp;&nbsp;&nbsp;
  <img width="400" alt="Untitled-1" src="https://github.com/user-attachments/assets/e2c99d10-83c1-4bad-a8cc-87c6b5289ad1" />
</div>


### 📱 Mobile UI
<div align="center">
  <img width="300" alt="Screenshot 1" src="https://github.com/user-attachments/assets/52b91234-d38e-4918-a4fc-a3dd39ffef39" />&nbsp;&nbsp;&nbsp;
  <img width="300" alt="Screenshot 2" src="https://github.com/user-attachments/assets/5443c631-cd18-450c-90f4-b1a5b6e08f28" />
</div>

## Configuration

### 🛜 Wi‑Fi Setup

- Use the Scan button to see nearby networks.
- select your Wi-Fi Network, enter its password, and click Connect to Wi‑Fi.
- The device reboots and joins the selected network.

### 📡 Radar Settings

- Someone Timeout (seconds) – how long after the last movement the system considers the room empty.
- Move Threshold – jitter value above which movement is detected.
- Filter Window & Filter Count – moving‑window parameters for noise reduction.
- Click Save Radar Settings to apply immediately.

### 📈 Auto‑Calibration

- The room must be empty.
- Click Start Calibration – the system samples for the set duration (default 60 s) and learns the background threshold.
- The LED blinks yellow during calibration.

### 📍Pin Configuration

- Change the GPIO pins for the WS2812 LED, someone output, and movement output.
- Click Save Pins – changes take effect after a reboot.

## Button Functions
### 🔘 Button Functions

The physical button (GPIO 0 on most boards, GPIO 8 on ESP32‑C3) works as follows:

**Press duration	Action**
- Short press (< 3 s)	Toggle SoftAP configuration mode
- Long press (3‑5 s)	Clear Wi‑Fi credentials and reboot
- Very long press (> 5 s)	Factory reset (erase all settings) and reboot

## RGB LED indicator
### 💡 LED & Physical Feedback
- **WS2812 RGB LED** – visual feedback for different states:
  - Breathing blue – SoftAP/config mode.
  - Breathing purple – no config.
  - Breathing red – disconnected / trying to reconnect.
  - Yellow blink – calibration in progress.
  - Green – movement detected.
  - White – someone present.

## Onboard LED indicator
### 🔵 Single‑colour LED (no WS2812 needed)

Boards with a plain onboard LED can show the device status with blink patterns:

| State | Pattern |
|---|---|
| No Wi‑Fi configured / SoftAP config mode | Steady blink, once a second |
| Wi‑Fi disconnected | One short flash every 2 s |
| Calibration in progress | Fast steady blink |
| Movement detected | Four blinks, pause, repeat |
| Someone present | Two blinks, pause, repeat |
| Empty room | Slow breathing |

- Enabled by default on **ESP32** (GPIO 2) and disabled on other chips.
- Change the pin with `idf.py menuconfig` → **WaveSight status LED**. Set it to `-1` to disable it, or enable **active low** if your LED is wired in reverse.
- The status LED owns its pin. If the `someone` or `move` output is set to the same GPIO, it goes back to its default (GPIO 4 or 5) at boot.
- The dashboard's LED on/off switch controls this LED too.

## Auto Calibration
### 📈 Correct calibration

1. **Make sure the room is completely empty** – no people or large moving objects.  
2. Go to the **Dashboard** (or **Settings → Calibration**).  
3. Click **“Start Calibration”**.
   - The LED will start **blinking yellow**.
   - A countdown timer appears showing the remaining time (60 seconds).
4. **Wait** until the timer reaches zero. The device automatically:
   - Stops sampling,
   - Calculates the optimal **Someone threshold** and **Move threshold** from the background noise,
   - Saves the new values permanently.
5. Once finished, the LED stops blinking and the status returns to “Idle”.

> ⚠️ **Important:**
> - During calibration, **no one should move in the direct line‑of‑sight between the router and the ESP32**. Even walking nearby can skew the background measurement.
> - For the most accurate results, place the **router and the ESP32 at roughly the same height** (e.g., on the same desk or shelf). Large height differences may reduce detection sensitivity after calibration.

> 🔄 Always run calibration **after** the device has been placed in its final location and connected to the same Wi‑Fi network it will monitor. Moving the router or the ESP32 may require recalibration.

## Troubleshooting
### ⁉️ Troubleshooting

**Build fails with `The "path" field in the manifest file ... does not point to a directory`?**
- `dependencies.lock` contains a folder path from another computer. Delete the file and build again; ESP‑IDF recreates it.

**Movement is never detected?**
- Run Auto Calibration with the room empty. The default move threshold can be far too high for your room.

**Radar charts show no data?**
- Ensure the ESP32 is connected to your Wi‑Fi router (not just the SoftAP). The radar analyses the connection to the access point.

**RGB LED not working?**
- Verify the WS2812 pin in Settings → Pin Configuration matches your hardware. For the ESP32‑S3‑DevKitC‑1, it should be 48.
  > ❗ **Notice:** Many ESP32 dev boards have a built‑in WS2812 RGB LED.  
  > you can configure WS2812 on ESP-IDF with `idf.py menuconfig` command, Component config -> WS2812 RGB LED.
  
  > or edit sdkconfig file with notepad and change WS2812 LED pin `CONFIG_WS2812_LED_GPIO=`


**Can’t access the dashboard after connecting to home Wi‑Fi?**
- Check the serial monitor for the assigned IP address, or look at your router’s client list.

**Stuck in SoftAP mode?**
- A short button press toggles SoftAP on/off. If the device was in SoftAP, pressing the button will exit it and reboot into station mode.

## Misc
### 💲 Donation

If you like my work and want to support me, you can send me a donation via crypto:

Ethereum: 0x283D333C14500dDB93aEE219D2AC1ab3a95ADd5E

Tether USDT (TRC20): TPTeQGyVVjK7yk3jXCqXeDZto38jWVU4v8
