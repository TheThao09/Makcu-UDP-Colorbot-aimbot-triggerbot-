# Makcu UDP Colorbot / Aimbot / Triggerbot

Công cụ Python hỗ trợ điều khiển chuột thông qua thiết bị **MAKCU** bằng cách phát hiện mục tiêu theo màu sắc (HSV). Dự án này sử dụng kỹ thuật xử lý ảnh để tìm mục tiêu trên màn hình và điều khiển chuột tự động nhằm hỗ trợ aim và trigger.

---

# Table of Contents

- Features
- Project Structure
- How It Works
- Installation
- Running the Program
- Configuration
- Troubleshooting
- Development Notes
- Disclaimer
- Credits

---

# Features

- 🎯 **Color-based Aimbot**
- 🔫 **Triggerbot**
- ⚡ **Fast HSV detection (no heavy AI model)**
- 🖱 **Control mouse through MAKCU device**
- ⚙ **Multiple configuration profiles**
- 💾 **Save / load configs**
- 🎨 Theme system
- 🔄 Reload detection parameters dynamically
- 📡 UDP communication support

---

# Project Structure
Makcu-UDP-Colorbot-aimbot-triggerbot
│
├── configs/ # Configuration files
├── themes/ # UI themes
│
├── main.py # Main program
├── config.py # Default parameters
├── detection.py # Color detection logic
├── mouse.py # Serial communication with MAKCU
├── OBS_UDP.py # UDP / OBS related features
│
├── requirements.txt # Python dependencies

---

# How It Works

## 1. Color Detection

The program detects targets using **HSV color filtering**.

Supported colors:

- purple
- yellow

The algorithm:

1. Capture a screen region
2. Convert image to HSV color space
3. Apply color threshold
4. Generate mask
5. Detect target pixels
6. Calculate offset from screen center

This method is lightweight and fast compared to AI-based detection.

---

# 2. Aimbot Logic

When enabled:

1. Program searches for target inside **FOV region**
2. Calculates relative position
3. Converts movement using DPI + sensitivity
4. Sends movement command to MAKCU device

Movement commands:
km.move(x, y)

---

# 3. Triggerbot

Triggerbot fires automatically when target is inside trigger FOV.

Process:

1. Detect target pixel inside small trigger area
2. Wait configured delay
3. Send click command

Commands used:
km.left(1)
km.left(0)

---

# 4. MAKCU Mouse Control

The file `mouse.py` handles:

- Serial port scanning
- Device connection
- Baud rate handshake
- Command transmission

Functions include:
move(x, y)
move_bezier(...)
click()
press()
release()

This allows precise hardware-level mouse control.

---

# Installation

## Requirements

- Python 3.10+
- Windows OS
- MAKCU device
- Serial drivers installed

---

## Install Dependencies
pip install -r requirements.txt

---

# Running the Program

Run the main script:
python main.py

The program will:

1. Load configuration
2. Initialize detection module
3. Connect to MAKCU device
4. Start aim / trigger logic

---

# Configuration

Default parameters are defined in:
config.py

---

# Config Profiles

Configurations can be stored as JSON files inside:
configs/

The program allows:

- Save configuration
- Load configuration
- Switch between profiles

---

# Troubleshooting

## Device Not Detected

Check:

- USB connection
- COM port availability
- Serial driver
- Correct baud rate

---

## Aim Not Working

Possible causes:

- Wrong target color
- FOV too small
- DPI mismatch
- Sensitivity incorrect

Try adjusting:
fovsize
offsetX
offsetY
smooth
speed

---

## Detection Too Slow

Lower these values:
target_fps
fovsize

---

# Development Notes

This project demonstrates:

- HSV image processing
- Hardware mouse emulation
- Serial communication
- Config management
- Real-time screen processing

It is intended primarily for **learning and experimentation**.

---

# Disclaimer

This repository is provided for **educational and research purposes only**.

The author does not take responsibility for misuse of the software or hardware.

Use responsibly and follow the rules of the platform where it is used.

---

# Credits

Original repository:
Hoangtien33/Makcu-UDP-Colorbot-aimbot-triggerbot-

---

# License

Refer to repository license for usage permissions.
