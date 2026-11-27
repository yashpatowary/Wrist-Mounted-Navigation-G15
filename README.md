# Wrist Mounted Navigation System

### Electronic Product Development — Group 15
KIIT University, Bhubaneswar  
School of Electronics Engineering

## Project Overview

The Wrist Mounted Navigation System is a wearable electronic
device that displays real-time navigation instructions received
from a smartphone through Bluetooth Low Energy (BLE).

The device reduces the need to repeatedly check a smartphone
while navigating.

## Key Features

- Turn-by-turn navigation
- Directional arrows and distance to the next turn
- Estimated time of arrival (ETA)
- Bluetooth Low Energy connectivity
- Phone-synchronized clock
- Temperature monitoring
- Battery percentage monitoring
- Rechargeable battery
- Compact wrist-mounted design

## Hardware Components

| Component | Specification |
|---|---|
| Microcontroller | nRF52840 SuperMini |
| Display | 1.3-inch SH1106 OLED, 128x64 |
| Temperature Sensor | LM35 |
| Battery | 3.7V, 500mAh LiPo |
| Connectivity | Bluetooth Low Energy |
| Enclosure | Wrist-mounted enclosure |

## Software and Development Tools

- Visual Studio Code
- PlatformIO
- Arduino Framework
- Adafruit Bluefruit
- U8g2 Library
- Chronos Mobile Application
- Google Maps

## Working Principle

Google Maps provides navigation instructions to the smartphone.
The Chronos application transfers navigation information through
Bluetooth Low Energy to the nRF52840 microcontroller, which
processes the received data and displays it on the OLED screen.

## Firmware

The firmware was developed using C++ in PlatformIO.

The repository includes the source code, supporting header files,
board configuration and PlatformIO configuration.

## Project Documentation

The complete lifecycle report includes:

- Feasibility Study
- Requirements Specification Document
- Product Design Report
- Circuit and Block Diagrams
- Simulation Documentation
- Product Test Report
- User Manual
- Quick Start Guide
- Component Datasheets
- Maintainability Assessment

## Project Status

Working hardware prototype developed and demonstrated to faculty.

## Academic Information

- Institution: KIIT University
- School: Electronics Engineering
- Subject: Electronic Product Development
- Group: 15
- Academic Session: 2026–27
- Course Instructor: Dr. Deepak Kumar Rout
