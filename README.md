# Wireless Gamecube Controller

# About 
This guide documents how to turn an original wired Nintendo GameCube controller into a wireless one using two Pro Micro nRF52840 boards. While this started as more of an experiment, the project was very useful and achieved very good performance so I put together a guide to make it easy for anyone to understand and install.

[![CI](https://img.shields.io/github/actions/workflow/status/codycarter1763/Wireless-Gamecube-Controller/build-nrf.yml?branch=main&style=for-the-badge&label=CI)](https://github.com/codycarter1763/Wireless-Gamecube-Controller/actions/workflows/build-nrf.yml)

## Features

| Feature | Details |
|---|---|
| **Low latency** | 1 kHz pad polling and a 2 Mbps radio. The receiver answers the console from a pre-built reply, so the console never waits on the radio. |
| **Long battery life** | About 19 days or 450+ hours of non-stop play with integrated 2000 mAh battery. |
| **Power saving** | Uses adaptive polling and auto deep-sleep logic for long playing and storage battery life. |
| **Robust link** | Automatic retries, duplicate and out-of-order packet filtering, and auto-reconnection if the receiver disappears. |
| **Wireless updates** | Controller button binds to reboot into Bluetooth DFU mode to flash new controller firmware wirelessly. |

# Gamecube Controller Protocol
Referring to a very useful reverse-engineering experiment for the Gamecube protocol done [here](https://www.int03.co.uk/crema/hardware/gamecube/gc-control.html), it helped document specific timing requirements and decode how the controller talks to the console and vice versa.

## The Data Wire
 
The data line uses an open-drain configuration. Devices communicate by pulling the line LOW or releasing it, allowing a pull-up resistor to bring the signal HIGH.
 
| Pin | Signal |
|---|---|
| 1 | 5 V (rumble motor) |
| 2 | Data (3.3 V, open-drain) |
| 3 | Ground |
| 4 | Ground |
| 5 | Not connected |
| 6 | 3.3 V (logic) |
| 7 | Cable shield / ground |

## Data Packet
The console sends commands to request controller information.

| Command | Value | Function |
|---|---|---|
| Controller ID | `0x00` | Requests controller identification |
| Poll | `0x40` | Requests current button and analog inputs |
| Origin | `0x41` | Requests controller calibration values |
| Recalibrate | `0x42` | Requests recalibration data |
| Reset | `0xFF` | Resets controller communication |

A standard controller poll returns an 8-byte response containing button states, joystick positions, C-stick positions, and analog trigger values as shown below.


<img width="1225" height="252" alt="image" src="https://github.com/user-attachments/assets/12dbf96c-cd91-4f85-80b8-9de42abdd931" />

## Low-Latency Receiver Architecture

One of the main design considerations was ensuring that wireless communication would not interfere with the GameCube's Joybus timing requirements. Rather than forwarding each console poll over the wireless link, the receiver maintains the latest controller state locally. When a new wireless packet arrives, the receiver updates its internal controller state and pre-encodes the appropriate Joybus responses. 

This architecture allows the receiver to handle GameCube communication independently of the wireless link, significantly reducing the effect of radio latency on controller to console response time.


# Installation
## Hardware Requirements

| Component | Quantity | 
|---|---|
| Pro Micro nRF52840 | 2 | 
| Original or third party GameCube controller | 1 | 
| LiPo battery (I used 2 1000 mAh batteries in parallel) | 1 |
| 1A 3.7V Lithium Battery Charging Board (For faster charging than onboard nRF) | 1 | 
| 3.3V to 5V Boost Converter (For rumble) | 1 | 
| 1 kΩ pull-up resistor | 1 |  
| Wiring and soldering supplies | - | 

**Important:** Use a 3.3 V-compatible nRF52840 board. The GameCube data line must not be connected directly to a 5 V GPIO input.

## Schematic

## Routing Controller Case

# Testing

# Conclusion
Feel free to take this repo and either improve on the software or install into your own controller!
