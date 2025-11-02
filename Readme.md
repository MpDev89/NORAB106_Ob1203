# NORAB106 OB1203 Project

# 📟 Embedded Project
Embedded Application with OB1203 proximity sensor integrated in uBlox NORAB106 development environment. NORAB106 handles health mesaurements with hardware interrupt generated from finger proximity.

## 🚀 Features
- ✅ Detect finger proximity to start measurement
- ✅ Provide respiration rate, oxigen saturazione data

## 🚀 Code Features
- ✅ Abstration layer to manage gpios
- ✅ Abstraction layer to manage i2c protocol
- ✅ Code integration to zephyr libraries starting from Renesas code legacy

## 🔧 Requisiti
- Microcontrollore: UBLOX NORAB106
- Toolchain: VsCode + Extensions nRF Connect
- Hardware:
  - Sensore: US082-OB1203EVZ
  - Main Board: EVK-NORAB106
- Programming Interface: USB-UART

## 🛠️ Tecnologie utilizzate
- Linguaggi: C
- Framework: ncs 2.2.0
- Librerie: Zephyr

## 🏗️ Hardware Setup
EVK-NORAB106 communicates with the sensor via SPI. The following setup shall be reproduced:
| US082-OB1203EVZ header pin | EVK NORAB106 header pin |
|:-----------:|:------------:|
| PMOD Int System Pin 6     | 3.3V |
| PMOD Int System Pin 5     | 3.3V |
| PMOD Int System Pin 4     | P1.02 (SDA) |
| PMOD Int System Pin 3     | P1.03 (SCL) |
| PMOD Int System Pin 1     | P1.04 (INT) |

## 🏗️ Software Toolchian Setup
- Install VS-Code
- Install Extensions: nRF Connect for VS Code and nRF Connect for VS Code Extension Pack
- From nRF Connect, install SDK toolchain v3.0.2 (next version shouldn't be a problem)
- From nRF Connect, install n.c.s 2.2.0 (it's a big constraint to use EVK-NORAB106).

## 🏗️ Software Application Setup
- Clone github project (see suggestion below) then, there're some preliminary actions to recognize the board.
- Download the entire package https://github.com/u-blox/u-blox-sho-OpenCPU/tree/master 
- From downloaded package.
   1. navigate to the folder "zephyr/boards/arm/archive/ubx_evknorab10_nrf5340_ncs220"
   2. copy the folder and past in your ncs path  "C:\ncs\v2.2.0\zephyr\boards\arm\"
   3. At this point, you 'll able to create new project using EVK board NORAB106
- Copy and paste the renesas ob1203 file bindings (.yaml) in the folder C:\ncs\v2.2.0\zephyr\dts\bindings\sensor"
- Update .dts and .dtsi evk files from to "zephyr/boards/arm/archive/ubx_evknorab10_nrf5340_ncs220" (it's required to use correctly the device tree macros)
- import the project in VS-Code.
- Select nRF Connect Extension in the activity bar and in this section you can build the project and flash software in your evk.


## 📦 Github Setup
Clone the repository:
```bash
git clone https://github.com/your-username/project-name.git
cd project-name
```

## 🗒️ Test and Results
TBD

## 🗒️ Licensing
This project includes original code from Renesas Electronics, custom code and zephyr libraries code under the Apache 2.0 License. See the LICENSE file for details.
Additional functionality was added by Marconatale Parise in June 2025, including:
- Data structure to extrapolate sensor data. 
- Function to improve the code readability and for debug

File modified contain the following initial comment: "This code includes modifications by Marconatale Parise, 2025."

## 🌐 Contatti
[![Email](https://img.shields.io/badge/mail-marconatale%20parise-blue)](mailto:mp@tech-in-mind.it)  
[![LinkedIn](https://img.shields.io/badge/Linkedin-marconatale%20parise-blue)](https://www.linkedin.com/in/marconatale-parise-48a07b94)  
[![GitHub](https://img.shields.io/badge/Account-Github-black)](https://github.com/MpDev89)
