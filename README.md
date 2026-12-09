# Fault-Tolerant Self-Diagnosing Automotive ECU Network (STM32 & ESP32)

Bare-metal Embedded C firmware on an **STM32F411RE (ARM Cortex-M4)** monitoring ECU paired with an **ESP32** sensor node over a **250 kbps Classical CAN 2.0A bus**. Implements real-time sensor validation, a 4.5 s CAN communication watchdog, OBD-II style Diagnostic Trouble Codes (DTCs), and last-valid-data retention (`LIMP` mode).

## Working Demo

https://github.com/Pavitraburra/stm32-ecu-diagnostic-firmware/blob/main/media/working-model.mp4

*(Demonstrates live 250 kbps CAN frame reception, physical sensor disconnection triggering `DTC:P0118` limp-mode fallback with automatic recovery, overheat simulation `DTC:P0217 FAN:MAX`, and operating-mode cycling via onboard button `B1`.)*

## System Architecture & Circuit Diagram

![Circuit Connection Diagram](media/circuit-diagram.jpeg)

* **ESP32 Sensor Node (`firmware/esp32_ecu_node`):** Reads temperature and humidity from a DHT11 sensor (`GPIO27`) every 2 seconds, validates against `NaN`/read failures, packs a 5-byte payload under standard 11-bit CAN ID `0x101`, and transmits via its integrated **TWAI** controller and **SN65HVD230** transceiver (with automatic bus-off recovery).
* **STM32F411RE Monitoring ECU (`firmware/stm32-baremetal-ecu`):** Written in **bare-metal register-level C** (direct `REG32` peripheral access for `RCC`, `GPIO`, `SysTick`, `SPI1`, and `USART2`, plus bit-banged I2C on `PB8`/`PB9`). Interfaces with an external **MCP2515 CAN controller** (Waveshare RS485 CAN HAT, 12 MHz crystal, `CNF1=0x01, CNF2=0xA2, CNF3=0x02`) over `SPI1` to parse CAN frames, run fault diagnostics, and drive a 16×2 LCD.

## Hardware Pinout & Bill of Materials

| Node / Subsystem | Pin / Terminal | Connected To | Protocol / Function |
| :--- | :--- | :--- | :--- |
| **STM32 → MCP2515** | `PA5` (`D13`) | `SCK` | `SPI1` Clock (1 MHz, Mode 0) |
| **STM32 → MCP2515** | `PA6` (`D12`) | `MISO` | `SPI1` Master In Slave Out |
| **STM32 → MCP2515** | `PA7` (`D11`) | `MOSI` | `SPI1` Master Out Slave In |
| **STM32 → MCP2515** | `PB6` (`D10`) | `CS` | Software Chip Select |
| **STM32 → LCD** | `PB8` (`D15`) | PCF8574 `SCL` | Bit-banged I2C Clock (`0x27` / `0x3F`) |
| **STM32 → LCD** | `PB9` (`D14`) | PCF8574 `SDA` | Bit-banged I2C Data |
| **STM32 → User Input** | `PC13` | Onboard Button `B1` | Active-low mode selector (40 ms debounce) |
| **STM32 → Debug VCP** | `PA2` (`USART2 TX`) | ST-LINK Virtual COM | Serial diagnostic log at 115200 baud |
| **ESP32 → DHT11** | `GPIO27` | DHT11 `DATA` | Single-wire temperature & humidity input |
| **ESP32 → SN65HVD230** | `GPIO5` | Transceiver `TXD` | TWAI CAN Transmit |
| **ESP32 → SN65HVD230** | `GPIO4` | Transceiver `RXD` | TWAI CAN Receive |
| **Differential CAN Bus** | `CANH` / `CANL` | MCP2515 `CANH` / `CANL` | Classical CAN 2.0A @ 250 kbps (Common GND) |

## CAN 2.0A Frame Format (`ID: 0x101`, `DLC: 5`, `250 kbps`)

| Byte | Signal | Encoding / Description |
| :--- | :--- | :--- |
| **0** | Temperature High Byte | Bits 15–8 of signed `Temperature × 10` (e.g., `30.0 °C` → `0x012C`) |
| **1** | Temperature Low Byte | Bits 7–0 of signed `Temperature × 10` |
| **2** | Relative Humidity | Unsigned integer `% RH` |
| **3** | Sensor Health Flag | `0x00` = Valid reading, `0x01` = Sensor fault (`NaN` / disconnected) |
| **4** | Rolling Message Counter | Increments `0–255` per transmitted frame |

## Fault Detection & OBD-II Diagnostic Trouble Codes

| Condition | Detection Rule | DTC | LCD Status Output | Fail-Safe Behaviour |
| :--- | :--- | :--- | :--- | :--- |
| **Normal Operation** | Valid CAN frames, thresholds nominal | `NONE` | `T:xx.xC H:xx% OK` / `CAN:OK  FAN:NORM` | Updates live & backup memory |
| **Sensor Fault** | Status byte `0x01` or Mode 2 demo | `P0118` | `DTC:P0118 SENS!` / `SAFE:xx.xC LIMP` | Retains last valid temperature |
| **CAN Bus Timeout** | No `0x101` frame for `> 4.5 s` | `U0100` | `DTC:U0100 NO-CAN` / `SAFE:xx.xC LIMP` | Flags bus loss; auto-recovers on frame |
| **Overheat Alert** | Temperature `≥ 34.0 °C` or Mode 1 (`98 °C`) | `P0217` | `T:xx.xC H:xx% !` / `DTC:P0217 FANMAX` | Commands max cooling state |
| **High Humidity** | Relative humidity `> 80 %` | `P0071` | `T:xx.xC H:xx% !` / `DTC:P0071 MOIST!` | Logs moisture warning |
| **MCP2515 Error** | SPI / mode check fails at boot | — | `MCP2515 SPI ERR!` / `CHECK D10-D13` | Halts CAN init with wiring alert |

## Repository Structure

```text
stm32-ecu-diagnostic-firmware/
├── firmware/
│   ├── stm32-baremetal-ecu/     # Bare-metal C source, startup assembly & STM32F411RE linker scripts
│   └── esp32_ecu_node/          # ESP32 TWAI CAN transmitter & DHT11 acquisition sketch
├── hardware/                    # System architecture & circuit connection diagrams
├── media/
│   ├── circuit-diagram.jpeg     # Complete ECU network electrical connection diagram
│   └── working-model.mp4        # Live fault-injection & limp-mode recovery video
├── LICENSE                      # MIT License
└── README.md
```
