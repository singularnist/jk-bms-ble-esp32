h1. 🔋 BLE BMS Integration (JK & JBD)

This repository contains an embedded C++ implementation for communication with Battery Management Systems (BMS) over Bluetooth Low Energy (BLE).

h2. Supported Manufacturers

* JK (JiKong) BMS
* JBD (XiaoXiang) BMS

h2. Overview

The system is designed for embedded platforms (e.g., ESP32 with Ethernet/Wi-Fi connectivity) and provides:

* BLE device discovery
* Automatic connection and reconnection handling
* Proprietary frame parsing
* Data normalization
* JSON generation
* HTTP transmission to remote server

h2. Collected Parameters

The following battery metrics are retrieved and processed:

* Total battery voltage
* Individual cell voltages
* Number of active cells
* Charge/discharge current
* State of Charge (SOC)
* MOSFET temperature
* Battery temperature sensors (if supported)
* Nominal capacity
* Remaining capacity
* Cycle count
* Power (Voltage x Current)
* BMS operational state
* Local device IP address

h2. Data Flow

# BLE connection to BMS
# Frame reception and assembly
# Binary payload parsing
# Unit conversion and normalization
# JSON structure creation
# HTTP POST to monitoring server

h2. Example JSON Output - JK BMS

<pre>
{
  "activeCells": 8,
  "bmsName": "EVEREST-JK-11",
  "bmsType": "JK",
  "cellVoltages": [3.4380, 3.4340, 3.4330, 3.4340, 3.4330, 3.4330, 3.4320, 3.4320],
  "current": 0,
  "cycles": 81,
  "localIP": "172.16.210.10",
  "mosTemp": 22.3,
  "nominalCap": 100.0,
  "power": 0,
  "remainingCap": 100.0,
  "soc": 100,
  "state": true,
  "totalVoltage": 27.4720
}
</pre>

h2. Example JSON Output - JBD BMS

<pre>
{
  "activeCells": 8,
  "bmsName": "EVEREST-JBD-1112",
  "bmsType": "JBD",
  "cellVoltages": [3.3040, 3.3060, 3.3030, 3.3070, 3.3020, 3.3070, 3.3020, 3.3090],
  "current": -3.67,
  "cycles": 1,
  "localIP": "172.16.210.10",
  "mosTemp": 24.3,
  "nominalCap": 100,
  "power": -97.03,
  "remainingCap": 95.23,
  "soc": 95,
  "state": true,
  "temperatures": [24.3, 22.8, 22.8],
  "totalVoltage": 26.44
}
</pre>

h2. Use Cases

* Remote battery monitoring
* Solar energy systems
* Energy storage systems
* Industrial battery supervision
* IoT battery telemetry platforms

h2. Architecture Overview

BLE BMS -> Frame Parsing -> Data Processing -> JSON Generation -> HTTP Transmission -> Monitoring Server
