### RFM69OOK

This project is an attempt to create a general OOK transceiver library, primarily for LowPowerLab's Moteino (http://lowpowerlab.com/moteino/). It should also work in many other Arduino derivatives that make use of Hope RF's RFM69 radio transceiver modules.

Code is originally based on https://github.com/LowPowerLab/RFM69 by LowPowerLab, with many parts removed, completely rewritten or amended for operation in OOK mode.

OOK sampling code and a complete decoding example for a cheap weather station temperature transmitter is included.

For ongoing development and usage discussion, please see: https://lowpowerlab.com/forum/index.php/topic,1286.0.html

#### Necessary modifications to the Moteino

First, for this library to work, a simple change needs to be made on the Moteino. In order for the necessary signal to reach the MCU, a pair of digital I/O pins need to be connected between the module and the mote. The following table summarizes the changes necessary.

Moteino model                | RFM69 pin | Moteino pin
---------------------------- | --------- | -------------
All Moteinos with Atmega328p | DIO2      | 3
Moteino Mega                 | DIO2      | 10

#### Examples

- **OOKDumper**: dumps the pulse timing of received OOK signals.
- **WeatherStationReceiver1**, **WeatherStationReceiver1Irq**: decoder for a cheap weather station temperature transmitter (polled and interrupt-driven).
- **OOKTransmitTest**: OOK transmission test.
- **ThermostatReceiver**: receiver for 868 MHz room thermostats sending 40-bit pulse-width frames (seen from Computherm Q7RF thermostats). It uses the RFM69's packet mode: the sync word detector finds the frame sync and the sketch decodes the frames from the FIFO, so it needs no DIO2 connection. It prints each valid frame (ID, 0x80, command, XOR check byte) with its copy count and RSSI, and flashes the LED short for OFF, long for ON. Each frame line carries the board time of the burst and the decoded state. Serial commands set the own thermostat ID, whether the LED and the output cover all IDs or only the own one, a frequency correction and the OOK threshold; settings are saved to EEPROM. See its [README](Examples/ThermostatReceiver/README.md) for usage, a Node-RED flow to MQTT and Home Assistant samples.
