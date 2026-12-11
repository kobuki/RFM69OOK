# ThermostatReceiver

Receiver for 868 MHz OOK room thermostats sending 40-bit pulse-width frames (seen from Computherm Q7RF thermostats). It runs on a Moteino or any ATmega328P board with an 868 MHz RFM69 module, and uses the radio's packet mode: no DIO2 or interrupt pin connection is needed.

## Wireless protocol

868.29 MHz, OOK. A thermostat sends one burst of about 390 ms on every state change and repeats it every 8 minutes.

| Part | Timing |
|---|---|
| preamble | about 44 pulses of 220 µs high / 220 µs low |
| sync | 2000 µs high, 2000 µs low |
| bit 0 | 400 µs high, 800 µs low |
| bit 1 | 800 µs high, 400 µs low |
| frame end | the last bit's low part is about 500 µs longer |

A burst holds 4 copies of the frame, each with its own sync and 40 bits, MSB first:

| Byte | Content |
|---|---|
| 1–2 | thermostat ID |
| 3 | 0x80 |
| 4 | command: 0x80 ON (heat), 0x00 OFF |
| 5 | check byte: XOR of bytes 1–4 |

Example: `12 34 80 80 26` is ID 1234 ON. Some Q7RF projects describe a different format with 220 µs symbols; this sketch does not decode that one.

The sketch samples the signal in 200 µs chips (5000 bps). The radio's sync word detector finds the first frame's sync, and the sketch decodes every frame of the burst from the high/low run lengths it reads from the FIFO. Frames with a wrong check byte are dropped; identical copies are counted.

## Hardware

- RFM69 (868 MHz) on the usual Moteino SPI pins.
- LED on D9 (`LED` in the sketch, -1 for none): a long flash for ON, a short one for OFF.
- Serial: 115200 baud.

## Serial commands

Commands end with CR or LF. They take effect at once; `e` saves them to EEPROM.

| Command | Meaning | Default |
|---|---|---|
| `i<hex>` | own thermostat ID, 4 hex digits, case ignored (0 = none) | 0 |
| `l<0\|1>` | LED flashes for 0 all IDs, 1 the own ID only | 0 |
| `s<0\|1>` | F lines for 0 all IDs, 1 the own ID only | 0 |
| `x<raw>` | RSSI threshold, raw 100..255 (200 = -100 dBm) | 200 |
| `f<Hz>` | frequency correction, ±100000 Hz | 0 |
| `o<dB>` | OOK fixed threshold floor | 6 |
| `v<0..3>` | verbose: decoder detail, raw chips, RSSI reads (not saved) | 0 |
| `e` | save settings to EEPROM | |
| `d` | load the defaults (not saved) | |
| `r` | reset | |
| `?` | show settings | |

## Output

```
F 5123456 1234808026 ON 4 -42      frame: board ms, frame hex, ON/OFF/?, copies, RSSI (dBm, 0 = not measured)
F 5843210 12348000A6 OFF 3 -45
H 3600012 310 12 47                heartbeat every 60 s: board ms, syncs, frames, bad bursts
# OK i1234 l1 s1 x200 f0 o6 v0 (868291000 Hz)   settings and command replies
```

`E`, `R` and `S` lines (decoder detail, raw chips, RSSI reads) appear in verbose mode only.

## First setup

1. Start with the defaults (`d`) and switch the thermostat on and off; its frames show up as F lines. Neighbours' thermostats may show up too.
2. Set its ID from the first 4 hex digits of the frame, e.g. `i1234`.
3. Limit the LED and the output to it with `l1` and `s1`, then save with `e`.

## MQTT via ser2net and Node-RED

Share the serial port over TCP with ser2net (4.x, `/etc/ser2net.yaml`):

```yaml
connection: &room_thermostat
  accepter: tcp,22225
  connector: serialdev,/dev/ttyS0,115200N81,local
  options:
    max-connections: 2
```

Import [node-red-flow.json](node-red-flow.json) into Node-RED, set the receiver's host in the TCP node and your broker in the MQTT node. The flow publishes:

| Topic | Payload |
|---|---|
| `thermostat/<ID>/message` | JSON: `id`, `state`, `raw`, `cmd`, `copies`, `rssi`, `ms` |
| `thermostat/<ID>/state` | `ON` or `OFF`, retained |
| `thermostat/receiver/status` | JSON from the H lines: `ms`, `syncs`, `frames`, `bad` |
| `thermostat/receiver/message` | JSON from the # lines: `message` |

## Home Assistant

[home-assistant-mqtt.yaml](home-assistant-mqtt.yaml) defines a binary sensor for the heating state and an RSSI sensor for one thermostat.

Optional chart with the [plotly-graph-card](https://github.com/dbuezas/lovelace-plotly-graph-card) (HACS): a temperature line over a band that is filled while the heating is on. Replace `sensor.room_temperature` with your own sensor.

```yaml
type: custom:plotly-graph
title: Room temperature and thermostat
hours_to_show: 24
refresh_interval: 10
entities:
  - entity: binary_sensor.room_thermostat_heating
    name: Heating
    yaxis: y
    filters:
      - map_y: 'y === "on" ? 1 : 0'
    line:
      shape: hv
      width: 0
      color: rgba(255,120,0,0)
    fill: tozeroy
    fillcolor: rgba(255,120,0,0.25)
    hovertemplate: '%{x}<br>Heating: %{y}<extra></extra>'
  - entity: sensor.room_temperature
    name: Room temperature
    yaxis: y2
layout:
  yaxis:
    range: [0, 1]
    visible: false
    fixedrange: true
  yaxis2:
    overlaying: y
    side: left
    title:
      text: °C
    visible: true
    tickformat: '.1f'
    hoverformat: '.2f'
```

The band is on the hidden first axis so it is drawn behind the line. Set both axes explicitly: without them the card assigns axes by unit and may put the temperature on the hidden one.

---

Creating this example was assisted by Claude Code.
