# RC5 BMS telemetry pair

Coordinated firmware for an ESP32 master and up to 32 ATmega328P Arduino Nano nodes.
The master exposes a local Wi-Fi access point and a self-contained dashboard. Each
poll begins with a short, non-RC5 optical wake pilot. Sleeping nodes wake on its
edge, wait for the pilot to finish, restart the RC5 receiver from a clean state,
then decode one complete addressed RC5 request. Every node learns the target cell,
measurement type and sequence from that request. The target measures and transmits;
all other nodes passively decode the same three response frames and update their own
32-cell pack cache. Nodes remain awake across a scan because successive requests are
closer together than the 500 ms radio-quiet timeout. They return to power-down after
500 ms without any decoded RC5 traffic.

## Files

- `IR_BMS_Master/IR_BMS_Master.ino` — ESP32 master.
- `IR_BMS_Master/BmsIrProtocol.h` — shared packet encoder/CRC implementation.
- `IR_BMS_Node/IR_BMS_Node.ino` — Nano node.
- `IR_BMS_Node/BmsIrProtocol.h` — identical copy of the shared protocol header.
- `IR_BMS_Node/BmsPackState.h` — fixed-size passive 32-cell cache and response validator.
- `tests/protocol_test.cpp` — host-side packet mapping/CRC test.
- `tests/node_pack_test.cpp` — host-side passive cache, sequencing, freshness and corruption tests.
- `Makefile` — reproducible host test target (`make test`).

Open the two `.ino` files separately in Arduino IDE; each sketch folder already
contains its matching `BmsIrProtocol.h`. The duplicated header copies are
intentional; keep them identical when editing.

## Required software

Use **Arduino-IRremote 4.7.1** on both targets. The code uses the 4.x stream API,
RC5 sender toggle control, and the 3-argument receiver `begin()` API. Arduino-IRremote
5.x is not source-compatible with all 4.x projects; do not upgrade this project to 5.x
without porting and retesting it.

The OLED is optional. When `ENABLE_OLED_STATUS` is set to `1`, install the **U8g2**
Arduino library. The node uses its U8x8 text-only API, not a graphics framebuffer;
this avoids reserving the SSD1306's 1024-byte full-screen buffer in the Nano's 2 KiB
SRAM. With OLED disabled, no U8g2 headers or code are compiled into the node.

For the Nano, select an ATmega328P Nano board/processor. Some clone boards require
**ATmega328P (Old Bootloader)**. For the master, select the appropriate ESP32 board
and install the Espressif Arduino core.

## Node configuration

Build every Nano with a unique RC5 address in the range 0–31. In
`IR_BMS_Node/IR_BMS_Node.ino`, change:

```cpp
#define NODE_ID 5
#define ENABLE_OLED_STATUS 1  // optional 128x64 SSD1306 display
```

`ENABLE_OLED_STATUS` defaults to `0`; change it to `1` only on nodes with a
compatible 128x64 SSD1306 I2C module. The default I2C address is `0x3C`; change
`OLED_I2C_ADDRESS` if the display uses `0x3D`. For PlatformIO, use per-node build
flags such as `-DNODE_ID=5 -DENABLE_OLED_STATUS=1`. Do not flash the same ID into
multiple nodes.

Calibrate the internal bandgap constant per Nano if millivolt accuracy matters:

```cpp
#define BANDGAP_MV_X_1023 1125300UL
```

With the node powered from a stable, measured VCC, first note the voltage
reported by the node using the current constant. Set a calibrated constant using:

`new_constant = current_constant * meter_VCC_mV / node_reported_VCC_mV`

This avoids needing a debug build that exposes the raw bandgap ADC code. Calibrate
near the middle of the intended battery voltage range, then verify at low and high
battery voltage; the internal bandgap itself has temperature and device variation.

The returned voltage is the Nano's **VCC**, not inherently the battery-cell
voltage. It equals cell voltage only if the node is powered directly from that
cell rail, with no regulator or other drop between the cell and VCC. A Nano
powered through VIN/USB generally reports its regulated MCU supply instead. For a
board-level Nano, direct single-cell power belongs on the MCU VCC/5V rail, not VIN;
verify the board's power path and do not connect USB power at the same time unless
it is isolated or power-ORed.

The auxiliary value is the raw internal ATmega temperature-sensor ADC code. It is
not degrees Celsius and is not a calibrated battery-temperature reading. Use an
external cell-mounted NTC or a battery-monitor AFE for actual cell temperature.

## Master configuration

In `IR_BMS_Master/IR_BMS_Master.ino`, change the access-point credentials before deployment:

```cpp
#define BMS_AP_SSID "BMS_Master_AP"
#define BMS_AP_PASSWORD "CHANGE-THIS-PASSWORD"
```

The password must satisfy the ESP32 SoftAP minimum length (8 characters). Connect
to the AP and open `http://192.168.4.1/` unless the board reports a different AP IP.
The page and styles are embedded in the firmware; no Internet/CDN access is needed.

## Wiring and optical link

Default pins:

| Device | Signal | Pin |
|---|---|---:|
| Nano | IR receiver output | D2 / PCINT18 (also INT0) |
| Nano | IR LED driver input | D3 |
| Nano (optional OLED) | I2C SDA | A4 |
| Nano (optional OLED) | I2C SCL | A5 |
| ESP32 | IR receiver output | GPIO15 |
| ESP32 | IR LED driver input | GPIO4 |

Use demodulating IR receivers matched to the 36 kHz carrier. The receiver output
must idle HIGH and assert LOW for received marks. The Nano input uses `INPUT_PULLUP`
and the ATmega328P D2 pin-change interrupt (PCINT18) for edge-latched wake-up.

The master wake pilot is two 700 us carrier bursts separated by 500 us. At 36 kHz,
each burst contains about 25 carrier cycles and the gap contains about 18 cycles.
This exceeds the 10-cycle minimum burst length and fits the 12..35-cycle
short-burst gap guidance that also accommodates TSOP384-class receivers. The pilot
is deliberately not an RC5 frame. After the pilot, the master waits
`WAKE_TO_REQUEST_MS` (150 ms by
default) before sending one complete RC5 request. The Nano waits for the receiver
output to remain HIGH for 2 ms before restarting IRremote, so a partially captured
pilot cannot be presented to the RC5 decoder. Each node keeps its receiver active
until 500 ms have passed without any decoded RC5 traffic. Requests and all three
response frames refresh this inactivity timer, so nodes stay awake across the
complete scan and can build a shared pack snapshot. The
60 ms response-frame quiet interval is used only to delimit a three-frame response
stream and to defer OLED writes; it is not the node's sleep timeout. After each
completed or timed-out transaction, the master waits 100 ms before issuing the next
pilot. A node that wakes late can join on a later request in the same scan.

The 150 ms delay is intended to exceed ordinary ATmega328P Nano clock-startup
settings and leave margin for receiver restart. Increase `WAKE_TO_REQUEST_MS` if
your oscillator fuses or clock source require a longer startup. The request must
arrive after the node has completed startup and its HIGH-idle qualification, but
before its 500 ms radio-inactivity timeout expires. The HIGH qualification is
normally 2 ms; 15 ms is only the bounded fallback if the receiver output does not
return HIGH.
The ATmega328P PCINT flag is asynchronous and can wake from power-down; unlike a
short low-level pulse, the pin-change flag remains latched for the CPU to service.
Do not connect a 5 V receiver output directly to an ESP32 GPIO; use a 3.3 V receiver
or a proper level shifter. Drive the IR LED through a transistor/MOSFET and a
current-limiting resistor rather than sourcing LED current directly from a GPIO.
Provide a common signal ground where the receiver/transmitter circuits require it.

GPIO15 is an ESP32 strapping pin. Its normal idle-HIGH receiver output is usually
compatible, but if the receiver pulls it LOW during reset or the board has boot
strapping issues, move `IR_RX_PIN` to a non-strapping input such as GPIO27 and
rewire accordingly.


## Optional 128x64 OLED

Enable it in the Nano sketch:

```cpp
#define ENABLE_OLED_STATUS 1
#define OLED_I2C_ADDRESS 0x3C
```

Use a 128x64 SSD1306 I2C display on Nano A4/SDA and A5/SCL. The module must be
rated for the node's actual single-cell supply range. Ensure its I2C pull-ups do
not pull SDA/SCL above Nano VCC; do not power a 5 V-pulled-up module from a
separate 5 V rail while the MCU is running directly from a 1S cell unless the
I2C lines are level-shifted.

The display rotates through three pages, each held for about three seconds of
active runtime:

1. **Local cell:** node ID, VCC to 1 mV resolution, voltage freshness, raw AUX ADC,
   AUX freshness, and the number of fresh voltage/AUX records in the pack.
2. **Pack page 1:** cells 00–15.
3. **Pack page 2:** cells 16–31.

Each pack entry is formatted as `ID:V.VV`. `:` means the voltage record is fresh,
`!` means the value is retained but stale, and `?----` means no valid reading has
been received. The pack pages deliberately prioritize all 32 cell voltages over
extra headings; the node IDs make the page ranges unambiguous. AUX values for every
node are retained in RAM and exposed through `PackState`, but the compact pack grid
shows voltage because that is the primary per-cell balancing/status quantity.

Page transfers happen only after a response stream has ended and the receiver has
seen the configured quiet interval. This keeps the I2C display update out of the
three-frame RC5 response. At 8 MHz the sketch selects 200 kHz I2C (the AVR TWI bit
rate register must remain in its valid range); at higher clock rates it selects
400 kHz. The OLED remains powered and keeps its last image while the MCU is in
power-down. That display current can exceed the ATmega328P sleep current, so leave
the option disabled on nodes where minimum standby consumption is more important
than a continuously visible display.

## Passive pack cache and node API

Every node maintains a `BmsPack::PackState` with separate voltage and AUX values,
receive timestamps, validity flags and freshness state for all 32 IDs. The master
request already identifies the target node, operation and transaction sequence, so
passive listeners do not need a larger response frame or a new CRC format. They
store that request context, collect the three response frames in any order, check
the RC5 toggle, echoed sequence and CRC-8/ATM, and publish the value only when the
whole packet validates. The target node updates its own record directly because it
stops its receiver while transmitting.

Other node code can use `packState.cell(id)`, `packState.voltageFresh(id, nowMs)`,
`packState.auxFresh(id, nowMs)`, and `freshVoltageCount(nowMs)` to implement pack
summaries or balancing eligibility. Do not use a value for balancing unless its
freshness check passes. The cache is RAM-only and is reconstructed from the next
master scan after reset. Since `millis()` stops in power-down, the node conservatively
marks cached records stale whenever it wakes from power-down; each record becomes
fresh again only after a complete valid response arrives.

## Wire protocol

- Request RC5 address: node ID (0–31).
- Request command: `0b11osss`. The `o` bit selects the operation (`0` = VCC
  millivolts, `1` = raw internal temperature ADC); `sss` are the low three
  transaction-sequence bits. The sequence high bit is carried in the RC5 toggle
  bit.
- Request command class `11` is reserved for requests. Response frame classes
  are `00`, `01`, and `10`; class `11` is never emitted in a response. This
  prevents an arbitrary response payload from being misinterpreted as a request
  by another sleeping node.
- Wake-up: a non-RC5 36 kHz pilot precedes the request. The pilot wakes the Nano
  but is not decoded as RC5; the master waits 150 ms and sends one complete request.
- Sequence: four bits, wrapping after 16 transactions per node. Three low bits are
  in the request command and the high bit is carried in the RC5 toggle bit.
- Response: three RC5 frames. Each frame transports nine payload bits using the
  five-bit RC5 address plus the low four command bits. Frame type occupies command
  bits 5:4. The 27 payload bits encode the 16-bit measurement, CRC-8/ATM, and the
  low three sequence bits. The high sequence bit is carried in the RC5 toggle bit.
- CRC-8/ATM (poly `0x07`) covers node ID, operation, full four-bit sequence, and
  the 16-bit value.

The master allows one outstanding node transaction at a time, validates the
complete three-frame packet before updating a measurement, and uses exponential
retry backoff after failures. Voltage and AUX values have independent timestamps.
AUX is deliberately sampled once every 16 polls per node, so its stale threshold is
five minutes; voltage has a one-minute stale threshold.
The synchronous ESP32 `WebServer` is serviced only while the radio state machine is
idle; HTTP responses can be deferred by one radio transaction (normally a few
hundred milliseconds) rather than blocking reception between response frames.

## Distributed pack snapshot and scheduling

All nodes share the same 36 kHz optical link intentionally. The master sends a
non-RC5 wake pilot before each addressed request. A node that is asleep wakes on the
pilot, restarts its RC5 receiver, and decodes the complete request. Every node stores
the target address, operation and transaction sequence, then passively receives the
target's three response frames. After CRC and sequence validation, it updates the
same per-node/per-measurement cache. The responding node updates its own cache
locally because its receiver is stopped during transmission.

Nodes do not go back to sleep after hearing a request addressed to another cell.
They remain in the receive loop across the sweep; every decoded request and response
refreshes the 500 ms radio-inactivity timer. The master normally starts the next
request about 250 ms after the preceding response completes (100 ms guard plus
150 ms pilot-to-request delay), so the nodes can collect a complete scan. After the
last decoded RC5 frame, a node enters power-down after 500 ms of radio silence.
A node that missed a request or part of a response can recover on a later request;
its cache only publishes complete, CRC-valid measurement packets.

## Test

On a host with a C++11 compiler, from this directory run:

```sh
make test
```

Expected output includes:

```text
all protocol encodings verified
all passive pack-cache tests passed
```

The second test exercises all six response-frame orders, independent per-node and
per-operation storage, toggle/sequence validation, CRC rejection, conflicting
duplicates, millisecond wrap and stale invalidation after power-down. These host tests
do not validate IR optical range, receiver recovery, timing margins, OLED controller
compatibility, ADC calibration, ESP32/Nano peripheral interaction, or hardware power
consumption.

## Important engineering limits

- The shared optical channel is intentional: every node can reconstruct the pack
  snapshot from the master requests and node responses. The RC5 address is checked
  only after the MCU wakes; there is no selective hardware wake-up. Nodes stay awake
  while a scan is active and return to power-down only after 500 ms of RC5 silence.
  This improves shared-state availability at the cost of higher active time. Measure
  complete-node energy over repeated 32-node scans, including the IR receiver and
  optional OLED.
- A four-bit transaction sequence wraps after 16 polls per node. CRC and the
  single-outstanding-transaction scheduler reject ordinary corruption and stale
  mismatched replies, but this is not an authenticated or anti-replay protocol.
- Power-down only sleeps the ATmega328P. An enabled OLED remains powered and
  displays its last page. A stock Nano's regulator, power LED,
  USB-serial interface, and the always-powered IR receiver can dominate total
  standby current. Measure the complete board, not only MCU sleep current.
- For a directly connected single-cell Li-ion supply (roughly 3.0..4.2 V), the
  voltage measurement does represent the MCU VCC/cell rail. However, the classic
  ATmega328P speed grade permits up to 8 MHz over 2.7..5.5 V; 16 MHz is specified
  only from 4.5 V upward. Use an 8 MHz clock/fuse/bootloader configuration for a
  1S cell, or keep the MCU supply above the 16 MHz minimum. Ensure the battery
  protection cutoff also prevents VCC falling below the MCU's 2.7 V minimum.
- This is telemetry firmware, not a battery safety controller. Cell overvoltage,
  undervoltage, overcurrent, and overtemperature protection must remain in
  independent hardware/protection circuitry; do not rely on the IR link or Wi-Fi
  dashboard for protective shutdown.

## Bench acceptance checks

Before deploying more than one node:

1. Observe the master LED-driver waveform. Confirm two 36 kHz carrier bursts, each
   about 700 us, with a 500 us gap; verify the RC5 request starts 150 ms after the
   pilot ends.
2. Observe Nano D2. Confirm the pilot edge wakes the MCU, the input returns HIGH,
   the receiver is restarted after the 2 ms idle qualification, and the next decoded
   frame is the complete RC5 request rather than a partial pilot capture.
3. Confirm the 100 ms post-transaction guard is visible between consecutive
   pilots, and verify a node that misses a response can still decode the next request.
4. Test wake-up and response at the battery's low, nominal and fully charged
   voltages. Compare reported VCC against a calibrated meter and verify clock
   operation remains inside the ATmega328P voltage/frequency grade.
5. Poll every configured node repeatedly. Confirm exactly three response frames,
   correct CRC, sequence wrap, and that every Nano reconstructs the same 32-cell
   voltage/AUX table over a complete scan. Confirm every node remains awake across
   the scan and sleeps only after 500 ms of RC5 silence.
6. Enable the OLED on one node first. Confirm the local page, both 16-cell pack pages,
   freshness markers, 0x3C/0x3D address, and I2C operation at the selected CPU clock.
   Verify the display page transition does not cause missed response frames.
7. Measure current through a complete 32-node scan with OLED disabled and enabled.
   Nodes intentionally remain awake while the scan is active; the OLED can dominate
   current when enabled and remains lit through MCU power-down.
8. Load the dashboard during continuous polling. Confirm that JSON responses may
   pause until the current RC5 transaction completes, and that no response frames
   are lost while an HTTP client is requesting data.
