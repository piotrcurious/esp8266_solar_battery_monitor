# RC5 BMS telemetry pair

Coordinated firmware for an ESP32 master and up to 32 ATmega328P Arduino Nano nodes.
The master exposes a local Wi-Fi access point and a self-contained dashboard. Nodes
wake on an RC5 optical edge, take the requested measurement, transmit a framed
response, and return to power-down sleep.

## Files

- `IR_BMS_Master/IR_BMS_Master.ino` — ESP32 master.
- `IR_BMS_Master/BmsIrProtocol.h` — shared packet encoder/CRC implementation.
- `IR_BMS_Node/IR_BMS_Node.ino` — Nano node.
- `IR_BMS_Node/BmsIrProtocol.h` — identical copy of the shared protocol header.
- `tests/protocol_test.cpp` — host-side packet mapping/CRC test.

Open the two `.ino` files separately in Arduino IDE; each sketch folder already
contains its matching `BmsIrProtocol.h`. The duplicated header copies are
intentional; keep them identical when editing.

## Required software

Use **Arduino-IRremote 4.7.1** on both targets. The code uses the 4.x stream API,
RC5 sender toggle control, and the 3-argument receiver `begin()` API. Arduino-IRremote
5.x is not source-compatible with all 4.x projects; do not upgrade this project to 5.x
without porting and retesting it.

For the Nano, select an ATmega328P Nano board/processor. Some clone boards require
**ATmega328P (Old Bootloader)**. For the master, select the appropriate ESP32 board
and install the Espressif Arduino core.

## Node configuration

Build every Nano with a unique RC5 address in the range 0–31. In
`IR_BMS_Node/IR_BMS_Node.ino`, change:

```cpp
#define NODE_ID 5
```

For PlatformIO, the equivalent is a per-node build flag such as `-DNODE_ID=5`.
Do not flash the same ID into multiple nodes.

Calibrate the internal bandgap constant per Nano if millivolt accuracy matters:

```cpp
#define BANDGAP_MV_X_1023 1125300UL
```

With the node powered from a stable, measured VCC, obtain the ADC code returned
for the internal bandgap and set the constant to:

`measured_VCC_mV * measured_bandgap_ADC_code`

The returned voltage is the Nano's **VCC**, not inherently the battery-cell
voltage. It equals cell voltage only if the node is powered directly from that
cell rail, with no regulator or other drop between the cell and VCC. A Nano
powered through VIN/USB generally reports its regulated MCU supply instead.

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
| ESP32 | IR receiver output | GPIO15 |
| ESP32 | IR LED driver input | GPIO4 |

Use a demodulating IR receiver suitable for the RC5 carrier (nominally 36 kHz). The receiver output
must idle HIGH and assert LOW for received marks. The Nano input uses `INPUT_PULLUP` and the ATmega328P D2 pin-change interrupt
(PCINT18) for edge-latched wake-up. The master sends the request twice; the first
frame wakes a sleeping Nano, and the second arrives after oscillator start-up so
the RC5 decoder can receive a complete request. This timing assumes ordinary Nano
clock-startup fuses (well below the 114 ms frame-start interval); if the fuses have
been customized for a longer start-up delay, increase `REQUEST_REPEAT_GAP_MS` on
the master and ensure the node's `REQUEST_LISTEN_MS` still covers the second frame.
Do not connect a 5 V receiver output directly to an ESP32 GPIO; use a 3.3 V receiver
or a proper level shifter. Drive the IR LED through a transistor/MOSFET and a
current-limiting resistor rather than sourcing LED current directly from a GPIO.
Provide a common signal ground where the receiver/transmitter circuits require it.

GPIO15 is an ESP32 strapping pin. Its normal idle-HIGH receiver output is usually
compatible, but if the receiver pulls it LOW during reset or the board has boot
strapping issues, move `IR_RX_PIN` to a non-strapping input such as GPIO27 and
rewire accordingly.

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
- Sequence: four bits, wrapping after 16 transactions per node. The master sends
  two identical request frames; the second is the recovery opportunity after Nano
  oscillator/receiver start-up.
- Response: three RC5 frames. Each frame transports nine payload bits using the
  five-bit RC5 address plus the low four command bits. Frame type occupies command
  bits 5:4. The 27 payload bits encode the 16-bit measurement, CRC-8/ATM, and the
  low three sequence bits. The high sequence bit is carried in the RC5 toggle bit.
- CRC-8/ATM (poly `0x07`) covers node ID, operation, full four-bit sequence, and
  the 16-bit value.

The master allows one outstanding node transaction at a time, validates the
complete three-frame packet before updating a measurement, and uses exponential
retry backoff after failures. Voltage and AUX values have independent timestamps.

## Test

On a host with a C++11 compiler, from this directory run:

```sh
make test
```

Or compile the test directly:

```sh
g++ -std=c++11 -Itests tests/protocol_test.cpp -o protocol_test
./protocol_test
```

Expected output:

```text
all protocol encodings verified
```

This test validates packet bit mapping and CRC arithmetic. It does not validate
IR optical range, receiver recovery, timing margins, ADC calibration, ESP32/Nano
peripheral interaction, or hardware power consumption.

## Important engineering limits

- Any IR transmission visible to a node can wake it, including request and
  response frames. The RC5 address is checked only after the MCU wakes and decodes
  a frame, so this is not selective hardware wake-up. Non-target nodes return to
  sleep immediately after decoding a frame that is not addressed to them.
- A four-bit transaction sequence wraps after 16 polls per node. CRC and the
  single-outstanding-transaction scheduler reject ordinary corruption and stale
  mismatched replies, but this is not an authenticated or anti-replay protocol.
- Power-down only sleeps the ATmega328P. A stock Nano's regulator, power LED,
  USB-serial interface, and the always-powered IR receiver can dominate total
  standby current. Measure the complete board, not only MCU sleep current.
- This is telemetry firmware, not a battery safety controller. Cell overvoltage,
  undervoltage, overcurrent, and overtemperature protection must remain in
  independent hardware/protection circuitry; do not rely on the IR link or Wi-Fi
  dashboard for protective shutdown.
