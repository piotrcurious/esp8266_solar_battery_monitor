# RC5 BMS telemetry pair

Coordinated firmware for an ESP32 master and up to 32 ATmega328P Arduino Nano nodes.
The master exposes a local Wi-Fi access point and a self-contained dashboard. Each
poll begins with a short, non-RC5 optical wake pilot. Sleeping nodes wake on its
edge, wait for the pilot to finish, restart the RC5 receiver from a clean state,
then accept one complete addressed RC5 request. Nodes return to power-down after
responding or after receiving a complete RC5 request for another node. Nodes that
wake on response traffic drain the three-frame packet before sleeping.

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
| ESP32 | IR receiver output | GPIO15 |
| ESP32 | IR LED driver input | GPIO4 |

Use demodulating IR receivers matched to the 36 kHz carrier. The receiver output
must idle HIGH and assert LOW for received marks. The Nano input uses `INPUT_PULLUP`
and the ATmega328P D2 pin-change interrupt (PCINT18) for edge-latched wake-up.

The master wake pilot is two 700 us carrier bursts separated by 500 us. At 36 kHz,
each burst contains about 25 carrier cycles and the gap contains about 18 cycles.
This exceeds the 10-cycle minimum burst length and fits the 12..35-cycle
short-burst gap guidance that also accommodates TSOP384-class receivers. The pilot is deliberately not an
RC5 frame. After the pilot, the master waits `WAKE_TO_REQUEST_MS` (150 ms by
default) before sending one complete RC5 request. The Nano waits for the receiver
output to remain HIGH for 2 ms before restarting IRremote, so a partially captured
pilot cannot be presented to the RC5 decoder. The request-listen window is
400 ms. Nodes that decode response traffic remain
awake until 60 ms of response-frame silence, preventing a wake/sleep cycle for each
of the three frames. After each completed or timed-out transaction, the master waits
100 ms before issuing the next pilot. A node that wakes late and misses the response
packet remains in its bounded 400 ms listen window and can still hear the next request.

The 150 ms delay is intended to exceed ordinary ATmega328P Nano clock-startup
settings and leave margin for receiver restart. Increase `WAKE_TO_REQUEST_MS` if
your oscillator fuses or clock source require a longer startup. The request must
arrive after the node has completed startup and its HIGH-idle qualification, but
before its 400 ms listening window expires. The HIGH qualification is normally 2 ms;
15 ms is only the bounded fallback if the receiver output does not return HIGH.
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
The synchronous ESP32 `WebServer` is serviced only while the radio state machine is
idle; HTTP responses can be deferred by one radio transaction (normally a few
hundred milliseconds) rather than blocking reception between response frames.

## Scheduling and response wake handling

Because the master and all nodes share one optical carrier, every transmission can
wake a sleeping node. A non-target node that hears a request-class frame for another
address returns to power-down immediately. A node awakened by the response packet
recognizes its reserved response classes and waits for 60 ms of frame silence before
sleeping; the master then enforces a 100 ms inter-transaction guard. The 400 ms listen
window also covers a node that wakes late and cannot decode the tail of the previous
response packet, allowing it to receive the next request while already awake.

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

- Any IR transmission visible to a node can wake it, including response frames.
  The RC5 address is checked only after the MCU wakes and decodes a frame, so this
  is not selective hardware wake-up. Non-target nodes return to sleep after they
  decode a complete request frame addressed elsewhere. If response traffic wakes
  them, they remain awake until 60 ms of response-frame silence, preventing three
  separate wake cycles for the packet. With a shared carrier, response traffic can
  still wake other nodes; measure whole-node energy
  under a full 32-node poll cycle. A separate uplink carrier and receiver tuned
  only to that carrier is a possible hardware-level optimization if this dominates
  the standby budget.
- A four-bit transaction sequence wraps after 16 polls per node. CRC and the
  single-outstanding-transaction scheduler reject ordinary corruption and stale
  mismatched replies, but this is not an authenticated or anti-replay protocol.
- Power-down only sleeps the ATmega328P. A stock Nano's regulator, power LED,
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
   correct CRC, sequence wrap, independent AUX/VCC timestamps, and recovery after
   a deliberately missed pilot or request.
6. Measure a sleeping non-target node's current while another node transmits its
   response. The shared-carrier design allows response frames to wake that node;
   average current must be measured over a full polling cycle, not inferred from
   the ATmega328P power-down figure alone.
7. Load the dashboard during continuous polling. Confirm that JSON responses may
   pause until the current RC5 transaction completes, and that no response frames
   are lost while an HTTP client is requesting data.
