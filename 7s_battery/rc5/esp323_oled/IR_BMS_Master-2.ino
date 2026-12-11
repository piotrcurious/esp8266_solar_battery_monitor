#include <WiFi.h>
#include <WebServer.h>

#define DECODE_RC5
#define NO_LED_FEEDBACK_CODE
#include <IRremote.hpp>

#include "BmsIrProtocol.h"

namespace {

// Configure these before deployment. The default AP password is intentionally
// a placeholder, not a production credential.
#ifndef BMS_AP_SSID
#define BMS_AP_SSID "BMS_Master_AP"
#endif
#ifndef BMS_AP_PASSWORD
#define BMS_AP_PASSWORD "CHANGE-THIS-PASSWORD"
#endif

constexpr uint8_t IR_RX_PIN = 15; // ESP32 strapping pin; see README if bootstrapping is affected
constexpr uint8_t IR_TX_PIN = 4;
constexpr uint8_t TOTAL_NODES = 32;

// Two short 36 kHz carrier bursts form a wake-only pilot. Each 700 us burst
// is about 25 carrier cycles, above the 10-cycle minimum for common TSOP382/
// TSOP384-class receivers. The 500 us gap is about 18 cycles: above 12 cycles
// and inside the 10..35-cycle short-burst guidance for TSOP384-class parts.
constexpr uint8_t IR_CARRIER_KHZ = 36;
constexpr uint16_t WAKE_PILOT_BURST_US = 700;
constexpr uint16_t WAKE_PILOT_GAP_US = 500;
constexpr uint16_t WAKE_PILOT_RAW_US[] = {
    WAKE_PILOT_BURST_US, WAKE_PILOT_GAP_US,
    WAKE_PILOT_BURST_US, WAKE_PILOT_GAP_US
};
constexpr uint32_t WAKE_TO_REQUEST_MS = 150;
constexpr uint32_t RESPONSE_TIMEOUT_MS = 450;
constexpr uint32_t POST_TRANSACTION_GUARD_MS = 100;
static_assert((WAKE_PILOT_BURST_US * IR_CARRIER_KHZ) / 1000U >= 10U,
              "Wake bursts must contain at least 10 carrier cycles");
static_assert((WAKE_PILOT_GAP_US * IR_CARRIER_KHZ) / 1000U >= 12U,
              "Wake-pilot inter-burst gap is too short for TSOP384-class receivers");
static_assert((WAKE_PILOT_GAP_US * IR_CARRIER_KHZ) / 1000U <= 35U,
              "Wake-pilot inter-burst gap exceeds TSOP384 short-burst guidance");
static_assert(POST_TRANSACTION_GUARD_MS >=
                  (BmsIr::RESPONSE_FRAME_QUIET_MS + 20U),
              "Guard must exceed the node response-frame quiet interval with margin");
constexpr uint32_t OFFLINE_AFTER_MS = 60000;
constexpr uint32_t AUX_OFFLINE_AFTER_MS = 300000; // AUX is sampled every 16 polls/node
constexpr uint32_t INITIAL_RETRY_MS = 1000;
constexpr uint32_t MAX_RETRY_MS = 30000;
constexpr uint8_t AUX_EVERY_N_POLLS = 16;

WebServer server(80);

// Status describes the most recent transaction, while voltage/aux validity
// and timestamps independently describe the age of each stored measurement.
enum NodeStatus : uint8_t {
    NODE_OFFLINE = 0,
    NODE_ONLINE,
    NODE_INCOMPLETE,
    NODE_CRC_ERROR,
    NODE_SEQUENCE_ERROR
};

struct NodeRecord {
    uint16_t voltageMv = 0;
    uint16_t auxRaw = 0;
    bool haveVoltage = false;
    bool haveAux = false;
    bool voltageStale = false;
    bool auxStale = false;
    uint32_t lastVoltageMs = 0;
    uint32_t lastAuxMs = 0;
    uint32_t lastSuccessMs = 0;
    uint32_t totalPolls = 0;
    uint32_t successfulPolls = 0;
    uint32_t crcErrors = 0;
    uint32_t sequenceErrors = 0;
    uint32_t incompleteErrors = 0;
    uint32_t timeouts = 0;
    uint32_t nextEligibleMs = 0;
    uint8_t failureStreak = 0;
    uint8_t queryCount = 0;
    uint8_t nextSequence = 0;
    NodeStatus status = NODE_OFFLINE;
};

NodeRecord nodes[TOTAL_NODES];

struct RxPacket {
    uint16_t payload[3] = {0, 0, 0};
    uint8_t presentMask = 0;
    bool conflict = false;
};

enum PollState : uint8_t {
    POLL_IDLE = 0,
    POLL_WAIT_REQUEST,
    POLL_WAIT_RESPONSE
};

struct ActivePoll {
    PollState state = POLL_IDLE;
    uint8_t nodeId = 0;
    uint8_t operation = BmsIr::OP_VOLTAGE_MV;
    uint8_t sequence = 0;
    uint8_t toggle = 0;
    uint8_t requestCommand = 0;
    uint32_t requestAtMs = 0;
    uint32_t responseDeadlineMs = 0;
    RxPacket rx;
};

ActivePoll activePoll;
uint8_t nodeCursor = 0;
uint32_t cycleCounter = 0;
uint32_t nextSchedulerRunMs = 0;

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#101820">
<title>IR BMS</title>
<style>
:root{color-scheme:dark;font-family:system-ui,-apple-system,Segoe UI,sans-serif;background:#101820;color:#e8eef2}
*{box-sizing:border-box}body{margin:0;padding:20px;max-width:1400px;margin-inline:auto}
header{display:flex;align-items:baseline;gap:14px;flex-wrap:wrap;margin-bottom:18px}
h1{font-size:1.55rem;margin:0;color:#78dfca}.muted{color:#93a3ad;font-size:.85rem}
#grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(145px,1fr));gap:10px}
.node{background:#1b2832;border:1px solid #2b3a45;border-radius:10px;padding:13px;min-height:112px}
.node-top{display:flex;justify-content:space-between;align-items:center;color:#aab8c1;font-size:.78rem}
.voltage{font:700 1.35rem ui-monospace,SFMono-Regular,Consolas,monospace;margin:12px 0 7px}
.detail{font-size:.76rem;color:#9eafb9;line-height:1.55}
.state{font-weight:700;font-size:.68rem;letter-spacing:.04em}
.ONLINE .state{color:#79dfad}.OFFLINE .state{color:#f18a8a}.INCOMPLETE .state,.CRC_ERROR .state,.SEQUENCE_ERROR .state{color:#f4c56a}
footer{margin-top:18px;color:#85949e;font-size:.78rem}
</style>
</head>
<body>
<header><h1>IR BMS</h1><span class="muted">Cycle <strong id="cycle">0</strong></span><span class="muted" id="updated">Waiting for data</span></header>
<main id="grid" aria-live="polite"></main>
<footer>Voltage is node VCC in millivolts. AUX is the raw internal temperature-sensor ADC code, not degrees Celsius.</footer>
<script>
const grid=document.getElementById('grid');
function ageText(ms){if(ms<0)return 'never';if(ms>60000)return 'stale';if(ms<1000)return ms+' ms';return (ms/1000).toFixed(1)+' s';}
function render(data){
 document.getElementById('cycle').textContent=data.cycle;
 document.getElementById('updated').textContent='Updated '+new Date().toLocaleTimeString();
 grid.innerHTML=data.nodes.map(n=>{
  const voltage=n.v_ok?(n.mv/1000).toFixed(3)+' V':'—';
  const aux=n.aux_ok?('AUX ADC '+n.aux):'AUX —';
  const vAge=n.v_age<0?'V age never':('V age '+ageText(n.v_age));
  const aAge=n.aux_age<0?'AUX age never':('AUX age '+ageText(n.aux_age));
  const reliability=n.polls?Math.round(100*n.ok/n.polls):0;
  return `<section class="node ${n.status}">
   <div class="node-top"><span>Node ${n.id}</span><span class="state">${n.status}</span></div>
   <div class="voltage">${voltage}</div>
   <div class="detail">${aux}<br>${vAge} · ${aAge}<br>Poll success ${reliability}% · CRC ${n.crc} · sequence ${n.seq} · incomplete ${n.incomplete} · timeout ${n.timeout}</div>
  </section>`;
 }).join('');
}
async function update(){
 try{const r=await fetch('/data',{cache:'no-store'});if(!r.ok)throw new Error('HTTP '+r.status);render(await r.json());}
 catch(e){document.getElementById('updated').textContent='Connection error';}
}
update();setInterval(update,1500);
</script>
</body>
</html>
)HTML";

bool timeReached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

const char *statusName(NodeStatus status) {
    switch (status) {
        case NODE_ONLINE: return "ONLINE";
        case NODE_INCOMPLETE: return "INCOMPLETE";
        case NODE_CRC_ERROR: return "CRC_ERROR";
        case NODE_SEQUENCE_ERROR: return "SEQUENCE_ERROR";
        default: return "OFFLINE";
    }
}

long jsonAge(bool valid, bool stale, uint32_t stamp, uint32_t now,
              uint32_t staleAfterMs) {
    if (!valid) {
        return -1L;
    }
    // Once stale, pin the displayed age at the threshold + 1 ms. The stale
    // latch avoids a misleading young age when millis() wraps after ~49 days.
    if (stale) {
        return static_cast<long>(staleAfterMs + 1U);
    }
    return static_cast<long>(now - stamp); // known to be <= OFFLINE_AFTER_MS
}

void handleRoot() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleData() {
    const uint32_t now = static_cast<uint32_t>(millis());
    String json;
    json.reserve(8192);
    json += F("{\"cycle\":");
    json += String(cycleCounter);
    json += F(",\"nodes\":[");

    for (uint8_t i = 0; i < TOTAL_NODES; ++i) {
        const NodeRecord &n = nodes[i];
        char row[256];
        snprintf(row, sizeof(row),
                 "{\"id\":%u,\"mv\":%u,\"aux\":%u,\"v_ok\":%s,\"aux_ok\":%s,"
                 "\"v_age\":%ld,\"aux_age\":%ld,\"status\":\"%s\","
                 "\"polls\":%lu,\"ok\":%lu,\"crc\":%lu,\"seq\":%lu,"
                 "\"incomplete\":%lu,\"timeout\":%lu}",
                 static_cast<unsigned>(i),
                 static_cast<unsigned>(n.voltageMv),
                 static_cast<unsigned>(n.auxRaw),
                 n.haveVoltage ? "true" : "false",
                 n.haveAux ? "true" : "false",
                 jsonAge(n.haveVoltage, n.voltageStale, n.lastVoltageMs, now,
                         OFFLINE_AFTER_MS),
                 jsonAge(n.haveAux, n.auxStale, n.lastAuxMs, now,
                         AUX_OFFLINE_AFTER_MS),
                 statusName(n.status),
                 static_cast<unsigned long>(n.totalPolls),
                 static_cast<unsigned long>(n.successfulPolls),
                 static_cast<unsigned long>(n.crcErrors),
                 static_cast<unsigned long>(n.sequenceErrors),
                 static_cast<unsigned long>(n.incompleteErrors),
                 static_cast<unsigned long>(n.timeouts));
        if (i != 0) {
            json += ',';
        }
        json += row;
    }

    json += F("]}");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

void updateOfflineStates(uint32_t now) {
    for (uint8_t i = 0; i < TOTAL_NODES; ++i) {
        NodeRecord &n = nodes[i];
        if (n.haveVoltage &&
            static_cast<uint32_t>(now - n.lastVoltageMs) > OFFLINE_AFTER_MS) {
            n.voltageStale = true;
        }
        if (n.haveAux &&
            static_cast<uint32_t>(now - n.lastAuxMs) > AUX_OFFLINE_AFTER_MS) {
            n.auxStale = true;
        }
        if (n.successfulPolls != 0 &&
            static_cast<uint32_t>(now - n.lastSuccessMs) > OFFLINE_AFTER_MS) {
            n.status = NODE_OFFLINE;
        }
    }
}

uint32_t retryDelayFor(uint8_t failureStreak) {
    // 1, 2, 4, 8, 16, then 30 seconds; capped to avoid overflow.
    uint8_t shift = (failureStreak == 0) ? 0 : static_cast<uint8_t>(failureStreak - 1);
    if (shift > 4) {
        return MAX_RETRY_MS;
    }
    uint32_t delayMs = INITIAL_RETRY_MS << shift;
    return (delayMs > MAX_RETRY_MS) ? MAX_RETRY_MS : delayMs;
}

void recordFailure(NodeStatus failureStatus, bool timeoutFailure) {
    NodeRecord &n = nodes[activePoll.nodeId];
    if (timeoutFailure) {
        ++n.timeouts;
    } else if (failureStatus == NODE_CRC_ERROR) {
        ++n.crcErrors;
    } else if (failureStatus == NODE_SEQUENCE_ERROR) {
        ++n.sequenceErrors;
    } else {
        ++n.incompleteErrors;
    }

    if (n.failureStreak < 8) {
        ++n.failureStreak;
    }

    const uint32_t now = static_cast<uint32_t>(millis());
    if (n.successfulPolls == 0 ||
        static_cast<uint32_t>(now - n.lastSuccessMs) > OFFLINE_AFTER_MS) {
        n.status = NODE_OFFLINE;
    } else {
        n.status = failureStatus;
    }
    n.nextEligibleMs = now + retryDelayFor(n.failureStreak);
    activePoll.state = POLL_IDLE;
    // Allow nodes draining the three-frame response packet to sleep
    // before the next pilot. Nodes that missed the response remain
    // in their bounded listen window and can still hear the next request.
    nextSchedulerRunMs = now + POST_TRANSACTION_GUARD_MS;
}

void recordSuccess(uint16_t value) {
    NodeRecord &n = nodes[activePoll.nodeId];
    const uint32_t now = static_cast<uint32_t>(millis());

    if (activePoll.operation == BmsIr::OP_VOLTAGE_MV) {
        n.voltageMv = value;
        n.haveVoltage = true;
        n.voltageStale = false;
        n.lastVoltageMs = now;
    } else {
        n.auxRaw = value;
        n.haveAux = true;
        n.auxStale = false;
        n.lastAuxMs = now;
    }

    n.lastSuccessMs = now;
    n.successfulPolls++;
    n.failureStreak = 0;
    n.status = NODE_ONLINE;
    n.nextEligibleMs = now;
    activePoll.state = POLL_IDLE;
    // Keep the next wake pilot outside the previous response tail.
    nextSchedulerRunMs = now + POST_TRANSACTION_GUARD_MS;
}

void beginPoll(uint8_t nodeId) {
    NodeRecord &n = nodes[nodeId];

    activePoll.nodeId = nodeId;
    activePoll.operation = ((n.queryCount++ % AUX_EVERY_N_POLLS)
                            == (AUX_EVERY_N_POLLS - 1))
                               ? BmsIr::OP_TEMP_ADC
                               : BmsIr::OP_VOLTAGE_MV;
    activePoll.sequence = static_cast<uint8_t>((n.nextSequence + 1U) & 0x0FU);
    n.nextSequence = activePoll.sequence;
    activePoll.toggle = BmsIr::requestToggle(activePoll.sequence);
    activePoll.requestCommand = BmsIr::makeRequestCommand(activePoll.operation,
                                                           activePoll.sequence);
    activePoll.rx = RxPacket{};

    ++n.totalPolls;
    // The pilot is deliberately not RC5. Sleeping nodes wake on its first
    // demodulated edge, but the IRremote RC5 decoder is restarted only after
    // the pilot has ended. One complete addressed RC5 request follows after a
    // conservative oscillator/receiver startup interval.
    IrReceiver.stop();
    IrSender.sendRaw(WAKE_PILOT_RAW_US,
                     sizeof(WAKE_PILOT_RAW_US) / sizeof(WAKE_PILOT_RAW_US[0]),
                     IR_CARRIER_KHZ);
    IrReceiver.start();

    activePoll.requestAtMs = static_cast<uint32_t>(millis()) + WAKE_TO_REQUEST_MS;
    activePoll.state = POLL_WAIT_REQUEST;
}

void scheduleNextPoll(uint32_t now) {
    if (activePoll.state != POLL_IDLE || !timeReached(now, nextSchedulerRunMs)) {
        return;
    }

    uint32_t shortestWait = 0xFFFFFFFFUL;

    // At most one address-space scan per call. If every node is in backoff,
    // sleep the scheduler until the earliest retry instead of spinning.
    for (uint8_t checked = 0; checked < TOTAL_NODES; ++checked) {
        const uint8_t candidate = nodeCursor;
        nodeCursor = static_cast<uint8_t>((nodeCursor + 1U) % TOTAL_NODES);
        if (nodeCursor == 0) {
            ++cycleCounter;
        }

        const uint32_t due = nodes[candidate].nextEligibleMs;
        if (timeReached(now, due)) {
            nextSchedulerRunMs = now;
            beginPoll(candidate);
            return;
        }

        const uint32_t waitMs = due - now;
        if (waitMs < shortestWait) {
            shortestWait = waitMs;
        }
    }

    if (shortestWait != 0xFFFFFFFFUL) {
        nextSchedulerRunMs = now + shortestWait;
    }
}

void addResponseFrame(uint8_t address, uint8_t command) {
    const uint8_t frameType = static_cast<uint8_t>((command >> 4) & 0x03U);
    if (frameType >= BmsIr::RESPONSE_FRAME_COUNT) {
        return;
    }

    const uint16_t payload = BmsIr::responsePayload(address, command);
    const uint8_t bit = static_cast<uint8_t>(1U << frameType);

    if (activePoll.rx.presentMask & bit) {
        if (activePoll.rx.payload[frameType] != payload) {
            activePoll.rx.conflict = true;
        }
    } else {
        activePoll.rx.payload[frameType] = payload;
        activePoll.rx.presentMask |= bit;
    }
}

void evaluateCompletedPacket() {
    if (activePoll.rx.conflict) {
        recordFailure(NODE_INCOMPLETE, false);
        return;
    }

    const uint16_t p0 = activePoll.rx.payload[0];
    const uint16_t p1 = activePoll.rx.payload[1];
    const uint16_t p2 = activePoll.rx.payload[2];

    const uint16_t value = static_cast<uint16_t>((p0 & 0x01FFU)
                              | ((p1 & 0x007FU) << 9));
    const uint8_t receivedCrc = static_cast<uint8_t>(((p1 >> 7) & 0x03U)
                                  | ((p2 & 0x003FU) << 2));
    const uint8_t echoedSequence = static_cast<uint8_t>((p2 >> 6) & 0x07U);

    if (echoedSequence != (activePoll.sequence & 0x07U)) {
        recordFailure(NODE_SEQUENCE_ERROR, false);
        return;
    }

    const uint8_t expectedCrc = BmsIr::packetCrc8(activePoll.nodeId,
                                                   activePoll.operation,
                                                   activePoll.sequence,
                                                   value);
    if (receivedCrc != expectedCrc) {
        recordFailure(NODE_CRC_ERROR, false);
        return;
    }

    recordSuccess(value);
}

void serviceIrReceiver() {
    if (activePoll.state != POLL_WAIT_RESPONSE) {
        return;
    }

    if (!IrReceiver.decode()) {
        return;
    }

    if (IrReceiver.decodedIRData.protocol == RC5) {
        const uint8_t receivedToggle =
            (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_TOGGLE_BIT) ? 1U : 0U;
        if (receivedToggle == activePoll.toggle) {
            addResponseFrame(IrReceiver.decodedIRData.address,
                             IrReceiver.decodedIRData.command);
        }
    }

    IrReceiver.resume();

    if (activePoll.rx.presentMask == 0x07U) {
        evaluateCompletedPacket();
    }
}

void servicePollState() {
    if (activePoll.state == POLL_WAIT_REQUEST) {
        // Drain any spurious decode/noise during the pilot-to-request quiet
        // interval; it must not be mixed into the upcoming response packet.
        if (IrReceiver.decode()) {
            IrReceiver.resume();
        }

        if (timeReached(static_cast<uint32_t>(millis()), activePoll.requestAtMs)) {
            IrReceiver.stop();
            IrSender.setNextToggleBitValueForRC5AndRC6(activePoll.toggle);
            IrSender.sendRC5(activePoll.nodeId, activePoll.requestCommand, 0, true);
            IrReceiver.start();
            activePoll.responseDeadlineMs = static_cast<uint32_t>(millis()) + RESPONSE_TIMEOUT_MS;
            activePoll.state = POLL_WAIT_RESPONSE;
        }
        return;
    }

    if (activePoll.state == POLL_WAIT_RESPONSE) {
        serviceIrReceiver();
        if (activePoll.state == POLL_WAIT_RESPONSE &&
            timeReached(static_cast<uint32_t>(millis()), activePoll.responseDeadlineMs)) {
            recordFailure(NODE_INCOMPLETE, true);
        }
    }
}

} // namespace

void setup() {
    Serial.begin(115200);

    WiFi.mode(WIFI_AP);
    const bool apStarted = WiFi.softAP(BMS_AP_SSID, BMS_AP_PASSWORD);

    IrReceiver.begin(IR_RX_PIN, 0xFF, false);
    IrSender.begin(IR_TX_PIN, 0xFF);

    server.on("/", HTTP_GET, handleRoot);
    server.on("/data", HTTP_GET, handleData);
    server.begin();

    Serial.println();
    Serial.println(F("IR BMS master started"));
    Serial.printf("SoftAP: %s (%s)\n", BMS_AP_SSID,
                  apStarted ? "started" : "FAILED");
    Serial.printf("Dashboard: http://%s/\n", WiFi.softAPIP().toString().c_str());
}

void loop() {
    // WebServer is synchronous. Do not let a slow HTTP client block the IR
    // receive path while a wake/request/response transaction is in flight.
    // Browser requests wait until the current radio transaction completes.
    if (activePoll.state == POLL_IDLE) {
        server.handleClient();
    }

    const uint32_t now = static_cast<uint32_t>(millis());
    updateOfflineStates(now);
    servicePollState();
    scheduleNextPoll(static_cast<uint32_t>(millis()));

    // Yield to Wi-Fi/TCP-IP without creating a long polling delay.
    delay(1);
}
