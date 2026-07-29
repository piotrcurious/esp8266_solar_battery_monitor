#include "wifi_settings.h"
#include "telemetry_frame.hpp"
#include <ESPAsyncWebServer.h>
#include <AsyncUDP.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <Preferences.h>

// Define this flag to restrict the receiver to AP-only mode on a predefined channel
#define AP_mode_only

// Define this flag to enable SSD1306 OLED display and Boot button support
#define USE_MINI_OLED

#ifdef USE_MINI_OLED
#include <Wire.h>
#include <U8g2lib.h>

// OLED pins and definition
#define SDA_PIN 5
#define SCL_PIN 6
#define BUTTON_PIN 9  // ESP32-C3 Boot button is on GPIO 9
U8G2_SSD1306_72X40_ER_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// Display modes:
// 0: Overall (Packets + Voltage)
// 1: Voltage
// 2: Voltage Zoom (large font)
// 3: Temperature
// 4: Temperature Zoom (large font)
// 5: Humidity
// 6: Humidity Zoom (large font)
// 7: RSSI
// 8: RSSI Zoom (large font)
// 9: Radio Active Time
// 10: Radio Active Time Zoom (large font)
// 11: Avg Packet Interval
// 12: Avg Packet Interval Zoom (large font)
// 13: Summary Screen (configurable summary)
#define NUM_OLED_MODES 14
int oled_display_mode = 0;
bool oled_is_asleep = false;
uint32_t oled_last_activity = 0;
const uint32_t oled_timeout_ms = 3600000; // 1 hour
int last_dot_x = -1;
int last_dot_y = -1;

// Summary screen compile-time configuration: comment out/uncomment to customize the Summary Screen
#define SUMMARY_SHOW_VOLTAGE
#define SUMMARY_SHOW_TEMP
#define SUMMARY_SHOW_HUMID
#define SUMMARY_SHOW_RSSI
#endif

// Track packet arrival times and moving average
uint32_t last_packet_time_ms = 0;
float avg_packet_interval_ms = 0.0f;

#define NUMBER_OF_BUFFERS 5
#define MINUTES_GRAPH_BUFFER_MAX 1440

// Buffers to store 24 hours of data (1 minute resolution)
float* minutes_buffer[NUMBER_OF_BUFFERS];
int buffer_head = 0; // Circular buffer head
uint32_t total_packets = 0;
telemetry_frame last_frame;
bool new_packet_received = false;
bool has_any_packet = false;

// Flags for deferring operations to loop() to avoid crashes in async/interrupt handlers
volatile bool update_display_flag = false;
uint32_t last_displayed_packets = 0;
telemetry_frame last_displayed_frame;

volatile bool reboot_requested = false;
uint32_t reboot_timer = 0;

SemaphoreHandle_t bufferMutex = NULL;
Preferences prefs;

// Current STA settings
String current_sta_ssid;
String current_sta_password;

AsyncWebServer server(80);
AsyncUDP udp;

void loadSettings() {
    prefs.begin("wifi-config", true);
    current_sta_ssid = prefs.getString("ssid", sta_ssid);
    current_sta_password = prefs.getString("pass", sta_password);
    prefs.end();
}

void saveSettings(String ssid, String pass) {
    prefs.begin("wifi-config", false);
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
}

// HTML/JS/WebGL Frontend
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <title>ESP32 WebGL Telemetry</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body { background: #050505; color: #eee; font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; margin: 0; overflow: hidden; }
        #controls { position: absolute; top: 10px; left: 10px; z-index: 10; background: rgba(20,20,20,0.85); padding: 15px; border-radius: 8px; border: 1px solid #444; backdrop-filter: blur(4px); }
        canvas { display: block; width: 100vw; height: 100vh; }
        .btn { background: #333; border: 1px solid #555; color: #ccc; padding: 8px 12px; cursor: pointer; margin: 4px; border-radius: 4px; transition: all 0.2s; font-size: 14px; min-width: 130px; text-align: left; display: flex; align-items: center; }
        .btn:hover { background: #444; border-color: #777; }
        .btn.active { background: #0056b3; color: white; border-color: #007bff; box-shadow: 0 0 10px rgba(0,123,255,0.4); }
        #info { position: absolute; bottom: 10px; left: 10px; font-size: 12px; opacity: 0.6; pointer-events: none; }
        .legend-color { display: inline-block; width: 12px; height: 12px; margin-right: 10px; border-radius: 2px; flex-shrink: 0; }
        .toggle-group { margin-top: 10px; padding-top: 10px; border-top: 1px solid #444; }

        /* Modal Styles */
        .modal { display: none; position: fixed; z-index: 100; left: 0; top: 0; width: 100%; height: 100%; background: rgba(0,0,0,0.8); }
        .modal-content { background: #222; margin: 15% auto; padding: 20px; border: 1px solid #444; width: 300px; border-radius: 8px; }
        .modal-content h2 { margin-top: 0; font-size: 18px; }
        .modal-content input { width: 100%; padding: 8px; margin: 10px 0; background: #333; border: 1px solid #555; color: white; box-sizing: border-box; }
        .modal-content .actions { display: flex; justify-content: flex-end; gap: 10px; }

        /* Graph Labels Overlay */
        .graph-label-overlay {
            position: absolute;
            pointer-events: none;
            font-family: monospace;
            font-size: 11px;
            color: #ccc;
            background: rgba(10, 10, 10, 0.85);
            padding: 4px 8px;
            border-radius: 4px;
            border: 1px solid #333;
            z-index: 5;
            box-shadow: 0 0 8px rgba(0,0,0,0.5);
        }
        .graph-min-max {
            font-size: 10px;
            opacity: 0.8;
            margin-left: 5px;
        }
    </style>
</head>
<body>
    <div id="labels-container"></div>
    <div id="controls">
        <div style="margin-bottom:10px; font-weight:bold; color:#aaa; font-size:11px; text-transform:uppercase; letter-spacing:1px;">Channels</div>
        <button id="btn-combined" class="btn active" onclick="setMode(-1)"><span class="legend-color" style="background:white; border:1px solid #888"></span>Overlay View</button>
        <button id="btn-0" class="btn" onclick="setMode(0)"><span class="legend-color" style="background:red"></span>TX Active</button>
        <button id="btn-1" class="btn" onclick="setMode(1)"><span class="legend-color" style="background:lime"></span>Voltage</button>
        <button id="btn-2" class="btn" onclick="setMode(2)"><span class="legend-color" style="background:yellow"></span>RSSI</button>
        <button id="btn-3" class="btn" onclick="setMode(3)"><span class="legend-color" style="background:blue"></span>Humidity</button>
        <button id="btn-4" class="btn" onclick="setMode(4)"><span class="legend-color" style="background:white"></span>Temperature</button>

        <div class="toggle-group">
            <button id="btn-stack" class="btn" onclick="toggleStack()"><span class="legend-color" style="background:#888"></span>Stack Graphs</button>
            <button class="btn" onclick="openSettings()"><span class="legend-color" style="background:#555"></span>WiFi Settings</button>
        </div>
    </div>

    <div id="settingsModal" class="modal">
        <div class="modal-content">
            <h2>WiFi Settings</h2>
            <label>STA SSID</label>
            <input type="text" id="staSsid" placeholder="SSID">
            <label>STA Password</label>
            <input type="password" id="staPass" placeholder="Password">
            <div class="actions">
                <button class="btn" style="min-width:auto" onclick="closeSettings()">Cancel</button>
                <button class="btn active" style="min-width:auto" onclick="saveWifiSettings()">Save & Reboot</button>
            </div>
        </div>
    </div>

    <div id="info">Packets: <span id="pkt">0</span> | IPs: <span id="ips">...</span></div>
    <canvas id="glCanvas"></canvas>

    <script>
        const canvas = document.getElementById('glCanvas');
        const gl = canvas.getContext('webgl');
        let currentMode = -1;
        let isStacked = false;
        let telemetryData = new Float32Array(5 * 1440);

        const channelNames = [
            "TX Active",
            "Voltage",
            "RSSI",
            "Humidity",
            "Temperature"
        ];

        const colors = [
            [1.0, 0.2, 0.2, 1.0], // Red
            [0.2, 1.0, 0.2, 1.0], // Green
            [1.0, 1.0, 0.2, 1.0], // Yellow
            [0.3, 0.6, 1.0, 1.0], // Blue
            [0.9, 0.9, 0.9, 1.0]  // White
        ];

        const colorHex = [
            "#ff3333",
            "#33ff33",
            "#ffff33",
            "#4da6ff",
            "#e6e6e6"
        ];

        const vsSource = `
            attribute vec2 aPosition;
            uniform vec2 uScale;
            uniform vec2 uOffset;
            void main() {
                gl_Position = vec4(aPosition * uScale + uOffset, 0.0, 1.0);
            }
        `;

        const fsSource = `
            precision mediump float;
            uniform vec4 uColor;
            void main() {
                gl_FragColor = uColor;
            }
        `;

        function createShader(gl, type, source) {
            const shader = gl.createShader(type);
            gl.shaderSource(shader, source);
            gl.compileShader(shader);
            return shader;
        }

        const program = gl.createProgram();
        gl.attachShader(program, createShader(gl, gl.VERTEX_SHADER, vsSource));
        gl.attachShader(program, createShader(gl, gl.FRAGMENT_SHADER, fsSource));
        gl.linkProgram(program);
        gl.useProgram(program);

        const positionBuffer = gl.createBuffer();
        const aPosition = gl.getAttribLocation(program, 'aPosition');
        const uScale = gl.getUniformLocation(program, 'uScale');
        const uOffset = gl.getUniformLocation(program, 'uOffset');
        const uColor = gl.getUniformLocation(program, 'uColor');

        function setMode(m) {
            currentMode = m;
            updateButtons();
            draw();
        }

        function toggleStack() {
            isStacked = !isStacked;
            updateButtons();
            draw();
        }

        function updateButtons() {
            document.querySelectorAll('.btn').forEach(b => b.classList.remove('active'));
            if (currentMode === -1) document.getElementById('btn-combined').classList.add('active');
            else document.getElementById('btn-' + currentMode).classList.add('active');
            if (isStacked) document.getElementById('btn-stack').classList.add('active');
        }

        function openSettings() {
            document.getElementById('settingsModal').style.display = 'block';
        }

        function closeSettings() {
            document.getElementById('settingsModal').style.display = 'none';
        }

        async function saveWifiSettings() {
            const ssid = document.getElementById('staSsid').value;
            const pass = document.getElementById('staPass').value;
            const formData = new FormData();
            formData.append('ssid', ssid);
            formData.append('pass', pass);

            try {
                await fetch('/settings', { method: 'POST', body: formData });
                alert("Settings saved. Device will reboot.");
                closeSettings();
            } catch (e) {
                alert("Error saving settings.");
            }
        }

        async function fetchData() {
            // Fetch status independently with cache-busting to ensure real-time packet & IP updates
            try {
                const statusRes = await fetch('/status?t=' + Date.now());
                const status = await statusRes.json();
                document.getElementById('pkt').innerText = status.packets;
                document.getElementById('ips').innerText = status.ips;
            } catch (e) {
                console.error("Error fetching status:", e);
            }

            // Fetch graph binary data independently
            try {
                const response = await fetch('/data?t=' + Date.now());
                if (response.ok) {
                    const buffer = await response.arrayBuffer();
                    telemetryData = new Float32Array(buffer);
                    draw();
                }
            } catch (e) {
                console.error("Error fetching telemetry data:", e);
            }
        }

        function draw() {
            canvas.width = window.innerWidth;
            canvas.height = window.innerHeight;
            gl.viewport(0, 0, canvas.width, canvas.height);
            gl.clearColor(0.01, 0.01, 0.01, 1.0);
            gl.clear(gl.COLOR_BUFFER_BIT);

            gl.enableVertexAttribArray(aPosition);
            gl.bindBuffer(gl.ARRAY_BUFFER, positionBuffer);
            gl.vertexAttribPointer(aPosition, 2, gl.FLOAT, false, 0, 0);

            const labelsContainer = document.getElementById('labels-container');
            labelsContainer.innerHTML = '';

            const drawChannel = (idx, color, viewScale = [1, 1], viewOffset = [0, 0]) => {
                const offset = idx * 1440;
                let min = Infinity, max = -Infinity;
                let lastVal = null;
                for (let i = 0; i < 1440; i++) {
                    let v = telemetryData[offset + i];
                    if (isNaN(v)) continue;
                    if (v < min) min = v;
                    if (v > max) max = v;
                    lastVal = v;
                }
                if (min === Infinity) return;
                if (max === min) { max += 0.1; min -= 0.1; }

                let points = [];
                const flush = () => {
                    if (points.length >= 4) {
                        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(points), gl.STATIC_DRAW);
                        gl.uniform2fv(uScale, viewScale);
                        gl.uniform2fv(uOffset, viewOffset);
                        gl.uniform4fv(uColor, color);
                        gl.drawArrays(gl.LINE_STRIP, 0, points.length / 2);
                    }
                    points = [];
                };

                for (let i = 0; i < 1440; i++) {
                    let v = telemetryData[offset + i];
                    if (isNaN(v)) flush();
                    else {
                        points.push((i / 1439) * 2 - 1, ((v - min) / (max - min)) * 2 - 1);
                    }
                }
                flush();

                // Generate dynamic HTML overlays for scales and labels
                const labelDiv = document.createElement('div');
                labelDiv.className = 'graph-label-overlay';
                labelDiv.style.borderColor = colorHex[idx];

                // Calculate position relative to viewport
                // viewOffset contains normal WebGL offset coords [-1.0, 1.0] and viewScale is scaling multiplier
                // Map the vertical height segment to percentage height
                const yOffsetPct = (1.0 - viewOffset[1]) * 50;
                if (currentMode === -1 && !isStacked) {
                    // Stagger the overlays in non-stacked combined/overlay view to prevent overlapping in the top-right
                    labelDiv.style.top = `calc(10px + ${idx * 30}px)`;
                } else {
                    labelDiv.style.top = `calc(${yOffsetPct}% - 20px)`;
                }
                labelDiv.style.right = '20px';

                const formattedMin = min.toFixed(1);
                const formattedMax = max.toFixed(1);
                const formattedCurrent = lastVal !== null ? lastVal.toFixed(1) : "N/A";

                labelDiv.innerHTML = `
                    <span style="color:${colorHex[idx]}; font-weight:bold;">${channelNames[idx]}</span>: ${formattedCurrent}
                    <span class="graph-min-max"> (Min: ${formattedMin} | Max: ${formattedMax})</span>
                `;
                labelsContainer.appendChild(labelDiv);
            };

            if (currentMode === -1) {
                if (isStacked) {
                    for (let i = 0; i < 5; i++) {
                        drawChannel(i, colors[i], [0.95, 0.18], [0, 0.8 - i * 0.4]);
                    }
                } else {
                    for (let i = 0; i < 5; i++) {
                        drawChannel(i, colors[i], [0.95, 0.9], [0, 0]);
                    }
                }
            } else {
                drawChannel(currentMode, colors[currentMode], [0.95, 0.9], [0, 0]);
            }
        }

        setInterval(fetchData, 2000);
        window.addEventListener('resize', draw);
        fetchData();
    </script>
</body>
</html>
)rawliteral";

void update_minute_tick() {
    if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        buffer_head = (buffer_head + 1) % MINUTES_GRAPH_BUFFER_MAX;

        // If we have received a new packet, OR if we have previously received packets (so we have valid history)
        if (new_packet_received || has_any_packet) {
            if (minutes_buffer[0]) minutes_buffer[0][buffer_head] = last_frame.radio_active_time;
            if (minutes_buffer[1]) minutes_buffer[1][buffer_head] = last_frame.voltage_ADC0;
            if (minutes_buffer[2]) minutes_buffer[2][buffer_head] = last_frame.wifi_rssi;
            if (minutes_buffer[3]) minutes_buffer[3][buffer_head] = last_frame.SH4x_rel_humidity;
            if (minutes_buffer[4]) minutes_buffer[4][buffer_head] = last_frame.SH4x_temperature;
            new_packet_received = false;
        } else {
            for (int j = 0; j < NUMBER_OF_BUFFERS; j++) {
                if (minutes_buffer[j]) {
                    minutes_buffer[j][buffer_head] = NAN;
                }
            }
        }
        xSemaphoreGive(bufferMutex);
    }
}

#ifdef USE_MINI_OLED
// Maps a progress value to pixel coordinates along the border perimeter of a 72x40 display
void get_border_coords(float progress, int &x, int &y) {
    int step = (int)(progress * 220.0f) % 220;
    if (step < 0) step += 220;

    if (step < 71) {
        x = step;
        y = 0;
    } else if (step < 110) {
        x = 71;
        y = step - 71;
    } else if (step < 181) {
        x = 71 - (step - 110);
        y = 39;
    } else {
        x = 0;
        y = 39 - (step - 181);
    }
}

// Draws a center-aligned string at vertical coordinate y
void drawCenteredStr(const char* str, int y) {
    int w = u8g2.getStrWidth(str);
    int x = (72 - w) / 2;
    if (x < 0) x = 0;
    u8g2.drawStr(x, y, str);
}

// OLED Display Helper
void updateOLEDDisplay(uint32_t packets, const telemetry_frame& frame) {
    if (oled_is_asleep) {
        return;
    }

    u8g2.clearBuffer();
    u8g2.setDrawColor(1);

    char buf[32] = "";

    // Determine if we are in a large-font zoom mode (even modes between 2 and 12)
    bool is_zoom_mode = (oled_display_mode >= 2 && oled_display_mode <= 12 && oled_display_mode % 2 == 0);

    if (is_zoom_mode) {
        u8g2.setFont(u8g2_font_logisoso20_tr);
        switch (oled_display_mode) {
            case 2:  // Voltage Zoom
                snprintf(buf, sizeof(buf), "%.2f", frame.voltage_ADC0);
                break;
            case 4:  // Temperature Zoom
                snprintf(buf, sizeof(buf), "%.1f", frame.SH4x_temperature);
                break;
            case 6:  // Humidity Zoom
                snprintf(buf, sizeof(buf), "%.1f", frame.SH4x_rel_humidity);
                break;
            case 8:  // RSSI Zoom
                snprintf(buf, sizeof(buf), "%.1f", frame.wifi_rssi);
                break;
            case 10: // Radio Active Time Zoom
                snprintf(buf, sizeof(buf), "%.1f", frame.radio_active_time);
                break;
            case 12: // Avg Packet Interval Zoom
                snprintf(buf, sizeof(buf), "%.1f", avg_packet_interval_ms / 1000.0f);
                break;
        }
        drawCenteredStr(buf, 30);
    } else if (oled_display_mode == 13) {
        // Summary Screen
        u8g2.setFont(u8g2_font_5x8_tr);
        int line_y = 8;
#ifdef SUMMARY_SHOW_VOLTAGE
        snprintf(buf, sizeof(buf), "V: %.2fV", frame.voltage_ADC0);
        u8g2.drawStr(2, line_y, buf);
        line_y += 8;
#endif
#ifdef SUMMARY_SHOW_TEMP
        snprintf(buf, sizeof(buf), "T: %.1fC", frame.SH4x_temperature);
        u8g2.drawStr(2, line_y, buf);
        line_y += 8;
#endif
#ifdef SUMMARY_SHOW_HUMID
        snprintf(buf, sizeof(buf), "H: %.1f%%", frame.SH4x_rel_humidity);
        u8g2.drawStr(2, line_y, buf);
        line_y += 8;
#endif
#ifdef SUMMARY_SHOW_RSSI
        snprintf(buf, sizeof(buf), "R: %.1fdBm", frame.wifi_rssi);
        u8g2.drawStr(2, line_y, buf);
        line_y += 8;
#endif
    } else {
        // Standard small font screens
        u8g2.setFont(u8g2_font_5x8_tr);
        char line1[32] = "";
        char line2[32] = "";

        switch (oled_display_mode) {
            case 0: // Overall
                snprintf(line1, sizeof(line1), "Pkts: %u", packets);
                snprintf(line2, sizeof(line2), "Volt: %.2fV", frame.voltage_ADC0);
                break;
            case 1: // Voltage
                snprintf(line1, sizeof(line1), "Voltage");
                snprintf(line2, sizeof(line2), "%.2f V", frame.voltage_ADC0);
                break;
            case 3: // Temperature
                snprintf(line1, sizeof(line1), "Temp");
                snprintf(line2, sizeof(line2), "%.1f C", frame.SH4x_temperature);
                break;
            case 5: // Humidity
                snprintf(line1, sizeof(line1), "Humid");
                snprintf(line2, sizeof(line2), "%.1f %%", frame.SH4x_rel_humidity);
                break;
            case 7: // RSSI
                snprintf(line1, sizeof(line1), "RSSI");
                snprintf(line2, sizeof(line2), "%.1f dBm", frame.wifi_rssi);
                break;
            case 9: // Radio Active Time
                snprintf(line1, sizeof(line1), "RadioTx");
                snprintf(line2, sizeof(line2), "%.1f ms", frame.radio_active_time);
                break;
            case 11: // Avg Packet Interval
                snprintf(line1, sizeof(line1), "AvgInterval");
                snprintf(line2, sizeof(line2), "%.1fs", avg_packet_interval_ms / 1000.0f);
                break;
        }

        u8g2.drawStr(0, 12, line1);
        u8g2.drawStr(0, 28, line2);
    }

    // Initial dot drawing on full refresh
    if (avg_packet_interval_ms > 0.0f && last_packet_time_ms > 0) {
        uint32_t elapsed = millis() - last_packet_time_ms;
        float progress = (float)elapsed / avg_packet_interval_ms;
        // Draw the dot at current progress (progress can exceed 1.0f if stale, but get_border_coords wraps step automatically)
        int new_dot_x, new_dot_y;
        get_border_coords(progress, new_dot_x, new_dot_y);
        u8g2.drawPixel(new_dot_x, new_dot_y);
        last_dot_x = new_dot_x;
        last_dot_y = new_dot_y;
    } else {
        last_dot_x = -1;
        last_dot_y = -1;
    }

    u8g2.sendBuffer();
}
#endif

void setup() {
    Serial.begin(115200);

#ifdef USE_MINI_OLED
    // Initialize built-in Boot Button
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Initialize I2C and OLED display
    Wire.begin(SDA_PIN, SCL_PIN);
    u8g2.begin();

    // Draw initial state or loading screen
    u8g2.clearBuffer();
    u8g2.setDrawColor(1);
    u8g2.setFont(u8g2_font_5x8_tr);
    u8g2.drawStr(0, 12, "Booting...");
    u8g2.drawStr(0, 28, "Waiting pkts");
    u8g2.sendBuffer();

    oled_last_activity = millis();
#endif

    bufferMutex = xSemaphoreCreateMutex();
    loadSettings();

    // Dynamic allocation of individual buffers
    for (int j = 0; j < NUMBER_OF_BUFFERS; j++) {
        minutes_buffer[j] = (float*)malloc(MINUTES_GRAPH_BUFFER_MAX * sizeof(float));
        if (minutes_buffer[j]) {
            for (int i = 0; i < MINUTES_GRAPH_BUFFER_MAX; i++) {
                minutes_buffer[j][i] = NAN;
            }
        }
    }

#ifdef AP_mode_only
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password, channel, hidden, max_connection, beacon_interval);
#else
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(ap_ssid, ap_password);
    WiFi.begin(current_sta_ssid.c_str(), current_sta_password.c_str());
#endif

    if (udp.listenMulticast(multicastIP, multicastPort)) {
        udp.onPacket([](AsyncUDPPacket packet) {
            if (packet.length() == sizeof(telemetry_frame)) {
                // Mutex protection for last_frame and new_packet_received
                if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    memcpy(&last_frame, packet.data(), sizeof(telemetry_frame));
                    new_packet_received = true;
                    has_any_packet = true;
                    total_packets++;

                    // Calculate moving average of packet arrival intervals
                    uint32_t now = millis();
                    if (last_packet_time_ms != 0) {
                        uint32_t interval = now - last_packet_time_ms;
                        if (avg_packet_interval_ms == 0.0f) {
                            avg_packet_interval_ms = (float)interval;
                        } else {
                            avg_packet_interval_ms = 0.1f * interval + 0.9f * avg_packet_interval_ms;
                        }
                    }
                    last_packet_time_ms = now;

                    // Safely set display update payload to be processed in loop()
                    last_displayed_packets = total_packets;
                    last_displayed_frame = last_frame;
                    update_display_flag = true;

                    xSemaphoreGive(bufferMutex);
                }
            }
        });
    }

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send_P(200, "text/html", index_html);
    });

    server.on("/data", HTTP_GET, [](AsyncWebServerRequest *request){
        // Capture current head under mutex
        int current_head;
        if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            current_head = buffer_head;
            xSemaphoreGive(bufferMutex);
        } else {
            request->send(503, "text/plain", "Busy");
            return;
        }

        // Chunked response to avoid large memory peak and re-order circular buffer
        AsyncWebServerResponse *response = request->beginChunkedResponse("application/octet-stream", [current_head](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
            size_t total_size = NUMBER_OF_BUFFERS * MINUTES_GRAPH_BUFFER_MAX * sizeof(float);
            if (index >= total_size) return 0;

            size_t global_float_index = index / sizeof(float);
            size_t channel = global_float_index / MINUTES_GRAPH_BUFFER_MAX;
            size_t time_index = global_float_index % MINUTES_GRAPH_BUFFER_MAX;

            // In circular buffer, the oldest data is at (head + 1) % MAX
            // and the newest is at (head) % MAX.
            // We want to send in chronological order: oldest to newest.
            size_t circular_index = (current_head + 1 + time_index) % MINUTES_GRAPH_BUFFER_MAX;

            size_t bytes_to_copy = 0;
            // Send at least 1 float, up to maxLen
            while (bytes_to_copy + sizeof(float) <= maxLen && index + bytes_to_copy < total_size) {
                size_t current_global_float_index = (index + bytes_to_copy) / sizeof(float);
                size_t current_channel = current_global_float_index / MINUTES_GRAPH_BUFFER_MAX;
                size_t current_time_index = current_global_float_index % MINUTES_GRAPH_BUFFER_MAX;
                size_t current_circular_index = (current_head + 1 + current_time_index) % MINUTES_GRAPH_BUFFER_MAX;

                if (minutes_buffer[current_channel]) {
                    memcpy(buffer + bytes_to_copy, &minutes_buffer[current_channel][current_circular_index], sizeof(float));
                } else {
                    float nan_val = NAN;
                    memcpy(buffer + bytes_to_copy, &nan_val, sizeof(float));
                }
                bytes_to_copy += sizeof(float);
            }

            return bytes_to_copy;
        });
        response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
        request->send(response);
    });

    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
        String json = "{";
        json += "\"packets\":" + String(total_packets) + ",";
#ifdef AP_mode_only
        json += "\"ips\":\"AP: " + WiFi.softAPIP().toString() + "\"";
#else
        json += "\"ips\":\"STA: " + WiFi.localIP().toString() + ", AP: " + WiFi.softAPIP().toString() + "\"";
#endif
        json += "}";
        AsyncWebServerResponse *response = request->beginResponse(200, "application/json", json);
        response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
        request->send(response);
    });

    server.on("/settings", HTTP_POST, [](AsyncWebServerRequest *request){
        if (request->hasParam("ssid", true) && request->hasParam("pass", true)) {
            String new_ssid = request->getParam("ssid", true)->value();
            String new_pass = request->getParam("pass", true)->value();
            saveSettings(new_ssid, new_pass);
            request->send(200, "text/plain", "Settings saved. Rebooting...");

            // Request delayed reboot asynchronously inside loop() to avoid blocking async web server thread
            reboot_requested = true;
            reboot_timer = millis();
        } else {
            request->send(400, "text/plain", "Missing parameters");
        }
    });

    server.begin();
}

void loop() {
    static uint32_t last_tick = 0;
    if (millis() - last_tick >= 60000) {
        update_minute_tick();
        last_tick = millis();
    }

#ifdef USE_MINI_OLED
    // Scan for debounced button press (Boot button is on GPIO 9, active LOW)
    static uint8_t last_btn_state = HIGH;
    static uint32_t last_debounce_time = 0;
    uint8_t current_btn_state = digitalRead(BUTTON_PIN);

    if (current_btn_state != last_btn_state) {
        if (millis() - last_debounce_time >= 50) { // 50ms debounce time
            last_debounce_time = millis();
            if (current_btn_state == LOW) { // Button was pressed down
                if (oled_is_asleep) {
                    // Wake up display and restore previously saved mode
                    oled_is_asleep = false;
                    u8g2.setPowerSave(0);
                    // Reset inactivity timer
                    oled_last_activity = millis();

                    // Immediately trigger display refresh with the restored mode
                    update_display_flag = true;
                } else {
                    // Display is already active, cycle through modes (0 to 5)
                    oled_display_mode = (oled_display_mode + 1) % NUM_OLED_MODES;
                    // Reset inactivity timer
                    oled_last_activity = millis();

                    // Immediately trigger display refresh
                    update_display_flag = true;
                }
            }
            last_btn_state = current_btn_state;
        }
    }

    // Handle 1 hour inactivity display sleep
    if (!oled_is_asleep && (millis() - oled_last_activity >= oled_timeout_ms)) {
        oled_is_asleep = true;
        u8g2.setPowerSave(1); // Put display in power saving sleep mode
    }

    // Safely update display in main loop/thread context rather than async callback,
    // rate-limiting display updates to at most once per 1000ms to prevent CPU starvation on ESP32-C3
    static uint32_t last_display_time = 0;
    if (update_display_flag && (millis() - last_display_time >= 1000)) {
        uint32_t p;
        telemetry_frame f;
        if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            p = last_displayed_packets;
            f = last_displayed_frame;
            update_display_flag = false;
            xSemaphoreGive(bufferMutex);
            updateOLEDDisplay(p, f);
            last_display_time = millis();
        }
    }

    // Rate-limited optimal moving dot update (at most every 500ms / 2Hz) to prevent CPU starvation
    static uint32_t last_dot_update_time = 0;
    if (!oled_is_asleep && avg_packet_interval_ms > 0.0f && last_packet_time_ms > 0) {
        if (millis() - last_dot_update_time >= 500) {
            uint32_t elapsed = millis() - last_packet_time_ms;
            float progress = (float)elapsed / avg_packet_interval_ms;
            int new_dot_x, new_dot_y;
            get_border_coords(progress, new_dot_x, new_dot_y);

            if (new_dot_x != last_dot_x || new_dot_y != last_dot_y) {
                // If progress exceeds 1.0f, the packet is late (stale data).
                // Do not erase the previous dot position to indicate stale data.
                if (progress <= 1.0f) {
                    if (last_dot_x >= 0 && last_dot_y >= 0) {
                        u8g2.setDrawColor(0);
                        u8g2.drawPixel(last_dot_x, last_dot_y);
                    }
                }
                // Draw new dot
                u8g2.setDrawColor(1);
                u8g2.drawPixel(new_dot_x, new_dot_y);

                last_dot_x = new_dot_x;
                last_dot_y = new_dot_y;

                u8g2.sendBuffer();
            }
            last_dot_update_time = millis();
        }
    }
#endif

    // Handle asynchronous delayed reboot request
    if (reboot_requested && (millis() - reboot_timer >= 1000)) {
        ESP.restart();
    }

    // Yield CPU time to background FreeRTOS tasks (WiFi, AsyncWebServer, etc.)
    delay(10);
}
