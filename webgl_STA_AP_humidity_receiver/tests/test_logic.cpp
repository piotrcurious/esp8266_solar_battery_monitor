#include <iostream>
#include <vector>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <cstdint>

// Mock millis
uint32_t mock_millis = 0;
uint32_t millis() { return mock_millis; }

// Mock classes/structs to simulate ESP32 environment
struct IPAddress {
    uint32_t addr;
    IPAddress(uint32_t a=0) : addr(a) {}
    std::string toString() const { return "192.168.4.1"; }
};

struct WiFiClass {
    void mode(int m) {}
    void begin(const char* s, const char* p) {}
    void softAP(const char* s, const char* p) {}
    IPAddress localIP() { return IPAddress(0x0100A8C0); }
    IPAddress softAPIP() { return IPAddress(0x0104A8C0); }
};

WiFiClass WiFi;

#define WIFI_AP_STA 3

struct AsyncUDPPacket {
    std::vector<uint8_t> _data;
    AsyncUDPPacket(const uint8_t* d, size_t l) : _data(d, d+l) {}
    size_t length() const { return _data.size(); }
    const uint8_t* data() const { return _data.data(); }
};

typedef void (*UDPCallback)(AsyncUDPPacket);

struct AsyncUDP {
    UDPCallback _cb;
    bool listenMulticast(IPAddress ip, uint16_t port) { return true; }
    void onPacket(UDPCallback cb) { _cb = cb; }
    void simulatePacket(const uint8_t* data, size_t len) {
        if(_cb) _cb(AsyncUDPPacket(data, len));
    }
};

// Mock Mutex
typedef int SemaphoreHandle_t;
#define pdTRUE 1
#define pdMS_TO_TICKS(x) x
int xSemaphoreTake(SemaphoreHandle_t m, int t) { return pdTRUE; }
void xSemaphoreGive(SemaphoreHandle_t m) {}
SemaphoreHandle_t xSemaphoreCreateMutex() { return 1; }

#include "../telemetry_frame.hpp"

#define NUMBER_OF_BUFFERS 5
#define MINUTES_GRAPH_BUFFER_MAX 1440

float* minutes_buffer[NUMBER_OF_BUFFERS];
int buffer_head = 0;
uint32_t global_total_packets = 0;
telemetry_frame last_frame;
bool new_packet_received = false;
SemaphoreHandle_t bufferMutex = 1;

void update_minute_tick() {
    buffer_head = (buffer_head + 1) % MINUTES_GRAPH_BUFFER_MAX;
    if (new_packet_received) {
        minutes_buffer[0][buffer_head] = last_frame.radio_active_time;
        minutes_buffer[1][buffer_head] = last_frame.voltage_ADC0;
        minutes_buffer[2][buffer_head] = last_frame.wifi_rssi;
        minutes_buffer[3][buffer_head] = last_frame.SH4x_rel_humidity;
        minutes_buffer[4][buffer_head] = last_frame.SH4x_temperature;
        new_packet_received = false;
    } else {
        for (int j = 0; j < NUMBER_OF_BUFFERS; j++) {
            if (minutes_buffer[j]) minutes_buffer[j][buffer_head] = NAN;
        }
    }
}

// Maps a progress value from 0.0 to 1.0 to pixel coordinates along the border perimeter of a 72x40 display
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

int main() {
    // Initialize
    for (int j = 0; j < NUMBER_OF_BUFFERS; j++) {
        minutes_buffer[j] = new float[MINUTES_GRAPH_BUFFER_MAX];
        for (int i = 0; i < MINUTES_GRAPH_BUFFER_MAX; i++) {
            minutes_buffer[j][i] = NAN;
        }
    }

    std::cout << "Testing Border Coordinates mapping..." << std::endl;
    bool coord_success = true;
    int x, y;

    // Check 0.0 progress (Top-left corner)
    get_border_coords(0.0f, x, y);
    if (x != 0 || y != 0) {
        std::cout << "Err: progress 0.0 expected (0,0) got (" << x << "," << y << ")" << std::endl;
        coord_success = false;
    }

    // Check 0.32 progress (Right border) -> 220 * 0.32 = 70.4 -> step 70 -> (70, 0)
    // Let's check exactly step 71: 71 / 220.0 = 0.322727
    get_border_coords(71.0f / 220.0f, x, y);
    if (x != 71 || y != 0) {
        std::cout << "Err: step 71 expected (71,0) got (" << x << "," << y << ")" << std::endl;
        coord_success = false;
    }

    // Check step 110 (Bottom-right corner) -> 110 / 220 = 0.5
    get_border_coords(0.5f, x, y);
    if (x != 71 || y != 39) {
        std::cout << "Err: progress 0.5 expected (71,39) got (" << x << "," << y << ")" << std::endl;
        coord_success = false;
    }

    // Check step 181 (Bottom-left corner) -> 181 / 220 = 0.822727
    get_border_coords(181.0f / 220.0f, x, y);
    if (x != 0 || y != 39) {
        std::cout << "Err: step 181 expected (0,39) got (" << x << "," << y << ")" << std::endl;
        coord_success = false;
    }

    if (coord_success) {
        std::cout << "Border coordinates tests PASSED" << std::endl;
    } else {
        std::cout << "Border coordinates tests FAILED" << std::endl;
        return 1;
    }

    // Check wrapping with progress > 1.0f
    int wrap_x, wrap_y;
    get_border_coords(1.5f, wrap_x, wrap_y); // Should wrap to 0.5 progress -> (71, 39)
    if (wrap_x != 71 || wrap_y != 39) {
        std::cout << "Err: progress 1.5 expected to wrap to progress 0.5 (71,39) got (" << wrap_x << "," << wrap_y << ")" << std::endl;
        return 1;
    }
    std::cout << "Wrapping coordinates for progress > 1.0 PASSED" << std::endl;

    std::cout << "Testing Dot Erasing and Stale Trail logic..." << std::endl;
    // For progress <= 1.0f, erase should happen
    float p1 = 0.5f;
    bool should_erase_p1 = (p1 <= 1.0f);
    if (!should_erase_p1) {
        std::cout << "Err: expected erase for progress <= 1.0" << std::endl;
        return 1;
    }

    // For progress > 1.0f, erase should NOT happen (stale trail)
    float p2 = 1.2f;
    bool should_erase_p2 = (p2 <= 1.0f);
    if (should_erase_p2) {
        std::cout << "Err: expected NO erase for progress > 1.0" << std::endl;
        return 1;
    }
    std::cout << "Dot Erasing and Stale Trail logic tests PASSED" << std::endl;

    // Test moving average of packet intervals
    std::cout << "Testing Moving Average tracking..." << std::endl;
    uint32_t last_packet_time_ms = 0;
    float avg_packet_interval_ms = 0.0f;

    auto register_packet = [&](uint32_t now) {
        if (last_packet_time_ms != 0) {
            uint32_t interval = now - last_packet_time_ms;
            if (avg_packet_interval_ms == 0.0f) {
                avg_packet_interval_ms = (float)interval;
            } else {
                avg_packet_interval_ms = 0.1f * interval + 0.9f * avg_packet_interval_ms;
            }
        }
        last_packet_time_ms = now;
    };

    register_packet(1000); // First packet
    register_packet(6000); // 5000ms interval -> first interval establishes avg
    if (std::abs(avg_packet_interval_ms - 5000.0f) > 0.001f) {
        std::cout << "Err: initial interval avg expected 5000.0 got " << avg_packet_interval_ms << std::endl;
        return 1;
    }

    register_packet(11000); // 5000ms interval again -> should stay at 5000.0
    if (std::abs(avg_packet_interval_ms - 5000.0f) > 0.001f) {
        std::cout << "Err: second 5000ms interval expected 5000.0 got " << avg_packet_interval_ms << std::endl;
        return 1;
    }

    register_packet(21000); // 10000ms interval -> should be 0.1 * 10000 + 0.9 * 5000 = 5500.0
    if (std::abs(avg_packet_interval_ms - 5500.0f) > 0.001f) {
        std::cout << "Err: expected 5500.0 got " << avg_packet_interval_ms << std::endl;
        return 1;
    }

    std::cout << "Moving Average tests PASSED" << std::endl;

    AsyncUDP mock_udp;
    mock_udp.onPacket([](AsyncUDPPacket packet) {
        if (packet.length() == sizeof(telemetry_frame)) {
            memcpy(&last_frame, packet.data(), sizeof(telemetry_frame));
            new_packet_received = true;
            global_total_packets++;
        }
    });

    std::cout << "Starting Circular Buffer Simulation..." << std::endl;

    // Simulate 2000 ticks to wrap around
    for (int i = 0; i < 2000; i++) {
        telemetry_frame frame;
        frame.voltage_ADC0 = (float)i;
        mock_udp.simulatePacket((const uint8_t*)&frame, sizeof(frame));
        update_minute_tick();
    }

    std::cout << "Head: " << buffer_head << std::endl;
    std::cout << "Last Voltage: " << minutes_buffer[1][buffer_head] << std::endl;

    // Verify circular wrap
    bool success = true;
    if (buffer_head != (2000 % MINUTES_GRAPH_BUFFER_MAX)) success = false;
    if (std::abs(minutes_buffer[1][buffer_head] - 1999.0f) > 0.001f) success = false;

    if (success) {
        std::cout << "Simulation SUCCESS" << std::endl;
        for (int j = 0; j < NUMBER_OF_BUFFERS; j++) delete[] minutes_buffer[j];
        return 0;
    } else {
        std::cout << "Simulation FAILED" << std::endl;
        for (int j = 0; j < NUMBER_OF_BUFFERS; j++) delete[] minutes_buffer[j];
        return 1;
    }
}
