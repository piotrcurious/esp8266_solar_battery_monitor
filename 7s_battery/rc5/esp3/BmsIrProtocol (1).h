#ifndef BMS_IR_PROTOCOL_H
#define BMS_IR_PROTOCOL_H

#include <Arduino.h>

// Shared wire protocol for the ATmega328P node and ESP32 master.
// Requires Arduino-IRremote 4.7.x (RC5 send/receive API).
namespace BmsIr {

static constexpr uint8_t OP_VOLTAGE_MV = 0x01;
static constexpr uint8_t OP_TEMP_ADC   = 0x02;

static constexpr uint8_t RESPONSE_FRAME_COUNT = 3;
static constexpr uint8_t RESPONSE_TYPE_MASK   = 0x03;
static constexpr uint8_t RESPONSE_TYPE_SHIFT  = 4;
static constexpr uint8_t INTER_FRAME_GAP_MS = 18;
static constexpr uint8_t RESPONSE_FRAME_QUIET_MS = 60;

struct Rc5Frame {
    uint8_t address; // 5 bits
    uint8_t command; // 6 bits; top two bits identify response frame
};

// Request command class 0b11 is reserved. Response frame classes are
// 0b00, 0b01 and 0b10, so a response can never masquerade as a request.
// Command[3] selects one of two operations; command[2:0] carries sequence[2:0].
// The RC5 toggle bit carries sequence[3].
static inline uint8_t makeRequestCommand(uint8_t operation, uint8_t sequence) {
    uint8_t operationBit;
    if (operation == OP_VOLTAGE_MV) {
        operationBit = 0;
    } else if (operation == OP_TEMP_ADC) {
        operationBit = 1;
    } else {
        return 0; // command class 00 is not a request
    }

    const uint8_t operationField = static_cast<uint8_t>(
        static_cast<uint16_t>(operationBit) << 3U);
    return static_cast<uint8_t>(0x30U
                                | operationField
                                | (sequence & 0x07U));
}

static inline uint8_t requestToggle(uint8_t sequence) {
    return static_cast<uint8_t>((sequence >> 3) & 0x01U);
}

static inline bool decodeRequest(uint8_t command,
                                 uint8_t receivedToggle,
                                 uint8_t &operation,
                                 uint8_t &sequence) {
    if ((command & 0x30U) != 0x30U) {
        return false;
    }

    operation = (command & 0x08U) ? OP_TEMP_ADC : OP_VOLTAGE_MV;
    sequence = static_cast<uint8_t>((command & 0x07U)
                                    | ((receivedToggle & 0x01U) << 3));
    return true;
}

static inline uint8_t crc8Update(uint8_t crc, uint8_t value) {
    crc ^= value;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        const uint16_t shifted = static_cast<uint16_t>(
            static_cast<uint16_t>(crc) << 1U);
        crc = (crc & 0x80U)
                  ? static_cast<uint8_t>(shifted ^ 0x07U)
                  : static_cast<uint8_t>(shifted);
    }
    return crc;
}

// CRC-8/ATM (poly 0x07, init 0x00, xorout 0x00), over:
// node ID, operation, 4-bit sequence, then the 16-bit value MSB first.
static inline uint8_t packetCrc8(uint8_t nodeId,
                                 uint8_t operation,
                                 uint8_t sequence,
                                 uint16_t value) {
    uint8_t crc = 0;
    crc = crc8Update(crc, static_cast<uint8_t>(nodeId & 0x1FU));
    crc = crc8Update(crc, static_cast<uint8_t>(operation & 0x03U));
    crc = crc8Update(crc, static_cast<uint8_t>(sequence & 0x0FU));
    crc = crc8Update(crc, static_cast<uint8_t>(value >> 8));
    crc = crc8Update(crc, static_cast<uint8_t>(value & 0xFFU));
    return crc;
}

static inline Rc5Frame makeResponseFrame(uint8_t frameType, uint16_t payload9) {
    Rc5Frame frame;
    frame.address = static_cast<uint8_t>((payload9 >> 4) & 0x1FU);
    const uint16_t typeField = static_cast<uint16_t>(
        static_cast<uint16_t>(frameType & RESPONSE_TYPE_MASK)
        << RESPONSE_TYPE_SHIFT);
    frame.command = static_cast<uint8_t>(typeField
                                         | static_cast<uint16_t>(payload9 & 0x0FU));
    return frame;
}

// Three 9-bit payloads carry 16 data bits + CRC-8 + sequence[2:0].
// The sequence MSB is also repeated in the RC5 toggle bit.
static inline void buildResponse(uint8_t nodeId,
                                 uint8_t operation,
                                 uint8_t sequence,
                                 uint16_t value,
                                 Rc5Frame out[RESPONSE_FRAME_COUNT]) {
    const uint8_t crc = packetCrc8(nodeId, operation, sequence, value);

    const uint16_t payload0 = static_cast<uint16_t>(value & 0x01FFU);
    const uint16_t payload1 = static_cast<uint16_t>(((value >> 9) & 0x007FU)
                                                   | ((crc & 0x03U) << 7));
    const uint16_t payload2 = static_cast<uint16_t>(((crc >> 2) & 0x3FU)
                                                   | ((sequence & 0x07U) << 6));

    out[0] = makeResponseFrame(0, payload0);
    out[1] = makeResponseFrame(1, payload1);
    out[2] = makeResponseFrame(2, payload2);
}

static inline uint16_t responsePayload(uint8_t address, uint8_t command) {
    return static_cast<uint16_t>(((address & 0x1FU) << 4)
                                | (command & 0x0FU));
}

} // namespace BmsIr

#endif // BMS_IR_PROTOCOL_H
