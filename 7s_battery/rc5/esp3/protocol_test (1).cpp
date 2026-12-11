#include <cstdint>
#include <cstdio>
#include "../IR_BMS_Node/BmsIrProtocol.h"

namespace {

bool testCrc8AtmCheckVector() {
    const char sample[] = "123456789";
    uint8_t crc = 0;
    for (size_t i = 0; sample[i] != '\0'; ++i) {
        crc = BmsIr::crc8Update(crc, static_cast<uint8_t>(sample[i]));
    }
    return crc == 0xF4U;
}

bool testEveryMeasurementValue() {
    const uint8_t nodeId = 5;
    const uint8_t operation = BmsIr::OP_TEMP_ADC;
    const uint8_t sequence = 13;

    for (uint32_t raw = 0; raw <= 0xFFFFUL; ++raw) {
        const uint16_t value = static_cast<uint16_t>(raw);
        BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
        BmsIr::buildResponse(nodeId, operation, sequence, value, frames);

        uint16_t payload[3];
        for (uint8_t i = 0; i < BmsIr::RESPONSE_FRAME_COUNT; ++i) {
            const uint8_t frameType = static_cast<uint8_t>(frames[i].command >> 4);
            if (frameType != i || frameType == 3U) {
                return false;
            }
            payload[i] = BmsIr::responsePayload(frames[i].address,
                                                frames[i].command);

            uint8_t decodedOperation = 0;
            uint8_t decodedSequence = 0;
            if (BmsIr::decodeRequest(frames[i].command,
                                     BmsIr::requestToggle(sequence),
                                     decodedOperation, decodedSequence)) {
                return false;
            }
        }

        const uint16_t decodedValue = static_cast<uint16_t>(
            (payload[0] & 0x01FFU) | ((payload[1] & 0x007FU) << 9));
        const uint8_t decodedCrc = static_cast<uint8_t>(
            ((payload[1] >> 7) & 0x03U) | ((payload[2] & 0x003FU) << 2));
        const uint8_t decodedSequenceLow = static_cast<uint8_t>(
            (payload[2] >> 6) & 0x07U);

        if (decodedValue != value
            || decodedCrc != BmsIr::packetCrc8(nodeId, operation,
                                                sequence, value)
            || decodedSequenceLow != (sequence & 0x07U)
            || BmsIr::requestToggle(sequence) != 1U) {
            return false;
        }
    }
    return true;
}

bool testSingleBitValueCorruptionChangesCrc() {
    const uint16_t samples[] = {0x0000U, 0x0001U, 0x1234U, 0x7FFFU, 0x8000U, 0xFFFFU};

    for (uint8_t nodeId = 0; nodeId < 32; ++nodeId) {
        for (uint8_t sequence = 0; sequence < 16; ++sequence) {
            for (uint8_t operation = BmsIr::OP_VOLTAGE_MV;
                 operation <= BmsIr::OP_TEMP_ADC; ++operation) {
                for (uint8_t sampleIndex = 0;
                     sampleIndex < static_cast<uint8_t>(sizeof(samples) / sizeof(samples[0]));
                     ++sampleIndex) {
                    const uint16_t value = samples[sampleIndex];
                    const uint8_t original = BmsIr::packetCrc8(
                        nodeId, operation, sequence, value);
                    for (uint8_t bit = 0; bit < 16; ++bit) {
                        const uint16_t corrupted = static_cast<uint16_t>(
                            value ^ static_cast<uint16_t>(1U << bit));
                        const uint8_t corruptedCrc = BmsIr::packetCrc8(
                            nodeId, operation, sequence, corrupted);
                        if (corruptedCrc == original) {
                            return false;
                        }
                    }
                }
            }
        }
    }
    return true;
}

bool testAllNodeOperationSequenceCombinations() {
    const uint8_t operations[] = {
        BmsIr::OP_VOLTAGE_MV,
        BmsIr::OP_TEMP_ADC
    };
    const uint16_t sampleValue = 0xA55AU;

    for (uint8_t nodeId = 0; nodeId < 32; ++nodeId) {
        for (uint8_t sequence = 0; sequence < 16; ++sequence) {
            for (uint8_t operation : operations) {
                const uint8_t command = BmsIr::makeRequestCommand(operation,
                                                                   sequence);
                uint8_t decodedOperation = 0;
                uint8_t decodedSequence = 0;

                if ((command & 0x30U) != 0x30U
                    || !BmsIr::decodeRequest(command,
                                             BmsIr::requestToggle(sequence),
                                             decodedOperation,
                                             decodedSequence)
                    || decodedOperation != operation
                    || decodedSequence != sequence) {
                    return false;
                }

                // The same command with the other toggle value means sequence+8.
                if (!BmsIr::decodeRequest(command,
                                          static_cast<uint8_t>(
                                              BmsIr::requestToggle(sequence) ^ 1U),
                                          decodedOperation,
                                          decodedSequence)
                    || decodedOperation != operation
                    || decodedSequence != static_cast<uint8_t>(sequence ^ 0x08U)) {
                    return false;
                }

                BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
                BmsIr::buildResponse(nodeId, operation, sequence,
                                     sampleValue, frames);
                uint16_t payload[3];
                for (uint8_t i = 0; i < BmsIr::RESPONSE_FRAME_COUNT; ++i) {
                    if ((frames[i].command >> 4) != i) {
                        return false;
                    }
                    payload[i] = BmsIr::responsePayload(frames[i].address,
                                                        frames[i].command);
                }

                const uint16_t decodedValue = static_cast<uint16_t>(
                    (payload[0] & 0x01FFU) | ((payload[1] & 0x007FU) << 9));
                const uint8_t decodedCrc = static_cast<uint8_t>(
                    ((payload[1] >> 7) & 0x03U) | ((payload[2] & 0x003FU) << 2));
                const uint8_t decodedSequenceLow = static_cast<uint8_t>(
                    (payload[2] >> 6) & 0x07U);

                if (decodedValue != sampleValue
                    || decodedCrc != BmsIr::packetCrc8(nodeId, operation,
                                                        sequence, sampleValue)
                    || decodedSequenceLow != (sequence & 0x07U)) {
                    return false;
                }
            }
        }
    }
    return true;
}

} // namespace

int main() {
    if (!testCrc8AtmCheckVector()) {
        std::puts("CRC-8/ATM check vector failed");
        return 1;
    }
    if (!testEveryMeasurementValue()) {
        std::puts("response packet round-trip failed");
        return 2;
    }
    if (!testAllNodeOperationSequenceCombinations()) {
        std::puts("request/response combinations failed");
        return 3;
    }
    if (!testSingleBitValueCorruptionChangesCrc()) {
        std::puts("single-bit data corruption escaped CRC");
        return 4;
    }
    std::puts("all protocol encodings verified");
    return 0;
}
