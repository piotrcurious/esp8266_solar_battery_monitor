#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../IR_BMS_Node/BmsIrProtocol.h"
#include "../IR_BMS_Node/BmsPackState.h"

namespace {

bool expect(bool condition, const char *message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        return false;
    }
    return true;
}

bool feedPacket(BmsPack::PackState &pack,
                uint8_t nodeId,
                uint8_t operation,
                uint8_t sequence,
                uint16_t value,
                uint32_t nowMs) {
    BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
    BmsIr::buildResponse(nodeId, operation, sequence, value, frames);
    pack.beginRequest(nodeId, operation, sequence);

    BmsPack::PacketResult result = BmsPack::PACKET_IGNORED;
    for (uint8_t i = 0; i < BmsIr::RESPONSE_FRAME_COUNT; ++i) {
        result = pack.addResponseFrame(frames[i].address, frames[i].command,
                                       BmsIr::requestToggle(sequence), nowMs);
    }
    return result == BmsPack::PACKET_ACCEPTED;
}

bool testPassivePacketAssemblyAllFrameOrders() {
    const uint8_t permutations[6][3] = {
        {0, 1, 2}, {0, 2, 1}, {1, 0, 2},
        {1, 2, 0}, {2, 0, 1}, {2, 1, 0}
    };

    for (uint8_t p = 0; p < 6; ++p) {
        BmsPack::PackState pack;
        BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
        const uint8_t nodeId = 23;
        const uint8_t operation = BmsIr::OP_VOLTAGE_MV;
        const uint8_t sequence = 13;
        const uint16_t measurement = 4178;
        BmsIr::buildResponse(nodeId, operation, sequence, measurement, frames);
        pack.beginRequest(nodeId, operation, sequence);

        BmsPack::PacketResult result = BmsPack::PACKET_IGNORED;
        for (uint8_t i = 0; i < 3; ++i) {
            const BmsIr::Rc5Frame &frame = frames[permutations[p][i]];
            result = pack.addResponseFrame(frame.address, frame.command,
                                           BmsIr::requestToggle(sequence), 123456UL);
        }

        if (!expect(result == BmsPack::PACKET_ACCEPTED,
                    "packet should validate regardless of frame order") ||
            !expect(pack.hasVoltage(nodeId), "voltage should be present") ||
            !expect(pack.cell(nodeId).voltageMv == measurement,
                    "measurement should be reconstructed exactly") ||
            !expect(pack.cell(nodeId).lastVoltageMs == 123456UL,
                    "timestamp should be captured at packet completion")) {
            return false;
        }
    }
    return true;
}

bool testIndependentMeasurementsAndNodes() {
    BmsPack::PackState pack;
    if (!expect(feedPacket(pack, 5, BmsIr::OP_VOLTAGE_MV, 3, 3921, 1000),
                "voltage packet should be accepted") ||
        !expect(feedPacket(pack, 6, BmsIr::OP_VOLTAGE_MV, 4, 4012, 1100),
                "second node voltage should be accepted") ||
        !expect(feedPacket(pack, 5, BmsIr::OP_TEMP_ADC, 5, 517, 1200),
                "aux packet should be accepted")) {
        return false;
    }

    return expect(pack.cell(5).voltageMv == 3921, "node 5 voltage retained") &&
           expect(pack.cell(5).auxRaw == 517, "node 5 AUX retained") &&
           expect(pack.cell(6).voltageMv == 4012, "node 6 voltage retained") &&
           expect(!pack.hasAux(6), "node 6 AUX remains independently unknown") &&
           expect(pack.freshVoltageCount(1500) == 2, "fresh voltage count") &&
           expect(pack.freshAuxCount(1500) == 1, "fresh AUX count");
}

bool testToggleAndSequenceRejection() {
    BmsPack::PackState pack;
    BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
    BmsIr::buildResponse(4, BmsIr::OP_VOLTAGE_MV, 9, 3800, frames);
    pack.beginRequest(4, BmsIr::OP_VOLTAGE_MV, 9);

    for (uint8_t i = 0; i < 2; ++i) {
        pack.addResponseFrame(frames[i].address, frames[i].command,
                              static_cast<uint8_t>(BmsIr::requestToggle(9) ^ 1U), 10);
    }
    if (!expect(!pack.hasVoltage(4), "wrong toggle must not publish data")) {
        return false;
    }

    // Re-start the context and corrupt the echoed low three sequence bits.
    pack.beginRequest(4, BmsIr::OP_VOLTAGE_MV, 9);
    const uint8_t wrongSequence = static_cast<uint8_t>((9U + 1U) & 0x07U);
    frames[2].address = static_cast<uint8_t>(
        (frames[2].address & 0x03U) | ((wrongSequence & 0x07U) << 2U));

    BmsPack::PacketResult result = BmsPack::PACKET_IGNORED;
    for (uint8_t i = 0; i < 3; ++i) {
        result = pack.addResponseFrame(frames[i].address, frames[i].command,
                                       BmsIr::requestToggle(9), 20);
    }
    return expect(result == BmsPack::PACKET_BAD_SEQUENCE,
                  "mismatched sequence must be rejected");
}

bool testCrcRejectionAndDuplicateConflict() {
    BmsPack::PackState pack;
    BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
    BmsIr::buildResponse(11, BmsIr::OP_TEMP_ADC, 6, 444, frames);
    pack.beginRequest(11, BmsIr::OP_TEMP_ADC, 6);

    // A changed bit in the measurement without a matching CRC is rejected.
    frames[0].command ^= 0x01U;
    BmsPack::PacketResult result = BmsPack::PACKET_IGNORED;
    for (uint8_t i = 0; i < 3; ++i) {
        result = pack.addResponseFrame(frames[i].address, frames[i].command,
                                       BmsIr::requestToggle(6), 300);
    }
    if (!expect(result == BmsPack::PACKET_BAD_CRC,
                "corrupt measurement must fail CRC") ||
        !expect(!pack.hasAux(11), "bad CRC must not update AUX")) {
        return false;
    }

    BmsIr::buildResponse(11, BmsIr::OP_TEMP_ADC, 7, 445, frames);
    pack.beginRequest(11, BmsIr::OP_TEMP_ADC, 7);
    pack.addResponseFrame(frames[0].address, frames[0].command,
                          BmsIr::requestToggle(7), 400);
    pack.addResponseFrame(static_cast<uint8_t>(frames[0].address ^ 1U),
                          frames[0].command, BmsIr::requestToggle(7), 400);
    pack.addResponseFrame(frames[1].address, frames[1].command,
                          BmsIr::requestToggle(7), 400);
    result = pack.addResponseFrame(frames[2].address, frames[2].command,
                                   BmsIr::requestToggle(7), 400);
    return expect(result == BmsPack::PACKET_CONFLICT,
                  "conflicting duplicate frame must invalidate packet") &&
           expect(!pack.hasAux(11), "conflicted packet must not update AUX");
}

bool testFreshnessWrapAndSleepInvalidation() {
    BmsPack::PackState pack;
    if (!expect(feedPacket(pack, 2, BmsIr::OP_VOLTAGE_MV, 1, 3980,
                           0xFFFFFF00UL), "wrap test packet accepted")) {
        return false;
    }
    if (!expect(pack.voltageFresh(2, 0x00000020UL),
                "millis wrap subtraction should remain valid")) {
        return false;
    }
    pack.markAllStale();
    if (!expect(!pack.voltageFresh(2, 0x00000020UL),
                "power-down wake must mark retained data stale")) {
        return false;
    }
    return expect(feedPacket(pack, 2, BmsIr::OP_VOLTAGE_MV, 2, 3985, 5000),
                  "new good packet refreshes stale voltage") &&
           expect(pack.voltageFresh(2, 5000), "refreshed voltage is fresh");
}

} // namespace

int main() {
    if (!testPassivePacketAssemblyAllFrameOrders() ||
        !testIndependentMeasurementsAndNodes() ||
        !testToggleAndSequenceRejection() ||
        !testCrcRejectionAndDuplicateConflict() ||
        !testFreshnessWrapAndSleepInvalidation()) {
        return EXIT_FAILURE;
    }
    std::puts("all passive pack-cache tests passed");
    return EXIT_SUCCESS;
}
