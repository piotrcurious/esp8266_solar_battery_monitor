#ifndef BMS_PACK_STATE_H
#define BMS_PACK_STATE_H

#include <stdint.h>
#include "BmsIrProtocol.h"

// Fixed-size passive pack cache for ATmega328P nodes. No heap allocation,
// String objects, or display framebuffer are used.
namespace BmsPack {

static const uint8_t NODE_COUNT = 32;
static const uint32_t VOLTAGE_STALE_MS = 60000UL;
static const uint32_t AUX_STALE_MS = 300000UL; // master samples AUX every 16 polls

static const uint8_t CELL_HAS_VOLTAGE = 0x01U;
static const uint8_t CELL_HAS_AUX     = 0x02U;
static const uint8_t CELL_VOLTAGE_STALE = 0x04U;
static const uint8_t CELL_AUX_STALE     = 0x08U;

enum PacketResult : uint8_t {
    PACKET_IGNORED = 0,
    PACKET_STORED,
    PACKET_ACCEPTED,
    PACKET_CONFLICT,
    PACKET_BAD_SEQUENCE,
    PACKET_BAD_CRC
};

struct CellRecord {
    uint16_t voltageMv;
    uint16_t auxRaw;
    uint32_t lastVoltageMs;
    uint32_t lastAuxMs;
    uint8_t flags;
};

struct RequestContext {
    uint8_t nodeId;
    uint8_t operation;
    uint8_t sequence;
    uint8_t expectedToggle;
    bool valid;
};

class PackState {
public:
    PackState() {
        clear();
    }

    void clear() {
        for (uint8_t i = 0; i < NODE_COUNT; ++i) {
            cells_[i].voltageMv = 0;
            cells_[i].auxRaw = 0;
            cells_[i].lastVoltageMs = 0;
            cells_[i].lastAuxMs = 0;
            cells_[i].flags = 0;
        }
        cancelRequest();
    }

    void beginRequest(uint8_t nodeId, uint8_t operation, uint8_t sequence) {
        cancelRequest();
        if (nodeId >= NODE_COUNT ||
            (operation != BmsIr::OP_VOLTAGE_MV &&
             operation != BmsIr::OP_TEMP_ADC)) {
            return;
        }
        request_.nodeId = nodeId;
        request_.operation = operation;
        request_.sequence = static_cast<uint8_t>(sequence & 0x0FU);
        request_.expectedToggle = BmsIr::requestToggle(sequence);
        request_.valid = true;
    }

    void cancelRequest() {
        request_.nodeId = 0;
        request_.operation = 0;
        request_.sequence = 0;
        request_.expectedToggle = 0;
        request_.valid = false;
        presentMask_ = 0;
        conflict_ = false;
        payload_[0] = 0;
        payload_[1] = 0;
        payload_[2] = 0;
    }

    void recordMeasurement(uint8_t nodeId,
                          uint8_t operation,
                          uint16_t value,
                          uint32_t nowMs) {
        if (nodeId >= NODE_COUNT) {
            return;
        }

        CellRecord &cell = cells_[nodeId];
        if (operation == BmsIr::OP_VOLTAGE_MV) {
            cell.voltageMv = value;
            cell.lastVoltageMs = nowMs;
            cell.flags = static_cast<uint8_t>(
                (cell.flags | CELL_HAS_VOLTAGE) & ~CELL_VOLTAGE_STALE);
        } else if (operation == BmsIr::OP_TEMP_ADC) {
            cell.auxRaw = value;
            cell.lastAuxMs = nowMs;
            cell.flags = static_cast<uint8_t>(
                (cell.flags | CELL_HAS_AUX) & ~CELL_AUX_STALE);
        }
    }

    PacketResult addResponseFrame(uint8_t address,
                                  uint8_t command,
                                  uint8_t receivedToggle,
                                  uint32_t nowMs) {
        if (!request_.valid ||
            (receivedToggle & 0x01U) != request_.expectedToggle) {
            return PACKET_IGNORED;
        }

        const uint8_t frameType = static_cast<uint8_t>((command >> 4U) & 0x03U);
        if (frameType >= BmsIr::RESPONSE_FRAME_COUNT) {
            return PACKET_IGNORED;
        }

        const uint8_t bit = static_cast<uint8_t>(1U << frameType);
        const uint16_t value = BmsIr::responsePayload(address, command);

        if ((presentMask_ & bit) != 0U) {
            if (payload_[frameType] != value) {
                conflict_ = true;
            }
        } else {
            payload_[frameType] = value;
            presentMask_ |= bit;
        }

        if (presentMask_ != 0x07U) {
            return PACKET_STORED;
        }

        if (conflict_) {
            cancelRequest();
            return PACKET_CONFLICT;
        }

        const uint16_t p0 = payload_[0];
        const uint16_t p1 = payload_[1];
        const uint16_t p2 = payload_[2];
        const uint16_t measurement = static_cast<uint16_t>(
            (p0 & 0x01FFU) | ((p1 & 0x007FU) << 9U));
        const uint8_t receivedCrc = static_cast<uint8_t>(
            ((p1 >> 7U) & 0x03U) | ((p2 & 0x003FU) << 2U));
        const uint8_t echoedSequence = static_cast<uint8_t>((p2 >> 6U) & 0x07U);

        const uint8_t nodeId = request_.nodeId;
        const uint8_t operation = request_.operation;
        const uint8_t sequence = request_.sequence;
        cancelRequest();

        if (echoedSequence != (sequence & 0x07U)) {
            return PACKET_BAD_SEQUENCE;
        }

        const uint8_t expectedCrc = BmsIr::packetCrc8(
            nodeId, operation, sequence, measurement);
        if (receivedCrc != expectedCrc) {
            return PACKET_BAD_CRC;
        }

        recordMeasurement(nodeId, operation, measurement, nowMs);
        return PACKET_ACCEPTED;
    }

    // millis() stops in ATmega328P power-down. When a wake pilot brings the
    // MCU back, conservatively invalidate freshness until the next complete
    // packet refreshes each measurement. Values remain available for display.
    void markAllStale() {
        for (uint8_t i = 0; i < NODE_COUNT; ++i) {
            if ((cells_[i].flags & CELL_HAS_VOLTAGE) != 0U) {
                cells_[i].flags |= CELL_VOLTAGE_STALE;
            }
            if ((cells_[i].flags & CELL_HAS_AUX) != 0U) {
                cells_[i].flags |= CELL_AUX_STALE;
            }
        }
    }

    const CellRecord &cell(uint8_t nodeId) const {
        static const CellRecord invalid = {0, 0, 0, 0, 0};
        return (nodeId < NODE_COUNT) ? cells_[nodeId] : invalid;
    }

    bool hasVoltage(uint8_t nodeId) const {
        return nodeId < NODE_COUNT &&
               (cells_[nodeId].flags & CELL_HAS_VOLTAGE) != 0U;
    }

    bool hasAux(uint8_t nodeId) const {
        return nodeId < NODE_COUNT &&
               (cells_[nodeId].flags & CELL_HAS_AUX) != 0U;
    }

    bool voltageFresh(uint8_t nodeId, uint32_t nowMs) const {
        return hasVoltage(nodeId) &&
               (cells_[nodeId].flags & CELL_VOLTAGE_STALE) == 0U &&
               static_cast<uint32_t>(nowMs - cells_[nodeId].lastVoltageMs)
                   <= VOLTAGE_STALE_MS;
    }

    bool auxFresh(uint8_t nodeId, uint32_t nowMs) const {
        return hasAux(nodeId) &&
               (cells_[nodeId].flags & CELL_AUX_STALE) == 0U &&
               static_cast<uint32_t>(nowMs - cells_[nodeId].lastAuxMs)
                   <= AUX_STALE_MS;
    }

    uint8_t freshVoltageCount(uint32_t nowMs) const {
        uint8_t count = 0;
        for (uint8_t i = 0; i < NODE_COUNT; ++i) {
            if (voltageFresh(i, nowMs)) {
                ++count;
            }
        }
        return count;
    }

    uint8_t freshAuxCount(uint32_t nowMs) const {
        uint8_t count = 0;
        for (uint8_t i = 0; i < NODE_COUNT; ++i) {
            if (auxFresh(i, nowMs)) {
                ++count;
            }
        }
        return count;
    }

private:
    CellRecord cells_[NODE_COUNT];
    RequestContext request_;
    uint16_t payload_[BmsIr::RESPONSE_FRAME_COUNT];
    uint8_t presentMask_;
    bool conflict_;
};

} // namespace BmsPack

#endif // BMS_PACK_STATE_H
