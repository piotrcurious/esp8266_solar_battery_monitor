#if !defined(__AVR_ATmega328P__)
#error "IR_BMS_Node requires an ATmega328P Nano"
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/power.h>
#include <avr/sleep.h>
#include <stdio.h>

#define DECODE_RC5
#define NO_LED_FEEDBACK_CODE
#include <IRremote.hpp>

#include "BmsIrProtocol.h"
#include "BmsPackState.h"

// Build each Nano with a distinct ID, 0..31:
//   -DNODE_ID=5
#ifndef NODE_ID
#define NODE_ID 5
#endif
static_assert(NODE_ID >= 0 && NODE_ID < BmsPack::NODE_COUNT,
              "NODE_ID must be in the RC5 address range 0..31");

// Optional text-only OLED status UI. U8x8 uses no 1 KiB framebuffer, which is
// important on the ATmega328P's 2 KiB SRAM. Set to 1 to enable.
#ifndef ENABLE_OLED_STATUS
#define ENABLE_OLED_STATUS 0
#endif

#if ENABLE_OLED_STATUS
#include <Wire.h>
#include <U8x8lib.h>
#ifndef OLED_I2C_ADDRESS
#define OLED_I2C_ADDRESS 0x3C
#endif
#endif

// D2 is PD2 / PCINT18 on the ATmega328P. A pin-change interrupt latches
// the wake-pilot edge even if the demodulator pulse has ended before the
// oscillator has completed its power-down start-up delay.
ISR(PCINT2_vect) {
    // The pilot has multiple edges. Disable this group immediately after the
    // first wake edge so the remaining pilot transitions do not retrigger the
    // ISR while foreground code is recovering the receiver.
    PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
    sleep_disable();
}

namespace {

constexpr uint8_t IR_RX_PIN = 2; // PD2 / PCINT18, active LOW receiver output
constexpr uint8_t IR_TX_PIN = 3;

// The master sends a non-RC5 pilot, waits for oscillator/receiver recovery,
// then sends one complete addressed RC5 request. All nodes decode that request
// and then passively collect the target's three response frames.
constexpr uint32_t RADIO_IDLE_TIMEOUT_MS = 500UL;
constexpr uint16_t RESPONSE_TURNAROUND_MS = 15;
constexpr uint32_t RX_IDLE_QUALIFY_US = 2000UL;
constexpr uint32_t RX_IDLE_TIMEOUT_US = 15000UL;
constexpr uint8_t ADC_SAMPLE_COUNT = 8;

// The next request begins approximately POST_TRANSACTION_GUARD_MS +
// WAKE_TO_REQUEST_MS after the previous response has ended. The receiver's
// quiet timeout must exceed that interval so nodes remain awake for the sweep.
// Master defaults: 100 ms post-transaction guard + 150 ms wake-to-request.
static_assert(RADIO_IDLE_TIMEOUT_MS > (100UL + 150UL + 50UL),
              "Radio idle timeout must exceed the master inter-request interval");

// ATmega328P speed grade: up to 8 MHz over 2.7..5.5 V; 16 MHz requires
// 4.5..5.5 V. A 1S Li-ion cell is below the 16 MHz voltage range.
#if defined(F_CPU) && (F_CPU > 8000000UL)
#warning "For direct 1S Li-ion operation, use an ATmega328P clock <= 8 MHz"
#endif

// Nominal 1.1 V bandgap * 1023, in mV.
// Calibrate per board: BANDGAP_MV_X_1023 = measured_VCC_mV * measured_ADC_code.
#ifndef BANDGAP_MV_X_1023
#define BANDGAP_MV_X_1023 1125300UL
#endif

BmsPack::PackState packState;
#if defined(__AVR__)
// Keep the passive cache bounded on the ATmega328P. The current structure is
// 429 bytes with the AVR ABI; this leaves most of the 2 KiB SRAM for IRremote,
// the optional text-only OLED driver, and call stack. Revisit this limit if the
// CellRecord or RequestContext structures change.
static_assert(sizeof(BmsPack::PackState) <= 432U,
              "PackState exceeded its ATmega328P SRAM budget");
#endif

#if ENABLE_OLED_STATUS
U8X8_SSD1306_128X64_NONAME_HW_I2C oled(U8X8_PIN_NONE);
uint8_t oledPage = 0; // 0 = local cell, 1 = cells 0..15, 2 = cells 16..31
uint32_t oledPageStartedMs = 0;
constexpr uint32_t OLED_PAGE_HOLD_MS = 3000UL;
constexpr uint32_t OLED_SAFE_QUIET_MS = 35UL;

void drawLocalCellPage(uint32_t nowMs) {
    char line[17];
    oled.clearDisplay();

    snprintf(line, sizeof(line), "CELL %02u", static_cast<unsigned>(NODE_ID));
    oled.drawString(0, 0, line);

    if (packState.hasVoltage(NODE_ID)) {
        const uint16_t mv = packState.cell(NODE_ID).voltageMv;
        snprintf(line, sizeof(line), "VCC %u.%03uV",
                 static_cast<unsigned>(mv / 1000U),
                 static_cast<unsigned>(mv % 1000U));
        oled.drawString(0, 1, line);
        oled.drawString(0, 2, packState.voltageFresh(NODE_ID, nowMs)
                                   ? "VOLTAGE: FRESH"
                                   : "VOLTAGE: STALE");
        const uint32_t ageSec = static_cast<uint32_t>(
            nowMs - packState.cell(NODE_ID).lastVoltageMs) / 1000UL;
        snprintf(line, sizeof(line), "V AGE: %lus",
                 static_cast<unsigned long>(ageSec));
        oled.drawString(0, 3, line);
    } else {
        oled.drawString(0, 1, "VCC: NO DATA");
        oled.drawString(0, 2, "VOLTAGE: WAIT");
        oled.drawString(0, 3, "V AGE: --");
    }

    if (packState.hasAux(NODE_ID)) {
        snprintf(line, sizeof(line), "AUX ADC: %u",
                 static_cast<unsigned>(packState.cell(NODE_ID).auxRaw));
        oled.drawString(0, 4, line);
        oled.drawString(0, 5, packState.auxFresh(NODE_ID, nowMs)
                                   ? "AUX: FRESH"
                                   : "AUX: STALE");
    } else {
        oled.drawString(0, 4, "AUX ADC: --");
        oled.drawString(0, 5, "AUX: NO DATA");
    }

    snprintf(line, sizeof(line), "PACK V: %02u/32",
             static_cast<unsigned>(packState.freshVoltageCount(nowMs)));
    oled.drawString(0, 6, line);
    snprintf(line, sizeof(line), "AUX FRESH: %02u/32",
             static_cast<unsigned>(packState.freshAuxCount(nowMs)));
    oled.drawString(0, 7, line);
}

void formatPackCell(uint8_t nodeId, uint32_t nowMs, char out[8]) {
    if (!packState.hasVoltage(nodeId)) {
        snprintf(out, 8, "%02u?----", static_cast<unsigned>(nodeId));
        return;
    }

    const BmsPack::CellRecord &cell = packState.cell(nodeId);
    const char freshness = packState.voltageFresh(nodeId, nowMs) ? ':' : '!';
    const uint16_t mv = cell.voltageMv;
    snprintf(out, 8, "%02u%c%u.%02u",
             static_cast<unsigned>(nodeId), freshness,
             static_cast<unsigned>(mv / 1000U),
             static_cast<unsigned>((mv % 1000U) / 10U));
}

void drawPackPage(uint8_t firstNode, uint32_t nowMs) {
    char line[17];
    char left[8];
    char right[8];
    oled.clearDisplay();

    // Eight rows x two seven-character records displays all 16 cells on one
    // page. ':' means fresh, '!' means stale, '?' means never received.
    for (uint8_t row = 0; row < 8; ++row) {
        const uint8_t leftId = static_cast<uint8_t>(firstNode + row * 2U);
        const uint8_t rightId = static_cast<uint8_t>(leftId + 1U);
        formatPackCell(leftId, nowMs, left);
        formatPackCell(rightId, nowMs, right);
        snprintf(line, sizeof(line), "%s %s", left, right);
        oled.drawString(0, row, line);
    }
}

void renderOledPage(uint32_t nowMs) {
    if (oledPage == 0U) {
        drawLocalCellPage(nowMs);
    } else if (oledPage == 1U) {
        drawPackPage(0U, nowMs);
    } else {
        drawPackPage(16U, nowMs);
    }
}

void initializeOled() {
    oled.setI2CAddress(static_cast<uint8_t>(OLED_I2C_ADDRESS << 1U));
    oled.begin();
#if defined(F_CPU) && (F_CPU <= 8000000UL)
    // TWI BR must remain >= 10 at 8 MHz; 200 kHz is a safe fast-mode rate.
    Wire.setClock(200000UL);
#else
    Wire.setClock(400000UL);
#endif
    oled.setFont(u8x8_font_chroma48medium8_r);
    oledPage = 0;
    oledPageStartedMs = static_cast<uint32_t>(millis());
    renderOledPage(oledPageStartedMs);
}

void serviceOled(uint32_t nowMs, uint32_t lastRadioActivityMs) {
    // Update only in a gap between RC5 frames. The master leaves about 250 ms
    // between response completion and the next request, so a text-only page
    // transfer can complete without starving the software decoder.
    if (static_cast<uint32_t>(nowMs - oledPageStartedMs) < OLED_PAGE_HOLD_MS ||
        static_cast<uint32_t>(nowMs - lastRadioActivityMs) < OLED_SAFE_QUIET_MS) {
        return;
    }

    oledPage = static_cast<uint8_t>((oledPage + 1U) % 3U);
    oledPageStartedMs = nowMs;
    renderOledPage(nowMs);
}
#endif // ENABLE_OLED_STATUS

void restartReceiverAfterWake() {
    // Do not let the wake-pilot's tail enter the RC5 decoder. PCINT wakes the
    // CPU asynchronously, but an unusually fast clock-start configuration
    // could let firmware run before the demodulator output has returned HIGH.
    const uint32_t startedAt = static_cast<uint32_t>(micros());
    uint32_t highSince = 0;
    bool trackingHigh = false;

    while (static_cast<uint32_t>(micros() - startedAt) < RX_IDLE_TIMEOUT_US) {
        const uint32_t nowUs = static_cast<uint32_t>(micros());
        if (digitalRead(IR_RX_PIN) == HIGH) {
            if (!trackingHigh) {
                highSince = nowUs;
                trackingHigh = true;
            } else if (static_cast<uint32_t>(nowUs - highSince)
                       >= RX_IDLE_QUALIFY_US) {
                break;
            }
        } else {
            trackingHigh = false;
        }
    }

    // start() resets IRremote's capture state machine via resume(), ensuring
    // that any fragment captured around the wake event is discarded.
    IrReceiver.start();
}

uint16_t readAdcAverage(uint8_t muxBits, uint8_t referenceBits) {
    const uint8_t savedAdmux = ADMUX;
    const uint8_t savedAdcsra = ADCSRA;

    ADCSRA = static_cast<uint8_t>(savedAdcsra | _BV(ADEN));
    ADMUX = static_cast<uint8_t>((referenceBits & (_BV(REFS1) | _BV(REFS0)))
                               | (muxBits & 0x0FU));

    // Allow reference/mux settling, then discard one conversion.
    delay(3);
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {
    }
    (void)ADC;

    uint32_t sum = 0;
    for (uint8_t i = 0; i < ADC_SAMPLE_COUNT; ++i) {
        ADCSRA |= _BV(ADSC);
        while (ADCSRA & _BV(ADSC)) {
        }
        sum += ADC;
    }

    ADMUX = savedAdmux;
    ADCSRA = savedAdcsra;

    return static_cast<uint16_t>((sum + (ADC_SAMPLE_COUNT / 2U))
                                 / ADC_SAMPLE_COUNT);
}

uint16_t readVccMillivolts() {
    // ATmega328P internal 1.1 V bandgap is ADC channel 14 (MUX = 1110),
    // measured against AVCC (REFS0 = 1).
    const uint8_t bandgapMux = _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
    const uint16_t raw = readAdcAverage(bandgapMux, _BV(REFS0));
    if (raw == 0) {
        return 0;
    }

    const uint32_t millivolts =
        (static_cast<uint32_t>(BANDGAP_MV_X_1023) + (raw / 2U)) / raw;
    return (millivolts > 0xFFFFUL) ? 0xFFFFU
                                  : static_cast<uint16_t>(millivolts);
}

uint16_t readInternalTemperatureAdc() {
    // ATmega328P internal temperature sensor is MUX channel 8.
    // Return the ADC code, not degrees Celsius: conversion needs per-chip
    // calibration and the sensor is not a precision temperature instrument.
    return readAdcAverage(_BV(MUX3), _BV(REFS1) | _BV(REFS0));
}

void sendMeasurement(uint8_t operation, uint8_t sequence, uint16_t value) {
    BmsIr::Rc5Frame frames[BmsIr::RESPONSE_FRAME_COUNT];
    BmsIr::buildResponse(static_cast<uint8_t>(NODE_ID), operation,
                         sequence, value, frames);

    const uint8_t toggle = static_cast<uint8_t>((sequence >> 3U) & 0x01U);

    // Pause receive sampling while transmitting. Restart afterward rather
    // than sleeping: this node must continue receiving the other 31 cells.
    IrReceiver.stop();

    for (uint8_t i = 0; i < BmsIr::RESPONSE_FRAME_COUNT; ++i) {
        if (i != 0U) {
            delay(BmsIr::INTER_FRAME_GAP_MS);
        }
        // Re-arm the same RC5 toggle for every frame in this measurement.
        IrSender.setNextToggleBitValueForRC5AndRC6(toggle);
        IrSender.sendRC5(frames[i].address, frames[i].command, 0, true);
    }

    IrReceiver.start();
}

void enterPowerDown() {
    IrReceiver.stop();

    const uint8_t savedAdcsra = ADCSRA;
    ADCSRA &= static_cast<uint8_t>(~_BV(ADEN));
    power_all_disable();

    set_sleep_mode(SLEEP_MODE_PWR_DOWN);

    // D2/PD2 is also PCINT18. Pin-change interrupts are asynchronously
    // detected and their flag is latched while the CPU clock is stopped. The
    // short wake-pilot need not remain LOW during oscillator start-up.
    cli();
    PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
    // This sketch owns PCINT2_vect, so enable only the D2/PCINT18 source.
    PCMSK2 = _BV(PCINT18);
    PCIFR = _BV(PCIF2); // write-one-to-clear any stale group flag
    PCICR |= _BV(PCIE2);

    // Do not enter sleep if a mark is already active. An edge occurring after
    // this check sets PCIF2 and wakes us immediately after SLEEP is executed.
    if (digitalRead(IR_RX_PIN) == LOW) {
        PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
        PCMSK2 = 0;
        PCIFR = _BV(PCIF2);
        sei();
        power_all_enable();
        ADCSRA = savedAdcsra;
        restartReceiverAfterWake();
        return;
    }

    sleep_enable();
#if defined(BODS) && defined(BODSE)
    sleep_bod_disable();
#endif
    sei();
    sleep_cpu();

    cli();
    sleep_disable();
    PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
    PCMSK2 = 0;
    PCIFR = _BV(PCIF2);
    sei();

    // millis() does not advance in power-down. Preserve cached values but mark
    // them stale until refreshed by complete response packets after this wake.
    packState.markAllStale();

    power_all_enable();
    ADCSRA = savedAdcsra;
    restartReceiverAfterWake();
}

void listenForPackSweep() {
    // The successful-poll spacing is approximately 250 ms from the end of one
    // response to the next request (100 ms guard + 150 ms pilot delay). Keeping
    // a 500 ms radio-quiet timeout lets every node collect a whole master scan.
    uint32_t lastRadioActivityMs = static_cast<uint32_t>(millis());
    uint32_t lastResponseFrameMs = 0;
    bool responsePending = false;
    bool responseStream = false;

    while (static_cast<uint32_t>(millis() - lastRadioActivityMs)
           < RADIO_IDLE_TIMEOUT_MS) {
        if (IrReceiver.decode()) {
            const bool isRc5 = (IrReceiver.decodedIRData.protocol == RC5);
            const uint8_t command = IrReceiver.decodedIRData.command;
            const uint8_t address = IrReceiver.decodedIRData.address;
            const uint8_t receivedToggle =
                (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_TOGGLE_BIT) ? 1U : 0U;
            uint8_t operation = 0;
            uint8_t sequence = 0;
            const bool isRequest = isRc5 &&
                BmsIr::decodeRequest(command, receivedToggle, operation, sequence);

            IrReceiver.resume();

            if (isRc5) {
                lastRadioActivityMs = static_cast<uint32_t>(millis());

                if (isRequest) {
                    // Every node learns the target and operation from the
                    // master's addressed request, then validates the following
                    // response against this context.
                    packState.beginRequest(address, operation, sequence);
                    responsePending = true;
                    responseStream = false;

                    if (address == NODE_ID) {
                        // The target's receiver is stopped during TX, so update
                        // its local cache directly before transmitting.
                        IrReceiver.stop();
                        delay(RESPONSE_TURNAROUND_MS);
                        const uint16_t value = (operation == BmsIr::OP_VOLTAGE_MV)
                                                   ? readVccMillivolts()
                                                   : readInternalTemperatureAdc();
                        packState.cancelRequest();
                        packState.recordMeasurement(NODE_ID, operation, value,
                                                     static_cast<uint32_t>(millis()));
                        sendMeasurement(operation, sequence, value);
                        lastRadioActivityMs = static_cast<uint32_t>(millis());
                        responsePending = false;
                        // This node cannot receive its own TX packet, but it
                        // knows the response stream has just finished.
                        responseStream = true;
                        lastResponseFrameMs = lastRadioActivityMs;
                    }
                } else {
                    // Response classes are 00, 01 and 10. A node woken by a
                    // response rather than the pilot may lack request context;
                    // it still drains the whole three-frame stream and remains
                    // awake for the next addressed request.
                    responseStream = true;
                    lastResponseFrameMs = lastRadioActivityMs;

                    if (responsePending) {
                        const BmsPack::PacketResult result =
                            packState.addResponseFrame(address, command,
                                                       receivedToggle,
                                                       lastRadioActivityMs);
                        if (result == BmsPack::PACKET_ACCEPTED ||
                            result == BmsPack::PACKET_CONFLICT ||
                            result == BmsPack::PACKET_BAD_SEQUENCE ||
                            result == BmsPack::PACKET_BAD_CRC) {
                            responsePending = false;
                        }
                    }
                }
            }
        }

        const uint32_t nowMs = static_cast<uint32_t>(millis());
        if (responseStream &&
            static_cast<uint32_t>(nowMs - lastResponseFrameMs)
                >= BmsIr::RESPONSE_FRAME_QUIET_MS) {
            responseStream = false;
        }

#if ENABLE_OLED_STATUS
        // Never transfer a page while a request is awaiting a response or
        // while any three-frame response stream is still in progress.
        if (!responsePending && !responseStream) {
            serviceOled(nowMs, lastRadioActivityMs);
        }
#endif
    }

    // A missing/incomplete packet must not be carried into the next poll.
    packState.cancelRequest();

#if ENABLE_OLED_STATUS
    // The 500 ms idle timeout proves the radio is quiet, so a final page update
    // is safe even when the last response was lost or incomplete.
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    serviceOled(nowMs, nowMs - OLED_SAFE_QUIET_MS);
#endif
}

} // namespace

void setup() {
    IrReceiver.begin(IR_RX_PIN, 0xFF, false);
    // IRremote configures the pin as INPUT; enable the internal pull-up again
    // for a defined idle HIGH level during power-down wake monitoring.
    pinMode(IR_RX_PIN, INPUT_PULLUP);
    IrSender.begin(IR_TX_PIN, 0xFF);

#if ENABLE_OLED_STATUS
    initializeOled();
#endif
}

void loop() {
    listenForPackSweep();

    enterPowerDown();
}
