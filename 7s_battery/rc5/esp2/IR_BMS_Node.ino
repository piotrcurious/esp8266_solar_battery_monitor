#if !defined(__AVR_ATmega328P__)
#error "IR_BMS_Node requires an ATmega328P Nano"
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/power.h>
#include <avr/sleep.h>

#define DECODE_RC5
#define NO_LED_FEEDBACK_CODE
#include <IRremote.hpp>

#include "BmsIrProtocol.h"

// Build each Nano with a distinct ID, 0..31:
//   -DNODE_ID=5
#ifndef NODE_ID
#define NODE_ID 5
#endif
static_assert(NODE_ID >= 0 && NODE_ID < 32, "NODE_ID must be in the RC5 address range 0..31");

// D2 is PD2 / PCINT18 on the ATmega328P. A pin-change interrupt latches
// the edge from the demodulator output; a LOW-level INT0 wake can miss an
// ~889 us RC5 mark while the oscillator is starting from power-down.
ISR(PCINT2_vect) {
    sleep_disable();
}

namespace {

constexpr uint8_t IR_RX_PIN = 2; // PD2 / PCINT18, active LOW receiver output
constexpr uint8_t IR_TX_PIN = 3;

constexpr uint32_t REQUEST_LISTEN_MS = 220;
constexpr uint16_t REQUEST_REPLY_GUARD_MS = 150;
constexpr uint8_t ADC_SAMPLE_COUNT = 8;

// Nominal 1.1 V bandgap * 1023, in mV.
// Calibrate per board: BANDGAP_MV_X_1023 = measured_VCC_mV * measured_ADC_code.
#ifndef BANDGAP_MV_X_1023
#define BANDGAP_MV_X_1023 1125300UL
#endif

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

    const uint8_t toggle = static_cast<uint8_t>((sequence >> 3) & 0x01U);

    // Stop sampling while transmitting. The node is going straight back to
    // power-down afterwards, so no receiver restart is needed here.
    IrReceiver.stop();

    for (uint8_t i = 0; i < BmsIr::RESPONSE_FRAME_COUNT; ++i) {
        if (i != 0) {
            delay(BmsIr::INTER_FRAME_GAP_MS);
        }
        // setNextToggleBitValueForRC5AndRC6() chooses the value for the next
        // automatically toggled transmission. Re-arm it before each frame
        // so all frames in this packet carry exactly the same toggle bit.
        IrSender.setNextToggleBitValueForRC5AndRC6(toggle);
        IrSender.sendRC5(frames[i].address, frames[i].command, 0, true);
    }
}

void enterPowerDown() {
    IrReceiver.stop();

    const uint8_t savedAdcsra = ADCSRA;
    ADCSRA &= static_cast<uint8_t>(~_BV(ADEN));
    power_all_disable();

    set_sleep_mode(SLEEP_MODE_PWR_DOWN);

    // D2/PD2 is also PCINT18. Pin-change interrupts are edge-triggered and
    // their flag is latched while the CPU clock is stopped. This is important:
    // the demodulator's RC5 marks are short, so a LOW-level INT0 wake is not
    // guaranteed to remain asserted for the oscillator start-up interval.
    cli();
    PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
    PCMSK2 &= static_cast<uint8_t>(~_BV(PCINT18));
    PCIFR = _BV(PCIF2); // write-one-to-clear any stale group flag
    PCMSK2 |= _BV(PCINT18);
    PCICR |= _BV(PCIE2);

    // Do not enter sleep if a mark is already active. An edge occurring after
    // this check sets PCIF2 and wakes us immediately after SLEEP is executed.
    if (digitalRead(IR_RX_PIN) == LOW) {
        PCICR &= static_cast<uint8_t>(~_BV(PCIE2));
        PCMSK2 &= static_cast<uint8_t>(~_BV(PCINT18));
        PCIFR = _BV(PCIF2);
        sei();
        power_all_enable();
        ADCSRA = savedAdcsra;
        IrReceiver.start();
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
    PCMSK2 &= static_cast<uint8_t>(~_BV(PCINT18));
    PCIFR = _BV(PCIF2);
    sei();

    power_all_enable();
    ADCSRA = savedAdcsra;
    IrReceiver.start();
}

bool decodeRequest(uint8_t &operation, uint8_t &sequence) {
    if (IrReceiver.decodedIRData.protocol != RC5 ||
        IrReceiver.decodedIRData.address != NODE_ID) {
        return false;
    }

    const uint8_t receivedToggle =
        (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_TOGGLE_BIT) ? 1U : 0U;

    // Sequence bit 3 is repeated in the RC5 toggle bit. The shared decoder
    // rejects unsupported operations and mismatched toggle/sequence values.
    return BmsIr::decodeRequest(IrReceiver.decodedIRData.command,
                                receivedToggle, operation, sequence);
}

void listenAndRespond() {
    const uint32_t startedAt = millis();

    while (static_cast<uint32_t>(millis() - startedAt) < REQUEST_LISTEN_MS) {
        if (IrReceiver.decode()) {
            const bool isRc5 = (IrReceiver.decodedIRData.protocol == RC5);
            uint8_t operation = 0;
            uint8_t sequence = 0;
            const bool validRequest = isRc5 && decodeRequest(operation, sequence);
            IrReceiver.resume();

            if (validRequest) {
                // A node with a fast oscillator may decode the first frame;
                // this guard lets the master finish its scheduled repeat frame
                // before the node starts transmitting its response.
                delay(REQUEST_REPLY_GUARD_MS);
                const uint16_t value = (operation == BmsIr::OP_VOLTAGE_MV)
                                           ? readVccMillivolts()
                                           : readInternalTemperatureAdc();
                sendMeasurement(operation, sequence, value);
                return;
            }

            if (isRc5) {
                // Every node sees the optical broadcast and wakes. Once an
                // RC5 frame has been decoded, nodes not addressed by it go
                // straight back to power-down instead of waiting out the
                // entire request window. The repeat may wake them once more.
                return;
            }
        }
    }
}

} // namespace

void setup() {
    IrReceiver.begin(IR_RX_PIN, 0xFF, false);
    // IRremote configures the pin as INPUT; enable the internal pull-up again
    // for a defined idle HIGH level during power-down wake monitoring.
    pinMode(IR_RX_PIN, INPUT_PULLUP);
    IrSender.begin(IR_TX_PIN, 0xFF);
}

void loop() {
    listenAndRespond();
    enterPowerDown();
}
