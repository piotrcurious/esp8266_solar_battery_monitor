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
// then sends exactly one complete RC5 request. The listen window includes the
// expected pilot-to-request delay plus margin for receiver startup variation.
constexpr uint32_t REQUEST_LISTEN_MS = 400;
constexpr uint16_t RESPONSE_TURNAROUND_MS = 15;
constexpr uint32_t RX_IDLE_QUALIFY_US = 2000UL;
constexpr uint32_t RX_IDLE_TIMEOUT_US = 15000UL;
constexpr uint8_t ADC_SAMPLE_COUNT = 8;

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

    power_all_enable();
    ADCSRA = savedAdcsra;
    restartReceiverAfterWake();
}

bool decodeRequest(uint8_t &operation, uint8_t &sequence) {
    if (IrReceiver.decodedIRData.protocol != RC5 ||
        IrReceiver.decodedIRData.address != NODE_ID) {
        return false;
    }

    const uint8_t receivedToggle =
        (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_TOGGLE_BIT) ? 1U : 0U;

    // Sequence bit 3 is carried in the RC5 toggle bit; the shared decoder
    // reconstructs the complete four-bit transaction sequence.
    return BmsIr::decodeRequest(IrReceiver.decodedIRData.command,
                                receivedToggle, operation, sequence);
}

void listenAndRespond() {
    const uint32_t startedAt = static_cast<uint32_t>(millis());
    uint32_t lastResponseFrameAt = 0;
    bool drainingResponsePacket = false;

    while (static_cast<uint32_t>(millis() - startedAt) < REQUEST_LISTEN_MS) {
        if (IrReceiver.decode()) {
            const bool isRc5 = (IrReceiver.decodedIRData.protocol == RC5);
            const uint8_t command = IrReceiver.decodedIRData.command;
            uint8_t operation = 0;
            uint8_t sequence = 0;
            const bool validRequest = isRc5 && decodeRequest(operation, sequence);
            IrReceiver.resume();

            if (validRequest) {
                // The master sends one complete RC5 request after the pilot
                // and startup interval. Stop the 50 us receive sampler before
                // ADC work; this also leaves the transmitter free to use its
                // timer without concurrent receiver activity.
                IrReceiver.stop();
                delay(RESPONSE_TURNAROUND_MS);
                const uint16_t value = (operation == BmsIr::OP_VOLTAGE_MV)
                                           ? readVccMillivolts()
                                           : readInternalTemperatureAdc();
                sendMeasurement(operation, sequence, value);
                return;
            }

            if (isRc5) {
                if ((command & 0x30U) == 0x30U) {
                    // Request-class frame for another node. The master sends
                    // exactly one request frame per pilot, so this node can
                    // safely return to power-down immediately.
                    return;
                }

                // Response classes are 00, 01 and 10. Every sleeping node can
                // see them on this shared optical channel. Remain awake across
                // the three-frame response packet so later frames do not cause
                // repeated power-down / wake-up cycles.
                drainingResponsePacket = true;
                lastResponseFrameAt = static_cast<uint32_t>(millis());
            }
        }

        if (drainingResponsePacket &&
            static_cast<uint32_t>(static_cast<uint32_t>(millis())
                                  - lastResponseFrameAt) >= BmsIr::RESPONSE_FRAME_QUIET_MS) {
            return;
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
