// analog_input.hpp — analog input: moving average of the pin voltage,
// reported every report_ms.
//
// The module only measures: it sends the average millivolts at the pin. What
// they mean (voltage behind a divider, light from a photoresistor, potentiometer
// position) is worked out by the application in route.
//
// A simple state machine, for consistency with the other modules:
//   FillingSt — the buffer is not full yet, the average is unreliable, send nothing;
//   ReadySt   — the buffer is full, send AnInValueEv every report_ms.
//
// The module does not read the pin: the application reads it (analogReadMilliVolts,
// which uses the factory ADC calibration) and sends SampleEv. This makes the
// module testable on a PC.
//
// Usage:
//
//   enum class AnalogId : uint8_t { Battery, Count };
//
//   using AppEvent = std::variant<ain::AnInValueEv<AnalogId>, ...>;
//   using AppQueue = fsm::EventQueue<AppEvent, 32>;
//   using Analog   = ain::AnalogInput<AppQueue, AnalogId, 16>;   // average of 16 samples
//
//   Analog analogs[] = {
//       //  id                  name       pin  out    report_ms
//       {AnalogId::Battery, "battery",   1,   queue, 1000},
//   };
//   for (Analog& a : analogs) fsm::start(a);
//
//   // main loop, e.g. every 10 ms via fsm::Periodic
//   for (Analog& a : analogs) {
//       fsm::dispatch(a, ain::SampleEv{int32_t(analogReadMilliVolts(a.pin)), now});
//   }
//
//   void route(App&, const ain::AnInValueEv<AnalogId>& e) {
//       switch (e.from.id) {
//           case AnalogId::Battery: {
//               float vin = e.pin_mv / 1000.0f * (100000 + 33000) / 33000;   // divider
//               ...
//           }
//       }
//   }
//
//               SampleEv: buffer is full
//   FillingSt ────────────────────────────▶ ReadySt ──┐ SampleEv: time to report,
//   (sends the first AnInValueEv right away)    ▲     │ sends AnInValueEv
//                                               └─────┘
//
// On the ESP32-S3 use ADC1 pins (GPIO1..10): ADC2 conflicts with WiFi.
// The calibrated ADC range is up to about 3.1 V at the pin.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <variant>
#include "fsm/fsm_free.hpp"
#include "fsm/fsm_event_queue.hpp"   // fsm::push

namespace ain {

using fsm::OneOf;
using fsm::Origin;

// ===================== What the input reports =====================
// Id — the application's input id type (usually an enum class).
template<class Id>
struct AnInValueEv {
    static constexpr const char* name = "AnInValueEv";
    Origin<Id> from;
    float      pin_mv;          // average voltage at the pin, mV
};

// ===================== What the input receives =====================
// One sample
struct SampleEv {
    static constexpr const char* name = "SampleEv";
    int32_t pin_mv;            // mV at the pin, from analogReadMilliVolts
    uint32_t now_ms;
};

// ===================== States =====================
struct FillingSt { static constexpr const char* name = "FillingSt"; };

struct ReadySt {
    static constexpr const char* name = "ReadySt";
    uint32_t next_report_ms;    // when to send the next AnInValueEv
};

// ===================== Data of one input =====================
// Queue — the application's queue type (must accept AnInValueEv<Id>).
// Id    — the application's input id type.
// N     — how many recent samples to average.
template<class Queue, class Id, std::size_t N>
struct AnalogInput {
    using State = std::variant<FillingSt, ReadySt>;
    using Next  = std::variant<FillingSt, ReadySt>;
    using Event = std::variant<SampleEv>;

    // --- configuration ---
    Id          id;             // name for code
    const char* name;           // name for humans, used in logs
    uint8_t     pin;            // where it is connected; read by the application
    Queue&      out;            // shared application queue

    uint32_t    report_ms;      // how often to send AnInValueEv

    // --- sample buffer: modified only by the state machine ---
    std::array<uint16_t, N> samples{};   // last N samples, mV at the pin
    std::size_t pos   = 0;      // where to write the next one
    std::size_t count = 0;      // how many are stored (up to N)
    uint32_t    sum   = 0;      // sum of the stored samples

    State current_state = FillingSt{};
};

// ===================== Helpers =====================
namespace detail {

// Add a sample to the buffer; the oldest one drops out
template<class Q, class Id, std::size_t N>
void add_sample(AnalogInput<Q, Id, N>& a, uint16_t pin_mv) {
    if (a.count == N) {
        a.sum -= a.samples[a.pos];
    } else {
        ++a.count;
    }
    a.samples[a.pos] = pin_mv;
    a.sum += pin_mv;
    a.pos = (a.pos + 1) % N;
}

// Send the average
template<class Q, class Id, std::size_t N>
void report(AnalogInput<Q, Id, N>& a) {
    float average_mv = float(a.sum) / float(a.count);
    fsm::push(a.out, AnInValueEv<Id>{{a.id, a.name}, average_mv});
}

}  // namespace detail

// ===================== Transitions =====================

// Fill the buffer; once full, report the first value and go to ReadySt
template<class Q, class Id, std::size_t N>
OneOf<FillingSt, ReadySt>
on(AnalogInput<Q, Id, N>& a, const FillingSt& s, const SampleEv& e) {
    detail::add_sample(a, e.pin_mv);
    if (a.count < N) return s;

    detail::report(a);
    return ReadySt{e.now_ms + a.report_ms};
}

// Buffer is full: add the sample; when it is time, send the average
template<class Q, class Id, std::size_t N>
ReadySt on(AnalogInput<Q, Id, N>& a, const ReadySt& s, const SampleEv& e) {
    detail::add_sample(a, e.pin_mv);
    if (int32_t(e.now_ms - s.next_report_ms) < 0) return s;   // not yet

    detail::report(a);
    return ReadySt{s.next_report_ms + a.report_ms};          // from the scheduled time, so no drift
}

// ===================== Enter / exit: not needed =====================
template<class Q, class Id, std::size_t N, class S> void on_enter(AnalogInput<Q, Id, N>&, const S&) {}
template<class Q, class Id, std::size_t N, class S> void on_exit (AnalogInput<Q, Id, N>&, const S&) {}

}  // namespace ain