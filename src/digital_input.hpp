// digital_input.hpp — digital input without debouncing: reports level changes.
//
// For clean signals (a logic output of another board, a sensor with a comparator).
// For mechanical contacts (button, reed switch) use debounce_button.hpp.
//
// The state machine does not read the pin: the application reads it and sends
// SampleEv. This makes the module testable on a PC.
//
// Reports (to the application queue):
//   HighEv — the level became high;
//   LowEv  — the level became low.
// The first SampleEv after start also produces an event, so the application
// learns the initial level.
//
// Usage:
//
//   enum class InputId : uint8_t { Door, Ready, Count };
//
//   using AppEvent = std::variant<din::HighEv<InputId>, din::LowEv<InputId>, ...>;
//   using AppQueue = fsm::EventQueue<AppEvent, 32>;
//   using Input    = din::DigitalInput<AppQueue, InputId>;
//
//   Input inputs[] = {
//       //  id              name     pin  mode          out
//       {InputId::Door,  "door",   5,   INPUT_PULLUP, queue},
//       {InputId::Ready, "ready",  6,   INPUT,        queue},
//   };
//   for (Input& in : inputs) { pinMode(in.pin, in.mode); fsm::start(in); }
//
//   // main loop
//   for (Input& in : inputs) {
//       fsm::dispatch(in, din::SampleEv{digitalRead(in.pin) == HIGH});
//   }
//
//   void route(App&, const din::HighEv<InputId>& e) { switch (e.from.id) { ... } }
//
//   UnknownSt ── SampleEv: high ──▶ HighSt   (on enter: sends HighEv)
//       │                            ▲   │
//       │                  SampleEv: │   │ SampleEv:
//       │                    high    │   │ low
//       │                            │   ▼
//       └──── SampleEv: low ──────▶ LowSt    (on enter: sends LowEv)
//
//   Same level as the current one (LowSt + low): no change and no event.

#pragma once

#include <cstdint>
#include <variant>
#include "fsm/fsm_free.hpp"
#include "fsm/fsm_event_queue.hpp"   // fsm::push

namespace din {

using fsm::IgnoreSt;
using fsm::OneOf;
using fsm::Origin;

// ===================== What the input reports =====================
// Id — the application's input id type (usually an enum class).
template<class Id>
struct HighEv {
    static constexpr const char* name = "HighEv";
    Origin<Id> from;
};

template<class Id>
struct LowEv {
    static constexpr const char* name = "LowEv";
    Origin<Id> from;
};

// ===================== What the input receives =====================
// The level read from the pin
struct SampleEv {
    static constexpr const char* name = "SampleEv";
    bool high;
};

// ===================== States =====================
struct UnknownSt { static constexpr const char* name = "UnknownSt"; };   // not read yet
struct LowSt     { static constexpr const char* name = "LowSt"; };
struct HighSt    { static constexpr const char* name = "HighSt"; };

// ===================== Data of one input =====================
// Queue — the application's queue type (must accept HighEv<Id> and LowEv<Id>).
// Id    — the application's input id type.
template<class Queue, class Id>
struct DigitalInput {
    using State = std::variant<UnknownSt, LowSt, HighSt>;
    using Next  = std::variant<IgnoreSt, LowSt, HighSt>;
    using Event = std::variant<SampleEv>;

    Id          id;             // name for code
    const char* name;           // name for humans, used in logs
    uint8_t     pin;            // where it is connected; read by the application
    uint8_t     mode;           // INPUT / INPUT_PULLUP / INPUT_PULLDOWN
    Queue&      out;            // shared application queue
    State current_state = UnknownSt{};
};

// ===================== Transitions =====================
// One transition for all states: only the level decides where to go.
// If the level is the same (LowSt -> LowSt), the type does not change, so
// on_enter is not called and no event is sent.
template<class Q, class Id, class S>
OneOf<LowSt, HighSt> on(DigitalInput<Q, Id>&, const S&, const SampleEv& e) {
    if (e.high) return HighSt{};
    return LowSt{};
}

// ===================== Entering a state is the level change =====================
template<class Q, class Id>
void on_enter(DigitalInput<Q, Id>&, const UnknownSt&) {}

template<class Q, class Id>
void on_enter(DigitalInput<Q, Id>& in, const HighSt&) {
    fsm::push(in.out, HighEv<Id>{{in.id, in.name}});
}

template<class Q, class Id>
void on_enter(DigitalInput<Q, Id>& in, const LowSt&) {
    fsm::push(in.out, LowEv<Id>{{in.id, in.name}});
}

template<class Q, class Id, class S> void on_exit(DigitalInput<Q, Id>&, const S&) {}

}  // namespace din