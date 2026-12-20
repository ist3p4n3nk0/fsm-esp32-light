// blinker.hpp — blinker: toggles an output using the on_ms / off_ms intervals.
//
// The state machine only tracks time. The current phase is in BlinkSt (field on).
// pin is where the output is connected; the state machine never touches it, the
// application writes it.
// on_ms / off_ms are the blinker's configuration; they can be changed at any time
// and take effect from the next toggle.
// off_ms = 0 means there is no "off" phase: the output stays on continuously.
// duration_ms is how long to blink after BlinkOnEv before stopping automatically
// (0: until stopped by BlinkOffEv). It is read when BlinkOnEv arrives.
// It sends no events: route knows who starts or stops it and why.
//
// Each blinker is a separate Blinker instance:
//   id    — name for code (the application's enum class), checked by the compiler;
//   name  — name for humans, used only in logs;
//   pin, on_ms, off_ms, duration_ms — configuration.
//
// Usage:
//
//   enum class BlinkerId : uint8_t { Status, Alarm, Count };
//   using Blinker = blink::Blinker<BlinkerId>;
//
//   Blinker blinkers[] = {
//       //  id                 name      pin  on_ms  off_ms  duration_ms
//       {BlinkerId::Status, "status",   2,   200,   800},          // until stopped
//       {BlinkerId::Alarm,  "alarm",    4,   100,   100,    5000}, // 5 s, then stop
//   };
//   for (Blinker& b : blinkers) { pinMode(b.pin, OUTPUT); fsm::start(b); }
//
//   fsm::dispatch(b, blink::BlinkOnEv{millis()});   // start, or restart if already blinking
//   fsm::dispatch(b, blink::BlinkOffEv{});          // stop; false: was already off
//
//   // main loop
//   for (Blinker& b : blinkers) {
//       fsm::dispatch(b, blink::TickEv{now});
//       const auto* s = std::get_if<blink::BlinkSt>(&b.current_state);   // blinking?
//       digitalWrite(b.pin, s && s->on ? HIGH : LOW);                    // and in the "on" phase
//   }
//
//              BlinkOnEv
//   OffSt ─────────────────▶ BlinkSt ──┐ TickEv: time to toggle on;
//     ▲                        │  ▲    │ BlinkOnEv: restart
//     │  BlinkOffEv, or TickEv │  └────┘
//     │  after duration_ms     │
//     └────────────────────────┘
//
//   BlinkOnEv while already blinking: restarts the phase and the duration
//   (dispatch returns true).
//   BlinkOffEv while already off: ignored (dispatch returns false).

#pragma once

#include <cstdint>
#include <variant>
#include "fsm/fsm_free.hpp"

namespace blink {

using fsm::IgnoreSt;
using fsm::OneOf;

// ===================== Events =====================
struct BlinkOnEv {
    static constexpr const char* name = "BlinkOnEv";
    uint32_t now_ms;            // when to start: the "on" phase begins here and lasts on_ms
};

struct BlinkOffEv {
    static constexpr const char* name = "BlinkOffEv";
};

// Passage of time, so the blinker knows when to toggle
struct TickEv {
    static constexpr const char* name = "TickEv";
    uint32_t now_ms;
};

// ===================== States =====================
struct OffSt { static constexpr const char* name = "OffSt"; };

// Only what changes while blinking; the intervals are in Blinker
struct BlinkSt {
    static constexpr const char* name = "BlinkSt";
    uint32_t next_ms;           // when to toggle next
    bool     on;                // current phase: true is "on"
    uint32_t stop_ms;           // when to stop (if duration_ms != 0)
};

// ===================== Data of one blinker =====================
// Id — the application's blinker id type (usually an enum class).
template<class Id>
struct Blinker {
    using State = std::variant<OffSt, BlinkSt>;
    using Next  = std::variant<IgnoreSt, OffSt, BlinkSt>;
    using Event = std::variant<BlinkOnEv, BlinkOffEv, TickEv>;

    Id          id;             // name for code
    const char* name;           // name for humans, used in logs
    uint8_t     pin;            // where it is connected; written by the application
    uint32_t    on_ms;          // length of the "on" phase
    uint32_t    off_ms;         // length of the "off" phase; 0: stays on continuously
    uint32_t    duration_ms = 0;// how long to blink; 0: until stopped
    State current_state = OffSt{};
};

// ===================== Transitions =====================
// Every function starts with `template<class Id>` because Blinker has a parameter
// (the id type). The function bodies do not depend on it.

// Start blinking; if already blinking, start over ("on" phase, new duration)
template<class Id, class S>
BlinkSt on(Blinker<Id>& b, const S&, const BlinkOnEv& e) {
    return BlinkSt{e.now_ms + b.on_ms, true, e.now_ms + b.duration_ms};
}

// Stop
template<class Id>
OffSt on(Blinker<Id>&, const BlinkSt&, const BlinkOffEv&) { return {}; }

// Stop when already off: change nothing (dispatch returns false)
template<class Id>
IgnoreSt on(Blinker<Id>&, const OffSt&, const BlinkOffEv&) { return {}; }

// Time passes while the blinker is off: nothing to do
template<class Id>
IgnoreSt on(Blinker<Id>&, const OffSt&, const TickEv&) { return {}; }

// Blinking: stop when the duration is over; toggle when it is time.
// Without an "off" phase, stay on.
template<class Id>
OneOf<IgnoreSt, OffSt, BlinkSt>
on(Blinker<Id>& b, const BlinkSt& s, const TickEv& e) {
    if (b.duration_ms && int32_t(e.now_ms - s.stop_ms) >= 0) return OffSt{};   // duration is over

    if (b.off_ms == 0) return IgnoreSt{}; // no OFF phase

    if (int32_t(e.now_ms - s.next_ms) < 0) return IgnoreSt{};   // not yet (safe across millis overflow)

    BlinkSt next = s;
    next.on = !s.on;
    next.next_ms += next.on ? b.on_ms : b.off_ms;               // from the scheduled time, so no drift
    return next;
}

// ===================== Enter / exit: not needed for the blinker =====================
template<class Id, class S> void on_enter(Blinker<Id>&, const S&) {}
template<class Id, class S> void on_exit (Blinker<Id>&, const S&) {}

}  // namespace blink