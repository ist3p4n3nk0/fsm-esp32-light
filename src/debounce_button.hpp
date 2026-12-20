// debounce_button.hpp — debounced button. One state machine, any number of buttons.
//
// The button does not count samples, it MEASURES TIME: a new level is accepted
// once it has held for stable_ms milliseconds in a row. The time comes with every
// event (PinSampleEv::now_ms) and is set by whoever reads the pin, so the logic
// does not depend on the polling rate.
//
// Each button is a separate Button instance:
//   id    — name for code (the application's enum class), checked by the compiler;
//   name  — name for humans, used only in logs;
//   pin   — where the button is physically connected. The main loop reads the pin,
//           not the state machine, so the state machine does not depend on Arduino
//           and can be tested on a PC.
//
// Usage in an application:
//
//   enum class ButtonId : uint8_t { Start, Stop };
//
//   using AppEvent = std::variant<btn::PressEv<ButtonId>, btn::ReleaseEv<ButtonId>, ...>;
//   using AppQueue = fsm::EventQueue<AppEvent, 32>;
//   using Button   = btn::Button<AppQueue, ButtonId>;
//
//   Button buttons[] = {
//       {ButtonId::Start, "start", 21, queue},
//       {ButtonId::Stop,  "stop",  46, queue, 10},     // stable_ms = 10
//   };
//
//   // main loop
//   fsm::dispatch(b, btn::PinSampleEv{digitalRead(b.pin) == LOW, millis()});
//
// Level 1 = pressed, 0 = released:
//
//   ReleasedSt  ── level 1 ──────────────────▶ PressingSt
//   PressingSt  ── level 0 (bounce) ─────────▶ ReleasedSt
//   PressingSt  ── 1 held for stable_ms ─────▶ PressedSt    (sends PressEv)
//   PressedSt   ── level 0 ──────────────────▶ ReleasingSt
//   ReleasingSt ── level 1 (bounce) ─────────▶ PressedSt
//   ReleasingSt ── 0 held for stable_ms ─────▶ ReleasedSt   (sends ReleaseEv)

#pragma once

#include <cstdint>
#include <variant>
#include "fsm/fsm_free.hpp"
#include "fsm/fsm_event_queue.hpp"   // fsm::push

namespace btn {

using fsm::IgnoreSt;
using fsm::OneOf;
using fsm::Origin;

// ===================== What the button reports =====================
template<class Id>
struct PressEv {
    static constexpr const char* name = "PressEv";
    Origin<Id> from;
};

template<class Id>
struct ReleaseEv {
    static constexpr const char* name = "ReleaseEv";
    Origin<Id> from;
};

// ===================== States =====================
// PressingSt and ReleasingSt remember WHEN the new level started.
struct ReleasedSt  { static constexpr const char* name = "ReleasedSt"; };
struct PressingSt  { static constexpr const char* name = "PressingSt";  uint32_t since_ms = 0; };
struct PressedSt   { static constexpr const char* name = "PressedSt"; };
struct ReleasingSt { static constexpr const char* name = "ReleasingSt"; uint32_t since_ms = 0; };

// ===================== Event: pin sample together with its time =====================
struct PinSampleEv {
    static constexpr const char* name = "PinSampleEv";
    bool pressed;
    uint32_t now_ms;            // when it was read
};

// ===================== Data of one button =====================
// Queue — the application's queue type (must accept PressEv<Id> and ReleaseEv<Id>).
// Id    — the application's button id type.
template<class Queue, class Id>
struct Button {
    using State = std::variant<ReleasedSt, PressingSt, PressedSt, ReleasingSt>;
    using Next  = std::variant<IgnoreSt, ReleasedSt, PressingSt, PressedSt, ReleasingSt>;
    using Event = std::variant<PinSampleEv>;

    Id          id;                 // name for code
    const char* name;               // name for humans
    uint8_t     pin;                // where the button is physically connected
    Queue&      out;                // shared application queue
    uint16_t    stable_ms = 5;      // how many milliseconds the level must hold
    State current_state = ReleasedSt{};
};

// ===================== Transitions =====================
// Every function starts with `template<class Q, class Id>` because Button has two
// parameters (queue type and id type). The function bodies do not depend on them.

template<class Q, class Id>
OneOf<IgnoreSt, PressingSt>
on(Button<Q, Id>&, const ReleasedSt&, const PinSampleEv& e) {
    if (!e.pressed) return IgnoreSt{};
    return PressingSt{e.now_ms};                                // remember the start
}

template<class Q, class Id>
OneOf<ReleasedSt, PressingSt, PressedSt>
on(Button<Q, Id>& b, const PressingSt& s, const PinSampleEv& e) {
    if (!e.pressed) return ReleasedSt{};                        // bounce
    if (e.now_ms - s.since_ms < b.stable_ms) return s;          // still waiting
    fsm::push(b.out, PressEv<Id>{{b.id, b.name}});          // a real press
    return PressedSt{};
}

template<class Q, class Id>
OneOf<IgnoreSt, ReleasingSt>
on(Button<Q, Id>&, const PressedSt&, const PinSampleEv& e) {
    if (e.pressed) return IgnoreSt{};
    return ReleasingSt{e.now_ms};
}

template<class Q, class Id>
OneOf<PressedSt, ReleasingSt, ReleasedSt>
on(Button<Q, Id>& b, const ReleasingSt& s, const PinSampleEv& e) {
    if (e.pressed) return PressedSt{};                          // bounce
    if (e.now_ms - s.since_ms < b.stable_ms) return s;          // still waiting
    fsm::push(b.out, ReleaseEv<Id>{{b.id, b.name}});        // a real release
    return ReleasedSt{};
}

template<class Q, class Id, class S> void on_enter(Button<Q, Id>&, const S&) {}
template<class Q, class Id, class S> void on_exit (Button<Q, Id>&, const S&) {}

}  // namespace btn