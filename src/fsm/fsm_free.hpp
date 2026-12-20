// fsm_free.hpp — shared mechanics for class-free state machines: start and dispatch.
//
// A state machine is a plain struct with data; its logic is free functions next to it:
//
//   namespace light {
//       struct Light {
//           using State = std::variant<OffSt, RedSt, GreenSt>;
//           using Next  = std::variant<fsm::IgnoreSt, OffSt, RedSt, GreenSt>;
//           using Event = std::variant<StartEv, NextEv, StopEv>;
//
//           Hw& hw;
//           State current_state = OffSt{};
//       };
//
//       RedSt on(Light&, const OffSt&, const StartEv&) { return {}; }
//       void  on_enter(Light& l, const RedSt&) { ... }
//       ...
//   }
//
//   light::Light l{hw};
//   fsm::start(l);
//   fsm::dispatch(l, light::StartEv{});
//
// Names for debugging: in every state and event put
//   static constexpr const char* name = "RedSt";
// then fsm::state_name(l) and fsm::event_name(e) return them.
// If you do not call these functions, name is not needed.
//
// ============================================================================
// HOW dispatch FINDS on / on_enter / on_exit
// ============================================================================
//
// dispatch is declared here, before the state machine's functions, so ordinary
// lookup does not see them. ADL (argument-dependent lookup) does the job: the
// function is also searched for in the namespaces where the argument types are
// declared. The first argument is light::Light&, so on(...) is looked up in
// namespace light.
//
// Hence the rule: the state machine struct, its states, its events and all
// on / on_enter / on_exit functions live in ONE namespace.
//
// Python: as if dispatch did `getattr(module_of(type(m)), "on")(m, s, e)`.

#pragma once

#include <type_traits>
#include <variant>
#include "ulog.h"

namespace fsm {

constexpr const char * FSM_TOPIC = "fsm";

struct IgnoreSt {};   // "the event was ignored"

// Return type of on when several results are possible: the exact list of them:
//   fsm::OneOf<IgnoreSt, PressingSt> on(Button&, const ReleasedSt&, const SampleEv&)
// It is a plain std::variant, only with a name that reads well in a signature.
// Returning a state that is not in the list is a compile error.
template<class... States>
using OneOf = std::variant<States...>;

// Where an event came from: who sent it (button, sensor, ...). Stored in the event
// as the field from, so the sender's data does not mix with the event's own fields:
//   struct PressEv { static constexpr const char* name = "PressEv"; Origin<Id> from; };
//   e.from.id, e.from.name
// Id — the application's sender id type (usually an enum class).
template<class Id>
struct Origin {
    Id id;                      // who, for logic
    const char* name;           // its name, for logs
};

namespace detail {

// ============================================================================
// State machine steps. Each has exactly one std::visit: it extracts the concrete
// type from the variant and calls the function for that type. The function name
// says WHAT is done; how it is done is the single line inside.
// ============================================================================

// Call on_enter for the current state.
// Python: on_enter(m, m.current_state)
template<class M>
void enter_current_state(M& m) {
    std::visit([&](const auto& s) { on_enter(m, s); }, m.current_state);
}

// Call on_exit for the current state.
// Python: on_exit(m, m.current_state)
template<class M>
void exit_current_state(M& m) {
    std::visit([&](const auto& s) { on_exit(m, s); }, m.current_state);
}

// Convert the result of on to the common Next type.
//   concrete state (RedSt)            — wrapped automatically;
//   list (OneOf<IgnoreSt, RedSt>)     — take out what is inside and wrap it.
// Python: the result is already just an object, nothing to convert.
template<class Next, class T>
Next to_next(const T& result) { return result; }

template<class Next, class... Ts>
Next to_next(const std::variant<Ts...>& result) {
    return std::visit([](const auto& s) -> Next { return s; }, result);
}

// Find and run on for the pair (current state, event).
// Python: return on(m, m.current_state, ev)
//
// The on functions return different types (RedSt, OneOf<...>, IgnoreSt); to_next
// brings them to a single Next, because visit must return one type.
template<class M>
typename M::Next find_transition(M& m, const typename M::Event& ev) {
    using Next = typename M::Next;
    return std::visit(
        [&](const auto& s, const auto& e) -> Next { return to_next<Next>(on(m, s, e)); },
        m.current_state, ev);
}

// ---- apply the result of on: separately for IgnoreSt and for a state ----

// IgnoreSt: the event was ignored
template<class M>
bool apply(M&, const IgnoreSt&) { return false; }

// New state S
template<class M, class S>
bool apply(M& m, const S& next_state) {
    if (std::holds_alternative<S>(m.current_state)) {          // same state: no hooks
        m.current_state = next_state;
        return true;
    }
    exit_current_state(m);
    m.current_state = next_state;
    on_enter(m, next_state);                           // the type is known (S), no visit needed
    return true;
}

// Unpack the result of on (IgnoreSt or a state) and apply it.
// Python: return apply(m, next_state)
template<class M>
bool apply_transition(M& m, const typename M::Next& next_state) {
    return std::visit([&](const auto& s) { return apply(m, s); }, next_state);
}

}  // namespace detail

// ============================================================================
// What the user calls
// ============================================================================

// Enter the initial state
template<class M>
void start(M& m) {
    detail::enter_current_state(m);
}

// true: the event was handled, false: it was ignored.
//
// `const typename M::Event&`: the event type is taken from the state machine, so
// you can pass just StartEv{}: it is wrapped into the event variant automatically.
template<class M>
bool dispatch(M& m, const typename M::Event& ev) {
    auto next_state = detail::find_transition(m, ev);
    return detail::apply_transition(m, next_state);
}

// Name of the current state.  Python: type(m.current_state).name
template<class M>
const char* state_name(const M& m) {
    return std::visit([](const auto& s) { return std::decay_t<decltype(s)>::name; }, m.current_state);
}

// Name of an event (a variant of events).  Python: type(e).name
template<class... Es>
const char* event_name(const std::variant<Es...>& e) {
    return std::visit([](const auto& ev) { return std::decay_t<decltype(ev)>::name; }, e);
}

}  // namespace fsm