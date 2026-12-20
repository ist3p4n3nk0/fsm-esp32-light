// fsm_event_queue.hpp — event queue and delivery of events to state machines.
//
//   using AppEvent = std::variant<ButtonRawEv, ClickEv, ...>;   // all events
//   using AppQueue = fsm::EventQueue<AppEvent, 32>;
//
//   // routes: one function per event type
//   void route(App& app, const ClickEv& e) { fsm::dispatch(app.lamps, e); }
//   ...
//
//   fsm::push(app.queue, ClickEv{});   // enqueue
//   fsm::drain(app.queue, app);        // deliver queued events
//
// ============================================================================
// HOW drain FINDS route
// ============================================================================
//
// The same way dispatch finds on: through ADL. route is looked up in the namespace
// of the App type (and of the event types). So route(App&, ...) must live in the
// same namespace as struct App.
//
// Python:
//     while queue:
//         route(app, queue.popleft())
//
// ============================================================================
// INTERRUPTS
// ============================================================================
//
// This queue is for the main loop: push and pop run in the same thread of execution.
// Calling push from an ISR would need a version with std::atomic counters.

#pragma once

#include <array>
#include <cstdint>
#include <cstddef>
#include <optional>
#include <variant>

namespace fsm {

// ===================== Fixed-size queue, no heap =====================
// Ring buffer: a plain struct with data plus free functions push/pop, like the
// state machines. Python: collections.deque, except that push does not evict old
// items but returns false when there is no room.
//
// Change head and size only through push/pop: they depend on each other.
template<class Event, std::size_t N>
struct EventQueue {
    using value_type = Event;

    std::array<Event, N> buf{};
    std::size_t head = 0;   // where to read from
    std::size_t size = 0;   // how many are stored

    // Diagnostics, read only:
    std::size_t peak    = 0;   // most events ever stored at once, helps to choose N
    uint32_t    dropped = 0;   // how many events were lost to overflow
};

// Append an event. false: the queue is full and the event is lost
// (dropped is incremented, so the loss is visible even if the result is not checked).
// Python: q.append(e)
template<class Event, std::size_t N, class E>
bool push(EventQueue<Event, N>& q, const E& e) {
    if (q.size == N) {
        ++q.dropped;
        return false;
    }
    q.buf[(q.head + q.size) % N] = e;     // E (e.g. ClickEv) is wrapped into Event automatically
    ++q.size;
    if (q.size > q.peak) q.peak = q.size;
    return true;
}

// Take the first event, or nullopt if the queue is empty.
// Python: q.popleft() if q else None
template<class Event, std::size_t N>
std::optional<Event> pop(EventQueue<Event, N>& q) {
    if (q.size == 0) return std::nullopt;
    Event e = q.buf[q.head];
    q.head = (q.head + 1) % N;
    --q.size;
    return e;
}

template<class Event, std::size_t N>
bool empty(const EventQueue<Event, N>& q) { return q.size == 0; }

namespace detail {

// Pass one event from the queue to route: extract the concrete type from the
// variant and call route for that type.
// Python: route(app, event)
template<class App, class Event>
void route_one(App& app, const Event& e) {
    std::visit([&](const auto& ev) { route(app, ev); }, e);
}

}  // namespace detail

// ===================== Deliver events from the queue =====================
// State machines may add new events during processing; drain picks those up too.
// Each event is processed to completion before the next one starts
// (run-to-completion).
//
// But no more than max_events per call, so that a chain of events that generate
// each other (route for A sends B, route for B sends A) does not hang loop(). The
// rest stay in the queue until the next call. The default limit is the queue size:
// normal operation never has that many at once.
//
// Returns how many events were processed.
template<class Event, std::size_t N, class App>
std::size_t drain(EventQueue<Event, N>& queue, App& app, std::size_t max_events = N) {
    std::size_t done = 0;
    while (done < max_events) {
        auto e = pop(queue);
        if (!e) break;
        detail::route_one(app, *e);
        ++done;
    }
    return done;
}

}  // namespace fsm