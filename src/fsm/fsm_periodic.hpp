// fsm_periodic.hpp — schedule for regular actions in the main loop.
//
//   fsm::Periodic buttons_poll{1};     // every 1 ms
//   fsm::Periodic adc_poll{50};        // every 50 ms
//
//   while (true) {
//       uint32_t now = millis();
//       if (buttons_poll.due(now)) { ... }
//       if (adc_poll.due(now))     { ... }
//   }
//
// Python:
//     if now >= next: next += period; do_it()

#pragma once

#include <cstdint>

namespace fsm {

struct Periodic {
    uint32_t period_ms;
    uint32_t next_ms = 0;     // when to run next (0: immediately)

    // true: it is time to run.
    //
    // next_ms advances by one period instead of becoming "now + period": if this
    // call is late, the next one is not shifted with it, so the schedule does not
    // drift. Missed periods are caught up: due() returns true once for each.
    //
    // Comparing through int32_t(now - next) stays correct even when the uint32_t
    // millisecond counter overflows (after ~49 days of uptime).
    bool due(uint32_t now_ms) {
        if (int32_t(now_ms - next_ms) < 0) return false;
        next_ms += period_ms;
        return true;
    }
};

}  // namespace fsm