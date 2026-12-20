#include <Arduino.h>
#include <variant>
#include "fsm/fsm_event_queue.hpp"
#include "fsm/fsm_free.hpp"
#include "fsm/fsm_periodic.hpp"
#include "debounce_button.hpp"
#include "blinker.hpp"
#include "digital_input.hpp"
#include "analog_input.hpp"
#include "ulog.h"
#include "utils.hpp"

enum class ButtonId : uint8_t { ExternalBtn, InternalBtn, Count  };
enum class BlinkerId : uint8_t { RedLedBlinker, GreenLedBlinker, LightLedBlinker, Count  };
enum class DigitalInputId : uint8_t { AlertInput, Count  };
enum class AnalogInputId : uint8_t { LightSensorInput, Count  };

constexpr uint8_t EXTERNAL_BUTTON_PIN = 21;
constexpr uint8_t INTERNAL_BUTTON_PIN = 0;

constexpr uint8_t RED_LED_PIN = 4;
constexpr uint8_t GREEN_LED_PIN = 5;
constexpr uint8_t LIGHT_LED_PIN = 6;

constexpr uint8_t ALLERT_PIN = 13;
constexpr uint8_t LIGHT_SENSOR_PIN = 7;
constexpr uint8_t QUANTUM = 1;
constexpr uint8_t QUANTUM_ANALOG = 1;

constexpr uint32_t RED_LED_ON_PHASE_MS = 250;
constexpr uint32_t RED_LED_OFF_PHASE_MS = 250;
constexpr uint32_t RED_LED_BLINK_DURATION_MS = 5000;

constexpr uint32_t GREEN_LED_ON_PHASE_MS = 250;
constexpr uint32_t GREEN_LED_OFF_PHASE_MS = 250;
constexpr uint32_t GREEN_LED_BLINK_DURATION_MS = 0; // no limit

constexpr uint8_t RES = 12;
constexpr uint16_t ANALOG_INPUT_SAMPLES = 512;

constexpr uint8_t LIGHT_PERCENT_TRESHHOLD_DARK  = 30;   // below this it is dark
constexpr uint8_t LIGHT_PERCENT_TRESHHOLD_LIGHT = 35;   // above this it is bright

constexpr uint16_t INTERNAL_BUTTON_STABLE_MS  = 10;     // debounce time of the BOOT button

constexpr uint32_t LIGHT_SENSOR_REPORT_MS     = 2000;   // how often to report the light level
constexpr uint32_t LIGHT_LED_ON_PHASE_MS      = 0;      // off = 0: stays on continuously
constexpr uint32_t LIGHT_LED_OFF_PHASE_MS     = 0;
constexpr uint32_t LIGHT_LED_DURATION_MS      = 0;      // 0: until switched off

constexpr uint32_t SERIAL_BAUD      = 115200;
constexpr uint32_t MONITOR_WAIT_MS  = 5000;    // startup delay when WAIT_FOR_MONITOR is defined

constexpr size_t   LOG_LINE_SIZE    = 160;     // line buffer in log_to_serial
constexpr const char * ROUTE_TOPIC = "route";
constexpr const char * DISPATCH_TOPIC = "dispatch";
constexpr const char * MAIN_TOPIC = "main";

// ===================== Application queue =====================
using PressEv   = btn::PressEv<ButtonId>;
using ReleaseEv = btn::ReleaseEv<ButtonId>;
using HighEv   = din::HighEv<DigitalInputId>;
using LowEv    = din::LowEv<DigitalInputId>;
using AnInValueEv    = ain::AnInValueEv<AnalogInputId>;

using AppEvent = std::variant<PressEv, ReleaseEv, HighEv, LowEv, AnInValueEv>;
using AppQueue = fsm::EventQueue<AppEvent, 512>;

using Button = btn::Button<AppQueue, ButtonId>;
using Blinker = blink::Blinker<BlinkerId>;
using DigitalInput    = din::DigitalInput<AppQueue, DigitalInputId>;
using AnalogInput    = ain::AnalogInput<AppQueue, AnalogInputId, ANALOG_INPUT_SAMPLES>;

using utils::light_percent;
using utils::to_index;

// ===================== Application =====================
enum class MainLightLevel : uint8_t { Unknown, Dark, Bright };

struct AppConditions {
    uint8_t  in_signal_level = HIGH;  // current level of the signal input (assumed HIGH until the first event)
    MainLightLevel light_level      = MainLightLevel::Unknown;  // light level: unknown until the first report
};

struct App {
    AppConditions conditions;
    AppQueue queue;
    Button buttons[to_index(ButtonId::Count)]= {
        {ButtonId::ExternalBtn, "external_btn", EXTERNAL_BUTTON_PIN, queue},
        {ButtonId::InternalBtn, "internal_btn", INTERNAL_BUTTON_PIN, queue, INTERNAL_BUTTON_STABLE_MS},
    };
    Blinker blinkers[to_index(BlinkerId::Count)] = {
      {
        BlinkerId::RedLedBlinker,
        "red_led_blinker",
        RED_LED_PIN,
        RED_LED_ON_PHASE_MS,
        RED_LED_OFF_PHASE_MS,
        RED_LED_BLINK_DURATION_MS,
      },
      {
        BlinkerId::GreenLedBlinker,
        "green_led_blinker",
        GREEN_LED_PIN,
        GREEN_LED_ON_PHASE_MS,
        GREEN_LED_OFF_PHASE_MS,
        GREEN_LED_BLINK_DURATION_MS,
      },
      {
        BlinkerId::LightLedBlinker,
        "light_led_blinker",
        LIGHT_LED_PIN,
        LIGHT_LED_ON_PHASE_MS,
        LIGHT_LED_OFF_PHASE_MS,
        LIGHT_LED_DURATION_MS,
      },
    };
    DigitalInput dig_inputs[to_index(DigitalInputId::Count)] = {
      {
        DigitalInputId::AlertInput,
        "alert_digital_input",
        ALLERT_PIN,
        INPUT_PULLUP,
        queue,
      },
    };
    AnalogInput analog_inputs[to_index(AnalogInputId::Count)] = {
      {
        AnalogInputId::LightSensorInput,
        "alert_analog_input",
        LIGHT_SENSOR_PIN,
        queue,
        LIGHT_SENSOR_REPORT_MS,
      },
    };
};

App app;
fsm::Periodic pin_polls{QUANTUM};
fsm::Periodic analog_polls{QUANTUM_ANALOG};

// ===================== Get entities =====================
Button&       button(App& app, ButtonId id)              { return app.buttons[to_index(id)]; }
DigitalInput& digital_input(App& app, DigitalInputId id) { return app.dig_inputs[to_index(id)]; }
AnalogInput&  analog_input(App& app, AnalogInputId id)   { return app.analog_inputs[to_index(id)]; }
Blinker&      blinker(App& app, BlinkerId id)            { return app.blinkers[to_index(id)]; }

void update_main_light(App& app) {
    Blinker& main = blinker(app, BlinkerId::LightLedBlinker);
    if (app.conditions.in_signal_level == LOW && app.conditions.light_level == MainLightLevel::Dark) {
      blink::BlinkOnEv next_state = blink::BlinkOnEv{millis()};
      ulog_t_info(DISPATCH_TOPIC, "it is DARK and no signal main light -> %s", next_state.name);
      fsm::dispatch(main, next_state);
      return;
    }
    blink::BlinkOffEv next_state = blink::BlinkOffEv{};
    ulog_t_info(DISPATCH_TOPIC, "ensure main light -> %s", next_state.name);
    fsm::dispatch(main, next_state);
}

MainLightLevel get_main_light_level(App& app, double pin_mv) {
  float p = light_percent(pin_mv);
  MainLightLevel light_level = app.conditions.light_level;
  if (p < LIGHT_PERCENT_TRESHHOLD_DARK)  light_level = MainLightLevel::Dark;
  if (p > LIGHT_PERCENT_TRESHHOLD_LIGHT) light_level = MainLightLevel::Bright;
  return light_level;
}


void write_leds(App& app) {
    for (Blinker& b : app.blinkers) {
        const auto* s = std::get_if<blink::BlinkSt>(&b.current_state);
        digitalWrite(b.pin, s && s->on ? HIGH : LOW);
    }
}

// ===================== Routes =====================
void route(App& app, const PressEv& e) {
    Button& btn = button(app, e.from.id);
    Blinker& red_blinker = blinker(app, BlinkerId::RedLedBlinker);
    Blinker& green_blinker = blinker(app, BlinkerId::GreenLedBlinker);

    ulog_t_info(ROUTE_TOPIC, "ev: '%s' btn: '%s' pin: %d is pressed", e.name, btn.name, btn.pin);

    switch (e.from.id) {
        case ButtonId::ExternalBtn:
          break;
        case ButtonId::InternalBtn:
          ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  red_blinker.name, red_blinker.pin, blink::BlinkOffEv{}.name);
          fsm::dispatch(red_blinker,   blink::BlinkOffEv{});

          ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  green_blinker.name, green_blinker.pin, blink::BlinkOffEv{}.name);
          fsm::dispatch(green_blinker,   blink::BlinkOffEv{});
          break;
        case ButtonId::Count:
          break;
    }
}

void route(App& app, const ReleaseEv& e) {
    Button& btn = button(app, e.from.id);
    ulog_t_info(ROUTE_TOPIC, "ev: '%s' btn: '%s' pin: %d is released", e.name, btn.name, btn.pin);
}

void route(App& app, const HighEv& e) {
  DigitalInput& din = digital_input(app, e.from.id);
  Blinker& red_blinker = blinker(app, BlinkerId::RedLedBlinker);
  Blinker& green_blinker = blinker(app, BlinkerId::GreenLedBlinker);

  ulog_t_info(ROUTE_TOPIC, "ev: '%s' din: '%s' pin: %d is HIGH", e.name, din.name, din.pin);

  switch (e.from.id) {
    case DigitalInputId::AlertInput:
      app.conditions.in_signal_level = HIGH;

      ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  green_blinker.name, green_blinker.pin, blink::BlinkOnEv{}.name);
      fsm::dispatch(green_blinker, blink::BlinkOnEv{millis()});

      ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  red_blinker.name, red_blinker.pin, blink::BlinkOffEv{}.name);
      fsm::dispatch(red_blinker,   blink::BlinkOffEv{});

      update_main_light(app);
      break;

    case DigitalInputId::Count:
      break;
  }
}

void route(App& app, const LowEv& e)  { 
  DigitalInput& din = digital_input(app, e.from.id);
  Blinker& red_blinker = blinker(app, BlinkerId::RedLedBlinker);
  Blinker& green_blinker = blinker(app, BlinkerId::GreenLedBlinker);

  ulog_t_info(ROUTE_TOPIC, "ev: '%s' din: '%s' pin: %d is LOW", e.name, din.name, din.pin);

  switch (e.from.id) {
    case DigitalInputId::AlertInput:
      app.conditions.in_signal_level = LOW;

      ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  green_blinker.name, green_blinker.pin, blink::BlinkOffEv{}.name);
      fsm::dispatch(green_blinker,   blink::BlinkOffEv{});

      ulog_t_info(DISPATCH_TOPIC, "blinker: '%s' pin: '%d' -> event: %s",  red_blinker.name, red_blinker.pin, blink::BlinkOnEv{}.name);
      fsm::dispatch(red_blinker, blink::BlinkOnEv{millis()});

      update_main_light(app);
      break;
    case DigitalInputId::Count:
      break;
  }
}

void route(App& app, const AnInValueEv& e) {
    AnalogInput& ain = analog_input(app, e.from.id);
    ulog_t_info(ROUTE_TOPIC, "ev: '%s' ain: '%s' pin: %d is %5.2f mV %.0f%%", e.name, ain.name, ain.pin, e.pin_mv, light_percent(e.pin_mv));

    switch (e.from.id) {
        case AnalogInputId::LightSensorInput: {
          MainLightLevel light_level = get_main_light_level(app, e.pin_mv);
          if (app.conditions.light_level == light_level) break;

          app.conditions.light_level = light_level;
          update_main_light(app);
          break;
        }
        case AnalogInputId::Count:
          break;
    }
}

void log_time_prefix(ulog_event*, char* prefix, size_t size) {
    snprintf(prefix, size, "%7lu ", (unsigned long)millis());
}

void log_to_serial(ulog_event* ev, void*) {
    char line[LOG_LINE_SIZE];
    ulog_event_to_cstr(ev, line, sizeof line);
    Serial.println(line);
}

void serial_initialized(const char* msg) {
  static bool initialized = false;
  if (!initialized) { Serial.begin(SERIAL_BAUD); initialized = true; }
  Serial.println(msg);
}


// ===================== setup / loop =====================
void setup() {
    serial_initialized("Serial is ready!!!");
#ifdef WAIT_FOR_MONITOR
    delay(MONITOR_WAIT_MS);
#endif

    ulog_prefix_set_fn(log_time_prefix);
    ulog_output_level_set(ULOG_OUTPUT_STDOUT, ULOG_LEVEL_FATAL);   // stdout on the ESP32 is not the USB console
    ulog_output_add(log_to_serial, nullptr, ULOG_LEVEL_TRACE);
    ulog_topic_add(MAIN_TOPIC, ULOG_OUTPUT_ALL, ULOG_LEVEL_INFO);
    ulog_topic_add(ROUTE_TOPIC,  ULOG_OUTPUT_ALL, ULOG_LEVEL_INFO);
    ulog_topic_add(DISPATCH_TOPIC,  ULOG_OUTPUT_ALL, ULOG_LEVEL_INFO);
    ulog_topic_add(fsm::FSM_TOPIC,  ULOG_OUTPUT_ALL, ULOG_LEVEL_INFO);

    for (Button& btn : app.buttons) {
        pinMode(btn.pin, INPUT_PULLUP);                    // button connects the pin to GND
        fsm::start(btn);
    }

    for (Blinker blnk: app.blinkers) {
        pinMode(blnk.pin, OUTPUT);
        digitalWrite(blnk.pin, LOW);
        fsm::start(blnk);
    }

    for (DigitalInput& din : app.dig_inputs) {
      pinMode(din.pin, din.mode);
      fsm::start(din);
    }

    for (AnalogInput& ain : app.analog_inputs) {
      // do not set pinMode ANALOG it increases mV all the time :( 
      fsm::start(ain);
    }
    analogReadResolution(RES);

    ulog_t_info(MAIN_TOPIC, "Setup done!");
}

void loop() {
    uint32_t now = millis();

    // read values and send them to FSMs as events
    if (pin_polls.due(now)) {
        for (Button& b : app.buttons) {
            bool pressed = digitalRead(b.pin) == LOW;
            fsm::dispatch(b, btn::PinSampleEv{pressed, now});
        }

        for (DigitalInput& din : app.dig_inputs) {
          fsm::dispatch(din, din::SampleEv{digitalRead(din.pin) == HIGH});

        }
    }

    if (analog_polls.due(now)) {
        for (AnalogInput& ain : app.analog_inputs) {
          fsm::dispatch(ain, ain::SampleEv{analogReadMilliVolts(ain.pin), now});
        }

    }

    fsm::drain(app.queue, app);

    for (Blinker& b : app.blinkers) {
        fsm::dispatch(b, blink::TickEv{now});
    }
    write_leds(app);

    static uint32_t reported_dropped = 0;
    if (app.queue.dropped != reported_dropped) {
    ulog_t_error(MAIN_TOPIC, "queue is full: lost %lu events, peak=%u",
                     (unsigned long)(app.queue.dropped - reported_dropped),
                     (unsigned)app.queue.peak);
    reported_dropped = app.queue.dropped;
    }
}