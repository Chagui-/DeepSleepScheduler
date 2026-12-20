
// -------------------------------------------------------------------------------------------------
// Definition of ESP32, included inside of class Scheduler
// -------------------------------------------------------------------------------------------------

// Sleeps longer than this use deep sleep, which restarts the chip on wake up. Shorter
// sleeps use light sleep, which keeps RAM and the program state. Deep sleep saves much
// more power but every wake up runs setup() again, so the threshold is a trade off
// between power and wake up cost.
#ifndef DEEP_SLEEP_THRESHOLD_MS
#define DEEP_SLEEP_THRESHOLD_MS 60000
#endif

private:
void init();

public:
/**
    Callback executed just before sleep start.
*/
void setBeforeSleepCallback(void (*before_sleep_callback)(SleepMethod, uint64_t));

/**
    Wake up cause of the most recent light sleep, e.g. ESP_SLEEP_WAKEUP_TIMER or
    ESP_SLEEP_WAKEUP_EXT0. Returns ESP_SLEEP_WAKEUP_UNDEFINED before the first light sleep.
    Deep sleep restarts the chip, use esp_sleep_get_wakeup_cause() in setup() for that case.
*/
esp_sleep_wakeup_cause_t getLastWakeupCause() const;

/**
    Do not call this method, it is used by the task timeout supervision.
    It is dispatched from the esp_timer task, not from an interrupt.
*/
static void taskTimeoutCallbackStatic(void *arg);

private:
// One shot timer used to supervise the running task. esp_timer is used instead of the
// hw_timer_t API because its interface is stable across ESP-IDF 4.x/5.x and arduino-esp32
// 2.x/3.x, it exists on every ESP32 variant (no timer number to get wrong), and its
// callback runs in a task rather than in an ISR.
esp_timer_handle_t task_timeout_timer = NULL;
// duration the timer is armed with, 0 when supervision is disabled
uint64_t task_timeout_duration_ms = 0;
esp_sleep_wakeup_cause_t last_wakeup_cause = ESP_SLEEP_WAKEUP_UNDEFINED;

void taskWdtEnable(const uint8_t value);
void taskWdtDisable();
inline uint64_t wdtTimeoutToDurationMs(const uint8_t value);
void sleepIfRequired();
inline void sleep(uint64_t durationMs, bool queueEmpty);
inline SleepMode evaluateSleepMode(uint64_t &maxWaitTimeMillis, bool &queueEmpty);
inline void notifyBeforeSleep(SleepMethod sleepMethod, uint64_t durationMs);
inline void startLightSleep();

// Guards the task queue and noSleepLocksCount. A spinlock is used instead of
// noInterrupts()/interrupts() because the latter is not nest safe on arduino-esp32 and
// only masks interrupts on the calling core, so it does not protect against the second
// core or against other FreeRTOS tasks. The _SAFE variants pick the ISR or the task
// implementation automatically, so the schedule methods stay callable from an interrupt.
mutable portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
inline void lock() const {
  portENTER_CRITICAL_SAFE(&mux);
}
inline void unlock() const {
  portEXIT_CRITICAL_SAFE(&mux);
}

void (*before_sleep_callback)(SleepMethod, uint64_t) = nullptr;
