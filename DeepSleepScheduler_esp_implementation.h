
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>

#ifndef LIBCALL_DEEP_SLEEP_SCHEDULER
// -------------------------------------------------------------------------------------------------
// Implementation (usuallly in CPP file)
// -------------------------------------------------------------------------------------------------
void Scheduler::init() {}

void Scheduler::setBeforeSleepCallback(void (*before_sleep_callback)(Scheduler::SleepMethod sleep_method, uint64_t sleep_duration)) {
  this->before_sleep_callback = before_sleep_callback;
}

esp_sleep_wakeup_cause_t Scheduler::getLastWakeupCause() const {
  return last_wakeup_cause;
}

/**
   Returns the system time in milliseconds. ESP-IDF keeps this running across deep sleep,
   so schedules survive a deep sleep restart as long as they were persisted (see
   setBeforeSleepCallback()).

   NOTE: this is wall clock time. Calling settimeofday() (which ESP32Time::setTime() and
   NTP do) moves the epoch under the scheduler, and every already queued
   scheduledUptimeMillis shifts by the same amount. Sync the clock before scheduling,
   or reschedule everything afterwards.
*/
uint64_t Scheduler::getMillis() const {
  struct timeval tv;
  gettimeofday(&tv, NULL);
  return ((uint64_t)tv.tv_sec) * 1000 + ((uint64_t)tv.tv_usec) / 1000;
}

// -------------------------------------------------------------------------------------------------
// Task timeout supervision
// -------------------------------------------------------------------------------------------------
void Scheduler::taskTimeoutCallbackStatic(void *arg) {
  (void)arg;
#ifdef SUPERVISION_CALLBACK
  if (supervisionCallbackRunnable != NULL) {
    // Dispatched from the esp_timer task and not from an interrupt, so unlike before
    // delay() and flash access (Serial, SD, ...) are allowed in run().
    supervisionCallbackRunnable->run();
  }
#endif

  esp_rom_printf("Task timeout abort by DeepSleepScheduler\n");
  ESP_ERROR_CHECK(ESP_ERR_TIMEOUT);
}

void Scheduler::taskWdtEnable(const uint8_t value) {
  if (value == NO_SUPERVISION) {
    taskWdtDisable();
    return;
  }
  if (task_timeout_timer == NULL) {
    esp_timer_create_args_t args = {};
    args.callback = &Scheduler::taskTimeoutCallbackStatic;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "dss_task_timeout";
    if (esp_timer_create(&args, &task_timeout_timer) != ESP_OK) {
      task_timeout_timer = NULL;
      task_timeout_duration_ms = 0;
      return;
    }
  }
  task_timeout_duration_ms = wdtTimeoutToDurationMs(value);
  taskWdtReset();
}

void Scheduler::taskWdtDisable() {
  task_timeout_duration_ms = 0;
  if (task_timeout_timer != NULL) {
    // keep the handle allocated, taskWdtEnable() re-arms it without allocating again
    esp_timer_stop(task_timeout_timer);
  }
}

void Scheduler::taskWdtReset() {
  if (task_timeout_timer != NULL && task_timeout_duration_ms != 0) {
    // esp_timer_stop() returns ESP_ERR_INVALID_STATE when not running, which is fine here
    esp_timer_stop(task_timeout_timer);
    esp_timer_start_once(task_timeout_timer, task_timeout_duration_ms * 1000ULL);
  }
}

inline uint64_t Scheduler::wdtTimeoutToDurationMs(const uint8_t value) {
  uint64_t durationMs;
  switch (value) {
    case TIMEOUT_15MS: {
        durationMs = 15;
        break;
      }
    case TIMEOUT_30MS: {
        durationMs = 30;
        break;
      }
    case TIMEOUT_60MS: {
        durationMs = 60;
        break;
      }
    case TIMEOUT_120MS: {
        durationMs = 120;
        break;
      }
    case TIMEOUT_250MS: {
        durationMs = 250;
        break;
      }
    case TIMEOUT_500MS: {
        durationMs = 500;
        break;
      }
    case TIMEOUT_1S: {
        durationMs = 1000;
        break;
      }
    case TIMEOUT_2S: {
        durationMs = 2000;
        break;
      }
    case TIMEOUT_4S: {
        durationMs = 4000;
        break;
      }
    case TIMEOUT_8S: {
        durationMs = 8000;
        break;
      }
    default: {
        // should not happen
        durationMs = 15;
      }
  }
  return durationMs;
}

// -------------------------------------------------------------------------------------------------
// Sleep
// -------------------------------------------------------------------------------------------------
void Scheduler::sleepIfRequired() {
  uint64_t maxWaitTimeMillis = 0;
  bool queueEmpty = false;
  const SleepMode sleepMode = evaluateSleepMode(maxWaitTimeMillis, queueEmpty);

  if (sleepMode == NO_SLEEP) {
    return;
  }

#ifdef AWAKE_INDICATION_PIN
  digitalWrite(AWAKE_INDICATION_PIN, LOW);
#endif
  if (sleepMode == SLEEP) {
    taskWdtDisable();
    sleep(maxWaitTimeMillis, queueEmpty);
  } else { // IDLE
    // delay() and not yield(): yield() only switches to tasks of the same or higher
    // priority, so the FreeRTOS idle task never runs and the task watchdog trips on
    // IDLE0/IDLE1 after a few seconds of waiting. delay() also stops the busy loop
    // from burning power at full clock.
    delay(1);
  }
  // THE PROGRAM CONTINUES FROM HERE AFTER WAKING UP
#ifdef AWAKE_INDICATION_PIN
  digitalWrite(AWAKE_INDICATION_PIN, HIGH);
#endif
}

/**
   Decides how to wait for the next task. Also returns how long to wait
   (maxWaitTimeMillis, 0 for an unlimited wait) and whether the queue is empty, so that
   sleepIfRequired() does not have to look at the queue a second time.
*/
inline Scheduler::SleepMode Scheduler::evaluateSleepMode(uint64_t &maxWaitTimeMillis, bool &queueEmpty) {
  // read the clock outside of the critical section, getMillis() may block
  const uint64_t currentSchedulerMillis = getMillis();

  lock();
  queueEmpty = first == NULL;
  const uint64_t firstScheduledUptimeMillis = queueEmpty ? 0 : first->scheduledUptimeMillis;
  unlock();

  maxWaitTimeMillis = 0;

  const bool sleepDelayElapsed =
#ifdef SLEEP_DELAY
    millis() >= lastTaskFinishedMillis + SLEEP_DELAY;
#else
    true;
#endif

  if (queueEmpty) {
    // nothing to wait for, sleep until an external wake up source fires
    return (doesSleep() && sleepDelayElapsed) ? SLEEP : IDLE;
  }

  if (firstScheduledUptimeMillis > currentSchedulerMillis) {
    maxWaitTimeMillis = firstScheduledUptimeMillis - currentSchedulerMillis;
  }
  if (maxWaitTimeMillis == 0) {
    // the first task is due, run it instead of sleeping
    return NO_SLEEP;
  }
  if (!doesSleep() || maxWaitTimeMillis < BUFFER_TIME_MS || !sleepDelayElapsed) {
    // use IDLE for values less than BUFFER_TIME_MS
    return IDLE;
  }
  return SLEEP;
}

inline void Scheduler::notifyBeforeSleep(SleepMethod sleepMethod, uint64_t durationMs) {
  if (before_sleep_callback != NULL) {
    before_sleep_callback(sleepMethod, durationMs);
  }
  // pending serial output is lost otherwise
  Serial.flush();
}

inline void Scheduler::startLightSleep() {
  const esp_err_t result = esp_light_sleep_start();
  last_wakeup_cause = esp_sleep_get_wakeup_cause();
  if (result != ESP_OK) {
    // Light sleep was rejected, e.g. because a wake up source is already pending.
    // Fall back to a short delay so that we do not spin at full power.
    delay(1);
  }
}

/**
   Waits durationMs milliseconds, or until an external wake up source fires when
   durationMs is 0 and the queue is empty.

   Sleeps longer than DEEP_SLEEP_THRESHOLD_MS use deep sleep and DO NOT RETURN: the chip
   restarts and runs setup() again. Persist whatever you need in the callback set by
   setBeforeSleepCallback(). Shorter sleeps use light sleep and return normally, in that
   case getLastWakeupCause() tells you what woke the CPU up.
*/
void Scheduler::sleep(uint64_t durationMs, bool queueEmpty) {
  if (queueEmpty && durationMs == 0) {
    // Nothing in the queue: wait for an external wake up source only (e.g. one
    // configured with esp_sleep_enable_ext0_wakeup()), no timer is armed.
#ifdef ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP
    notifyBeforeSleep(DEEP_SLEEP, 0);
    esp_deep_sleep_start(); // does not return
#else
    // Light sleep keeps the program state but draws roughly 100x more current than
    // deep sleep. Define ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP on battery powered devices.
    notifyBeforeSleep(LIGHT_SLEEP, 0);
    startLightSleep();
#endif
    return;
  }

  if (durationMs > DEEP_SLEEP_THRESHOLD_MS) {
    notifyBeforeSleep(DEEP_SLEEP, durationMs);
    // Arm the wake up timer after the callback so that the time the callback takes is
    // not added on top of durationMs.
    esp_sleep_enable_timer_wakeup(durationMs * 1000ULL);
    esp_deep_sleep_start(); // does not return, the chip restarts on wake up
    return;
  }

  notifyBeforeSleep(LIGHT_SLEEP, durationMs);
  esp_sleep_enable_timer_wakeup(durationMs * 1000ULL);
  startLightSleep();
  // do not leave the timer armed for the next sleep, which may be an unlimited one
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
}

#endif // #ifndef LIBCALL_DEEP_SLEEP_SCHEDULER
