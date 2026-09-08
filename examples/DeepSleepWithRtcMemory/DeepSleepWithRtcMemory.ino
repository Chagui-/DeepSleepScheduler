/*
   Deep sleep restarts the chip, so the task queue is lost on every wake up.
   This example persists the schedule in RTC memory from the beforeSleep callback
   and restores it in setup().

   Waits longer than DEEP_SLEEP_THRESHOLD_MS (60s by default) use deep sleep, so
   with a 5 minute interval below every wake up goes through setup() again.
*/
// wake up from an unlimited wait with deep sleep instead of light sleep,
// which draws about 100x less current while the queue is empty
#define ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP
#include <DeepSleepScheduler.h>
#include <esp_sleep.h>

#define TASK_ID_MEASURE "measure"

// survives deep sleep, cleared on power on and on a hard reset
RTC_DATA_ATTR uint64_t measureUptimeMillis = 0;

void measure() {
  Serial.printf("measuring at %llu\n", scheduler.getMillis());
  scheduler.scheduleDelayed(measure, 5 * 60 * 1000UL, TASK_ID_MEASURE);
}

void beforeSleep(Scheduler::SleepMethod sleepMethod, uint64_t sleepDurationMs) {
  if (sleepMethod != Scheduler::SleepMethod::DEEP_SLEEP) {
    // light sleep keeps the queue in RAM, nothing to persist
    return;
  }
  measureUptimeMillis = 0;
  for (Scheduler::Task *task = scheduler.getTaskQueue(); task != NULL; task = task->next) {
    if (strcmp(task->task_id, TASK_ID_MEASURE) == 0) {
      measureUptimeMillis = task->scheduledUptimeMillis;
    }
  }
}

void setup() {
  Serial.begin(115200);
  scheduler.setBeforeSleepCallback(beforeSleep);

  if (measureUptimeMillis != 0) {
    // woken up from deep sleep, continue where we left off
    scheduler.scheduleAt(measure, measureUptimeMillis, TASK_ID_MEASURE);
  } else {
    scheduler.schedule(measure, TASK_ID_MEASURE);
  }
}

void loop() {
  scheduler.execute();
}
