/*
   Shows when the CPU is in sleep mode (LED off) and active (LED on).

   Waits shorter than 2 ms are not slept at all, the scheduler just yields
   (see BUFFER_TIME_MS). Waits up to DEEP_SLEEP_THRESHOLD_MS use light sleep,
   which keeps RAM and the program state. Longer waits use deep sleep, which
   restarts the chip on wake up, so setup() runs again for those.
*/

#define AWAKE_INDICATION_PIN LED_BUILTIN
#include <DeepSleepScheduler.h>

void allowCpuToSleep();

void keepCpuOn() {
  // As many times as aquireNoSleepLock() is called, we also need
  // to call releaseNoSleepLock() to let the CPU fall into sleep
  // again.
  scheduler.acquireNoSleepLock();
  scheduler.scheduleDelayed(allowCpuToSleep, 3000);
}

void allowCpuToSleep() {
  scheduler.releaseNoSleepLock();
  scheduler.scheduleDelayed(keepCpuOn, 3000);
}

void setup() {
  scheduler.schedule(keepCpuOn);
}

void loop() {
  scheduler.execute();
}
