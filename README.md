# Arduino DeepSleepScheduler Library #
https://github.com/PRosenb/DeepSleepScheduler

DeepSleepScheduler is a lightweight, cooperative task scheduler library with configurable sleep and task supervision.

**This fork supports ESP32 only.** The AVR and ESP8266 back ends have been removed, along with the
defines that were specific to them (`SLEEP_MODE`, `MIN_WAIT_TIME_FOR_SLEEP`, `SLEEP_TIME_XXX_CORRECTION`,
`SUPERVISION_CALLBACK_TIMEOUT`, `ESP8266_MAX_DELAY_TIME_MS`, `ESP32_TASK_WDT_TIMER_NUMBER`).

## Features ##
- Easy to use
- Configurable task supervision using a one shot `esp_timer`
- Automatically picks light sleep or deep sleep based on how long the wait is
- Callback before sleeping, so state can be persisted to RTC memory before deep sleep restarts the chip
- Small footprint

## Installation ##
- The library can be installed directly in the [Arduino Software (IDE)](https://www.arduino.cc/en/Main/Software) as follows:
  - Menu Sketch->Include Library->Manage Libraries...
  - On top right in "Filter your search..." type: DeepSleepScheduler
  - The DeepSleepScheduler library will show
  - Click on it and then click "Install"
  - For more details see manual [Installing Additional Arduino Libraries](https://www.arduino.cc/en/Guide/Libraries#toc3)
- If you do not use the [Arduino Software (IDE)](https://www.arduino.cc/en/Main/Software):
  - [Download the latest version](https://github.com/PRosenb/DeepSleepScheduler/releases/latest)
  - Uncompress the downloaded file
  - This will result in a folder containing all the files for the library. The folder name includes the version: **DeepSleepScheduler-x.y.z**
  - Rename the folder to **DeepSleepScheduler**
  - Copy the renamed folder to your **libraries** folder
- With PlatformIO, add it to `lib_deps` in `platformio.ini`.

## Getting Started ##
Simple blink:
```c++
#include <DeepSleepScheduler.h>
#include <esp_sleep.h>

bool ledOn = true;

void toggleLed() {
  if (ledOn) {
    ledOn = false;
    digitalWrite(LED_BUILTIN, HIGH);
  } else {
    ledOn = true;
    digitalWrite(LED_BUILTIN, LOW);
  }
  scheduler.scheduleDelayed(toggleLed, 1000);
}

void setup() {
  // ESP_PD_DOMAIN_RTC_PERIPH needs to be kept on
  // in order for the LED to stay on during sleep
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);

  pinMode(LED_BUILTIN, OUTPUT);
  scheduler.schedule(toggleLed);
}

void loop() {
  scheduler.execute();
}
```
Simple blink with Runnable:
```c++
#include <DeepSleepScheduler.h>
#include <esp_sleep.h>

class BlinkRunnable: public Runnable {
  private:
    bool ledOn = true;
    const byte ledPin;
    const int delay;
  public:
    BlinkRunnable(byte ledPin, int delay) : ledPin(ledPin), delay(delay) {
      pinMode(ledPin, OUTPUT);
    }
    virtual void run() {
      if (ledOn) {
        ledOn = false;
        digitalWrite(ledPin, HIGH);
      } else {
        ledOn = true;
        digitalWrite(ledPin, LOW);
      }
      scheduler.scheduleDelayed(this, delay);
    }
};

void setup() {
  BlinkRunnable *blinkRunnable = new BlinkRunnable(LED_BUILTIN, 1000);
  scheduler.schedule(blinkRunnable);
}

void loop() {
  scheduler.execute();
}
```

## Light Sleep and Deep Sleep ##
When no task is due, the scheduler waits for the next one. How it waits depends on how long the wait is:

| Wait until the next task | What happens |
| --- | --- |
| less than `BUFFER_TIME_MS` (2 ms) | `delay(1)`, no sleep |
| up to `DEEP_SLEEP_THRESHOLD_MS` (60 s) | `esp_light_sleep_start()`, RAM and program state are kept, `sleep()` returns normally |
| more than `DEEP_SLEEP_THRESHOLD_MS` | `esp_deep_sleep_start()`, **the chip restarts** and runs `setup()` again |
| nothing in the queue | waits for an external wake up source only, light sleep by default or deep sleep with `ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP` |

Because deep sleep restarts the chip, the task queue is lost on those wake ups. Register a callback with
`setBeforeSleepCallback()`, walk `getTaskQueue()` and store what you need in `RTC_DATA_ATTR` variables,
then restore the schedule in `setup()`. See the
[DeepSleepWithRtcMemory](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/DeepSleepWithRtcMemory/DeepSleepWithRtcMemory.ino)
example.

After a light sleep, `getLastWakeupCause()` tells you what woke the CPU up, e.g. `ESP_SLEEP_WAKEUP_EXT0`
for a button press as opposed to `ESP_SLEEP_WAKEUP_TIMER`.

## Examples ##
The following example sketches are included in the **DeepSleepScheduler** library.
You can also see them in the [Arduino Software (IDE)](https://www.arduino.cc/en/Main/Software) in menu File->Examples->DeepSleepScheduler.
- [**Blink**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/Blink/Blink.ino): On other simple LED blink example
- [**BlinkRunnable**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/BlinkRunnable/BlinkRunnable.ino): A simple LED blink example using Runnable
- [**ScheduleRepeated**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/ScheduleRepeated/ScheduleRepeated.ino): Shows how to execute a repeated task. The library does not support it intrinsic to save memory.
- [**ScheduleFromInterrupt**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/ScheduleFromInterrupt/ScheduleFromInterrupt.ino): Shows how to react to an interrupt, which cannot schedule directly because it must not allocate memory
- [**DeepSleepWithRtcMemory**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/DeepSleepWithRtcMemory/DeepSleepWithRtcMemory.ino): Shows how to keep a schedule across the restart caused by deep sleep
- [**ShowSleep**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/ShowSleep/ShowSleep.ino): Shows with the LED, when the CPU is in sleep or awake
- [**Supervision**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/Supervision/Supervision.ino): Shows how to activate the task supervision in order to restart the CPU when a task takes too much time
- [**SupervisionWithCallback**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/SupervisionWithCallback/SupervisionWithCallback.ino): Shows how to activate the task supervision and get a callback when a task takes too much time
- [**SerialWithDeepSleepDelay**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/SerialWithDeepSleepDelay/SerialWithDeepSleepDelay.ino): Shows how to use `SLEEP_DELAY` to allow serial write to finish before entering sleep
- [**SchedulerWithOtherTaskPriority**](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/SchedulerWithOtherTaskPriority/SchedulerWithOtherTaskPriority.ino): Shows how to set an other FreeRTOS task priority for tasks scheduled by DeepSleepScheduler

## Reference ##
### Methods ###
```c++
/*
  All schedule methods return true if the task was queued and false if the memory
  allocation for it failed. The schedule is dropped in that case, it is not executed.

  task_id is stored by reference and never copied. It must stay valid for as long as
  the task is queued, so pass a string literal or another string with static storage
  duration.

  NOTE: the schedule and remove methods allocate and free memory, which is not allowed
  in an interrupt handler on ESP32. Call them from a task only. To react to an
  interrupt, set a volatile flag in the handler and check it from a task, see the
  ScheduleFromInterrupt example. The queue itself is guarded by a spinlock, so it is
  safe to use the scheduler from more than one task and from both cores.
*/

/**
  Schedule the callback method as soon as possible but after other tasks
  that are to be scheduled immediately and are in the queue already.
  @param callback: the method to be called on the main thread
*/
bool schedule(void (*callback)(), const char *task_id = "");
/**
  Schedule the Runnable as soon as possible but after other tasks
  that are to be scheduled immediately and are in the queue already.
  @param runnable: the Runnable on which the run() method will be called on the main thread
*/
bool schedule(Runnable *runnable, const char *task_id = "");

/**
  Schedule the callback method as soon as possible and remove all other
  tasks with the same callback. This is useful if a trigger may fire multiple
  times and you want one execution only.
  @param callback: the method to be called on the main thread
*/
bool scheduleOnce(void (*callback)(), const char *task_id = "");
/**
  Schedule the Runnable as soon as possible and remove all other
  tasks with the same Runnable. This is useful if a trigger may fire multiple
  times and you want one execution only.
  @param runnable: the Runnable on which the run() method will be called on the main thread
*/
bool scheduleOnce(Runnable *runnable, const char *task_id = "");

/**
  Schedule the callback after delayMillis milliseconds.
  @param callback: the method to be called on the main thread
  @param delayMillis: the time to wait in milliseconds until the callback shall be made
*/
bool scheduleDelayed(void (*callback)(), uint64_t delayMillis, const char *task_id = "");
/**
  Schedule the callback after delayMillis milliseconds.
  @param runnable: the Runnable on which the run() method will be called on the main thread
  @param delayMillis: the time to wait in milliseconds until the callback shall be made
*/
bool scheduleDelayed(Runnable *runnable, uint64_t delayMillis, const char *task_id = "");

/**
  Schedule the callback when getMillis() reaches uptimeMillis.
  @param callback: the method to be called on the main thread
  @param uptimeMillis: the value of getMillis() at which the callback shall be made
*/
bool scheduleAt(void (*callback)(), uint64_t uptimeMillis, const char *task_id = "");
/**
  Schedule the callback when getMillis() reaches uptimeMillis.
  @param runnable: the Runnable on which the run() method will be called on the main thread
  @param uptimeMillis: the value of getMillis() at which the callback shall be made
*/
bool scheduleAt(Runnable *runnable, uint64_t uptimeMillis, const char *task_id = "");

/**
  Schedule the callback method as next task even if other tasks are in the queue already.
  @param callback: the method to be called on the main thread
*/
bool scheduleAtFrontOfQueue(void (*callback)(), const char *task_id = "");
/**
  Schedule the callback method as next task even if other tasks are in the queue already.
  @param runnable: the Runnable on which the run() method will be called on the main thread
*/
bool scheduleAtFrontOfQueue(Runnable *runnable, const char *task_id = "");

/**
  Check if this callback is scheduled at least once already.
  This method allocates nothing and may be called from an interrupt, but bear in
  mind that it loops through the run queue until it finds it or reaches the end.
  @param callback: callback to check
*/
bool isScheduled(void (*callback)()) const;

/**
  Check if this runnable is scheduled at least once already.
  This method allocates nothing and may be called from an interrupt, but bear in
  mind that it loops through the run queue until it finds it or reaches the end.
  @param runnable: Runnable to check
*/
bool isScheduled(Runnable *runnable) const;

/**
  Returns the scheduled time of the task that is currently running.
  If no task is currently running, 0 is returned.
*/
uint64_t getScheduleTimeOfCurrentTask() const;

/**
  Cancel all schedules. The currently running task is not affected.
*/
void removeAllTasks();
/**
  Cancel all schedules that were scheduled for this callback.
  @param callback: method of which all schedules shall be removed
*/
void removeCallbacks(void (*callback)());
/**
  Cancel all schedules that were scheduled for this runnable.
  @param runnable: instance of Runnable of which all schedules shall be removed
*/
void removeCallbacks(Runnable *runnable);

/**
  Returns the queue of tasks to execute as a linked list.
  Only call this from the main thread (e.g. from a task or from the callback set by
  setBeforeSleepCallback()), the list is not locked while you walk it.
*/
Task* getTaskQueue();

/**
  Acquire a lock to prevent the CPU from entering sleep.
  acquireNoSleepLock() supports up to 255 locks. Further calls are ignored
  (the count saturates) so that the CPU never starts sleeping unexpectedly.
  You need to call releaseNoSleepLock() the same amount of times
  to allow the CPU to enter sleep again.
*/
void acquireNoSleepLock();

/**
  Release the lock acquired by acquireNoSleepLock(). Please make sure you
  call releaseNoSleepLock() the same amount of times as acquireNoSleepLock(),
  otherwise the CPU is not allowed to enter sleep.
*/
void releaseNoSleepLock();

/**
  return: true if the CPU is currently allowed to enter sleep, false otherwise.
*/
bool doesSleep() const;

/**
  Configure the supervision of future tasks. Can be deactivated with NO_SUPERVISION.
  Default: TIMEOUT_8S
  @param taskTimeout: The task timeout to be used
*/
void setTaskTimeout(TaskTimeout taskTimeout);

/**
   Resets the task watchdog. After this call returns, the currently running
   Task can run up to the configured TaskTimeout set by setTaskTimeout().
*/
void taskWdtReset();

/**
  return: The milliseconds since startup of the device where the sleep time was added.
          This value does not consider the time when the CPU is in infinite deep sleep
          while nothing is in the queue.

  NOTE: this is wall clock time (gettimeofday()). Calling settimeofday(), which NTP and
  ESP32Time::setTime() do, moves the epoch under the scheduler and shifts every already
  queued schedule by the same amount. Sync the clock before scheduling, or reschedule
  everything afterwards.
*/
uint64_t getMillis() const;

/**
  Callback executed just before sleep starts, with the sleep method that is about to be
  used and its duration in milliseconds. For SleepMethod::DEEP_SLEEP the chip restarts
  instead of returning, so this is the place to persist state to RTC memory.
  @param before_sleep_callback: the method to call, or nullptr to remove the callback
*/
void setBeforeSleepCallback(void (*before_sleep_callback)(SleepMethod, uint64_t));

/**
  Wake up cause of the most recent light sleep, e.g. ESP_SLEEP_WAKEUP_TIMER or
  ESP_SLEEP_WAKEUP_EXT0. Returns ESP_SLEEP_WAKEUP_UNDEFINED before the first light sleep.
  Deep sleep restarts the chip, use esp_sleep_get_wakeup_cause() in setup() for that case.
*/
esp_sleep_wakeup_cause_t getLastWakeupCause() const;

/**
  Sets the runnable to be called when the task supervision detects a task that runs too long.
  The run() method is dispatched from the esp_timer task, so unlike in an interrupt handler
  delay() and flash access are allowed. When run() returns, ESP_ERROR_CHECK() restarts the CPU.
  See description of SUPERVISION_CALLBACK.
  @param runnable: instance of Runnable where the run() method is called
*/
void setSupervisionCallback(Runnable *runnable);

/**
  This method needs to be called from your loop() method and does not return.
*/
void execute();
```

### Enumerations ###
```c++
enum TaskTimeout {
  TIMEOUT_15MS,
  TIMEOUT_30MS,
  TIMEOUT_60MS,
  TIMEOUT_120MS,
  TIMEOUT_250MS,
  TIMEOUT_500MS,
  TIMEOUT_1S,
  TIMEOUT_2S,
  TIMEOUT_4S,
  TIMEOUT_8S,
  NO_SUPERVISION
};

enum Scheduler::SleepMethod {
  LIGHT_SLEEP,
  DEEP_SLEEP
};
```

### Define Options ###
- `#define LIBCALL_DEEP_SLEEP_SCHEDULER`: The header file contains definition and implementation. For that reason, it can be included once only in a project. To use it in multiple files, define `LIBCALL_DEEP_SLEEP_SCHEDULER` before all include statements except one.

All following options are to be set **before** the include where **no** `LIBCALL_DEEP_SLEEP_SCHEDULER` is defined.

- `#define SLEEP_DELAY`: Prevent the CPU from entering sleep for the specified amount of milliseconds after finishing the previous task.
- `#define DEEP_SLEEP_THRESHOLD_MS`: Waits longer than this use deep sleep, which restarts the chip on wake up. Shorter waits use light sleep, which keeps RAM and the program state. Default is `60000`. Lower it to save more power, raise it if running `setup()` again is expensive.
- `#define ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP`: When the queue is empty, enter deep sleep instead of light sleep. Recommended for battery powered devices: without it an empty queue keeps the CPU in light sleep (~0.8 mA) instead of deep sleep (~10 uA). Only enable it if you can restore your state after the restart.
- `#define SUPERVISION_CALLBACK`: Allows to specify a callback `Runnable` to be called when a task runs too long. The callback is dispatched from the `esp_timer` task and not from an interrupt, so `delay()` and flash access are allowed. When the callback returns, `ESP_ERROR_CHECK()` restarts the CPU.
- `#define AWAKE_INDICATION_PIN`: Show on a LED if the CPU is active or in sleep mode.
HIGH = active, LOW = sleeping

## Implementation Notes ##
- Definition and code are in the header file. It is done like this to allow the user to configure the library by using `#define`. You can still include the header file in multiple files of a project by using `#define LIBCALL_DEEP_SLEEP_SCHEDULER`. See [Define Options](#define-options).
- No matter how callbacks were scheduled, they are always run on the thread that runs the `scheduler.execute()` function. The scheduler can therefore be used as a convenient way to pass control from one task to a regular thread.
- The task queue is guarded by a FreeRTOS spinlock (`portMUX_TYPE`) rather than by `noInterrupts()`/`interrupts()`. The latter is not nest safe on arduino-esp32 and only masks interrupts on the calling core, so it does not protect against the second core or against other tasks. Memory is never allocated or freed while the lock is held, because `malloc()` and `free()` may block and are not allowed in a critical section.
- Task supervision uses a one shot `esp_timer` rather than a hardware timer. That API is unchanged across ESP-IDF 4.x/5.x and arduino-esp32 2.x/3.x, exists on every ESP32 variant, and dispatches its callback from a task instead of from an ISR.
- On ESP32 FreeRTOS is used. It allows to run multiple threads in parallel and manages their switching and prioritisation. DeepSleepScheduler (that also runs on memory constrained CPUs) is a cooperative task scheduler that runs all tasks on the thread that calls `scheduler.execute()`. The advantage of that is, that there is no need to synchronize the tasks against each other. On the other hand, they do not run in parallel. To change the FreeRTOS priority of all tasks run by DeepSleepScheduler, set it before `scheduler.execute()` is called. See [SchedulerWithOtherTaskPriority](https://github.com/PRosenb/DeepSleepScheduler/blob/master/examples/SchedulerWithOtherTaskPriority/SchedulerWithOtherTaskPriority.ino) for details.
- `execute()` never returns. Everything you want to happen after a light sleep wake up therefore has to be done in a task or in the `setBeforeSleepCallback()` callback.

## Contributions ##
Enhancements and improvements are welcome.

## License ##
```
Arduino DeepSleepScheduler Library
Copyright (c) 2018 Peter Rosenberg (https://github.com/PRosenb).

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
```
