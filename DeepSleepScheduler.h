/*
    Copyright 2016-2016 Peter Rosenberg

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.
*/
/*
  This file is part of the DeepSleepScheduler library for Arduino.
  Definition and code are in the header file in order to allow the user to configure the library by using defines.

  This fork supports ESP32 only. The AVR and ESP8266 back ends have been removed.

  The following options are available:
  - #define LIBCALL_DEEP_SLEEP_SCHEDULER: This h file can only be included once within a project as it also contains the implementation.
    To use it in multiple files, define LIBCALL_DEEP_SLEEP_SCHEDULER before all include statements except one.
  All following options are to be set before the include where no LIBCALL_DEEP_SLEEP_SCHEDULER is defined.
  - #define SLEEP_DELAY: Prevent the CPU from entering sleep for the specified amount of milli seconds after finishing the previous task.
  - #define DEEP_SLEEP_THRESHOLD_MS: Sleeps longer than this use deep sleep (which restarts the chip on wake up),
    shorter ones use light sleep (which keeps RAM and the program state). Defaults to 60000.
  - #define SUPERVISION_CALLBACK: Allows to specify a callback Runnable to be called when a task runs too long.
    The callback is dispatched from the esp_timer task, not from an interrupt, so delay() and flash access are
    allowed. When the callback returns, the CPU is restarted by ESP_ERROR_CHECK().
  - #define ESP_DEEP_SLEEP_FOR_INFINITE_SLEEP: When the queue is empty, enter deep sleep instead of light sleep.
    Recommended for battery powered devices: without it, an empty queue keeps the CPU in light sleep (~0.8 mA)
    instead of deep sleep (~10 uA). Only enable it if you can restore your state after the restart, e.g. from
    RTC memory in the callback set by setBeforeSleepCallback().
  - #define AWAKE_INDICATION_PIN: Show on a LED if the CPU is active or in sleep mode. HIGH = active, LOW = sleeping.
*/

#ifndef DEEP_SLEEP_SCHEDULER_H
#define DEEP_SLEEP_SCHEDULER_H

// -------------------------------------------------------------------------------------------------
// Definition (usually in H file)
// -------------------------------------------------------------------------------------------------
#include <Arduino.h>
#include <new>
#include "DeepSleepScheduler_esp_includes.h"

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
// deprecated spelling of TIMEOUT_15MS, kept for backwards compatibility
#define TIMEOUT_15Ms TIMEOUT_15MS

/**
  Extend from Runnable in order to have the run() method run by the scheduler.
*/
class Runnable {
  public:
    virtual ~Runnable() {}
    virtual void run() = 0;
};

class Scheduler {
  public:
    enum SleepMethod {
      LIGHT_SLEEP,
      DEEP_SLEEP
    };
    class Task {
      public:
        Task(const uint64_t scheduledUptimeMillis, const bool isCallbackTask, const char * task_id)
          : scheduledUptimeMillis(scheduledUptimeMillis), isCallbackTask(isCallbackTask), next(NULL), task_id(task_id) {
        }
        void execute() {
          // do in base class to prevent virtual method
          if (isCallbackTask) {
            ((CallbackTask*)this)->callback();
          } else {
            ((RunnableTask*)this)->runnable->run();
          }
        }
        bool equalCallback(const Task *task) const {
          // do in base class to prevent virtual method
          if (isCallbackTask) {
            return task->isCallbackTask && ((const CallbackTask*)task)->callback == ((const CallbackTask*)this)->callback;
          } else {
            return !task->isCallbackTask && ((const RunnableTask*)task)->runnable == ((const RunnableTask*)this)->runnable;
          }
        }
        /**
          Deletes task through a pointer to its actual type. Task has no virtual destructor
          (to avoid a vtable), so "delete (Task*)derived" would be undefined behaviour.
        */
        static void destroy(Task *task) {
          if (task->isCallbackTask) {
            delete (CallbackTask*)task;
          } else {
            delete (RunnableTask*)task;
          }
        }
        const uint64_t scheduledUptimeMillis;
        // dynamic_cast is not supported by default as it compiles with -fno-rtti
        // Therefore, we use this variable to detect which Task type it is.
        const bool isCallbackTask;
        Task *next;
        /**
          Identifier of the task, stored by reference and never copied. It must stay valid
          for as long as the task is queued, so pass a string literal or another string with
          static storage duration. Never NULL when the default value is used.
        */
        const char *task_id;
    };

    /*
      All schedule methods return true if the task was queued and false if the memory
      allocation for it failed. The schedule is dropped in that case, it is not executed.

      task_id is stored by reference and not copied, see Task::task_id.

      NOTE: the schedule and remove methods allocate and free memory, which is not
      allowed in an interrupt handler on ESP32. Call them from a task only. To react to
      an interrupt, set a volatile flag in the handler and check it from a task, see
      the ScheduleFromInterrupt example. The queue itself is guarded by a spinlock, so
      it is safe to use the scheduler from more than one task and from both cores.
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
    inline bool doesSleep() const;

    /**
      Returns the queue of tasks to execute as a linked list.
      Only call this from the main thread (e.g. from a task or from the callback
      set by setBeforeSleepCallback()), the list is not locked while you walk it.
    */
    Task* getTaskQueue() {
      return first;
    }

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
    */
    uint64_t getMillis() const;

#ifdef SUPERVISION_CALLBACK
    /**
      Sets the runnable to be called when the task supervision detects a task that runs too long.
      The run() method is dispatched from the esp_timer task, so unlike in an interrupt handler
      delay() and flash access are allowed. When run() returns, ESP_ERROR_CHECK() restarts the CPU.
      See description of SUPERVISION_CALLBACK.
      @param runnable: instance of Runnable where the run() method is called
    */
    void setSupervisionCallback(Runnable *runnable) {
      supervisionCallbackRunnable = runnable;
    }
#endif

    /**
      This method needs to be called from your loop() method and does not return.
    */
    void execute();

    /**
      Constructor of the scheduler. Do not all this method as there is only one instance of Scheduler supported.
    */
    Scheduler();

  private:
    class CallbackTask: public Task {
      public:
        CallbackTask(void (*callback)(), const uint64_t scheduledUptimeMillis, const char *task_id)
          : Task(scheduledUptimeMillis, true, task_id), callback(callback) {
        }
        void (* const callback)();
    };
    class RunnableTask: public Task {
      public:
        RunnableTask(Runnable *runnable, const uint64_t scheduledUptimeMillis, const char *task_id)
          : Task(scheduledUptimeMillis, false, task_id), runnable(runnable) {
        }
        Runnable * const runnable;
    };

    /**
      Sleep times shorter than this use IDLE instead of a real sleep.
    */
    static const uint64_t BUFFER_TIME_MS = 2;

    /**
      controls if sleep is done, 0 does sleep
    */
    byte noSleepLocksCount;

    void insertTask(Task *task);
    void insertTaskAndRemoveExisting(Task *newTask);
    bool isTaskScheduled(const Task *reference) const;
    void removeMatchingTasks(const Task *reference);

    // The following three helpers must be called while holding the lock. They never
    // free memory: unlinkMatchingTasks() returns the removed tasks as a linked list so
    // that the caller can destroyList() them after unlock(). Calling free() (and thus
    // delete) inside a critical section can block and is not allowed on ESP32.
    void insertTaskLocked(Task *newTask);
    Task *unlinkMatchingTasks(const Task *reference);
    static void destroyList(Task *list);

  private:
    enum SleepMode {
      NO_SLEEP,
      IDLE,
      SLEEP
    };

#ifdef SUPERVISION_CALLBACK
    static Runnable *supervisionCallbackRunnable;
#endif

    /**
      currently set task timeout
    */
    TaskTimeout taskTimeout;
    /**
      first element in the run queue
    */
    Task *first;
    /*
      the task currently running or null if none running
    */
    Task *current;
#ifdef SLEEP_DELAY
    /**
      The time in millis since start up when the last task finished.
      Used to delay deep sleep.
    */
    uint64_t lastTaskFinishedMillis;
#endif

    inline void setupTaskTimeoutIfConfigured();
    inline bool executeNextIfTime();
    inline void reactivateTaskTimeoutIfRequired();

    // These methods MUST be defined by the definition include
    // void taskWdtEnable(const uint8_t value);
    // void taskWdtReset();
    // void taskWdtDisable();
    // void sleepIfRequired();
    // void lock() const;
    // void unlock() const;
#include "DeepSleepScheduler_esp_definition.h"
};

extern Scheduler scheduler;

#ifndef LIBCALL_DEEP_SLEEP_SCHEDULER
// -------------------------------------------------------------------------------------------------
// Implementation (usuallly in CPP file)
// -------------------------------------------------------------------------------------------------
/**
   the one and only instance of Scheduler
*/
Scheduler scheduler;

#ifdef SUPERVISION_CALLBACK
Runnable *Scheduler::supervisionCallbackRunnable;
#endif

Scheduler::Scheduler() {
#ifdef AWAKE_INDICATION_PIN
  pinMode(AWAKE_INDICATION_PIN, OUTPUT);
#endif
  taskTimeout = TIMEOUT_8S;

  first = NULL;
  current = NULL;
  noSleepLocksCount = 0;

  init();
}

bool Scheduler::schedule(void (*callback)(), const char *task_id) {
  Task *newTask = new (std::nothrow) CallbackTask(callback, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::schedule(Runnable *runnable, const char *task_id) {
  Task *newTask = new (std::nothrow) RunnableTask(runnable, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::scheduleOnce(void (*callback)(), const char *task_id) {
  Task *newTask = new (std::nothrow) CallbackTask(callback, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTaskAndRemoveExisting(newTask);
  return true;
}

bool Scheduler::scheduleOnce(Runnable *runnable, const char *task_id) {
  Task *newTask = new (std::nothrow) RunnableTask(runnable, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTaskAndRemoveExisting(newTask);
  return true;
}

bool Scheduler::scheduleDelayed(void (*callback)(), uint64_t delayMillis, const char *task_id) {
  Task *newTask = new (std::nothrow) CallbackTask(callback, getMillis() + delayMillis, task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::scheduleDelayed(Runnable *runnable, uint64_t delayMillis, const char *task_id) {
  Task *newTask = new (std::nothrow) RunnableTask(runnable, getMillis() + delayMillis, task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::scheduleAt(void (*callback)(), uint64_t uptimeMillis, const char *task_id) {
  Task *newTask = new (std::nothrow) CallbackTask(callback, uptimeMillis, task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::scheduleAt(Runnable *runnable, uint64_t uptimeMillis, const char *task_id) {
  Task *newTask = new (std::nothrow) RunnableTask(runnable, uptimeMillis, task_id);
  if (newTask == NULL) {
    return false;
  }
  insertTask(newTask);
  return true;
}

bool Scheduler::scheduleAtFrontOfQueue(void (*callback)(), const char *task_id) {
  Task *newTask = new (std::nothrow) CallbackTask(callback, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  lock();
  newTask->next = first;
  first = newTask;
  unlock();
  return true;
}

bool Scheduler::scheduleAtFrontOfQueue(Runnable *runnable, const char *task_id) {
  Task *newTask = new (std::nothrow) RunnableTask(runnable, getMillis(), task_id);
  if (newTask == NULL) {
    return false;
  }
  lock();
  newTask->next = first;
  first = newTask;
  unlock();
  return true;
}

bool Scheduler::isScheduled(void (*callback)()) const {
  const CallbackTask reference(callback, 0, "");
  return isTaskScheduled(&reference);
}

bool Scheduler::isScheduled(Runnable *runnable) const {
  const RunnableTask reference(runnable, 0, "");
  return isTaskScheduled(&reference);
}

bool Scheduler::isTaskScheduled(const Task *reference) const {
  bool scheduled = false;
  lock();
  for (Task *currentTask = first; currentTask != NULL; currentTask = currentTask->next) {
    if (currentTask->equalCallback(reference)) {
      scheduled = true;
      break;
    }
  }
  unlock();
  return scheduled;
}

uint64_t Scheduler::getScheduleTimeOfCurrentTask() const {
  uint64_t scheduledUptimeMillis = 0;
  lock();
  if (current != NULL) {
    scheduledUptimeMillis = current->scheduledUptimeMillis;
  }
  unlock();
  return scheduledUptimeMillis;
}

void Scheduler::removeAllTasks() {
  lock();
  Task *removed = first;
  first = NULL;
  unlock();

  destroyList(removed);
}

void Scheduler::removeCallbacks(void (*callback)()) {
  const CallbackTask reference(callback, 0, "");
  removeMatchingTasks(&reference);
}

void Scheduler::removeCallbacks(Runnable *runnable) {
  const RunnableTask reference(runnable, 0, "");
  removeMatchingTasks(&reference);
}

void Scheduler::removeMatchingTasks(const Task *reference) {
  lock();
  Task *removed = unlinkMatchingTasks(reference);
  unlock();

  destroyList(removed);
}

void Scheduler::acquireNoSleepLock() {
  lock();
  if (noSleepLocksCount != 255) {
    noSleepLocksCount++;
  }
  // else saturate: wrapping around to 0 would silently allow the CPU to sleep
  unlock();
}

void Scheduler::releaseNoSleepLock() {
  lock();
  if (noSleepLocksCount != 0) {
    noSleepLocksCount--;
  }
  unlock();
}

bool Scheduler::doesSleep() const {
  // single byte read, atomic, no lock required
  return noSleepLocksCount == 0;
}

void Scheduler::setTaskTimeout(TaskTimeout taskTimeout) {
  lock();
  this->taskTimeout = taskTimeout;
  unlock();
}

// Inserts a new task in the ordered lists of tasks.
void Scheduler::insertTask(Task *newTask) {
  lock();
  insertTaskLocked(newTask);
  unlock();
}

// Inserts a new task in the ordered lists of tasks and remove all existing tasks with the same callback
void Scheduler::insertTaskAndRemoveExisting(Task *newTask) {
  lock();
  // newTask is not in the queue yet so it cannot remove itself
  Task *removed = unlinkMatchingTasks(newTask);
  insertTaskLocked(newTask);
  unlock();

  destroyList(removed);
}

void Scheduler::insertTaskLocked(Task *newTask) {
  if (first == NULL) {
    newTask->next = NULL;
    first = newTask;
  } else if (first->scheduledUptimeMillis > newTask->scheduledUptimeMillis) {
    // insert before first
    newTask->next = first;
    first = newTask;
  } else {
    Task *previousTask = first;
    while (previousTask->next != NULL
           && previousTask->next->scheduledUptimeMillis <= newTask->scheduledUptimeMillis) {
      previousTask = previousTask->next;
    }
    // insert after previousTask
    newTask->next = previousTask->next;
    previousTask->next = newTask;
  }
}

// Unlinks every queued task that has the same callback as reference and returns them
// as a linked list. The caller destroys them outside of the critical section.
Scheduler::Task *Scheduler::unlinkMatchingTasks(const Task *reference) {
  Task *removed = NULL;
  Task *previousTask = NULL;
  Task *currentTask = first;
  while (currentTask != NULL) {
    Task *nextTask = currentTask->next;
    if (currentTask->equalCallback(reference)) {
      if (previousTask == NULL) {
        first = nextTask;
      } else {
        previousTask->next = nextTask;
      }
      currentTask->next = removed;
      removed = currentTask;
    } else {
      previousTask = currentTask;
    }
    currentTask = nextTask;
  }
  return removed;
}

void Scheduler::destroyList(Task *list) {
  while (list != NULL) {
    Task *nextTask = list->next;
    Task::destroy(list);
    list = nextTask;
  }
}

void Scheduler::setupTaskTimeoutIfConfigured() {
  lock();
  const TaskTimeout taskTimeoutLocal = taskTimeout;
  unlock();
  if (taskTimeoutLocal != NO_SUPERVISION) {
    // outside of the critical section, taskWdtEnable() allocates and may block
    taskWdtEnable(taskTimeoutLocal);
  }
}

bool Scheduler::executeNextIfTime() {
  // read the clock outside of the critical section, getMillis() may block
  const uint64_t nowMillis = getMillis();

  lock();
  if (first != NULL && first->scheduledUptimeMillis <= nowMillis) {
    current = first;
    first = current->next;
    current->next = NULL;
  }
  Task *taskToRun = current;
  unlock();

  if (taskToRun == NULL) {
    return false;
  }

  taskWdtReset();
  taskToRun->execute();
  taskWdtReset();
#ifdef SLEEP_DELAY
  lastTaskFinishedMillis = millis();
#endif
  lock();
  current = NULL;
  unlock();
  // clear current before freeing it so getScheduleTimeOfCurrentTask() cannot see a freed task
  Task::destroy(taskToRun);
  return true;
}

void Scheduler::reactivateTaskTimeoutIfRequired() {
  lock();
  const TaskTimeout taskTimeoutLocal = taskTimeout;
  unlock();
  if (taskTimeoutLocal != NO_SUPERVISION) {
    // change back to taskTimeout
    taskWdtEnable(taskTimeoutLocal);
  } else {
    // tasks are not supervised, deactivate WDT
    taskWdtDisable();
  }
}

void Scheduler::execute() {
  setupTaskTimeoutIfConfigured();
  while (true) {
    bool hasExecuted = executeNextIfTime();
    while (hasExecuted) {
      hasExecuted = executeNextIfTime();
    }

    sleepIfRequired();
    reactivateTaskTimeoutIfRequired();
  }
  // never executed so no need to deactivate the WDT
}

#endif // #ifndef LIBCALL_DEEP_SLEEP_SCHEDULER

#include "DeepSleepScheduler_esp_implementation.h"

#endif // #ifndef DEEP_SLEEP_SCHEDULER_H
