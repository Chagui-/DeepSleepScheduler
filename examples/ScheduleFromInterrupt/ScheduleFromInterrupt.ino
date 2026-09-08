/*
   Reacts to a GPIO interrupt.

   The schedule methods allocate memory, and malloc() is not allowed in an ISR on
   ESP32, so the ISR only sets a flag and a polling task does the scheduling. The
   interrupt still wakes the CPU up from light sleep on its own.
*/
#include <DeepSleepScheduler.h>
#include <esp_sleep.h>

#define INTERRUPT_PIN 4

volatile bool interruptPending = false;

void IRAM_ATTR isrInterruptPin() {
  interruptPending = true;
  // detach interrupt to prevent executing it multiple
  // time when touching more more than once.
  detachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN));
}

void ledOn() {
  digitalWrite(LED_BUILTIN, HIGH);
  scheduler.scheduleDelayed(ledOff, 2000);
}

void ledOff() {
  digitalWrite(LED_BUILTIN, LOW);
  attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), isrInterruptPin, FALLING);
}

void checkInterrupt() {
  if (interruptPending) {
    interruptPending = false;
    scheduler.scheduleOnce(ledOn);
  }
  scheduler.scheduleDelayed(checkInterrupt, 100);
}

void setup() {
  // wake up from light and deep sleep using ext0 (4 low)
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_4, LOW);

  pinMode(INTERRUPT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), isrInterruptPin, FALLING);
  pinMode(LED_BUILTIN, OUTPUT);
  scheduler.schedule(checkInterrupt);
}

void loop() {
  scheduler.execute();
}
