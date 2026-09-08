#define SUPERVISION_CALLBACK
#include <DeepSleepScheduler.h>

void block() {
  while (1);
}

class SupervisionCallback: public Runnable {
    void run() {
      // This method is dispatched from the esp_timer task and not from an
      // interrupt, so delay() and flash access (Serial, SD, ...) are allowed.
      // Use it to record why the device is about to restart.
      Serial.println(F("task ran too long, restarting"));
      Serial.flush();
      digitalWrite(LED_BUILTIN, HIGH);
      delay(500);
      // ESP_ERROR_CHECK() restarts the CPU when this method returns
    }
};

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  scheduler.setTaskTimeout(TIMEOUT_2S);
  scheduler.setSupervisionCallback(new SupervisionCallback());
  scheduler.scheduleDelayed(block, 1000);
}

void loop() {
  scheduler.execute();
}
