#include <assert.h>
#include "../firmware/receiver/plane_receiver/SafetyInterlock.h"

int main() {
  SafetyInterlock gate;
  // A transmitter already in ARM at receiver boot cannot start the motor.
  gate.accept(true, false, true);
  gate.accept(true, false, true);
  assert(!gate.armed);
  gate.accept(false, true, true);
  gate.accept(true, false, true);
  assert(gate.armed);
  // RF timeout / invalid packet / sensor fault all call lock().
  gate.lock();
  for (int i = 0; i < 100; ++i) gate.accept(true, false, true);
  assert(!gate.armed);
  // Low throttle alone is not enough after a rejected high-throttle arm edge.
  gate.accept(false, true, true);
  gate.accept(true, false, false);
  gate.accept(true, false, true);
  assert(!gate.armed);
  gate.accept(false, true, true);
  gate.accept(true, false, true);
  assert(gate.armed);
  // DISARM must stop immediately even while throttle is high.
  gate.accept(false, true, false);
  assert(!gate.armed && !gate.ready);
  gate.accept(true, false, true);
  assert(!gate.armed);
  gate.accept(false, true, true);
  gate.accept(true, false, true);
  assert(gate.armed);
}
