#pragma once
#include <stdint.h>

// After boot or any safety stop, require DISARM at zero throttle, followed
// by a separate ARM request at zero throttle. A held ARM cannot unlock it.
struct SafetyInterlock {
  bool armed = false;
  bool ready = false;
  bool previousArm = true;

  void lock() { armed = false; ready = false; previousArm = true; }

  void accept(bool armRequest, bool disarmRequest, bool throttleLow) {
    if (disarmRequest) {
      armed = false;
      ready = throttleLow;
      previousArm = false;
      return;
    }
    if (armRequest && !previousArm) {
      armed = ready && throttleLow;
      ready = false; // A rejected high-throttle edge must be retried via DISARM.
    }
    previousArm = armRequest;
  }
};
