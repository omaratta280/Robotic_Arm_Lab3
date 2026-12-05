// Compiles the unmodified firmware sketch for the PC (see Arduino_host_stub.h).
#include "Arduino_host_stub.h"
#include FIRMWARE_PATH
int main() {
  setup();
  for (;;) {
    loop();
    if (Serial.eof) { loop(); return 0; }
    usleep(200);
  }
}
