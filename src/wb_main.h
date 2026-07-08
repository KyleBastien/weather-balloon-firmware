#ifndef WB_MAIN_H
#define WB_MAIN_H

// Top-level orchestration extracted from the .ino so it can be driven and
// coverage-measured on a host. The sketch's setup()/loop() forward here.

void wbSetup();
void wbLoop();

#endif // WB_MAIN_H
