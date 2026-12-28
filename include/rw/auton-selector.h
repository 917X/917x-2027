#pragma once

void addAuton(const char* name, void (*routine)());
void startAutonSelector();
void runSelectedAuton();
int getSelectedAuton();
// 917X addition, not part of RW-Template: picks a routine by name, like tapping it. After startAutonSelector(), it
// makes that routine the one every boot starts on, instead of the one the SD card remembers
void selectAuton(const char* name);
// 917X addition, not part of RW-Template: a line of your own text on the selector screen, under the position line.
// line 2 goes under line 1
void setSelectorInfo(void (*write)(char* text, int size), int line = 1);
