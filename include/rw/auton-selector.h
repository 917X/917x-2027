#pragma once

void addAuton(const char* name, void (*routine)());
void startAutonSelector();
void runSelectedAuton();
int getSelectedAuton();
// 917X addition, not part of RW-Template: a line of your own text on the selector screen, under the position line
void setSelectorInfo(void (*write)(char* text, int size));
