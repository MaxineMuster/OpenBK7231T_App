#pragma once

// BL0937 pin finder: finds candidates for CF, CF1 and SEL on pins that have no role yet.
// Console command: BL0937_PinScan [stop|apply|<pin> <pin> ...]

void BL0937Scan_Init(void);           // registers the command (call from BL0937_Init)
void BL0937Scan_RunEverySecond(void); // state machine, one step per second
int  BL0937Scan_IsActive(void);       // 1 while a scan is running
