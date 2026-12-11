#ifndef TMC_DRIVER_H
#define TMC_DRIVER_H

#include <stdint.h>

bool initTMCDrivers();
bool isTMCDetected();
bool isMotorUARTRequired(bool sample);
void refreshMotorDriverModes();
bool reconfigureMotorDriver(bool sample);
// False means unavailable/failed UART read; zero status alone is not proof of health.
bool readMotorDriverStatus(bool sample, uint32_t& status);

// Diagnostic register accessors (read-only, for hardware diagnostics)
uint32_t getSampleDrvStatus();
uint32_t getTitrateDrvStatus();
uint32_t getSampleIOIN();
uint32_t getTitrateIOIN();

#endif // TMC_DRIVER_H
