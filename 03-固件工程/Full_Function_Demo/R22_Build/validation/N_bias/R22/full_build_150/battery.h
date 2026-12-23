/* Fixed 6S battery reading for [BAT] telemetry; ADC/DMA is not exercised. */
#ifndef HOST_FULL_BATTERY_H
#define HOST_FULL_BATTERY_H
#include <stdint.h>
uint32_t Battery_GetVoltage_mV(void);
uint32_t Battery_GetCellVoltage_mV(void);
uint8_t Battery_GetSOC(void);
uint16_t Battery_GetRaw(void);
uint8_t Battery_IsValid(void);
#endif /* HOST_FULL_BATTERY_H */
