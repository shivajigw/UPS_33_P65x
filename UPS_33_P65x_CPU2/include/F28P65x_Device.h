/*******************************************************************************
 * F28P65x_Device.h
 * CPU2 compatibility header for C2000Ware 6.x naming differences.
 ******************************************************************************/
#ifndef F28P65X_DEVICE_H
#define F28P65X_DEVICE_H

#include <stdbool.h>
#include "system_params.h"

#ifdef __TI_COMPILER_VERSION__

#include "driverlib.h"
#include "device.h"

#define UPS_RAMFUNC __attribute__((ramfunc))

#define IPC_CPU1_L_CPU2_R_BASE  IPC_CPU1_L_CPU2_R
#define IPC_CPU2_L_CPU1_R_BASE  IPC_CPU2_L_CPU1_R
#define INT_IPC_1               INT_CIPC1

#define GPIO_42_USB0DM          GPIO_42_GPIO42
#define GPIO_43_USB0DP          GPIO_43_GPIO43

#define GPIO_setMasterCore(pin, core) \
    GPIO_setControllerCore((pin), (core))

#else

#define UPS_RAMFUNC

#endif /* __TI_COMPILER_VERSION__ */

#endif /* F28P65X_DEVICE_H */
