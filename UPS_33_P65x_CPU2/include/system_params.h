/*******************************************************************************
 * system_params.h
 * TMS320F28P650DK8 - UPS_33_P65x CPU2
 * Shared clock definitions needed by CPU2 communication/peripheral modules.
 ******************************************************************************/
#ifndef SYSTEM_PARAMS_H
#define SYSTEM_PARAMS_H

#define CPU_FREQ_MHZ    200UL
#define CPU_FREQ_HZ     (CPU_FREQ_MHZ * 1000000UL)
#define LSPCLK_HZ       (CPU_FREQ_HZ / 4UL)

#endif /* SYSTEM_PARAMS_H */
