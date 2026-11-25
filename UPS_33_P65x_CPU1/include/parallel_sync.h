/*******************************************************************************
 * parallel_sync.h
 * TMS320F28P650DK8  -  UPS_33_P65x  CPU1
 * Parallel-unit low-frequency fundamental sync (master/slave), ported from
 * UPS_Inv_P65x's runSyncControl()/runBusSyncPLL(). PWM-carrier sync
 * (GPIO103/ECAP4) is wired for monitoring only in this pass -- see
 * parallel_sync.c header comment for what is and isn't implemented.
 ******************************************************************************/
#ifndef PARALLEL_SYNC_H
#define PARALLEL_SYNC_H

#include <stdint.h>
#include "ups_control.h"    /* SogiPll_t */

#define SYNC_SLAVE   0U
#define SYNC_MASTER  1U

void     ParallelSync_Setup(void);
void     ParallelSync_Update(void);

/* 1 = this unit's islanded frequency/phase is locked to the parallel bus
 * master (GPIO35/41). Inverter_Step() checks this before deciding whether
 * to drive the bypass PLL's islanded free-run from the bus sync instead of
 * running free at nominal frequency. */
uint16_t ParallelSync_IsLocked(void);

/* 1 = parallel cable detected (GPIO31, "Steck_Ok"). */
uint16_t ParallelSync_IsCableConnected(void);

/* 1 = a valid PWM-carrier edge is being received on GPIO103/ECAP4.
 * Monitoring only in this pass -- no corrective action is taken from it. */
uint16_t ParallelSync_IsCarrierSignalOk(void);

/* Drives pll->theta_internal/omega_internal from the parallel bus sync
 * instead of free-running at nominal. Call this in place of
 * SogiPll_IslandedRun(pll, ts) when ParallelSync_IsLocked() is true;
 * otherwise call SogiPll_IslandedRun() unchanged. */
void     ParallelSync_DriveIslandedPll(SogiPll_t *pll, float ts);

#endif /* PARALLEL_SYNC_H */
