/*******************************************************************************
 * rect_sequencer.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Rectifier and contactor sequencer state machine.
 *
 * Stepped every 1 ms by ISR_CPUTIMER0.
 *
 * State flow:
 *   IDLE → WAIT_GRID → PRECHARGE → CLOSE_MAIN → PWM_DELAY → RUNNING → TRIP
 *
 * Contactor GPIO assignments (from system_params.h):
 *   RECT_SS_CON_GPIO   = GPIO85  (active-low: 0 = contactor closed)
 *   RECT_MAIN_CON_GPIO = GPIO86  (active-low: 0 = contactor closed)
 *
 * Hardware requirement: The SS contactor routes the grid through a resistor
 * to limit inrush to the DC bus capacitors during precharge. Once the DC bus
 * reaches RECT_PRECHARGE_THRESH_V (held for RECT_PRECHARGE_HOLD_MS), the
 * main contactor is closed and the SS contactor opened simultaneously to
 * bypass the resistor. The SS contactor remains open for the rest of the
 * operating cycle.
 *
 * Reference: UPS_Rect_P65x sm_rec.c, AHF_P65x ahf_control.c
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"

extern volatile uint32_t g_cpu1_fault_flags;
extern volatile uint32_t g_cpu1_fault_flags_ext;
extern CpuAdcShadow_t    g_adc_shadow;

/* Contactor control macros (active-low relay driver) */
#define SS_CON_CLOSE()    GPIO_writePin(RECT_SS_CON_GPIO,   0U)
#define SS_CON_OPEN()     GPIO_writePin(RECT_SS_CON_GPIO,   1U)
#define MAIN_CON_CLOSE()  GPIO_writePin(RECT_MAIN_CON_GPIO, 0U)
#define MAIN_CON_OPEN()   GPIO_writePin(RECT_MAIN_CON_GPIO, 1U)

/*============================================================================
 * RectSeq_Init()
 * Called once from main() before interrupts are enabled.
 *===========================================================================*/
void RectSeq_Init(RectSeqCtrl_t *s)
{
    s->state              = RECT_SEQ_IDLE;
    s->timer_ms           = 0UL;
    s->grid_ok_ms         = 0UL;
    s->precharge_thresh_V = RECT_PRECHARGE_THRESH_V;
    s->enable_req         = 0U;
    s->ss_con_cmd         = 1U;   /* 1 = open  */
    s->main_con_cmd       = 1U;   /* 1 = open  */
    s->prechg_ok          = 0U;
    s->auto_retry         = 0U;
    s->grid_qual_ms_cfg        = RECT_GRID_QUAL_MS;
    s->precharge_timeout_ms_cfg = RECT_PRECHARGE_TIMEOUT_MS;
    s->precharge_hold_ms_cfg    = RECT_PRECHARGE_HOLD_MS;
    s->main_cont_delay_ms_cfg   = RECT_MAIN_CONT_DELAY_MS;
    s->pwm_delay_ms_cfg         = RECT_PWM_DELAY_MS;

    /* Ensure both contactors start open */
    SS_CON_OPEN();
    MAIN_CON_OPEN();
}

/*============================================================================
 * RectSeq_Step()  –  Called every 1 ms from ISR_CPUTIMER0
 *
 * p_r: pointer to the shared RectifierCtrl_t (reads grid_locked, drives
 *      Rectifier_Enable / Rectifier_Disable).
 *===========================================================================*/
void RectSeq_Step(RectSeqCtrl_t *s, RectifierCtrl_t *r)
{
    /* ---- Asynchronous fault trip: any latched fault leaves TRIP state ------ */
    if((g_cpu1_fault_flags != 0UL || g_cpu1_fault_flags_ext != 0UL) &&
       s->state != RECT_SEQ_IDLE  &&
       s->state != RECT_SEQ_TRIP)
    {
        Rectifier_Disable(r);
        SS_CON_OPEN();
        MAIN_CON_OPEN();
        s->ss_con_cmd   = 1U;
        s->main_con_cmd = 1U;
        s->timer_ms     = 0UL;
        s->state        = RECT_SEQ_TRIP;
        return;
    }

    switch(s->state)
    {
        /* -----------------------------------------------------------------
         * IDLE: Sit here until enable_req is asserted.
         * Both contactors remain open, rectifier PWM inhibited.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_IDLE:
        {
            if(s->enable_req)
            {
                s->grid_ok_ms = 0UL;
                s->timer_ms   = 0UL;
                s->state      = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * WAIT_GRID: Wait for SPLL lock maintained for RECT_GRID_QUAL_MS.
         * Lock lost mid-qualify restarts the qualify counter.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_WAIT_GRID:
        {
            if(!s->enable_req)
            {
                s->grid_ok_ms = 0UL;
                s->state      = RECT_SEQ_IDLE;
                break;
            }
            if(r->input_ok)
            {
                s->grid_ok_ms++;
                if(s->grid_ok_ms >= s->grid_qual_ms_cfg)
                {
                    /* 50/60 Hz auto-sensing: the SPLL has now held lock
                     * (broad 45-65 Hz window) for the full qualify period,
                     * so spll_freq_hz is a settled estimate -- classify it
                     * and narrow the acceptance window before proceeding. */
                    Rectifier_DetectGridNominal(r);
                    SS_CON_CLOSE();
                    s->ss_con_cmd  = 0U;
                    s->timer_ms    = 0UL;
                    s->prechg_ok   = 0U;
                    s->state       = RECT_SEQ_PRECHARGE;
                }
            }
            else
            {
                s->grid_ok_ms = 0UL;   /* Reset qualify if lock drops */
            }
            break;
        }

        /* -----------------------------------------------------------------
         * PRECHARGE: SS contactor closed. DC bus charges through soft-start
         * resistor. Two exit conditions:
         *   (a) vdc_total_V reaches threshold AND held for HOLD delay → advance
         *   (b) timer exceeds TIMEOUT_MS → precharge fault
         * ----------------------------------------------------------------- */
        case RECT_SEQ_PRECHARGE:
        {
            if(!s->enable_req)
            {
                SS_CON_OPEN();
                s->ss_con_cmd = 1U;
                s->state      = RECT_SEQ_IDLE;
                break;
            }

            s->timer_ms++;

            /* Timeout check */
            if(s->timer_ms >= s->precharge_timeout_ms_cfg)
            {
                SS_CON_OPEN();
                s->ss_con_cmd = 1U;
                Prot_TripAll(CPU1_FAULT_PRECHARGE_FAIL, 0UL);
                s->state = RECT_SEQ_TRIP;
                break;
            }

            /* Monitor DC bus */
            if(g_adc_shadow.vdc_total_V >= s->precharge_thresh_V)
            {
                s->prechg_ok = 1U;
            }

            /* Advance when charged AND minimum hold time elapsed */
            if(s->prechg_ok && (s->timer_ms >= s->precharge_hold_ms_cfg))
            {
                /* Open SS, close main simultaneously to bypass resistor */
                SS_CON_OPEN();
                MAIN_CON_CLOSE();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 0U;
                s->timer_ms     = 0UL;
                s->state        = RECT_SEQ_CLOSE_MAIN;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * CLOSE_MAIN: Wait RECT_MAIN_CONT_DELAY_MS for main contactor arc
         * suppression and mechanical settle before releasing PWM.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_CLOSE_MAIN:
        {
            s->timer_ms++;
            if(s->timer_ms >= s->main_cont_delay_ms_cfg)
            {
                s->timer_ms = 0UL;
                s->state    = RECT_SEQ_PWM_DELAY;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * PWM_DELAY: Additional stabilisation delay (RECT_PWM_DELAY_MS = 2 s)
         * before enabling rectifier PWM — allows DC bus to settle and avoids
         * large transient currents on first switch.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_PWM_DELAY:
        {
            s->timer_ms++;
            if(s->timer_ms >= s->pwm_delay_ms_cfg)
            {
                Rectifier_Enable(r);
                s->timer_ms = 0UL;
                s->state    = RECT_SEQ_RUNNING;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * RUNNING: Normal rectifier operation.
         * Deassert enable_req for controlled shutdown (no fault).
         * Fault path handled at the top of this function.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_RUNNING:
        {
            if(!s->enable_req)
            {
                Rectifier_Disable(r);
                MAIN_CON_OPEN();
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->state        = RECT_SEQ_IDLE;
            }
            else if(!r->input_ok)
            {
                Rectifier_Disable(r);
                SS_CON_OPEN();
                MAIN_CON_OPEN();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->grid_ok_ms   = 0UL;
                s->state        = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * TRIP: Fault latched. Both contactors open, rectifier inhibited.
         *
         * Recovery paths:
         *  Manual : operator clears faults via CPU2 (Prot_Reset called
         *           externally), then re-asserts enable_req.
         *  Auto   : s->auto_retry = 1 → wait 5 s, call Prot_Reset, restart.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_TRIP:
        {
            s->timer_ms++;

            if(s->auto_retry && s->timer_ms >= 5000UL)
            {
                Prot_Reset();
                s->timer_ms = 0UL;
                if(g_cpu1_fault_flags == 0UL && g_cpu1_fault_flags_ext == 0UL)
                {
                    s->grid_ok_ms = 0UL;
                    s->state      = RECT_SEQ_WAIT_GRID;
                }
                /* Else: fault persists — timer reset, will retry again in 5 s */
            }
            else if(!s->auto_retry &&
                    g_cpu1_fault_flags == 0UL && g_cpu1_fault_flags_ext == 0UL &&
                    s->enable_req)
            {
                /* Manual reset already performed by operator via Prot_Reset() */
                s->timer_ms   = 0UL;
                s->grid_ok_ms = 0UL;
                s->state      = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        default:
            s->state = RECT_SEQ_IDLE;
            break;
    }
}
