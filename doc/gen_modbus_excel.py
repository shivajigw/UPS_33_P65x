"""
gen_modbus_excel.py
Generate UPS_33_P65x Modbus register map Excel sheet from modbus_regs.h definitions.
Run: python gen_modbus_excel.py
Output: modbus_register_map.xlsx (same directory as this script)
"""

import openpyxl
from openpyxl.styles import (Font, PatternFill, Alignment, Border, Side,
                              GradientFill)
from openpyxl.utils import get_column_letter
import os

# ---------------------------------------------------------------------------
# Colour palette
# ---------------------------------------------------------------------------
CLR_HEADER      = "1F4E79"   # dark navy
CLR_HDR_TXT     = "FFFFFF"
CLR_GROUP_BAND  = {
    "Identity":       "D9E1F2",
    "Version":        "D9E1F2",
    "Inv Nominal":    "E2EFDA",
    "Inv User":       "E2EFDA",
    "Inv Cal":        "FFF2CC",
    "Inv Off Cal":    "FFF2CC",
    "Inv Alarm":      "FCE4D6",
    "Inv Harm":       "EDEDED",
    "Inv PID":        "D6E4BC",
    "Op Mode":        "EAD1DC",
    "Inv Expert":     "DAEEF3",
    "Rect Nominal":   "E2EFDA",
    "Rect User":      "E2EFDA",
    "Rect Cal":       "FFF2CC",
    "Rect ADC Cal":   "FFF2CC",
    "Rect Alarm":     "FCE4D6",
    "Rect Harm":      "EDEDED",
    "Rect PID":       "D6E4BC",
    "Rect Op Mode":   "EAD1DC",
    "Rect Expert":    "DAEEF3",
    # Metering sheet
    "Metering":       "D9E1F2",
}
CLR_RES         = "F2F2F2"   # reserved / padding rows

def thin_border():
    s = Side(style="thin", color="BFBFBF")
    return Border(left=s, right=s, top=s, bottom=s)

def cell_fill(hex_color):
    return PatternFill("solid", fgColor=hex_color)

# ---------------------------------------------------------------------------
# Register data
# Column order: reg#, hex, group, field, description, type, scale, unit,
#               default, access, notes
# ---------------------------------------------------------------------------
# type: "uint16" | "int16" | "float32" | "bitmap" | "direct" | "reserved"
# For float32: reg# is LOW word; the next address is HIGH word (noted)

HOLD_REGS = []

def add(addr, group, field, desc, dtype, scale, unit, default="", access="R/W", notes=""):
    HOLD_REGS.append((addr, group, field, desc, dtype, scale, unit,
                      str(default), access, notes))

def add_res(addr, group, n=1):
    for i in range(n):
        HOLD_REGS.append((addr + i, group, f"reserved", "Reserved", "reserved",
                          "-", "-", "-", "R/W", ""))

def add_pid(base, group, loop_name, loop_desc):
    """Add one PID loop (5 float params = 10 registers)."""
    fields = [
        ("kp",      "Proportional gain",  ""),
        ("ki",      "Integral gain",      ""),
        ("kd",      "Derivative gain",    ""),
        ("out_max", "Output upper clamp", ""),
        ("out_min", "Output lower clamp (typically negative)", ""),
    ]
    for idx, (fname, fdesc, fdef) in enumerate(fields):
        lo = base + idx * 2
        HOLD_REGS.append((lo, group,
                          f"{loop_name}.{fname}",
                          f"{loop_desc} – {fdesc}",
                          "float32", "direct (IEEE 754)",
                          "–", fdef, "R/W",
                          f"Lo word @ {lo:#06x}, Hi word @ {lo+1:#06x}"))

# ===========================================================================
# IDENTITY  0–2
# ===========================================================================
g = "Identity"
add(0,  g, "product_id",    "Product identifier",              "direct", "direct",   "–",    "",    "R/W")
add(1,  g, "system_rating", "System rating",                   "uint16", "×0.1",     "kVA",  "330")
add(2,  g, "serial_no",     "Serial number",                   "direct", "direct",   "–",    "")

# ===========================================================================
# VERSION  3–6
# ===========================================================================
g = "Version"
add(3,  g, "dsp_version",     "DSP firmware version",          "direct", "direct",   "–",   "1")
add(4,  g, "display_version", "Display firmware version",      "direct", "direct",   "–",   "1")
add_res(5, g, 2)

# ===========================================================================
# INV NOMINAL  7–16
# ===========================================================================
g = "Inv Nominal"
add(7,  g, "nominal_kw",     "Nominal active power",           "uint16", "×0.1",     "kW",  "300")
add(8,  g, "nominal_kva",    "Nominal apparent power",         "uint16", "×0.1",     "kVA", "330")
add(9,  g, "nominal_out_v",  "Nominal output voltage (L-N)",  "uint16", "×0.1",     "V",   "2300")
add(10, g, "out_freq",       "Output frequency",              "uint16", "×0.1",     "Hz",  "500")
add(11, g, "modbus_id",      "Inverter Modbus slave ID",      "direct", "direct",   "–",   "1")
add_res(12, g, 5)

# ===========================================================================
# INV USER  17–41
# ===========================================================================
g = "Inv User"
add(17, g, "test_mode",          "Test mode (0=normal, 1=test)",    "direct", "direct", "–",    "0")
add(18, g, "out_uv",             "Output UV trip level",            "uint16", "×0.1",   "V",    "1800")
add(19, g, "out_ov",             "Output OV trip level",            "uint16", "×0.1",   "V",    "2800")
add(20, g, "out_uv_delay",       "Output UV trip delay",            "uint16", "direct", "ms",   "100")
add(21, g, "out_ov_delay",       "Output OV trip delay",            "uint16", "direct", "ms",   "100")
add(22, g, "out_ok_voltage",     "Output OK confirm level",         "uint16", "×0.1",   "V",    "2300")
add(23, g, "out_ok_delay",       "Output OK confirm delay",         "uint16", "direct", "ms",   "100")
add(24, g, "out_voltage_ref",    "Output voltage reference",        "uint16", "×0.1",   "V",    "2300")
add(25, g, "bypass_uv",          "Bypass UV trip level",            "uint16", "×0.1",   "V",    "1800")
add(26, g, "bypass_ov",          "Bypass OV trip level",            "uint16", "×0.1",   "V",    "2800")
add(27, g, "bypass_freq_min",    "Bypass minimum frequency",        "uint16", "×0.1",   "Hz",   "450")
add(28, g, "bypass_freq_max",    "Bypass maximum frequency",        "uint16", "×0.1",   "Hz",   "550")
add(29, g, "bypass_uv_delay",    "Bypass UV trip delay",            "uint16", "direct", "ms",   "100")
add(30, g, "bypass_ov_delay",    "Bypass OV trip delay",            "uint16", "direct", "ms",   "100")
add(31, g, "bypass_freq_delay",  "Bypass frequency trip delay",     "uint16", "direct", "ms",   "100")
add(32, g, "bypass_fail_delay",  "Bypass fail confirm delay",       "uint16", "direct", "ms",   "100")
add(33, g, "bypass_ok_voltage",  "Bypass OK confirm level",         "uint16", "×0.1",   "V",    "2300")
add(34, g, "bypass_ok_delay",    "Bypass OK confirm delay",         "uint16", "direct", "ms",   "100")
add(35, g, "ss_con_on_v",        "SS contactor engage voltage",     "uint16", "×0.1",   "V",    "")
add_res(36, g, 6)

# ===========================================================================
# INV CAL  42–77
# ===========================================================================
g = "Inv Cal"
cal_note = "Cal factor: Raw×0.001 → scale (1000=1.000=nominal)"
for addr, field in enumerate(
        ["out_v_u_cal","out_v_v_cal","out_v_w_cal",
         "out_i_u_cal","out_i_v_cal","out_i_w_cal",
         "out_kw_u_cal","out_kw_v_cal","out_kw_w_cal",
         "inv_v_u_cal","inv_v_v_cal","inv_v_w_cal",
         "inv_i_u_cal","inv_i_v_cal","inv_i_w_cal",
         "bypass_v_r_cal","bypass_v_y_cal","bypass_v_b_cal",
         "dc_v_pos_cal","dc_v_neg_cal"], start=42):
    sensor = field.replace("_cal","")
    add(addr, g, field, f"{sensor} calibration factor", "uint16", "×0.001", "–", "1000", "R/W", cal_note)
# Full-scale maxima
for addr, field, desc, unit in [
        (62,"out_v_max","Output voltage full-scale","V"),
        (63,"out_i_max","Output current full-scale","A"),
        (64,"inv_v_max","Inverter voltage full-scale","V"),
        (65,"inv_i_max","Inverter current full-scale","A"),
        (66,"bypass_v_max","Bypass voltage full-scale","V"),
        (67,"dc_v_pos_max","DC positive rail full-scale","V"),
        (68,"dc_v_neg_max","DC negative rail full-scale","V")]:
    add(addr, g, field, desc, "uint16", "×0.1", unit, "", "R/W")
# Delta-I trims (signed)
for addr, field in [(69,"delta_i_u"),(70,"delta_i_v"),(71,"delta_i_w")]:
    add(addr, g, field, f"Delta current {field[-1].upper()} trim (signed)", "int16", "×0.1", "A", "0", "R/W")
add_res(72, g, 6)

# ===========================================================================
# INV OFF CAL  78–103
# ===========================================================================
g = "Inv Off Cal"
off_fields = [
    "out_v_u_off","out_v_v_off","out_v_w_off",
    "out_i_u_off","out_i_v_off","out_i_w_off",
    "inv_v_u_off","inv_v_v_off","inv_v_w_off",
    "inv_i_u_off","inv_i_v_off","inv_i_w_off",
    "bypass_v_r_off","bypass_v_y_off","bypass_v_b_off",
    "dc_v_pos_off","dc_v_neg_off",
    "bypass_i_r_off","bypass_i_y_off","bypass_i_b_off",
    "delta_i_u_off","delta_i_v_off","delta_i_w_off",
]
for addr, field in enumerate(off_fields, start=78):
    add(addr, g, field, f"{field.replace('_off','')} ADC offset (signed)", "int16", "×0.1", "–", "0", "R/W")
add_res(101, g, 3)

# ===========================================================================
# INV ALARM  104–134
# ===========================================================================
g = "Inv Alarm"
add(104, g, "dc_ok_level",        "DC bus OK confirm level",            "uint16", "×0.1",  "V",   "6500")
add(105, g, "dc_ov_level",        "DC OV trip level",                   "uint16", "×0.1",  "V",   "8500")
add(106, g, "dc_ov_delay",        "DC OV trip delay",                   "uint16", "direct","ms",  "50")
add(107, g, "dc_uv_level",        "DC UV trip level",                   "uint16", "×0.1",  "V",   "5500")
add(108, g, "dc_uv_delay",        "DC UV trip delay",                   "uint16", "direct","ms",  "100")
add(109, g, "overload_110_time",  "Overload 110% time limit",           "uint16", "×0.1",  "s",   "600")
add(110, g, "overload_125_time",  "Overload 125% time limit",           "uint16", "×0.1",  "s",   "100")
add(111, g, "overload_150_time",  "Overload 150% time limit",           "uint16", "×0.1",  "s",   "10")
add(112, g, "ot_trip_level",      "Over-temperature trip level",        "uint16", "×0.1",  "°C",  "900")
add(113, g, "ot_alarm_level",     "Over-temperature alarm level",       "uint16", "×0.1",  "°C",  "800")
add(114, g, "ot_trip_delay",      "Over-temperature trip delay",        "uint16", "direct","ms",  "1000")
add(115, g, "oc_delay",           "Over-current trip delay",            "uint16", "direct","ms",  "50")
add(116, g, "rev_pwr_trip_limit", "Reverse power trip limit",           "uint16", "×0.1",  "kW",  "100")
add(117, g, "rev_pwr_trip_delay", "Reverse power trip delay",           "uint16", "direct","ms",  "500")
add(118, g, "dsat_disable",       "DSAT disable (0=enabled, 1=disabled)","direct","direct","–",   "0")
add(119, g, "dsat_level",         "DSAT detection level",               "uint16", "×0.1",  "V",   "150")
add(120, g, "dsat_delay",         "DSAT confirmation delay",            "uint16", "direct","ms",  "10")
add(121, g, "auto_offset_cal",    "Trigger auto ADC offset calibration","direct", "direct","0/1", "0")
add(122, g, "bypass_phase_rev_en","Allow transfer on phase reversal",   "direct", "direct","0/1", "0")
add_res(123, g, 12)

# ===========================================================================
# INV HARM  135–150
# ===========================================================================
g = "Inv Harm"
harm_orders = [3,5,7,9,11,13,15,17]
for i, order in enumerate(harm_orders):
    add(135+i, g, f"harm_{order}th",
        f"{order}th harmonic injection enable", "direct","direct","0/1","0","R/W")
add_res(143, g, 8)

# ===========================================================================
# INV PID  151–190  (float, 4 loops × 5 params × 2 regs)
# ===========================================================================
g = "Inv PID"
pid_inv_loops = [
    (151, "op_v_pos_iq", "Output voltage – positive seq iq (reactive)"),
    (161, "op_v_pos_id", "Output voltage – positive seq id (active)"),
    (171, "op_v_neg_iq", "Output voltage – negative seq iq"),
    (181, "op_v_neg_id", "Output voltage – negative seq id"),
]
for base, loop, desc in pid_inv_loops:
    add_pid(base, g, loop, desc)

# ===========================================================================
# OP MODE  191–200
# ===========================================================================
g = "Op Mode"
add(191, g, "open_loop",      "Open loop (test) mode",          "direct","direct","0/1","0")
add(192, g, "stand_alone",    "Stand-alone (island) mode",      "direct","direct","0/1","0")
add(193, g, "grid_tied",      "Grid-tied (PQ) mode",            "direct","direct","0/1","0")
add(194, g, "dg_mode",        "Diesel generator support mode",  "direct","direct","0/1","0")
add(195, g, "di_mode",        "DI (diesel input) mode",         "direct","direct","0/1","0")
add(196, g, "smart_di_mode",  "Smart DI mode",                  "direct","direct","0/1","0")
add(197, g, "dc_balancer",    "DC balancer enable",             "direct","direct","0/1","0")
add_res(198, g, 3)

# ===========================================================================
# INV EXPERT  201–236
# ===========================================================================
g = "Inv Expert"
add(201, g, "sw_freq_inv",          "Inverter switching frequency",        "uint16","direct","Hz",  "8000")
add(202, g, "sampling_freq",        "Control sampling frequency",          "uint16","direct","Hz",  "16000")
add(203, g, "dead_band",            "Gate driver dead-band",               "uint16","direct","ns",  "200")
add(204, g, "reactive_pwr_ref",     "Reactive power reference",            "int16", "×0.1", "kVAr","0")
add(205, g, "active_pwr_ref",       "Active power reference",              "int16", "×0.1", "kW",  "0")
add(206, g, "slew_rate",            "Output voltage reference slew rate",  "uint16","×0.1", "V/s", "1000")
add(207, g, "g_vff",               "Voltage feed-forward gain",           "uint16","×0.001","–",  "1000")
add(208, g, "g_hc",                "Harmonic compensator gain",           "uint16","×0.001","–",  "500")
add(209, g, "g_vref",              "Voltage reference scaling gain",      "uint16","×0.001","–",  "1000")
add(210, g, "g_delta_i",           "Delta-current injector gain",         "uint16","×0.001","–",  "0")
add(211, g, "g_iff",               "Current feed-forward gain",           "uint16","×0.001","–",  "500")
add(212, g, "g_iz",                "Zero-sequence current gain",          "uint16","×0.001","–",  "0")
add(213, g, "g_invc",              "Inverter controller gain",            "uint16","×0.001","–",  "1000")
add(214, g, "filter_vdc_ff",       "VDC feed-forward filter time constant","uint16","×0.001","–", "100")
add(215, g, "inst_curr_loop_gain", "Instantaneous current loop gain",     "uint16","×0.001","–",  "500")
add(216, g, "g_vdc",               "DC bus voltage regulator gain",       "uint16","×0.001","–",  "100")
add(217, g, "dc_voltage_ref",      "DC bus voltage reference",            "uint16","×0.1",  "V",  "7000")
add(218, g, "rated_current",       "Inverter rated current",              "uint16","×0.1",  "A",  "")
add(219, g, "peak_curr_limit",     "Peak current limit",                  "uint16","×0.1",  "A",  "")
add(220, g, "inv_voltage_ref",     "Inverter output voltage reference",   "uint16","×0.1",  "V",  "2300")
add(221, g, "offset_phase1",       "Phase 1 angle offset (signed)",       "int16", "×0.001","–",  "0")
add(222, g, "offset_phase2",       "Phase 2 angle offset (signed)",       "int16", "×0.001","–",  "0")
add(223, g, "offset_phase3",       "Phase 3 angle offset (signed)",       "int16", "×0.001","–",  "0")
add(224, g, "offset_gain",         "Offset injection gain",               "uint16","×0.001","–",  "0")
add(225, g, "retransfer_v_diff",   "Retransfer max voltage difference",   "uint16","×0.1",  "V",  "50")
add(226, g, "retransfer_overlap_dly","Retransfer overlap delay",          "uint16","direct","ms",  "20")
add(227, g, "sync_freq_diff",      "Max synchronisation frequency diff",  "uint16","×0.1",  "Hz", "2")
add(228, g, "transfer_delay",      "Pre-transfer synchronisation time",   "uint16","direct","ms",  "200")
add(229, g, "sync_phase",          "Synchronisation phase target",        "int16", "×0.1", "deg","0")
add(230, g, "sync_phase_lock_range","Synchronisation phase lock band",    "uint16","×0.1", "deg","5")
add(231, g, "line_drop_comp",      "Line drop compensation gain",         "uint16","×0.001","–",  "0")
add(232, g, "async_transfer_delay","Asynchronous (fast) transfer delay",  "uint16","direct","ms",  "50")
add_res(233, g, 4)

# ===========================================================================
# RECT NOMINAL  237–250
# ===========================================================================
g = "Rect Nominal"
add(237, g, "nominal_input_v",  "Nominal input voltage (L-N)",        "uint16","×0.1","V",   "2300")
add(238, g, "modbus_id",        "Rectifier Modbus slave ID",          "direct","direct","–",  "2")
add(239, g, "rect_frequency",   "Rectifier input frequency",          "uint16","×0.1","Hz",  "500")
add(240, g, "nominal_kw",       "Nominal input active power",         "uint16","×0.1","kW",  "300")
add(241, g, "nominal_kva",      "Nominal input apparent power",       "uint16","×0.1","kVA", "330")
add_res(242, g, 9)

# ===========================================================================
# RECT USER  251–288
# ===========================================================================
g = "Rect User"
add(251, g, "test_mode",            "Test mode (0=normal, 1=test)",             "direct","direct","–",    "0")
add(252, g, "batt_ah",              "Battery capacity",                          "uint16","direct","Ah",   "")
add(253, g, "batt_type",            "Battery type code",                         "direct","direct","–",    "")
add(254, g, "no_of_cells",          "Number of cells in series",                 "uint16","direct","–",    "")
add(255, g, "batt_float_v",         "Float charge voltage",                      "uint16","×0.1",  "V",   "")
add(256, g, "batt_boost_v",         "Boost charge voltage",                      "uint16","×0.1",  "V",   "")
add(257, g, "batt_ext_boost_v",     "Extended boost charge voltage",             "uint16","×0.1",  "V",   "")
add(258, g, "batt_chg_current",     "Battery charge current limit",              "uint16","×0.1",  "A",   "")
add(259, g, "batt_low_trip_v",      "Battery low trip voltage",                  "uint16","×0.1",  "V",   "")
add(260, g, "batt_low_pre_alarm_v", "Battery low pre-alarm voltage",             "uint16","×0.1",  "V",   "")
add(261, g, "batt_nominal_v",       "Battery nominal voltage",                   "uint16","×0.1",  "V",   "")
add(262, g, "batt_temp_comp",       "Battery temperature compensation",          "uint16","×0.1",  "mV/cell/°C","")
add(263, g, "batt_low_level_delay", "Battery low level trip delay",              "uint16","direct","ms",  "5000")
add(264, g, "boost_charge_time",    "Boost charge duration",                     "uint16","×0.1",  "min", "")
add(265, g, "batt_high_trip_delay", "Battery high voltage trip delay",           "uint16","direct","ms",  "100")
add(266, g, "batt_ok_level_delay",  "Battery OK confirm delay",                  "uint16","direct","ms",  "500")
add(267, g, "input_uv",             "Input UV trip threshold",                   "uint16","×0.1",  "V",   "1800")
add(268, g, "input_ov",             "Input OV trip threshold",                   "uint16","×0.1",  "V",   "2800")
add(269, g, "input_freq_min",       "Input minimum frequency",                   "uint16","×0.1",  "Hz",  "450")
add(270, g, "input_freq_max",       "Input maximum frequency",                   "uint16","×0.1",  "Hz",  "550")
add(271, g, "input_uv_delay",       "Input UV trip delay",                       "uint16","direct","ms",  "500")
add(272, g, "input_ov_delay",       "Input OV trip delay",                       "uint16","direct","ms",  "100")
add(273, g, "input_freq_delay",     "Input frequency trip delay",                "uint16","direct","ms",  "500")
add(274, g, "input_fail_delay",     "Input fail confirm delay",                  "uint16","direct","ms",  "100")
add(275, g, "input_ok_v",           "Input OK confirm voltage",                  "uint16","×0.1",  "V",   "2100")
add(276, g, "input_ok_delay",       "Input OK confirm delay",                    "uint16","direct","ms",  "5000")
add(277, g, "fast_mains_fail_level","Fast mains fail detect level",              "uint16","×0.1",  "V",   "")
add(278, g, "fast_mains_fail_delay","Fast mains fail confirm delay",             "uint16","direct","ms",  "")
add(279, g, "ss_con_on_v",          "SS contactor engage voltage",               "uint16","×0.1",  "V",   "")
add(280, g, "fast_mains_ov_level",  "Fast mains OV detect level",               "uint16","×0.1",  "V",   "")
add(281, g, "batt_ov",              "Battery OV trip voltage",                   "uint16","×0.1",  "V",   "")
add(282, g, "batt_test_dchg_pwr",   "Battery test discharge power",              "uint16","×0.1",  "kW",  "")
add(283, g, "batt_test_dod_pct",    "Battery test depth of discharge",           "uint16","×0.1",  "%",   "")
add(284, g, "walk_in_time",         "Rectifier walk-in ramp time",               "uint16","direct","ms",  "5000")
add(285, g, "batt_capacity_pct",    "Estimated battery capacity",                "uint16","×0.1",  "%",   "")
add(286, g, "batt_temp_sensor_en",  "Battery temperature sensor enable",         "direct","direct","0/1", "0")
add_res(287, g, 2)

# ===========================================================================
# RECT CAL  289–326
# ===========================================================================
g = "Rect Cal"
rect_cal_fields = [
    ("input_i_r_cal","Input current R cal factor"),
    ("input_i_y_cal","Input current Y cal factor"),
    ("input_i_b_cal","Input current B cal factor"),
    ("input_v_r_cal","Input voltage R cal factor"),
    ("input_v_y_cal","Input voltage Y cal factor"),
    ("input_v_b_cal","Input voltage B cal factor"),
    ("input_kw_r_cal","Input kW R cal factor"),
    ("input_kw_y_cal","Input kW Y cal factor"),
    ("input_kw_b_cal","Input kW B cal factor"),
    ("batt_v_pos_cal","Battery voltage positive cal factor"),
    ("batt_v_neg_cal","Battery voltage negative cal factor"),
    ("batt_i_chg_pos_cal","Battery charge current positive cal factor"),
    ("batt_i_dchg_pos_cal","Battery discharge current positive cal factor"),
    ("batt_i_chg_neg_cal","Battery charge current negative cal factor"),
    ("batt_i_dchg_neg_cal","Battery discharge current negative cal factor"),
    ("dc_v_pos_cal","DC positive rail cal factor"),
    ("dc_v_neg_cal","DC negative rail cal factor"),
    ("rect_bridge_i_r_cal","Rectifier bridge current R cal factor"),
    ("rect_bridge_i_y_cal","Rectifier bridge current Y cal factor"),
    ("rect_bridge_i_b_cal","Rectifier bridge current B cal factor"),
    ("boost1_bridge_i_cal","Boost 1 bridge current cal factor"),
    ("boost2_bridge_i_cal","Boost 2 bridge current cal factor"),
]
for i, (field, desc) in enumerate(rect_cal_fields):
    add(289+i, g, field, desc, "uint16","×0.001","–","1000","R/W", "Cal factor: 1000=nominal")
# Full-scale maxima
rect_max_fields = [
    (311,"input_i_max","Input current full-scale","A"),
    (312,"input_v_max","Input voltage full-scale","V"),
    (313,"input_kw_max","Input kW full-scale","kW"),
    (314,"batt_v_max","Battery voltage full-scale","V"),
    (315,"batt_i_chg_pos_max","Battery charge current positive max","A"),
    (316,"batt_i_dchg_pos_max","Battery discharge current positive max","A"),
    (317,"batt_i_chg_neg_max","Battery charge current negative max","A"),
    (318,"batt_i_dchg_neg_max","Battery discharge current negative max","A"),
    (319,"dc_v_pos_max","DC positive rail full-scale","V"),
    (320,"dc_v_neg_max","DC negative rail full-scale","V"),
    (321,"rect_bridge_i_max","Rectifier bridge current full-scale","A"),
    (322,"boost1_bridge_i_max","Boost 1 bridge current full-scale","A"),
    (323,"boost2_bridge_i_max","Boost 2 bridge current full-scale","A"),
]
for addr, field, desc, unit in rect_max_fields:
    add(addr, g, field, desc, "uint16","×0.1", unit,"","R/W")
add_res(324, g, 3)

# ===========================================================================
# RECT ADC CAL  327–349
# ===========================================================================
g = "Rect ADC Cal"
rect_off_fields = [
    "input_i_r_off","input_i_y_off","input_i_b_off",
    "input_v_r_off","input_v_y_off","input_v_b_off",
    "batt_i_pos_off","batt_i_neg_off",
    "batt_v_pos_off","batt_v_neg_off",
    "dc_v_pos_off","dc_v_neg_off",
    "rect_bridge_i_r_off","rect_bridge_i_y_off","rect_bridge_i_b_off",
    "boost1_bridge_i_off","boost2_bridge_i_off",
]
for i, field in enumerate(rect_off_fields):
    add(327+i, g, field, f"{field.replace('_off','')} ADC offset (signed)",
        "int16","×0.1","–","0","R/W")
add_res(344, g, 6)

# ===========================================================================
# RECT ALARM  350–378
# ===========================================================================
g = "Rect Alarm"
add(350, g, "dc_ov_level",          "DC OV trip level",                    "uint16","×0.1","V",    "8500")
add(351, g, "dc_ov_delay",          "DC OV trip delay",                    "uint16","direct","ms", "50")
add(352, g, "walk_in_time",         "Rectifier walk-in ramp time",         "uint16","direct","ms", "5000")
add(353, g, "overload_125_time",    "Overload 125% time limit",            "uint16","×0.1","s",    "100")
add(354, g, "overload_150_time",    "Overload 150% time limit",            "uint16","×0.1","s",    "10")
add(355, g, "ot_trip_level",        "Over-temperature trip level",         "uint16","×0.1","°C",   "900")
add(356, g, "ot_alarm_level",       "Over-temperature alarm level",        "uint16","×0.1","°C",   "800")
add(357, g, "ot_delay",             "Over-temperature trip delay",         "uint16","direct","ms", "1000")
add(358, g, "oc_delay",             "Over-current trip delay",             "uint16","direct","ms", "50")
add(359, g, "precharge_holdoff_dly","Pre-charge holdoff delay",            "uint16","direct","ms", "2000")
add(360, g, "rev_pwr_trip_limit",   "Reverse power trip limit",            "uint16","×0.1","kW",   "100")
add(361, g, "rev_pwr_trip_delay",   "Reverse power trip delay",            "uint16","direct","ms", "500")
add(362, g, "dsat_enable",          "DSAT detection enable (1=enabled)",   "direct","direct","0/1","1")
add(363, g, "dsat_level",           "DSAT detection threshold",            "uint16","×0.1","V",    "150")
add(364, g, "dsat_delay",           "DSAT confirmation delay",             "uint16","direct","ms", "10")
add(365, g, "boost_ot_trip_level",  "Boost converter OT trip level",       "uint16","×0.1","°C",   "900")
add(366, g, "boost_ot_alarm_level", "Boost converter OT alarm level",      "uint16","×0.1","°C",   "800")
add(367, g, "auto_offset_cal",      "Trigger auto ADC offset calibration", "direct","direct","0/1","0")
add(368, g, "power_import_limit",   "Grid import power limit",             "uint16","×0.1","kW",   "")
add(369, g, "power_export_limit",   "Grid export power limit",             "uint16","×0.1","kW",   "")
add_res(370, g, 9)

# ===========================================================================
# RECT HARM  379–394
# ===========================================================================
g = "Rect Harm"
for i, order in enumerate(harm_orders):
    add(379+i, g, f"harm_{order}th",
        f"{order}th harmonic compensation enable","direct","direct","0/1","0","R/W")
add_res(387, g, 8)

# ===========================================================================
# RECT PID  395–464  (float, 7 loops × 5 params × 2 regs)
# ===========================================================================
g = "Rect PID"
pid_rect_loops = [
    (395, "ip_i_pos_iq", "Input current – positive seq iq (reactive)"),
    (405, "ip_i_pos_id", "Input current – positive seq id (active)"),
    (415, "ip_i_neg_iq", "Input current – negative seq iq"),
    (425, "ip_i_neg_id", "Input current – negative seq id"),
    (435, "dc_v",        "DC bus voltage outer loop"),
    (445, "batt_v",      "Battery voltage control loop"),
    (455, "batt_i",      "Battery current control loop"),
]
for base, loop, desc in pid_rect_loops:
    add_pid(base, g, loop, desc)

# ===========================================================================
# RECT OP MODE  465–472
# ===========================================================================
g = "Rect Op Mode"
add(465, g, "open_loop",         "Open loop (test) mode",         "direct","direct","0/1","0")
add(466, g, "dg_mode",           "Diesel generator support mode", "direct","direct","0/1","0")
add(467, g, "export_power_mode", "Grid export power mode",        "direct","direct","0/1","0")
add_res(468, g, 5)

# ===========================================================================
# RECT EXPERT  473–505
# ===========================================================================
g = "Rect Expert"
add(473, g, "sw_freq_rect",           "Rectifier switching frequency",           "uint16","direct","Hz",  "8000")
add(474, g, "sw_freq_charger",        "Charger switching frequency",             "uint16","direct","Hz",  "8000")
add(475, g, "sw_freq_booster",        "Booster switching frequency",             "uint16","direct","Hz",  "8000")
add(476, g, "sampling_freq",          "Control sampling frequency",              "uint16","direct","Hz",  "16000")
add(477, g, "dead_band",              "Gate driver dead-band",                   "uint16","direct","ns",  "200")
add(478, g, "reactive_pwr_ref",       "Reactive power reference",               "int16", "×0.1", "kVAr","0")
add(479, g, "active_pwr_ref",         "Active power reference",                 "int16", "×0.1", "kW",  "0")
add(480, g, "peak_curr_limit",        "Rectifier peak current limit",            "uint16","×0.1", "A",   "")
add(481, g, "boost_peak_curr_limit",  "Boost converter peak current limit",      "uint16","×0.1", "A",   "")
add(482, g, "dc_voltage_ref",         "DC bus voltage reference",                "uint16","×0.1", "V",   "7000")
add(483, g, "boost_voltage_ref",      "Boost converter output voltage ref",      "uint16","×0.1", "V",   "")
add(484, g, "buck_to_boost_v",        "DC voltage at which BUCK → BOOST",       "uint16","×0.1", "V",   "")
add(485, g, "boost_to_buck_v",        "DC voltage at which BOOST → BUCK",       "uint16","×0.1", "V",   "")
add(486, g, "rated_current",          "Rectifier rated current",                 "uint16","×0.1", "A",   "")
add(487, g, "g_hc",                   "Harmonic compensator gain",               "uint16","×0.001","–",  "500")
add(488, g, "g_recc",                 "Rectifier controller gain",               "uint16","×0.001","–",  "1000")
add(489, g, "g_vff",                  "Voltage feed-forward gain",               "uint16","×0.001","–",  "1000")
add(490, g, "g_iz",                   "Zero-sequence current gain",              "uint16","×0.001","–",  "0")
add(491, g, "rect_curr_ref_limit",    "Rectifier current reference limit",       "uint16","×0.1", "A",   "")
add(492, g, "rect_rev_pwr_threshold", "Rectifier reverse power threshold",       "uint16","×0.1", "kW",  "")
add(493, g, "rect_rev_pwr_trip_dly",  "Rectifier reverse power trip delay",      "uint16","direct","ms", "")
add_res(494, g, 12)

# ---------------------------------------------------------------------------
# Remap addresses: tight-packed layout → block-of-100 layout
# Each group gains an offset so that group N starts at N × 100.
# ---------------------------------------------------------------------------
_ADDR_MAP = [
    (  0,   2,    0),   # Identity      0 →    0
    (  3,   6,   97),   # Version       3 →  100  (+97)
    (  7,  16,  193),   # Inv Nominal   7 →  200  (+193)
    ( 17,  41,  283),   # Inv User     17 →  300  (+283)
    ( 42,  77,  358),   # Inv Cal      42 →  400  (+358)
    ( 78, 103,  422),   # Inv Off Cal  78 →  500  (+422)
    (104, 134,  496),   # Inv Alarm   104 →  600  (+496)
    (135, 150,  565),   # Inv Harm    135 →  700  (+565)
    (151, 190,  649),   # Inv PID     151 →  800  (+649)
    (191, 200,  709),   # Op Mode     191 →  900  (+709)
    (201, 236,  799),   # Inv Expert  201 → 1000  (+799)
    (237, 250,  863),   # Rect Nom    237 → 1100  (+863)
    (251, 288,  949),   # Rect User   251 → 1200  (+949)
    (289, 326, 1011),   # Rect Cal    289 → 1300 (+1011)
    (327, 349, 1073),   # Rect ADC    327 → 1400 (+1073)
    (350, 378, 1150),   # Rect Alarm  350 → 1500 (+1150)
    (379, 394, 1221),   # Rect Harm   379 → 1600 (+1221)
    (395, 464, 1305),   # Rect PID    395 → 1700 (+1305)
    (465, 472, 1335),   # Rect OpMode 465 → 1800 (+1335)
    (473, 505, 1427),   # Rect Expert 473 → 1900 (+1427)
]

def _remap(addr):
    for lo, hi, offset in _ADDR_MAP:
        if lo <= addr <= hi:
            return addr + offset
    raise ValueError(f"Address {addr} not mapped")

HOLD_REGS = [(_remap(r[0]),) + r[1:] for r in HOLD_REGS]

# Also remap the "Lo word / Hi word" note in float32 PID rows
def _fix_pid_note(row):
    if row[4] == "float32" and "Lo word" in row[9]:
        lo = row[0]
        return row[:9] + (f"Lo word @ {lo:#06x}, Hi word @ {lo+1:#06x}",)
    return row

HOLD_REGS = [_fix_pid_note(r) for r in HOLD_REGS]

# Verify
assert HOLD_REGS[-1][0] == 1932, f"Last row addr should be 1932, got {HOLD_REGS[-1][0]}"
assert len(HOLD_REGS) == 451,    f"Expected 451 rows, got {len(HOLD_REGS)}"

# ---------------------------------------------------------------------------
# METERING INPUT REGISTERS  (FC04)
# ---------------------------------------------------------------------------
METER_REGS = []

def madd(addr, field, desc, dtype, scale, unit, notes=""):
    METER_REGS.append((addr, field, desc, dtype, scale, unit, "R", notes))

madd(0,  "seq_state",      "Sequencer state (SequencerState_t enum)",    "uint16","direct","–")
madd(1,  "cpu1_fault_lo",  "CPU1 fault flags bits 15:0",                 "bitmap","direct","–")
madd(2,  "cpu1_fault_hi",  "CPU1 fault flags bits 31:16",                "bitmap","direct","–")
madd(3,  "cpu2_fault_lo",  "CPU2 fault flags bits 15:0",                 "bitmap","direct","–")
madd(4,  "vout_u_rms",     "Output voltage U RMS",                       "uint16","×0.1","V")
madd(5,  "vout_v_rms",     "Output voltage V RMS",                       "uint16","×0.1","V")
madd(6,  "vout_w_rms",     "Output voltage W RMS",                       "uint16","×0.1","V")
madd(7,  "iout_u_rms",     "Output current U RMS",                       "uint16","×0.1","A")
madd(8,  "iout_v_rms",     "Output current V RMS",                       "uint16","×0.1","A")
madd(9,  "iout_w_rms",     "Output current W RMS",                       "uint16","×0.1","A")
madd(10, "vin_r_rms",      "Input voltage R RMS",                        "uint16","×0.1","V")
madd(11, "vin_y_rms",      "Input voltage Y RMS",                        "uint16","×0.1","V")
madd(12, "vin_b_rms",      "Input voltage B RMS",                        "uint16","×0.1","V")
madd(13, "vdc_total",      "DC bus total voltage",                       "uint16","×0.1","V")
madd(14, "vbatt",          "Battery terminal voltage",                   "uint16","×0.1","V")
madd(15, "ibatt",          "Battery current (signed, +ve=charge)",       "int16", "×0.1","A", "Signed")
madd(16, "batt_soc_pct",   "Battery state of charge",                    "uint16","×0.1","%")
madd(17, "pout_total_kW",  "Total output active power",                  "uint16","×0.01","kW")
madd(18, "sout_total_kVA", "Total output apparent power",                "uint16","×0.01","kVA")
madd(19, "pout_pf",        "Output power factor",                        "uint16","×0.001","–", "1000=1.000")
madd(20, "pout_load_pct",  "Output load percentage",                     "uint16","×0.1","%")
madd(21, "grid_freq_hz",   "Grid input frequency",                       "uint16","×0.01","Hz")
madd(22, "temp_max",       "Maximum heatsink temperature",               "uint16","×0.1","°C")
madd(23, "temp_max_ch",    "Channel index of maximum temperature",       "uint16","direct","–")
madd(24, "cpu1_status_lo", "CPU1 status flags bits 15:0",                "bitmap","direct","–", "Extended")
madd(25, "cpu1_status_hi", "CPU1 status flags bits 31:16",               "bitmap","direct","–", "Extended")
madd(26, "pwm_enable",     "PWM enable status (b0=inv,b1=rect,b2=bb,b3=dcbal)", "bitmap","direct","–","Extended")
madd(27, "vout_avg_rms",   "Output average phase voltage RMS",           "uint16","×0.1","V","Extended")
madd(28, "vout_unbal_pct", "Output voltage unbalance",                   "uint16","×0.1","%","Extended")
madd(29, "vin_avg_rms",    "Input average phase voltage RMS",            "uint16","×0.1","V","Extended")
madd(30, "vbypass_r_rms",  "Bypass voltage R RMS",                       "uint16","×0.1","V","Extended")
madd(31, "vbypass_y_rms",  "Bypass voltage Y RMS",                       "uint16","×0.1","V","Extended")
madd(32, "vbypass_b_rms",  "Bypass voltage B RMS",                       "uint16","×0.1","V","Extended")
madd(33, "vdc_pos",        "DC positive rail voltage",                   "uint16","×0.1","V","Extended")
madd(34, "vdc_neg",        "DC negative rail voltage",                   "uint16","×0.1","V","Extended")
madd(35, "batt_power_kW",  "Battery power (signed, +ve=charging)",       "int16", "×0.01","kW","Extended; Signed")
madd(36, "iout_avg_rms",   "Output average phase current RMS",           "uint16","×0.1","A","Extended")
madd(37, "iin_r_rms",      "Input current R RMS",                        "uint16","×0.1","A","Extended")
madd(38, "iin_y_rms",      "Input current Y RMS",                        "uint16","×0.1","A","Extended")
madd(39, "iin_b_rms",      "Input current B RMS",                        "uint16","×0.1","A","Extended")
madd(40, "pout_u_kW",      "Output active power phase U",                "uint16","×0.01","kW","Extended")
madd(41, "pout_v_kW",      "Output active power phase V",                "uint16","×0.01","kW","Extended")
madd(42, "pout_w_kW",      "Output active power phase W",                "uint16","×0.01","kW","Extended")
madd(43, "qout_total_kVAR","Total output reactive power",                "uint16","×0.01","kVAR","Extended")
madd(44, "pin_total_kW",   "Total input active power",                   "uint16","×0.01","kW","Extended")
madd(45, "efficiency_pct", "UPS efficiency",                             "uint16","×0.1","%","Extended")
madd(46, "output_freq_hz", "Output frequency",                           "uint16","×0.01","Hz","Extended")
madd(47, "bypass_freq_hz", "Bypass frequency",                           "uint16","×0.01","Hz","Extended")
for ch in range(16):
    madd(48+ch, f"temp_ch[{ch}]", f"Temperature channel {ch}", "uint16","×0.1","°C","Extended")
madd(64, "res0", "Reserved", "uint16","–","–","")

# ===========================================================================
# Build Excel workbook
# ===========================================================================
wb = openpyxl.Workbook()

# ---------------------------------------------------------------------------
# Helper: write one sheet
# ---------------------------------------------------------------------------
def make_sheet_hold(wb):
    ws = wb.active
    ws.title = "Holding Regs (FC03-06-10)"

    headers = ["Reg#", "Hex Address", "Group", "Field Name",
               "Description", "Data Type", "Scale / Resolution",
               "Unit", "Default", "Access", "Notes"]
    col_widths = [6, 12, 14, 28, 48, 10, 22, 8, 10, 8, 36]

    # Header row
    ws.freeze_panes = "A2"
    for col, (h, w) in enumerate(zip(headers, col_widths), start=1):
        c = ws.cell(row=1, column=col, value=h)
        c.font = Font(bold=True, color=CLR_HDR_TXT, name="Calibri", size=10)
        c.fill = cell_fill(CLR_HEADER)
        c.alignment = Alignment(horizontal="center", vertical="center",
                                wrap_text=True)
        c.border = thin_border()
        ws.column_dimensions[get_column_letter(col)].width = w
    ws.row_dimensions[1].height = 28

    # Data rows
    prev_group = None
    for row_idx, (addr, group, field, desc, dtype, scale, unit,
                  default, access, notes) in enumerate(HOLD_REGS, start=2):

        hex_addr = f"0x{addr:04X}"
        values = [addr, hex_addr, group, field, desc, dtype, scale,
                  unit, default, access, notes]

        is_res = (dtype == "reserved")
        fill_color = CLR_RES if is_res else CLR_GROUP_BAND.get(group, "FFFFFF")

        for col, val in enumerate(values, start=1):
            c = ws.cell(row=row_idx, column=col, value=val)
            c.fill = cell_fill(fill_color)
            c.font = Font(name="Calibri", size=9,
                          color="808080" if is_res else "000000")
            c.alignment = Alignment(vertical="center", wrap_text=(col == 5))
            c.border = thin_border()
            if col == 1:   # Reg# – centre
                c.alignment = Alignment(horizontal="center", vertical="center")
            if col == 2:   # Hex – monospace
                c.font = Font(name="Courier New", size=9,
                              color="808080" if is_res else "000000")

        # Bold group name on first row of each group
        if group != prev_group:
            ws.cell(row=row_idx, column=3).font = Font(
                bold=True, name="Calibri", size=9,
                color="808080" if is_res else "000000")
        prev_group = group

    # Auto-filter
    ws.auto_filter.ref = f"A1:{get_column_letter(len(headers))}1"
    return ws


def make_sheet_meter(wb):
    ws = wb.create_sheet("Input Regs (FC04 – Metering)")

    headers = ["Reg#", "Hex Address", "Field Name", "Description",
               "Data Type", "Scale / Resolution", "Unit", "Access", "Notes"]
    col_widths = [6, 12, 24, 48, 10, 20, 8, 8, 28]

    ws.freeze_panes = "A2"
    for col, (h, w) in enumerate(zip(headers, col_widths), start=1):
        c = ws.cell(row=1, column=col, value=h)
        c.font = Font(bold=True, color=CLR_HDR_TXT, name="Calibri", size=10)
        c.fill = cell_fill(CLR_HEADER)
        c.alignment = Alignment(horizontal="center", vertical="center",
                                wrap_text=True)
        c.border = thin_border()
        ws.column_dimensions[get_column_letter(col)].width = w
    ws.row_dimensions[1].height = 28

    for row_idx, (addr, field, desc, dtype, scale, unit,
                  access, notes) in enumerate(METER_REGS, start=2):
        hex_addr = f"0x{addr:04X}"
        is_res = (field == "res0")
        fill_color = CLR_RES if is_res else CLR_GROUP_BAND["Metering"]
        values = [addr, hex_addr, field, desc, dtype, scale, unit, access, notes]
        for col, val in enumerate(values, start=1):
            c = ws.cell(row=row_idx, column=col, value=val)
            c.fill = cell_fill(fill_color)
            c.font = Font(name="Calibri", size=9,
                          color="808080" if is_res else "000000")
            c.alignment = Alignment(vertical="center", wrap_text=(col == 4))
            c.border = thin_border()
            if col == 1:
                c.alignment = Alignment(horizontal="center", vertical="center")
            if col == 2:
                c.font = Font(name="Courier New", size=9,
                              color="808080" if is_res else "000000")

    ws.auto_filter.ref = f"A1:{get_column_letter(len(headers))}1"
    return ws


def make_sheet_summary(wb):
    ws = wb.create_sheet("Summary")
    ws.column_dimensions["A"].width = 24
    ws.column_dimensions["B"].width = 14
    ws.column_dimensions["C"].width = 18
    ws.column_dimensions["D"].width = 40

    title_font = Font(bold=True, name="Calibri", size=11, color="1F4E79")
    body_font  = Font(name="Calibri", size=10)
    hdr_fill   = cell_fill("D9E1F2")

    rows = [
        ("Group", "Base (dec)", "Base (hex)", "Active / Block"),
        ("Identity",             0,  "0x0000",  " 3 / 100"),
        ("Version",            100,  "0x0064",  " 4 / 100"),
        ("Inv Nominal",        200,  "0x00C8",  "10 / 100"),
        ("Inv User",           300,  "0x012C",  "25 / 100"),
        ("Inv Cal",            400,  "0x0190",  "36 / 100"),
        ("Inv Off Cal",        500,  "0x01F4",  "26 / 100"),
        ("Inv Alarm",          600,  "0x0258",  "31 / 100"),
        ("Inv Harm",           700,  "0x02BC",  "16 / 100"),
        ("Inv PID (float32)",  800,  "0x0320",  "40 / 100"),
        ("Op Mode",            900,  "0x0384",  "10 / 100"),
        ("Inv Expert",        1000,  "0x03E8",  "36 / 100"),
        ("Rect Nominal",      1100,  "0x044C",  "14 / 100"),
        ("Rect User",         1200,  "0x04B0",  "38 / 100"),
        ("Rect Cal",          1300,  "0x0514",  "38 / 100"),
        ("Rect ADC Cal",      1400,  "0x0578",  "23 / 100"),
        ("Rect Alarm",        1500,  "0x05DC",  "29 / 100"),
        ("Rect Harm",         1600,  "0x0640",  "16 / 100"),
        ("Rect PID (float32)",1700,  "0x06A4",  "70 / 100"),
        ("Rect Op Mode",      1800,  "0x0708",  " 8 / 100"),
        ("Rect Expert",       1900,  "0x076C",  "33 / 100"),
        ("TOTAL",               "",  "",        "20 blocks × 100 = 2000"),
    ]

    ws.cell(row=1, column=1, value="UPS_33_P65x – Modbus Register Map Summary").font = \
        Font(bold=True, name="Calibri", size=13, color="1F4E79")
    ws.merge_cells("A1:D1")
    ws.cell(row=1, column=1).alignment = Alignment(horizontal="center")

    ws.cell(row=2, column=1,
            value="Function Code: FC03 / FC06 / FC10  (Holding Registers)  –  "
                  "Block-of-100 alignment: Group N starts at address N×100  "
                  "(0x0000 – 0x07CF, 2000 total)").font = body_font
    ws.merge_cells("A2:D2")
    ws.cell(row=3, column=1, value="PID parameters stored as IEEE 754 float32 (2 registers each, little-endian word order). "
                  "Each group has 100 register slots; unused addresses within a block read 0.").font = body_font
    ws.merge_cells("A3:D3")

    for r, row in enumerate(rows, start=5):
        for c, val in enumerate(row, start=1):
            cell = ws.cell(row=r, column=c, value=val)
            if r == 5:
                cell.font = Font(bold=True, name="Calibri", size=10, color=CLR_HDR_TXT)
                cell.fill = cell_fill(CLR_HEADER)
                cell.alignment = Alignment(horizontal="center")
            elif str(row[0]).startswith("TOTAL"):
                cell.font = Font(bold=True, name="Calibri", size=10)
                cell.fill = cell_fill("BDD7EE")
            elif "PID" in str(row[0]):
                cell.font = Font(name="Calibri", size=10, color="375623")
                cell.fill = cell_fill("E2EFDA")
            else:
                cell.font = body_font
                cell.fill = cell_fill("FFFFFF" if r % 2 == 0 else "F2F2F2")
            cell.border = thin_border()

    ws.row_dimensions[5].height = 18

    # Metering section
    ws.cell(row=r+2, column=1,
            value="Metering / Input Registers  (FC04 – read-only)").font = title_font
    ws.merge_cells(f"A{r+2}:D{r+2}")
    ws.cell(row=r+3, column=1, value=f"Total: 65 input registers  (0x0000 – 0x0040)").font = body_font
    ws.merge_cells(f"A{r+3}:D{r+3}")

    return ws


make_sheet_hold(wb)
make_sheet_meter(wb)
make_sheet_summary(wb)

# Move Summary to first position
wb.move_sheet("Summary", offset=-2)

out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "modbus_register_map.xlsx")
wb.save(out_path)
print(f"Saved: {out_path}")
print(f"  Holding registers: {len(HOLD_REGS)}")
print(f"  Input  registers : {len(METER_REGS)}")
