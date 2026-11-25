***********************************************************************
* F28P65x flash codestart branch
*
* Placed by the linker at BEGIN_CPU2 (0x0E0000 for CPU2 flash boot).
* CPU1 releases CPU2 from reset and tells CPU2 boot ROM to jump here.
***********************************************************************

WD_DISABLE  .set  1

    .ref _c_int00
    .global code_start

    .sect "codestart"
    .retain

code_start:
    .if WD_DISABLE == 1
        LB wd_disable
    .else
        LB _c_int00
    .endif

    .if WD_DISABLE == 1
    .text
wd_disable:
    SETC OBJMODE
    EALLOW
    MOVZ DP, #7029h>>6
    MOV @7029h, #0068h
    EDIS
    LB _c_int00
    .endif

    .end
