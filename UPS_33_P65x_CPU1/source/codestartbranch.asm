***********************************************************************
* F28P65x flash codestart branch
*
* Placed by the linker at BEGIN (0x080000 for CPU1 flash boot).
* The boot ROM jumps here after reset; this branch enters the RTS C
* startup routine, which then calls main().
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
