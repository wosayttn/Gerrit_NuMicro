/**************************************************************************//**
 * @file     acmp_reg.h
 * @version  V1.00
 * @brief    ACMP register definition header file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef __ACMP_REG_H__
#define __ACMP_REG_H__

#if defined ( __CC_ARM   )
    #pragma anon_unions
#endif

/******************************************************************************/
/*                Device Specific Peripheral registers structures             */
/******************************************************************************/

/**
    @addtogroup REGISTER Control Register
    @{
*/

/**
    @addtogroup ACMP Analog Comparator Controller (ACMP)
    Memory Mapped Structure for ACMP Controller
    @{
*/

typedef struct
{


    /**
     * @var ACMP_T::CTL[2]
     * Offset: 0x00  Analog Comparator Control Register n
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |ACMPEN    |ACMP Enable Bit
     * |        |          |0 = ACMP n Disabled.
     * |        |          |1 = ACMP n Enabled.
     * |[1]     |ACMPIE    |ACMP Interrupt Enable Bit
     * |        |          |0 = ACMPn interrupt Disabled.
     * |        |          |1 = ACMPn interrupt Enabled.
     * |        |          |Note:If WKEN (ACMP_CTLn[16]) is set to 1, the wake-up interrupt function will be enabled as well.
     * |[3]     |ACMPOINV  |ACMP Output Inverse
     * |        |          |0 = ACMPn output inverse Disabled.
     * |        |          |1 = ACMPn output inverse Enabled.
     * |[6:4]   |NEGSEL    |ACMP Negative Input Selection
     * |        |          |000 = ACMPn_N.
     * |        |          |001 = Internal comparator reference voltage (CRVn).
     * |        |          |010 = Band-gap voltage.
     * |        |          |011 = DAC0.
     * |        |          |Note: NEGSEL must select 0x1 in calibration mode.
     * |[10:8]  |POSSEL    |ACMP Positive Input Selection
     * |        |          |000 = ACMPn_P0 pin.
     * |        |          |001 = ACMPn_P1 pin.
     * |        |          |010 = ACMPn_P2 pin.
     * |        |          |011 = ACMPn_P3 pin.
     * |        |          |Others = Reserved.
     * |[12]    |OUTSEL    |ACMP Output Select
     * |        |          |0 = ACMPn output to ACMPn_O pin is unfiltered ACMP output.
     * |        |          |1 = ACMPn output to ACMPn_O pin is from filter output.
     * |[15:13] |FILTSEL   |ACMP Output Filter Count Selection
     * |        |          |000 = Filter function is Disabled.
     * |        |          |001 = ACMPn output is sampled 1 consecutive PCLK.
     * |        |          |010 = ACMPn output is sampled 2 consecutive PCLKs.
     * |        |          |011 = ACMPn output is sampled 4 consecutive PCLKs.
     * |        |          |100 = ACMPn output is sampled 8 consecutive PCLKs.
     * |        |          |101 = ACMPn output is sampled 16 consecutive PCLKs.
     * |        |          |110 = ACMPn output is sampled 32 consecutive PCLKs.
     * |        |          |111 = ACMPn output is sampled 64 consecutive PCLKs.
     * |[16]    |WKEN      |Power-down Wake-up Enable Bit
     * |        |          |0 = Wake-up function Disabled.
     * |        |          |1 = Wake-up function Enabled.
     * |[17]    |WLATEN    |Window Latch Mode Enable Bit
     * |        |          |0 = Window Latch Mode Disabled.
     * |        |          |1 = Window Latch Mode Enabled.
     * |[18]    |WCMPSEL   |Window Compare Mode Selection
     * |        |          |0 = Window Compare Mode Disabled.
     * |        |          |1 = Window Compare Mode is Selected.
     * |[21:20] |FCLKDIV   |ACMP Output Filter Clock Divider
     * |        |          |00 = ACMPn output filter clock = PCLK.
     * |        |          |01 = ACMPn output filter clock = PCLK/2.
     * |        |          |10 = ACMPn output filter clock = PCLK/4.
     * |        |          |11 = Reserved.
     * |        |          |Note: Use FCLKDIV under the condition of FILTSEL = 3'h7, then set FCLKDIV to get the effect of filtering 128,256 consecutive PCLKs.
     * |[26:24] |HYSSEL    |Hysteresis Mode Selection
     * |        |          |000 = Hysteresis is 0mV.
     * |        |          |001 = Hysteresis is 10mV.
     * |        |          |010 = Hysteresis is 20mV.
     * |        |          |011 = Hysteresis is 30mV.
     * |        |          |100 = Hysteresis is 40mV.
     * |        |          |Others = Reserved.
     * |[29:28] |MODESEL   |ACMP Operating Mode Selection
     * |        |          |The register affects analog characteristics as operating current, input offset voltage, setup time, propagation delay, etc.
     * |        |          |00 = ACMPn operating mode0.
     * |        |          |01 = ACMPn operating mode1.
     * |        |          |10 = ACMPn operating mode2.
     * |        |          |11 = ACMPn operating mode3.
     * |        |          |Note: Please refer to Analog comparator (ACMP) of Analog characteristics in the Datasheet.
     * |[31:30] |INTPOL    |Interrupt Condition Polarity Selection
     * |        |          |ACMPIF0 will be set to 1 when ACMP output edge condition is detected.
     * |        |          |00 = Rising edge or falling edge.
     * |        |          |01 = Rising edge.
     * |        |          |10 = Falling edge.
     * |        |          |11 = Reserved.
     * @var ACMP_T::STATUS
     * Offset: 0x08  Analog Comparator Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |ACMPIF0   |ACMP Interrupt Flag 0
     * |        |          |This bit is set by hardware when the edge condition defined by INTPOL (ACMP_CTL0[31:30]) is detected on ACMP0 output
     * |        |          |This will generate an interrupt if ACMPIE (ACMP_CTL0[1]) is set to 1.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * |[1]     |ACMPIF1   |ACMP Interrupt Flag 1
     * |        |          |This bit is set by hardware when the edge condition defined by INTPOL (ACMP_CTL1[31:30]) is detected on ACMP1 output
     * |        |          |This will cause an interrupt if ACMPIE (ACMP_CTL1[1]) is set to 1.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * |[4]     |ACMPO0    |ACMP Output 0
     * |        |          |Synchronized to the PCLK to allow reading by software
     * |        |          |Cleared when the ACMP0 is disabled, i.e
     * |        |          |ACMPEN (ACMP_CTL0[0]) is cleared to 0.
     * |[5]     |ACMPO1    |ACMP Output 1
     * |        |          |Synchronized to the PCLK to allow reading by software
     * |        |          |Cleared when the ACMP1 is disabled, i.e
     * |        |          |ACMPEN (ACMP_CTL1[0]) is cleared to 0.
     * |[8]     |WKIF0     |ACMP Power-down Wake-up Interrupt Flag 0
     * |        |          |This bit will be set to 1 when ACMP0 wake-up interrupt event occurs.
     * |        |          |0 = No power-down wake-up occurred.
     * |        |          |1 = Power-down wake-up occurred.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * |[9]     |WKIF1     |ACMP Power-down Wake-up Interrupt Flag 1
     * |        |          |This bit will be set to 1 when ACMP1 wake-up interrupt event occurs.
     * |        |          |0 = No power-down wake-up occurred.
     * |        |          |1 = Power-down wake-up occurred.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * |[12]    |ACMPS0    |ACMP Status 0
     * |        |          |Synchronized to the PCLK to allow reading by software
     * |        |          |Cleared when the ACMP 0 is disabled, i.e
     * |        |          |ACMPEN (ACMP_CTL0[0]) is cleared to 0.
     * |[13]    |ACMPS1    |ACMP Status 1
     * |        |          |Synchronized to the PCLK to allow reading by software
     * |        |          |Cleared when the ACMP1 is disabled, i.e
     * |        |          |ACMPEN (ACMP_CTL1[0]) is cleared to 0.
     * |[16]    |ACMPWO    |ACMP Window Output
     * |        |          |This bit shows the output status of window compare mode
     * |        |          |0 = The positive input voltage is outside the window.
     * |        |          |1 = The positive input voltage is in the window.
     * @var ACMP_T::VREF
     * Offset: 0x0C  Analog Comparator Reference Voltage Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[5:0]   |CRV0SEL   |ACMP Reference Voltage Setting 0
     * |        |          |Set CRV output voltage for ACMP0 negtive input.
     * |        |          |CRV0 = CRV0 source voltage * (CRV0SEL)/ 63.
     * |[6]     |CRV0SSEL  |CRV0 Source Voltage Selection
     * |        |          |0 = AVDD is selected as CRV0 source voltage.
     * |        |          |1 = The reference voltage defined by VREFCTL (SYS_VREFCTL[4:0]) register is selected as CRV0 source voltage.
     * |[8]     |CRV0EN    |CRV0 Enable Bit
     * |        |          |0 = CRV0 Disabled.
     * |        |          |1 = CRV0 Enabled.
     * |[21:16] |CRV1SEL   |ACMP Reference Voltage Setting 1
     * |        |          |Set CRV output voltage for ACMP1 negtive input.
     * |        |          |CRV1 = CRV1 source voltage * (CRV1SEL)/ 63.
     * |[22]    |CRV1SSEL  |CRV1 Source Voltage Selection
     * |        |          |0 = AVDD is selected as CRV1 source voltage.
     * |        |          |1 = The reference voltage defined by VREFCTL (SYS_VREFCTL[4:0]) register is selected as CRV1 source voltage.
     * |[24]    |CRV1EN    |CRV1 Enable Bit
     * |        |          |0 = CRV1 Disabled.
     * |        |          |1 = CRV1 Enabled.
     * @var ACMP_T::CALCTL
     * Offset: 0x10  Analog Comparator Calibration Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |CALTRG0   |ACMP Calibration Trigger 0
     * |        |          |Set ACMP0 calibration trigger.
     * |        |          |0 = Calibration is stopped.
     * |        |          |1 = Calibration is triggered.
     * |        |          |Note 1: Before this bit is enabled, ACMPEN(ACMP_CTL0[0]) should be set and the internal high speed RC oscillator (HIRC) should be enabled in advance.
     * |        |          |Note 2: Hardware will automatically clear this bit when the next calibration is triggered by software.
     * |        |          |Note 3: If user must trigger calibration twice or more times, the second trigger has to wait at least 300us after the previous calibration is done.
     * |[1]     |CALTRG1   |ACMP Calibration Trigger 1
     * |        |          |Set ACMP1 calibration trigger.
     * |        |          |0 = Calibration is stopped.
     * |        |          |1 = Calibration is triggered.
     * |        |          |Note 1: Before this bit is enabled, ACMPEN(ACMP_CTL1[0]) should be set and the internal high speed RC oscillator (HIRC) should be enabled in advance.
     * |        |          |Note 2: Hardware will automatically clear this bit when the next calibration is triggered by software.
     * |        |          |Note 3: If user must trigger calibration twice or more times, the second trigger has to wait at least 300us after the previous calibration is done.
     * |[5:4]   |CALCLK0   |ACMP Calibration Clock Rate Selection 0
     * |        |          |Set ACMP0 calibration clock rate.
     * |        |          |00 = 1.5 kHz.
     * |        |          |01 = 6 kHz.
     * |        |          |10 = 24 kHz.
     * |        |          |11 = 95 kHz.
     * |[7:6]   |CALCLK1   |ACMP Calibration Clock Rate Selection 1
     * |        |          |Set ACMP1 calibration clock rate.
     * |        |          |00 = 1.5 kHz.
     * |        |          |01 = 6 kHz.
     * |        |          |10 = 24 kHz.
     * |        |          |11 = 95 kHz.
     * |[8]     |OFFSETSEL |ACMP Trim Code Selection
     * |        |          |0 = calibration trim code will not minus 1 when calibrated done.
     * |        |          |1 = calibration trim code will not minus 1 when calibrated done.
     * |[17:16] |CALRVS    |Calibration Reference Voltage Selection
     * |        |          |00 = option0 (N-pair calibration: 3.3V - 80mV, P-pair calibration: 80mV).
     * |        |          |01 = option1.
     * |        |          |10 = option2 (N-pair calibration: 3.3V - 160mV, P-pair calibration: 160mV).
     * |        |          |11 = Reserved.
     * |        |          |Note: CRV0 and CRV1 must be the same setting in calibration
     * |        |          |Note: The details refer to Analog ACMP SPEC
     * @var ACMP_T::CALSR
     * Offset: 0x14  Analog Comparator Calibration Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |DONE0     |ACMP Calibration Done Status 0
     * |        |          |This bit will be set when ACMP0 calibration is done.
     * |        |          |0 = Calibrating.
     * |        |          |1 = Calibration done.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * |[4]     |DONE1     |ACMP Calibration Done Status 1
     * |        |          |This bit will be set when ACMP1 calibration is done.
     * |        |          |0 = Calibrating.
     * |        |          |1 = Calibration done.
     * |        |          |Note: Write 1 to clear this bit to 0.
     * @var ACMP_T::COFF
     * Offset: 0xFF0  Analog Comparator Calibration Offset Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |NCODE0    |ACMP Offset 0 of NMOS
     * |        |          |ACMP0 offset canceling trim code of NMOS
     * |        |          |Note: 1. Once ACMP0 is enabled, reading these bits will gets initial value from ROMMAP46[19:16]
     * |        |          |2. write MODESEL ACMP_CTL0[29:28] will decide NCODE0 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, NCODE0 load from ROM......MAP29[3:0]
     * |        |          | MODESEL = 2・b01, NCODE0 load from ROM......MAP29[19:16]
     * |        |          | MODESEL = 2・b10, NCODE0 load from ROMu2026...MAP30[3:0]
     * |        |          | MODESEL = 2・b11, NCODE0 load from ROMu2026...MAP30[19:16]
     * |[7]     |NSEL0     |ACMP Offset 0 of NMOS
     * |        |          |0 = trim NMOS negative offset.
     * |        |          |1 = trim NMOS positive offset.
     * |        |          |Note: 1. Once ACMP0 is enabled, reading this bit default will get initial value from ROMMAP46[20]
     * |        |          | 2. write MODESEL ACMP_CTL0[29:28] will decide NSEL0 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, NSEL0 load from ROM......MAP29[7]
     * |        |          | MODESEL = 2・b01, NSEL0 load from ROMu2026...MAP29[23]
     * |        |          | MODESEL = 2・b10, NSEL0 load from ROMu2026...MAP30[7]
     * |        |          | MODESEL = 2・b11, NSEL0 load from ROM......MAP30[23]
     * |        |          |2
     * |        |          |If ACMP0 is enabled and CALTRG0 (ACMP_CALCTL[0]]) is set, after calibration done DONE0(ACMP_CALSR[0]) will get NSEL0 value
     * |[11:8]  |PCODE0    |ACMP Offset 0 of PMOS
     * |        |          |ACMP0 offset canceling trim code of PMOS
     * |        |          |Note: 1. Once ACMP0 is enabled, reading these bits default will get initial value from ROMMAP46[27:24]
     * |        |          |2. write MODESEL ACMP_CTL0[29:28] will decide PCODE0 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, PCODE0 load from ROM......MAP29[11:8]
     * |        |          | MODESEL = 2・b01, PCODE0 load from ROMu2026...MAP29[27:24]
     * |        |          | MODESEL = 2・b10, PCODE0 load from ROMu2026...MAP30[11:8]
     * |        |          | MODESEL = 2・b11, PCODE0 load from ROMu2026...MAP30[27:24]
     * |[15]    |PSEL0     |ACMP Offset 0 of PMOS
     * |        |          |0 = trim PMOS negative offset.
     * |        |          |1 = trim PMOS positive offset.
     * |        |          |Note: 1. Once ACMP0 is enabled, reading this bit default will get initial value from ROMMAP46[28].
     * |        |          |2. write MODESEL ACMP_CTL0[29:28] will decide PSEL0 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, PSEL0 load from ROM......MAP29[15]
     * |        |          | MODESEL = 2・b01, PSEL0 load from ROMu2026...MAP29[31]
     * |        |          | MODESEL = 2・b10, PSEL0 load from ROMu2026...MAP30[15]
     * |        |          | MODESEL = 2・b11, PSEL0 load from ROMu2026...MAP30[31]
     * |        |          |3
     * |        |          |If ACMP0 is enabled and CALTRG0 (ACMP_CALCTL[0]]) is set, after calibration done DONE0(ACMP_CALSR[0]) will get PSEL0 value
     * |[19:16] |NCODE1    |ACMP Offset 1 of NMOS
     * |        |          |ACMP1 offset canceling trim code of PMOS
     * |        |          |Note: 1. Once ACMP1 is enabled, reading these bits default will get initial value from ROMMAP48[19:16]
     * |        |          |2. write MODESEL ACMP_CTL1[29:28] will decide NCODE1 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, NCODE1load from ROM......MAP31[3:0]
     * |        |          | MODESEL = 2・b01, NCODE1 load from ROMu2026...MAP31[19:16]
     * |        |          | MODESEL = 2・b10, NCODE1 load from ROMu2026...MAP33[3:0]
     * |        |          | MODESEL = 2・b11, NCODE1 load from ROMu2026...MAP33[19:16]
     * |[23]    |NSEL1     |ACMP Offset 1 of NMOS
     * |        |          |0 = trim NMOS negative offset.
     * |        |          |1 = trim NMOS positive offset.
     * |        |          |Note: 1. Once ACMP1 is enabled, reading this bit default will get initial value from ROMMAP48[20]
     * |        |          | 2. write MODESEL ACMP_CTL1[29:28] will decide NSEL1 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, NSEL1 load from ROM......MAP31[7]
     * |        |          | MODESEL = 2・b01, NSEL1 load from ROMu2026...MAP31[23]
     * |        |          | MODESEL = 2・b10, NSEL1 load from ROMu2026...MAP33[7]
     * |        |          | MODESEL = 2・b11, NSEL1 load from ROMu2026...MAP33[23]
     * |        |          |3
     * |        |          |If ACMP1 is enabled and CALTRG1 (ACMP_CALCTL[1]]) is set, after calibration done DONE1(ACMP_CALSR[4]) will get NSEL1 value
     * |[27:24] |PCODE1    |ACMP Offset 1 of PMOS
     * |        |          |ACMP1 offset canceling trim code of PMOS
     * |        |          |Note: 1. Once ACMP1 is enabled, reading these bits default will get initial value from ROMMAP48[27:24]
     * |        |          |2. write MODESEL ACMP_CTL1[29:28] will decide PCODE1 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, PCODE1 load from ROM......MAP31[11:8]
     * |        |          | MODESEL = 2・b01, PCODE1 load from ROMu2026...MAP31[27:24]
     * |        |          | MODESEL = 2・b10, PCODE1 load from ROMu2026...MAP33[11:8]
     * |        |          | MODESEL = 2・b11, PCODE1 load from ROMu2026...MAP33[27:24]
     * |[31]    |PSEL1     |ACMP Offset 1 of PMOS
     * |        |          |0 = trim PMOS negative offset.
     * |        |          |1 = trim PMOS positive offset.
     * |        |          |Note: 1. Once ACMP1 is enabled, reading this bit default will get initial value from ROMMAP48[28].
     * |        |          | 2. write MODESEL ACMP_CTL1[29:28] will decide PSEL1 load from which ROMMAP
     * |        |          | MODESEL = 2・b00, PSEL1 load from ROM......MAP31[15]
     * |        |          | MODESEL = 2・b01, PSEL1 load from ROM......MAP31[31]
     * |        |          | MODESEL = 2・b10, PSEL1 load from ROM......MAP33[15]
     * |        |          | MODESEL = 2・b11, PSEL1 load from ROM......MAP33[31]
     * |        |          |3
     * |        |          |If ACMP1 is enabled and CALTRG1 (ACMP_CALCTL[1]]) is set, after calibration done DONE1(ACMP_CALSR[4]) will get PSEL1 value
     * @var ACMP_T::HYSOFF
     * Offset: 0xFF4  Analog Comparator Hysteresis Offset
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |HYSN0     |The N-differential pair of ACMP interface control 0
     * |        |          |HYSN0 can monitor whether interface control of hysteresis to meet expectation for ACMP0 .
     * |        |          |Note: 1. HYSSEL (ACMP_CTL0[26:24]) = 3・b000. HYSN0 is not from ROMMAP and keep 4・b0000.
     * |        |          | 2. Update HYSN0:
     * |        |          | a.ACMP enable or MODESEL (ACMP_CTL0[29:28]) change or HYSSEL (ACMP_CTL0[26:24]) change.
     * |        |          |1
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL0[26:24])=3・b010 from ROMu2026u2026.MAP43[3:0].
     * |        |          |2
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL0[26:24])=3・b010 from ROMu2026u2026.MAP43[11:8].
     * |        |          |3
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL0[26:24])=3・b100 from ROMu2026u2026.MAP43[19:16].
     * |        |          |4
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL0[26:24])=3・b100 from ROMu2026u2026.MAP43[27:24].
     * |        |          | b. 4・b0000 reload by reset.
     * |        |          | c. Software write register.
     * |[7:4]   |HYSP0     |The P-differential pair of ACMP interface control 0
     * |        |          |HYSP0 can monitor whether interface control of hysteresis to meet expectation for ACMP0 .
     * |        |          |Note: 1. HYSSEL (ACMP_CTL0[26:24]) = 3・b000. HYSP0 is not from ROMMAP and keep 4・b0000.
     * |        |          | 2. Update HYSP0:
     * |        |          | a.ACMP enable or MODESEL (ACMP_CTL0[29:28]) change or HYSSEL (ACMP_CTL0[26:24]) change.
     * |        |          |1
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL0[26:24])=3・b010 from ROMu2026u2026.MAP43[7:4].
     * |        |          |2
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL0[26:24])=3・b010 from ROMu2026u2026.MAP43[15:12].
     * |        |          |3
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL0[26:24])=3・b100 from ROMu2026u2026.MAP43[23:20].
     * |        |          |4
     * |        |          |MODESEL (ACMP_CTL0[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL0[26:24])=3・b100 from ROMu2026u2026.MAP43[31:28].
     * |        |          | b. 4・b0000 reload by reset.
     * |        |          | c. Software write register.
     * |[11:8]  |HYSN1     |The N-differential pair of ACMP interface control 1
     * |        |          |HYSN1 can monitor whether interface control of hysteresis to meet expectation for ACMP1 .
     * |        |          |Note: 1. HYSSEL (ACMP_CTL1[26:24]) = 3・b000. HYSN1 is not from ROMMAP and keep 4・b0000.
     * |        |          | 2. Update HYSN1:
     * |        |          | a.ACMP enable or MODESEL (ACMP_CTL1[29:28]) change or HYSSEL (ACMP_CTL1[26:24]) change.
     * |        |          |1
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL1[26:24])=3・b010 from ROMMAP44[3:0].
     * |        |          |2
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL1[26:24])=3・b010 from ROMMAP44[11:8].
     * |        |          |3
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL1[26:24])=3・b100 from ROMMAP44[19:16].
     * |        |          |4
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL1[26:24])=3・b100 from ROMMAP44[27:24].
     * |        |          | b. 4・b0000 reload by reset.
     * |        |          | c. Software write register.
     * |[15:12] |HYSP1     |The P-differential pair of ACMP interface control 1
     * |        |          |HYSP1 can monitor whether interface control of hysteresis to meet expectation for ACMP1 .
     * |        |          |Note: 1. HYSSEL (ACMP_CTL1[26:24]) = 3・b000. HYSP1 is not from ROMMAP and keep 4・b0000.
     * |        |          | 2. Update HYSP1:
     * |        |          | a.ACMP enable or MODESEL (ACMP_CTL1[29:28]) change or HYSSEL (ACMP_CTL1[26:24]) change.
     * |        |          |1
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL1[26:24])=3・b010 from ROMMAP44[7:4].
     * |        |          |2
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL1[26:24])=3・b010 from ROMMAP44[15:12].
     * |        |          |3
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b00 or 2・b01 and HYSSEL (ACMP_CTL1[26:24])=3・b100 from ROMMAP44[23:20].
     * |        |          |4
     * |        |          |MODESEL (ACMP_CTL1[29:28])=2・b10 or 2・b11 and HYSSEL (ACMP_CTL1[26:24])=3・b100 from ROMMAP44[31:28].
     * |        |          | b. 4・b0000 reload by reset.
     * |        |          | c. Software write register.
     * @var ACMP_T::TEST
     * Offset: 0xFF8  Analog Comparator Test Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |CRV0TEST  |CRV0 Test Mode Enable Bit (Write Protect)
     * |        |          |0 = No effect.
     * |        |          |1 = CRV voltage output to ACMP0_N pin for voltage measure.
     * |        |          |This bit is designed for Nuvoton Lab use only.
     * |        |          |Note: This bit is write protected. Refer to the SYS_REGLCTL register.
     * |        |          |Note: NEGSEL (ACMP_CTL0[6:4]) or NEGSEL (ACMP_CTL1[6:4]) must select to 2・b01 in CRV test mode
     * |[1]     |CRV1TEST  |CRV1 Test Mode Enable Bit (Write Protect)
     * |        |          |0 = No effect.
     * |        |          |1 = CRV voltage output to ACMP1_N pin for voltage measure.
     * |        |          |This bit is designed for Nuvoton Lab use only.
     * |        |          |Note: This bit is write protected. Refer to the SYS_REGLCTL register.
     * |        |          |Note: NEGSEL (ACMP_CTL0[6:4]) or NEGSEL (ACMP_CTL1[6:4]) must select to 2・b01 in CRV test mode
     * |[4]     |OUTSEL0   |ACMP CRV Output Source Selection 0
     * |        |          |Set CRV output source selection for ACMP0 .
     * |        |          |0 = CRV0 output from resistor string.
     * |        |          |1 = CRV0 output from band-gap voltage.
     * |[5]     |OUTSEL1   |ACMP CRV Output Source Selection 1
     * |        |          |Set CRV output source selection for ACMP1 .
     * |        |          |0 = CRV1 output from resistor string.
     * |        |          |1 = CRV1 output from band-gap voltage.
     * |[6]     |OTEN0     |ACMP OFFSET Test Mode Enable 0
     * |        |          |Set offset test for ACMP0 .
     * |        |          |0 = ACMP0 offset test mode Disable.
     * |        |          |1 = ACMP0 offset test mode Enable.
     * |        |          |Note: If offset test mode enable, the ACMPx_N0 should add 1uF cap and comparator will become an unity gain buffer
     * |        |          |User can measure P0 channel and N0 channel voltage to get offset value.
     * |[7]     |OTEN1     |ACMP OFFSET Test Mode Enable 1
     * |        |          |Set offset test for ACMP1 .
     * |        |          |0 = ACMP1 offset test mode Disable.
     * |        |          |1 = ACMP1 offset test mode Enable.
     * |        |          |Note: If offset test mode enable, the ACMPx_N0 should add 1uF cap and comparator will become an unity gain buffer
     * |        |          |User can measure P0 channel and N0 channel voltage to get offset value.
     * |[8]     |HYSBYP0   |ACMP Hysteresis Adjust Function Selection 0
     * |        |          |Set Hysteresis Adjust Function bypass for ACMP0 .
     * |        |          |0 = adjust function is enabled.
     * |        |          |1 = adjust function is bypass.
     * |[9]     |HYSBYP1   |ACMP Hysteresis Adjust Function Selection 1
     * |        |          |Set Hysteresis Adjust Function bypass for ACMP1 .
     * |        |          |0 = adjust function is enabled.
     * |        |          |1 = adjust function is bypass.
     * |[12]    |CCL0DIS   |ACMP Speed Up Function Enable 0
     * |        |          |0 = ACMP0 Speed Up Function Enabled.
     * |        |          |1 = ACMP0 Speed Up Function Disabled.
     * |        |          |Note: ACMP speed up function only support MODESEL(ACMP_CTL0 [29:28])=2b・11 & 2b・10.
     * |[13]    |CCL1DIS   |ACMP Speed Up Function Enable 1
     * |        |          |0 = ACMP1 Speed Up Function Enabled.
     * |        |          |1 = ACMP1 Speed Up Function Disabled.
     * |        |          |Note: ACMP speed up function only support MODESEL(ACMP_CTL0 [29:28])=2b・11 & 2b・10.
     * @var ACMP_T::VERSION
     * Offset: 0xFFC  Analog Comparator RTL Design Version Number
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |MINOR     |Comp RTL Design MINOR Version Number
     * |        |          |Minor version number is dependent on module ECO version control.
     * |[23:16] |SUB       |Comp RTL Design SUB Version Number
     * |        |          |Major version number is correlated to Product Line.
     * |[31:24] |MAJOR     |Comp RTL Design MAJOR Version Number
     * |        |          |Major version number is correlated to Product Line.
     */
    __IO uint32_t CTL[2];                /*!< [0x0000-0x0004] Analog Comparator 0/1 Control Register                    */
    __IO uint32_t STATUS;                /*!< [0x0008] Analog Comparator Status Register                                */
    __IO uint32_t VREF;                  /*!< [0x000c] Analog Comparator Reference Voltage Control Register             */
    __IO uint32_t CALCTL;                /*!< [0x0010] Analog Comparator Calibration Control Register                   */
    __IO uint32_t CALSR;                 /*!< [0x0014] Analog Comparator Calibration Status Register                    */
    __I  uint32_t RESERVE0[1014];
    __IO uint32_t COFF;                  /*!< [0x0ff0] Analog Comparator Calibration Offset Register                    */
    __IO uint32_t HYSOFF;                /*!< [0x0ff4] Analog Comparator Hysteresis Offset                              */
    __IO uint32_t TEST;                  /*!< [0x0ff8] Analog Comparator Test Control Register                          */
    __I  uint32_t VERSION;               /*!< [0x0ffc] Analog Comparator RTL Design Version Number                      */

} ACMP_T;

/**
    @addtogroup ACMP_CONST ACMP Bit Field Definition
    Constant Definitions for ACMP Controller
@{ */

#define ACMP_CTL_ACMPEN_Pos              (0)                                               /*!< ACMP_T::CTL: ACMPEN Position           */
#define ACMP_CTL_ACMPEN_Msk              (0x1ul << ACMP_CTL_ACMPEN_Pos)                    /*!< ACMP_T::CTL: ACMPEN Mask               */

#define ACMP_CTL_ACMPIE_Pos              (1)                                               /*!< ACMP_T::CTL: ACMPIE Position           */
#define ACMP_CTL_ACMPIE_Msk              (0x1ul << ACMP_CTL_ACMPIE_Pos)                    /*!< ACMP_T::CTL: ACMPIE Mask               */

#define ACMP_CTL_ACMPOINV_Pos            (3)                                               /*!< ACMP_T::CTL: ACMPOINV Position         */
#define ACMP_CTL_ACMPOINV_Msk            (0x1ul << ACMP_CTL_ACMPOINV_Pos)                  /*!< ACMP_T::CTL: ACMPOINV Mask             */

#define ACMP_CTL_NEGSEL_Pos              (4)                                               /*!< ACMP_T::CTL: NEGSEL Position           */
#define ACMP_CTL_NEGSEL_Msk              (0x7ul << ACMP_CTL_NEGSEL_Pos)                    /*!< ACMP_T::CTL: NEGSEL Mask               */

#define ACMP_CTL_POSSEL_Pos              (8)                                               /*!< ACMP_T::CTL: POSSEL Position           */
#define ACMP_CTL_POSSEL_Msk              (0x7ul << ACMP_CTL_POSSEL_Pos)                    /*!< ACMP_T::CTL: POSSEL Mask               */

#define ACMP_CTL_OUTSEL_Pos              (12)                                              /*!< ACMP_T::CTL: OUTSEL Position           */
#define ACMP_CTL_OUTSEL_Msk              (0x1ul << ACMP_CTL_OUTSEL_Pos)                    /*!< ACMP_T::CTL: OUTSEL Mask               */

#define ACMP_CTL_FILTSEL_Pos             (13)                                              /*!< ACMP_T::CTL: FILTSEL Position          */
#define ACMP_CTL_FILTSEL_Msk             (0x7ul << ACMP_CTL_FILTSEL_Pos)                   /*!< ACMP_T::CTL: FILTSEL Mask              */

#define ACMP_CTL_WKEN_Pos                (16)                                              /*!< ACMP_T::CTL: WKEN Position             */
#define ACMP_CTL_WKEN_Msk                (0x1ul << ACMP_CTL_WKEN_Pos)                      /*!< ACMP_T::CTL: WKEN Mask                 */

#define ACMP_CTL_WLATEN_Pos              (17)                                              /*!< ACMP_T::CTL: WLATEN Position           */
#define ACMP_CTL_WLATEN_Msk              (0x1ul << ACMP_CTL_WLATEN_Pos)                    /*!< ACMP_T::CTL: WLATEN Mask               */

#define ACMP_CTL_WCMPSEL_Pos             (18)                                              /*!< ACMP_T::CTL: WCMPSEL Position          */
#define ACMP_CTL_WCMPSEL_Msk             (0x1ul << ACMP_CTL_WCMPSEL_Pos)                   /*!< ACMP_T::CTL: WCMPSEL Mask              */

#define ACMP_CTL_FCLKDIV_Pos             (20)                                              /*!< ACMP_T::CTL: FCLKDIV Position          */
#define ACMP_CTL_FCLKDIV_Msk             (0x3ul << ACMP_CTL_FCLKDIV_Pos)                   /*!< ACMP_T::CTL: FCLKDIV Mask              */

#define ACMP_CTL_HYSSEL_Pos              (24)                                              /*!< ACMP_T::CTL: HYSSEL Position           */
#define ACMP_CTL_HYSSEL_Msk              (0x7ul << ACMP_CTL_HYSSEL_Pos)                    /*!< ACMP_T::CTL: HYSSEL Mask               */

#define ACMP_CTL_MODESEL_Pos             (28)                                              /*!< ACMP_T::CTL: MODESEL Position          */
#define ACMP_CTL_MODESEL_Msk             (0x3ul << ACMP_CTL_MODESEL_Pos)                   /*!< ACMP_T::CTL: MODESEL Mask              */

#define ACMP_CTL_INTPOL_Pos              (30)                                              /*!< ACMP_T::CTL: INTPOL Position           */
#define ACMP_CTL_INTPOL_Msk              (0x3ul << ACMP_CTL_INTPOL_Pos)                    /*!< ACMP_T::CTL: INTPOL Mask               */

#define ACMP_STATUS_ACMPIF0_Pos          (0)                                               /*!< ACMP_T::STATUS: ACMPIF0 Position       */
#define ACMP_STATUS_ACMPIF0_Msk          (0x1ul << ACMP_STATUS_ACMPIF0_Pos)                /*!< ACMP_T::STATUS: ACMPIF0 Mask           */

#define ACMP_STATUS_ACMPIF1_Pos          (1)                                               /*!< ACMP_T::STATUS: ACMPIF1 Position       */
#define ACMP_STATUS_ACMPIF1_Msk          (0x1ul << ACMP_STATUS_ACMPIF1_Pos)                /*!< ACMP_T::STATUS: ACMPIF1 Mask           */

#define ACMP_STATUS_ACMPO0_Pos           (4)                                               /*!< ACMP_T::STATUS: ACMPO0 Position        */
#define ACMP_STATUS_ACMPO0_Msk           (0x1ul << ACMP_STATUS_ACMPO0_Pos)                 /*!< ACMP_T::STATUS: ACMPO0 Mask            */

#define ACMP_STATUS_ACMPO1_Pos           (5)                                               /*!< ACMP_T::STATUS: ACMPO1 Position        */
#define ACMP_STATUS_ACMPO1_Msk           (0x1ul << ACMP_STATUS_ACMPO1_Pos)                 /*!< ACMP_T::STATUS: ACMPO1 Mask            */

#define ACMP_STATUS_WKIF0_Pos            (8)                                               /*!< ACMP_T::STATUS: WKIF0 Position         */
#define ACMP_STATUS_WKIF0_Msk            (0x1ul << ACMP_STATUS_WKIF0_Pos)                  /*!< ACMP_T::STATUS: WKIF0 Mask             */

#define ACMP_STATUS_WKIF1_Pos            (9)                                               /*!< ACMP_T::STATUS: WKIF1 Position         */
#define ACMP_STATUS_WKIF1_Msk            (0x1ul << ACMP_STATUS_WKIF1_Pos)                  /*!< ACMP_T::STATUS: WKIF1 Mask             */

#define ACMP_STATUS_ACMPS0_Pos           (12)                                              /*!< ACMP_T::STATUS: ACMPS0 Position        */
#define ACMP_STATUS_ACMPS0_Msk           (0x1ul << ACMP_STATUS_ACMPS0_Pos)                 /*!< ACMP_T::STATUS: ACMPS0 Mask            */

#define ACMP_STATUS_ACMPS1_Pos           (13)                                              /*!< ACMP_T::STATUS: ACMPS1 Position        */
#define ACMP_STATUS_ACMPS1_Msk           (0x1ul << ACMP_STATUS_ACMPS1_Pos)                 /*!< ACMP_T::STATUS: ACMPS1 Mask            */

#define ACMP_STATUS_ACMPWO_Pos           (16)                                              /*!< ACMP_T::STATUS: ACMPWO Position        */
#define ACMP_STATUS_ACMPWO_Msk           (0x1ul << ACMP_STATUS_ACMPWO_Pos)                 /*!< ACMP_T::STATUS: ACMPWO Mask            */

#define ACMP_VREF_CRV0SEL_Pos            (0)                                               /*!< ACMP_T::VREF: CRV0SEL Position         */
#define ACMP_VREF_CRV0SEL_Msk            (0x3ful << ACMP_VREF_CRV0SEL_Pos)                 /*!< ACMP_T::VREF: CRV0SEL Mask             */

#define ACMP_VREF_CRV0SSEL_Pos           (6)                                               /*!< ACMP_T::VREF: CRV0SSEL Position        */
#define ACMP_VREF_CRV0SSEL_Msk           (0x1ul << ACMP_VREF_CRV0SSEL_Pos)                 /*!< ACMP_T::VREF: CRV0SSEL Mask            */

#define ACMP_VREF_CRV0EN_Pos             (8)                                               /*!< ACMP_T::VREF: CRV0EN Position          */
#define ACMP_VREF_CRV0EN_Msk             (0x1ul << ACMP_VREF_CRV0EN_Pos)                   /*!< ACMP_T::VREF: CRV0EN Mask              */

#define ACMP_VREF_CRV1SEL_Pos            (16)                                              /*!< ACMP_T::VREF: CRV1SEL Position         */
#define ACMP_VREF_CRV1SEL_Msk            (0x3ful << ACMP_VREF_CRV1SEL_Pos)                 /*!< ACMP_T::VREF: CRV1SEL Mask             */

#define ACMP_VREF_CRV1SSEL_Pos           (22)                                              /*!< ACMP_T::VREF: CRV1SSEL Position        */
#define ACMP_VREF_CRV1SSEL_Msk           (0x1ul << ACMP_VREF_CRV1SSEL_Pos)                 /*!< ACMP_T::VREF: CRV1SSEL Mask            */

#define ACMP_VREF_CRV1EN_Pos             (24)                                              /*!< ACMP_T::VREF: CRV1EN Position          */
#define ACMP_VREF_CRV1EN_Msk             (0x1ul << ACMP_VREF_CRV1EN_Pos)                   /*!< ACMP_T::VREF: CRV1EN Mask              */

#define ACMP_CALCTL_CALTRG0_Pos          (0)                                               /*!< ACMP_T::CALCTL: CALTRG0 Position       */
#define ACMP_CALCTL_CALTRG0_Msk          (0x1ul << ACMP_CALCTL_CALTRG0_Pos)                /*!< ACMP_T::CALCTL: CALTRG0 Mask           */

#define ACMP_CALCTL_CALTRG1_Pos          (1)                                               /*!< ACMP_T::CALCTL: CALTRG1 Position       */
#define ACMP_CALCTL_CALTRG1_Msk          (0x1ul << ACMP_CALCTL_CALTRG1_Pos)                /*!< ACMP_T::CALCTL: CALTRG1 Mask           */

#define ACMP_CALCTL_CALCLK0_Pos          (4)                                               /*!< ACMP_T::CALCTL: CALCLK0 Position       */
#define ACMP_CALCTL_CALCLK0_Msk          (0x3ul << ACMP_CALCTL_CALCLK0_Pos)                /*!< ACMP_T::CALCTL: CALCLK0 Mask           */

#define ACMP_CALCTL_CALCLK1_Pos          (6)                                               /*!< ACMP_T::CALCTL: CALCLK1 Position       */
#define ACMP_CALCTL_CALCLK1_Msk          (0x3ul << ACMP_CALCTL_CALCLK1_Pos)                /*!< ACMP_T::CALCTL: CALCLK1 Mask           */

#define ACMP_CALCTL_OFFSETSEL_Pos        (8)                                               /*!< ACMP_T::CALCTL: OFFSETSEL Position     */
#define ACMP_CALCTL_OFFSETSEL_Msk        (0x1ul << ACMP_CALCTL_OFFSETSEL_Pos)              /*!< ACMP_T::CALCTL: OFFSETSEL Mask         */

#define ACMP_CALCTL_CALRVS_Pos           (16)                                              /*!< ACMP_T::CALCTL: CALRVS Position        */
#define ACMP_CALCTL_CALRVS_Msk           (0x3ul << ACMP_CALCTL_CALRVS_Pos)                 /*!< ACMP_T::CALCTL: CALRVS Mask            */

#define ACMP_CALSR_DONE0_Pos             (0)                                               /*!< ACMP_T::CALSR: DONE0 Position          */
#define ACMP_CALSR_DONE0_Msk             (0x1ul << ACMP_CALSR_DONE0_Pos)                   /*!< ACMP_T::CALSR: DONE0 Mask              */

#define ACMP_CALSR_DONE1_Pos             (4)                                               /*!< ACMP_T::CALSR: DONE1 Position          */
#define ACMP_CALSR_DONE1_Msk             (0x1ul << ACMP_CALSR_DONE1_Pos)                   /*!< ACMP_T::CALSR: DONE1 Mask              */

#define ACMP_COFF_NCODE0_Pos             (0)                                               /*!< ACMP_T::COFF: NCODE0 Position          */
#define ACMP_COFF_NCODE0_Msk             (0xful << ACMP_COFF_NCODE0_Pos)                   /*!< ACMP_T::COFF: NCODE0 Mask              */

#define ACMP_COFF_NSEL0_Pos              (7)                                               /*!< ACMP_T::COFF: NSEL0 Position           */
#define ACMP_COFF_NSEL0_Msk              (0x1ul << ACMP_COFF_NSEL0_Pos)                    /*!< ACMP_T::COFF: NSEL0 Mask               */

#define ACMP_COFF_PCODE0_Pos             (8)                                               /*!< ACMP_T::COFF: PCODE0 Position          */
#define ACMP_COFF_PCODE0_Msk             (0xful << ACMP_COFF_PCODE0_Pos)                   /*!< ACMP_T::COFF: PCODE0 Mask              */

#define ACMP_COFF_PSEL0_Pos              (15)                                              /*!< ACMP_T::COFF: PSEL0 Position           */
#define ACMP_COFF_PSEL0_Msk              (0x1ul << ACMP_COFF_PSEL0_Pos)                    /*!< ACMP_T::COFF: PSEL0 Mask               */

#define ACMP_COFF_NCODE1_Pos             (16)                                              /*!< ACMP_T::COFF: NCODE1 Position          */
#define ACMP_COFF_NCODE1_Msk             (0xful << ACMP_COFF_NCODE1_Pos)                   /*!< ACMP_T::COFF: NCODE1 Mask              */

#define ACMP_COFF_NSEL1_Pos              (23)                                              /*!< ACMP_T::COFF: NSEL1 Position           */
#define ACMP_COFF_NSEL1_Msk              (0x1ul << ACMP_COFF_NSEL1_Pos)                    /*!< ACMP_T::COFF: NSEL1 Mask               */

#define ACMP_COFF_PCODE1_Pos             (24)                                              /*!< ACMP_T::COFF: PCODE1 Position          */
#define ACMP_COFF_PCODE1_Msk             (0xful << ACMP_COFF_PCODE1_Pos)                   /*!< ACMP_T::COFF: PCODE1 Mask              */

#define ACMP_COFF_PSEL1_Pos              (31)                                              /*!< ACMP_T::COFF: PSEL1 Position           */
#define ACMP_COFF_PSEL1_Msk              (0x1ul << ACMP_COFF_PSEL1_Pos)                    /*!< ACMP_T::COFF: PSEL1 Mask               */

#define ACMP_HYSOFF_HYSN0_Pos            (0)                                               /*!< ACMP_T::HYSOFF: HYSN0 Position         */
#define ACMP_HYSOFF_HYSN0_Msk            (0xful << ACMP_HYSOFF_HYSN0_Pos)                  /*!< ACMP_T::HYSOFF: HYSN0 Mask             */

#define ACMP_HYSOFF_HYSP0_Pos            (4)                                               /*!< ACMP_T::HYSOFF: HYSP0 Position         */
#define ACMP_HYSOFF_HYSP0_Msk            (0xful << ACMP_HYSOFF_HYSP0_Pos)                  /*!< ACMP_T::HYSOFF: HYSP0 Mask             */

#define ACMP_HYSOFF_HYSN1_Pos            (8)                                               /*!< ACMP_T::HYSOFF: HYSN1 Position         */
#define ACMP_HYSOFF_HYSN1_Msk            (0xful << ACMP_HYSOFF_HYSN1_Pos)                  /*!< ACMP_T::HYSOFF: HYSN1 Mask             */

#define ACMP_HYSOFF_HYSP1_Pos            (12)                                              /*!< ACMP_T::HYSOFF: HYSP1 Position         */
#define ACMP_HYSOFF_HYSP1_Msk            (0xful << ACMP_HYSOFF_HYSP1_Pos)                  /*!< ACMP_T::HYSOFF: HYSP1 Mask             */

#define ACMP_TEST_CRV0TEST_Pos           (0)                                               /*!< ACMP_T::TEST: CRV0TEST Position        */
#define ACMP_TEST_CRV0TEST_Msk           (0x1ul << ACMP_TEST_CRV0TEST_Pos)                 /*!< ACMP_T::TEST: CRV0TEST Mask            */

#define ACMP_TEST_CRV1TEST_Pos           (1)                                               /*!< ACMP_T::TEST: CRV1TEST Position        */
#define ACMP_TEST_CRV1TEST_Msk           (0x1ul << ACMP_TEST_CRV1TEST_Pos)                 /*!< ACMP_T::TEST: CRV1TEST Mask            */

#define ACMP_TEST_OUTSEL0_Pos            (4)                                               /*!< ACMP_T::TEST: OUTSEL0 Position         */
#define ACMP_TEST_OUTSEL0_Msk            (0x1ul << ACMP_TEST_OUTSEL0_Pos)                  /*!< ACMP_T::TEST: OUTSEL0 Mask             */

#define ACMP_TEST_OUTSEL1_Pos            (5)                                               /*!< ACMP_T::TEST: OUTSEL1 Position         */
#define ACMP_TEST_OUTSEL1_Msk            (0x1ul << ACMP_TEST_OUTSEL1_Pos)                  /*!< ACMP_T::TEST: OUTSEL1 Mask             */

#define ACMP_TEST_OTEN0_Pos              (6)                                               /*!< ACMP_T::TEST: OTEN0 Position           */
#define ACMP_TEST_OTEN0_Msk              (0x1ul << ACMP_TEST_OTEN0_Pos)                    /*!< ACMP_T::TEST: OTEN0 Mask               */

#define ACMP_TEST_OTEN1_Pos              (7)                                               /*!< ACMP_T::TEST: OTEN1 Position           */
#define ACMP_TEST_OTEN1_Msk              (0x1ul << ACMP_TEST_OTEN1_Pos)                    /*!< ACMP_T::TEST: OTEN1 Mask               */

#define ACMP_TEST_HYSBYP0_Pos            (8)                                               /*!< ACMP_T::TEST: HYSBYP0 Position         */
#define ACMP_TEST_HYSBYP0_Msk            (0x1ul << ACMP_TEST_HYSBYP0_Pos)                  /*!< ACMP_T::TEST: HYSBYP0 Mask             */

#define ACMP_TEST_HYSBYP1_Pos            (9)                                               /*!< ACMP_T::TEST: HYSBYP1 Position         */
#define ACMP_TEST_HYSBYP1_Msk            (0x1ul << ACMP_TEST_HYSBYP1_Pos)                  /*!< ACMP_T::TEST: HYSBYP1 Mask             */

#define ACMP_TEST_CCL0DIS_Pos            (12)                                              /*!< ACMP_T::TEST: CCL0DIS Position         */
#define ACMP_TEST_CCL0DIS_Msk            (0x1ul << ACMP_TEST_CCL0DIS_Pos)                  /*!< ACMP_T::TEST: CCL0DIS Mask             */

#define ACMP_TEST_CCL1DIS_Pos            (13)                                              /*!< ACMP_T::TEST: CCL1DIS Position         */
#define ACMP_TEST_CCL1DIS_Msk            (0x1ul << ACMP_TEST_CCL1DIS_Pos)                  /*!< ACMP_T::TEST: CCL1DIS Mask             */

#define ACMP_VERSION_MINOR_Pos           (0)                                               /*!< ACMP_T::VERSION: MINOR Position        */
#define ACMP_VERSION_MINOR_Msk           (0xfffful << ACMP_VERSION_MINOR_Pos)              /*!< ACMP_T::VERSION: MINOR Mask            */

#define ACMP_VERSION_SUB_Pos             (16)                                              /*!< ACMP_T::VERSION: SUB Position          */
#define ACMP_VERSION_SUB_Msk             (0xfful << ACMP_VERSION_SUB_Pos)                  /*!< ACMP_T::VERSION: SUB Mask              */

#define ACMP_VERSION_MAJOR_Pos           (24)                                              /*!< ACMP_T::VERSION: MAJOR Position        */
#define ACMP_VERSION_MAJOR_Msk           (0xfful << ACMP_VERSION_MAJOR_Pos)                /*!< ACMP_T::VERSION: MAJOR Mask            */

/**@}*/ /* ACMP_CONST */
/**@}*/ /* end of ACMP register group */
/**@}*/ /* end of REGISTER group */

#if defined ( __CC_ARM   )
    #pragma no_anon_unions
#endif

#endif /* __ACMP_REG_H__ */
