/**************************************************************************//**
 * @file     hsotg_reg.h
 * @version  V1.00
 * @brief    HSOTG register definition header file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef __HSOTG_REG_H__
#define __HSOTG_REG_H__

#if defined ( __CC_ARM   )
    #pragma anon_unions
#endif

/**
    @addtogroup REGISTER Control Register
    @{
*/

/**
    @addtogroup HSOTG High Speed USB 2.0 On-The-Go (HSOTG)
    Memory Mapped Structure for HSOTG Controller
    @{
*/

typedef struct
{


    /**
     * @var HSOTG_T::CTL
     * Offset: 0x00  HSOTG Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[5]     |WKEN      |OTG ID Pin Wake-up Enable Bit
     * |        |          |0 = OTG ID pin status change wake-up function Disabled.
     * |        |          |1 = OTG ID pin status change wake-up function Enabled.
     * @var HSOTG_T::PHYCTL
     * Offset: 0x04  HSOTG PHY Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |OTGPHYEN  |OTG PHY Enable Bit
     * |        |          |When the USB frame is configured as ID dependent, set this bit before use
     * |        |          |If the device is not configured as ID dependent, this bit is "don't care".
     * |        |          |0 = OTG PHY Disabled.
     * |        |          |1 = OTG PHY Enabled.
     * |[1]     |IDDETEN   |ID Detection Enable Bit
     * |        |          |0 = Detect ID pin status Disabled.
     * |        |          |1 = Detect ID pin status Enabled.
     * |[10:8]  |FSEL      |Reference Clock Frequency Select
     * |        |          |Selects OTG PHY reference clock frequency .
     * |        |          |000 = Reference clock is 19.2 MHz .
     * |        |          |001 = Reference clock is 20 MHz .
     * |        |          |010 = Reference clock is 24 MHz .
     * |        |          |011 = Reference clock is 16 MHz .
     * |        |          |100 = Reserved .
     * |        |          |101 = Reserved .
     * |        |          |110 = Reference clock is 26MHz .
     * |        |          |111 = Reference clock is 32 MHz .
     * |[12]    |OCPOL     |Overcurrent Polarity
     * |        |          |The polarity of off-chip USB VBUS power switch's overcurrent signal depends on the selected component
     * |        |          |A USB_VBUS_ST pin is used to monitor the signal of the off-chip USB VBUS power switch's overcurrent signal.Set this bit as following according to the polarity of off-chip USB VBUS power switch's overcurrent
     * |        |          |The overcurrent signal be used in USB HOST.
     * |        |          |0 = The polarity of off-chip USB VBUS power switch's overcurrent is low.
     * |        |          |1 = The polarity of off-chip USB VBUS power switch's overcurrent is high.
     * @var HSOTG_T::INTEN
     * Offset: 0x08  HSOTG Interrupt Enable Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[5]     |IDCHGIEN  |IDSTS Changed Interrupt Enable Bit
     * |        |          |If this bit is set to 1 and IDSTS (HSOTG_STATUS[1]) status is changed from high to low or from low to high, an interrupt will be asserted.
     * |        |          |0 = Interrupt Disabled.
     * |        |          |1 = Interrupt Enabled.
     * |[6]     |PDEVIEN   |Act As Peripheral Interrupt Enable Bit
     * |        |          |If this bit is set to 1 and the device is changed as a peripheral, an interrupt will be asserted.
     * |        |          |0 = This device as a peripheral interrupt Disabled.
     * |        |          |1 = This device as a peripheral interrupt Enabled.
     * |[7]     |HOSTIEN   |Act As Host Interrupt Enable Bit
     * |        |          |If this bit is set to 1 and the device is changed as a host, an interrupt will be asserted.
     * |        |          |0 = This device as a host interrupt Disabled.
     * |        |          |1 = This device as a host interrupt Enabled.
     * @var HSOTG_T::INTSTS
     * Offset: 0x0C  HSOTG Interrupt Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[5]     |IDCHGIF   |ID State Change Interrupt Status
     * |        |          |0 = IDSTS (HSOTG_STATUS[1]) not toggled.
     * |        |          |1 = IDSTS (HSOTG_STATUS[1]) from high to low or from low to high.
     * |        |          |Note: Write 1 to clear this flag.
     * |[6]     |PDEVIF    |Act As Peripheral Interrupt Status
     * |        |          |0= This device does not act as a peripheral.
     * |        |          |1 = This device acts as a peripheral.
     * |        |          |Note: Write 1 to clear this flag.
     * |[7]     |HOSTIF    |Act As Host Interrupt Status
     * |        |          |0 = This device does not act as a host.
     * |        |          |1 = This device acts as a host.
     * |        |          |Note: Write 1 to clear this flag.
     * @var HSOTG_T::STATUS
     * Offset: 0x10  HSOTG Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[1]     |IDSTS     |USB_ID Pin State of Mini-/Micro-Plug
     * |        |          |0 = Mini-A/Micro-A plug is attached.
     * |        |          |1 = Mini-B/Micro-B plug is attached.
     * |[6]     |ASPERI    |As Peripheral Status
     * |        |          |When OTG acts as peripheral, this bit is set.
     * |        |          |0 = OTG not as peripheral.
     * |        |          |1 = OTG as peripheral.
     * |[7]     |ASHOST    |As Host Status
     * |        |          |When OTG acts as Host, this bit is set.
     * |        |          |0 = OTG not as Host.
     * |        |          |1 = OTG as Host.
     * @var HSOTG_T::PHY1
     * Offset: 0x14  HSOTG PHY DP and DM Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |PUEN      |Software Control Pull Up/Down on Data Lines Enable Bit
     * |        |          |0 = Pull up/down resistors on data lines is controlled by OTG control logic
     * |        |          |1 = Pull up/down resistors on data lines is controlled by software.
     * |        |          |Note: User must set this bit high before controlling DPPDEN, DMPDEN, DPPUEN, DMPUEN and DPPU2EN.
     * |[1]     |DPPDEN    |D+ Pull-down Enable Bit Set PUEN to high before using this function
     * |        |          |0 = Pull-down on D+ pin Disabled. 1 = Pull-down on D+ pin Enabled.
     * |[2]     |DMPDEN    |D- Pull-down Enable Bit Set PUEN to high before using this function
     * |        |          |0 = Pull-down on D- pin Disabled. 1 = Pull-down on D- pin Enabled.
     * |[3]     |DPPUEN    |D+ Pull-up Enable Bit Set PUEN to high before using this function
     * |        |          |0 = Pull-up on D+ pin Disabled. 1 = Pull-up on D+ pin Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[4]     |DMPUEN    |D- Pull-up Enable Bit Set PUEN to high before using this function
     * |        |          |0 = pull-up on HSUSB_D- pin Disabled. 1 = pull-up on HSUSB_D- pin Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[5]     |DPPU2EN   |D+ Secondary Pull-up Enable Bit
     * |        |          |Set PUEN to high before using this function.
     * |        |          |0 = Secondary resistor pull-up on HSUSB_D+ pin Disabled
     * |        |          |1 = Secondary resistor pull-up on HSUSB_D+ pin Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * @var HSOTG_T::PHY2
     * Offset: 0x18  HSOTG PHY Comparator Control 2 Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |TXEN      |USB PHY Transmitter Enable Bit
     * |        |          |0 = USB PHY transmitter Enabled.
     * |        |          |1 = USB PHY transmitter Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[1]     |RXSEN     |USB PHY Single-end Mode Receiver Enable Bit
     * |        |          |0 = USB PHY single-end mode receiver Disabled.
     * |        |          |1 = USB PHY single-end mode receiver Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[2]     |RXDEN     |USB PHY Differential Mode Receiver Enable Bit
     * |        |          |0 = USB PHY differential mode receiver Disabled.
     * |        |          |1 = USB PHY differential mode receiver Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[3]     |VBCMPEN   |USB PHY VBUS Comparator Enable Bit
     * |        |          |0 = Detect VBUS voltage comparator Disabled.
     * |        |          |1 = Detect VBUS voltage comparator Enabled.
     * |        |          |Note: No functionality in Project M8531.
     * |[7]     |PHYCTL    |Software Control PHY Analog Part Enable Bit
     * |        |          |0 = Software control PHY analog part Disabled.
     * |        |          |1 = Software control PHY analog part Enabled.
     * |        |          |Note: Software must set this bit high before controlling VBCMPEN, RXDEN, RXSEN and TXEN.
     * |        |          |Note: No functionality in Project M8531.
     * @var HSOTG_T::PHY3
     * Offset: 0x1C  HSOTG PHY Comparator Control3
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[2:0]   |COMPDISTUNE|Disconnect Threshold Adjustment
     * |        |          |This bus adjusts voltage level for the threshold used to detect a disconnect event at the host
     * |        |          |111: +50.6%
     * |        |          |110: +38.9%
     * |        |          |101: +28.9%
     * |        |          |100: +20.2%
     * |        |          |011: +12.6%
     * |        |          |010: +5.9%
     * |        |          |001: 0, Design default
     * |        |          |000: -5.3%
     * |[5:3]   |SQRXTUNE  |Squelch Threshold Adjustment
     * |        |          |This bus adjust the voltage level for the threshold used to detect valid high-speed data
     * |        |          |111: -20%
     * |        |          |110: -15%
     * |        |          |101: -10%
     * |        |          |100: -5%
     * |        |          |011: 0, Design default
     * |        |          |010: +5%
     * |        |          |001: +10%
     * |        |          |000: +15%
     * |[7:6]   |VDATREFTUNE|Data Detect Voltage Adjustment
     * |        |          |This bus adjusts the threshold voltage level used to detect data during charger type detection.
     * |        |          |11: -20%
     * |        |          |10: -10%
     * |        |          |01: 0, Design default
     * |        |          |00: +10%
     * |[10:8]  |OTGTUNE   |Vbusvalid Threshold Adjustment
     * |        |          |This project not exist this parameter
     * |        |          |This bus adjusts the voltage level for the Vbusvalid threshold.
     * |        |          |000:-12%
     * |        |          |001:-9%
     * |        |          |010:-6%
     * |        |          |011: -3%
     * |        |          |100:0 (default)
     * |        |          |101:+3%
     * |        |          |110:+6%
     * |        |          |111:+9%
     * |[12:11] |TXHSXVTUNE|Transmitter High-speed Crossover Adjustment
     * |        |          |This bus adjusts the voltage at which the DP and DM signals cross while transmitting in HS mode.
     * |        |          |11: 0, Default setting
     * |        |          |10: +15 mV
     * |        |          |01: -15 mV
     * |        |          |00: Reserved
     * |[16:13] |TXFSLSTUNE|FS/LS Source Impedance Adjustment
     * |        |          |This bus adjusts the low and full-speed single-ended source indepedence while driving high
     * |        |          |The following adjustment value are based on nominal process, voltage and temperature.
     * |        |          |1111: -5%
     * |        |          |0111: -2.5%
     * |        |          |0011: 0, Design default
     * |        |          |0001: +2.5%
     * |        |          |0000: +5%
     * |[20:17] |TXVREFTUNE|HS DC Voltage Level Adjustment
     * |        |          |This bus adjusts the high-speed DC level voltage.
     * |        |          |1111: +36%
     * |        |          |1110: +33%
     * |        |          |1101: +30%
     * |        |          |1100: +27%
     * |        |          |1011: +24%
     * |        |          |1010: +21%
     * |        |          |1001: +18%
     * |        |          |1000: +15%
     * |        |          |0111: +12%
     * |        |          |0110: +9%
     * |        |          |0101: +6%
     * |        |          |0100: +3%
     * |        |          |0011: 0, Design default
     * |        |          |0010: -3%
     * |        |          |0001: -6%
     * |        |          |0000: -9%
     * |[22:21] |TXRISETUNE|HS Transmitter Rise/Fall Time Adjustment
     * |        |          |This bus adjusts the rise/fall times of the high-speed waveform.
     * |        |          |00:+20%
     * |        |          |01:+15%
     * |        |          |10:0(default)
     * |        |          |11:-10%
     * |[24:23] |TXRESTUNE |USB Source Impedance Adjustment
     * |        |          |In some applications, there can be significant series resistance on the DP and DM paths between the transceiver and cable
     * |        |          |This bus adjusts the driver source impedance compensates for added series resistance on the USB.
     * |        |          |11: Source impedance is decreased by approximately 4 ohm
     * |        |          |10: Source impedance is decreased by approximately 2 ohm
     * |        |          |01: 0, Design default
     * |        |          |00: Source impedance is increased by approximately 1.5 ohm
     * |[26:25] |TXPREEMPAMPTUNE|HS Transmitter Pre-emphasis Current Control
     * |        |          |This signal controls the amount of current sources to DP and DM after a J-to-K or K-to-J transition
     * |        |          |The HS transmitter pre-emphasis current is defined in terms of unit amounts
     * |        |          |Once unit amount is approximately 600uA and is defined as 1X pre-emphasis current.
     * |        |          |11: HS Transmitter pre-emphasis circuit sources 3x pre-emphasis current.
     * |        |          |10: HS Transmitter pre-emphasis circuit sources 1x pre-emphasis current.
     * |        |          |01: HS Transmitter pre-emphasis circuit sources 2x pre-emphasis current.
     * |        |          |00 (design default): HS Transmitter pre-emphasis is disabled
     * |        |          |If these signals are not used, set them to the design default.
     * |[27]    |TXPREEMPPULSETUNE|HS Transmitter Pre-emphasis Duration Control
     * |        |          |This signal controls the duration for which the HS pre-emphasis current is sourced onto DP and DM
     * |        |          |The HS transmitter pre-emphasis duration is defined in terms of unit amounts
     * |        |          |One unit of pre-emphasis duration is approximately 580ps and defined as 1X pre-emphasis duration
     * |        |          |This signal is valid only if either TXPREEMPAMPTUNE[1] or TXPREEMPAMPTUNE[0] is set to 1.
     * |        |          |1: 1x, short pre-emphasis current duration
     * |        |          |s0 (design default): 2x, long pre-emphasis current duration
     * @var HSOTG_T::PHY4
     * Offset: 0x20  HSOTG PHY Comparator Control4
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |ATERESET  |Reset Input From Automatic Test Equipment
     * |        |          |When the USB 2.0 PHY is powered up (not in Suspend or Sleep mode), an automatic tester can use this test signal to disable PHYCLOCK and FREECLK, then re-enable them with an aligned phase.
     * |        |          |0: The PHYCLOCK and FREECLK outputs are disabled
     * |        |          |1: The PHYCLOCK and FREECLK outputs are available within a specific period after ATERESET is deasserted.
     * |[1]     |TESTCLK   |Clocking Signal for TESTDATAIN
     * |        |          |This is a clocking signal for TESTDATAIN
     * |        |          |The test interface uses the positive edge of TESTCLK to latch TESTDATAIN
     * |        |          |TESTCLK does not need to be a continuous clock.
     * |[9:2]   |TESTDATAIN|Test Data Write Bus
     * |        |          |This test bus holds test data to be written to the USB 2.0 PHY
     * |        |          |Test data is presented on bit[3:0] and the corresponding write enable is presented in bit[7:4]
     * |        |          |If this bus is not used
     * |        |          |Tie it low.
     * |[13:10] |TESTADDR  |Test Interface Register Address
     * |        |          |This bus specifies the register address for writing to or reading from the test interface register.
     * |[14]    |TESTDATAOUTSEL|Test Data Out Select
     * |        |          |This test signal determines which signal appear on TESTDATAOUT
     * |        |          |0: Mode-defined, internally generated signals are output
     * |        |          |1: Mode-defined test register contents are output.
     * |[16:15] |VATESTENB |Analog Test Pin Select
     * |        |          |Enables analog test voltage to be placed on either the ANALOGTEST or ID pin.
     * |        |          |00: Analog test voltages cannot be viewed or applied on either ANALOGTEST or ID.
     * |        |          |01: Analog test voltages can be viewed or applied on ID.
     * |        |          |01: Analog test voltages can be viewed or applied on ANALOGTEST.
     * |        |          |11: Reserved
     * |[17]    |SIDDQ     |IDDQ Test Enable/Retention Mode
     * |        |          |This test signal enables you to perform IDDQ testing/retention mode by powering down all analog blocks
     * |        |          |Before asserting IDDQ, ensure that VDATSRCENB, VDATAETENB, BYPASSSEL and TESTBURNIN are set to 0.
     * |        |          |0: The analog blocks are powered up.
     * |        |          |1: The analog blocks are powered down.
     * |[18]    |LOOPBACKENB|Loopback Test Enable Bit
     * |        |          |This signal places the USB 2.0 PHY in loopback mode, which enables the receive and transmit logic concurrently.
     * |        |          |0: during data transmission, the receive logic is disabled.
     * |        |          |1: during data transmission, the receive logic is enabled.
     * |[19]    |SLEEPM    |Sleep Assertion
     * |        |          |Assertion this signal places the USB 2.0 PHY in Sleep mode according to the USB 2.0 Link Power Management(LPM) addendum to the USB2.0 specification
     * |        |          |In sleep mode, the transmitter is tri-state and the USB 2.0 PHY circuits are powered down except for the REFCLK_LOGIC block
     * |        |          |The REFCLK_LOGIC block remains powered when the USB2.0 PHY is placed in Sleep mode.
     * |        |          |0: Sleep mode
     * |        |          |1: Normal operating mode
     * |[20]    |OTGDISABLE|OTG Block Disable Bit
     * |        |          |This signal powers down the VBUS Valid comparator, but not the session valid comparator, nor the ID detection circuitry
     * |        |          |To save power, if the application does not use the OTG function, this input can be set high
     * |        |          |When set OTGEN high, OTGDISABLE will be set to low.
     * |        |          |0: The OTG block is powered up
     * |        |          |1: The OTG block is powered down.
     * |[21]    |VBUSVLDEXTSEL|External Vbusvalid Select
     * |        |          |This signal selects either the VBUSVLDEXT input of the internal session valid comparator to detect whether the VBUS signal on the USB cable is valid and to assert the DP pull-up resister
     * |        |          |The activation of the DP pull-up resistor also depends on the state of XCVRSEL, OPMODE, TERMSEL, DPPULLDOWN, and DMPULLDOWN.
     * |        |          |0: The internal session valid comparator is used to assert the DP pull-up resister.
     * |        |          |1 The VBUSVLDEXT input is used to assert the DP pull-up resister.
     * |[22]    |VBUSVLDEXT|External Vbusvalid Indicator
     * |        |          |This signal is valid in Device mode and only when the VBUSVLDEXTSEL signal is set to 1
     * |        |          |VBUSVLDEXT indicated whether the VBUSsignal on the USB cable is valid
     * |        |          |VBUSVLDEXT enables the pull-up resistor on the DP line
     * |        |          |VBUSVLDEXT does not change the OTGSESSVLD output.
     * |        |          |0: The VBUSsignal is not valid, and the pull-up resistor on DP is disabled.
     * |        |          |1 The VBUSsignal is valid, and the pull-up resistor on DP is enabled.
     * @var HSOTG_T::PHY5
     * Offset: 0x24  HSOTG PHY Comparator Control5
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |TESTDATAOUT|TESTDATAOUT
     * @var HSOTG_T::PHY6
     * Offset: 0x28  HSOTG PHY Comparator Control6
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |EFUSESEL0 |External resistance select
     * |        |          |0 = Selsect external 200 ohm to calibrate USB20 PHY high-speed source impedance 0.
     * |        |          |1 = Enable the internal resistor method with 4 bits EFUSEHSPB0 resistance control up to +/-18%.
     * |[7:4]   |EFUSEHSPB0|Internal 200-ohm Resistance Control
     * |        |          |1111: ~164ohm (-18%)
     * |        |          |0000: ~236ohm (+18%)
     * |[8]     |EQBYPASSENB0|Squelch Euqalized Bypass
     * |        |          |0 = EQUALIZER is enabled.
     * |        |          |1 = EQUALIZER is bypassed and acts as a simple differential input amplifier.
     * |[13:12] |PLLITUNE  |PLL integral Path Tune
     * |        |          |00 = 1.0x, Design default .
     * |        |          |01 = 2.0x.
     * |        |          |10 = 3.0x.
     * |        |          |11 = 4.0x.
     * |[19:16] |PLLPTUNE  |PLL Proportional Path Tune
     * |        |          |0000 = 4.0x.
     * |        |          |0001 = 4.5x.
     * |        |          |0010 = 5.0x.
     * |        |          |0011 = 5.5x.
     * |        |          |0100 = 6.0x.
     * |        |          |0101 = 6.5x.
     * |        |          |0110 = 7.0x.
     * |        |          |0111 = 7.5x.
     * |        |          |1000 = 8.0x.
     * |        |          |1001 = 8.5x.
     * |        |          |1010 = 9.0x.
     * |        |          |1011 = 9.5x.
     * |        |          |1100 = 10.0x, Design default.
     * |        |          |1101 = 10.5x.
     * |        |          |1110 = 11.0x.
     * |        |          |1111 = 11.5x.
     * @var HSOTG_T::VERSION
     * Offset: 0xFFC  HSOTG Version Number Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |MINOR     |RTL Design MINOR Version Number
     * |        |          |Minor version number is dependent on module's ECO version control.
     * |        |          |0x0000:(Current Minor Version Number)
     * |[23:16] |SUB       |RTL Design SUB Version Number
     * |        |          |Sub version number is correlated to module's key feature.
     * |        |          |0x02:(Current Sub Version Number)
     * |[31:24] |MAJOR     |RTL Design MAJOR Version Number
     * |        |          |Major version number is correlated to Product Line
     * |        |          |0x02:(Current Major Version Number)
     */
    __IO uint32_t CTL;                   /*!< [0x0000] HSOTG Control Register                                           */
    __IO uint32_t PHYCTL;                /*!< [0x0004] HSOTG PHY Control Register                                       */
    __IO uint32_t INTEN;                 /*!< [0x0008] HSOTG Interrupt Enable Register                                  */
    __IO uint32_t INTSTS;                /*!< [0x000c] HSOTG Interrupt Status Register                                  */
    __I  uint32_t STATUS;                /*!< [0x0010] HSOTG Status Register                                            */
    __IO uint32_t PHY1;                  /*!< [0x0014] HSOTG PHY DP and DM Control Register                             */
    __IO uint32_t PHY2;                  /*!< [0x0018] HSOTG PHY Comparator Control 2 Register                          */
    __IO uint32_t PHY3;                  /*!< [0x001c] HSOTG PHY Comparator Control3                                    */
    __IO uint32_t PHY4;                  /*!< [0x0020] HSOTG PHY Comparator Control4                                    */
    __I  uint32_t PHY5;                  /*!< [0x0024] HSOTG PHY Comparator Control5                                    */
    __IO uint32_t PHY6;                  /*!< [0x0028] HSOTG PHY Comparator Control6                                    */
    __I  uint32_t RESERVE0[1012];
    __I  uint32_t VERSION;               /*!< [0x0ffc] HSOTG Version Number Register                                    */

} HSOTG_T;

/**
    @addtogroup HSOTG_CONST HSOTG Bit Field Definition
    Constant Definitions for HSOTG Controller
@{ */

#define HSOTG_CTL_WKEN_Pos               (5)                                               /*!< HSOTG_T::CTL: WKEN Position            */
#define HSOTG_CTL_WKEN_Msk               (0x1ul << HSOTG_CTL_WKEN_Pos)                     /*!< HSOTG_T::CTL: WKEN Mask                */

#define HSOTG_PHYCTL_OTGPHYEN_Pos        (0)                                               /*!< HSOTG_T::PHYCTL: OTGPHYEN Position     */
#define HSOTG_PHYCTL_OTGPHYEN_Msk        (0x1ul << HSOTG_PHYCTL_OTGPHYEN_Pos)              /*!< HSOTG_T::PHYCTL: OTGPHYEN Mask         */

#define HSOTG_PHYCTL_IDDETEN_Pos         (1)                                               /*!< HSOTG_T::PHYCTL: IDDETEN Position      */
#define HSOTG_PHYCTL_IDDETEN_Msk         (0x1ul << HSOTG_PHYCTL_IDDETEN_Pos)               /*!< HSOTG_T::PHYCTL: IDDETEN Mask          */

#define HSOTG_PHYCTL_FSEL_Pos            (8)                                               /*!< HSOTG_T::PHYCTL: FSEL Position         */
#define HSOTG_PHYCTL_FSEL_Msk            (0x7ul << HSOTG_PHYCTL_FSEL_Pos)                  /*!< HSOTG_T::PHYCTL: FSEL Mask             */

#define HSOTG_PHYCTL_OCPOL_Pos           (12)                                              /*!< HSOTG_T::PHYCTL: OCPOL Position        */
#define HSOTG_PHYCTL_OCPOL_Msk           (0x1ul << HSOTG_PHYCTL_OCPOL_Pos)                 /*!< HSOTG_T::PHYCTL: OCPOL Mask            */

#define HSOTG_INTEN_IDCHGIEN_Pos         (5)                                               /*!< HSOTG_T::INTEN: IDCHGIEN Position      */
#define HSOTG_INTEN_IDCHGIEN_Msk         (0x1ul << HSOTG_INTEN_IDCHGIEN_Pos)               /*!< HSOTG_T::INTEN: IDCHGIEN Mask          */

#define HSOTG_INTEN_PDEVIEN_Pos          (6)                                               /*!< HSOTG_T::INTEN: PDEVIEN Position       */
#define HSOTG_INTEN_PDEVIEN_Msk          (0x1ul << HSOTG_INTEN_PDEVIEN_Pos)                /*!< HSOTG_T::INTEN: PDEVIEN Mask           */

#define HSOTG_INTEN_HOSTIEN_Pos          (7)                                               /*!< HSOTG_T::INTEN: HOSTIEN Position       */
#define HSOTG_INTEN_HOSTIEN_Msk          (0x1ul << HSOTG_INTEN_HOSTIEN_Pos)                /*!< HSOTG_T::INTEN: HOSTIEN Mask           */

#define HSOTG_INTSTS_IDCHGIF_Pos         (5)                                               /*!< HSOTG_T::INTSTS: IDCHGIF Position      */
#define HSOTG_INTSTS_IDCHGIF_Msk         (0x1ul << HSOTG_INTSTS_IDCHGIF_Pos)               /*!< HSOTG_T::INTSTS: IDCHGIF Mask          */

#define HSOTG_INTSTS_PDEVIF_Pos          (6)                                               /*!< HSOTG_T::INTSTS: PDEVIF Position       */
#define HSOTG_INTSTS_PDEVIF_Msk          (0x1ul << HSOTG_INTSTS_PDEVIF_Pos)                /*!< HSOTG_T::INTSTS: PDEVIF Mask           */

#define HSOTG_INTSTS_HOSTIF_Pos          (7)                                               /*!< HSOTG_T::INTSTS: HOSTIF Position       */
#define HSOTG_INTSTS_HOSTIF_Msk          (0x1ul << HSOTG_INTSTS_HOSTIF_Pos)                /*!< HSOTG_T::INTSTS: HOSTIF Mask           */

#define HSOTG_STATUS_IDSTS_Pos           (1)                                               /*!< HSOTG_T::STATUS: IDSTS Position        */
#define HSOTG_STATUS_IDSTS_Msk           (0x1ul << HSOTG_STATUS_IDSTS_Pos)                 /*!< HSOTG_T::STATUS: IDSTS Mask            */

#define HSOTG_STATUS_ASPERI_Pos          (6)                                               /*!< HSOTG_T::STATUS: ASPERI Position       */
#define HSOTG_STATUS_ASPERI_Msk          (0x1ul << HSOTG_STATUS_ASPERI_Pos)                /*!< HSOTG_T::STATUS: ASPERI Mask           */

#define HSOTG_STATUS_ASHOST_Pos          (7)                                               /*!< HSOTG_T::STATUS: ASHOST Position       */
#define HSOTG_STATUS_ASHOST_Msk          (0x1ul << HSOTG_STATUS_ASHOST_Pos)                /*!< HSOTG_T::STATUS: ASHOST Mask           */

#define HSOTG_PHY1_PUEN_Pos              (0)                                               /*!< HSOTG_T::PHY1: PUEN Position           */
#define HSOTG_PHY1_PUEN_Msk              (0x1ul << HSOTG_PHY1_PUEN_Pos)                    /*!< HSOTG_T::PHY1: PUEN Mask               */

#define HSOTG_PHY1_DPPDEN_Pos            (1)                                               /*!< HSOTG_T::PHY1: DPPDEN Position         */
#define HSOTG_PHY1_DPPDEN_Msk            (0x1ul << HSOTG_PHY1_DPPDEN_Pos)                  /*!< HSOTG_T::PHY1: DPPDEN Mask             */

#define HSOTG_PHY1_DMPDEN_Pos            (2)                                               /*!< HSOTG_T::PHY1: DMPDEN Position         */
#define HSOTG_PHY1_DMPDEN_Msk            (0x1ul << HSOTG_PHY1_DMPDEN_Pos)                  /*!< HSOTG_T::PHY1: DMPDEN Mask             */

#define HSOTG_PHY1_DPPUEN_Pos            (3)                                               /*!< HSOTG_T::PHY1: DPPUEN Position         */
#define HSOTG_PHY1_DPPUEN_Msk            (0x1ul << HSOTG_PHY1_DPPUEN_Pos)                  /*!< HSOTG_T::PHY1: DPPUEN Mask             */

#define HSOTG_PHY1_DMPUEN_Pos            (4)                                               /*!< HSOTG_T::PHY1: DMPUEN Position         */
#define HSOTG_PHY1_DMPUEN_Msk            (0x1ul << HSOTG_PHY1_DMPUEN_Pos)                  /*!< HSOTG_T::PHY1: DMPUEN Mask             */

#define HSOTG_PHY1_DPPU2EN_Pos           (5)                                               /*!< HSOTG_T::PHY1: DPPU2EN Position        */
#define HSOTG_PHY1_DPPU2EN_Msk           (0x1ul << HSOTG_PHY1_DPPU2EN_Pos)                 /*!< HSOTG_T::PHY1: DPPU2EN Mask            */

#define HSOTG_PHY2_TXEN_Pos              (0)                                               /*!< HSOTG_T::PHY2: TXEN Position           */
#define HSOTG_PHY2_TXEN_Msk              (0x1ul << HSOTG_PHY2_TXEN_Pos)                    /*!< HSOTG_T::PHY2: TXEN Mask               */

#define HSOTG_PHY2_RXSEN_Pos             (1)                                               /*!< HSOTG_T::PHY2: RXSEN Position          */
#define HSOTG_PHY2_RXSEN_Msk             (0x1ul << HSOTG_PHY2_RXSEN_Pos)                   /*!< HSOTG_T::PHY2: RXSEN Mask              */

#define HSOTG_PHY2_RXDEN_Pos             (2)                                               /*!< HSOTG_T::PHY2: RXDEN Position          */
#define HSOTG_PHY2_RXDEN_Msk             (0x1ul << HSOTG_PHY2_RXDEN_Pos)                   /*!< HSOTG_T::PHY2: RXDEN Mask              */

#define HSOTG_PHY2_VBCMPEN_Pos           (3)                                               /*!< HSOTG_T::PHY2: VBCMPEN Position        */
#define HSOTG_PHY2_VBCMPEN_Msk           (0x1ul << HSOTG_PHY2_VBCMPEN_Pos)                 /*!< HSOTG_T::PHY2: VBCMPEN Mask            */

#define HSOTG_PHY2_PHYCTL_Pos            (7)                                               /*!< HSOTG_T::PHY2: PHYCTL Position         */
#define HSOTG_PHY2_PHYCTL_Msk            (0x1ul << HSOTG_PHY2_PHYCTL_Pos)                  /*!< HSOTG_T::PHY2: PHYCTL Mask             */

#define HSOTG_PHY3_COMPDISTUNE_Pos       (0)                                               /*!< HSOTG_T::PHY3: COMPDISTUNE Position    */
#define HSOTG_PHY3_COMPDISTUNE_Msk       (0x7ul << HSOTG_PHY3_COMPDISTUNE_Pos)             /*!< HSOTG_T::PHY3: COMPDISTUNE Mask        */

#define HSOTG_PHY3_SQRXTUNE_Pos          (3)                                               /*!< HSOTG_T::PHY3: SQRXTUNE Position       */
#define HSOTG_PHY3_SQRXTUNE_Msk          (0x7ul << HSOTG_PHY3_SQRXTUNE_Pos)                /*!< HSOTG_T::PHY3: SQRXTUNE Mask           */

#define HSOTG_PHY3_VDATREFTUNE_Pos       (6)                                               /*!< HSOTG_T::PHY3: VDATREFTUNE Position    */
#define HSOTG_PHY3_VDATREFTUNE_Msk       (0x3ul << HSOTG_PHY3_VDATREFTUNE_Pos)             /*!< HSOTG_T::PHY3: VDATREFTUNE Mask        */

#define HSOTG_PHY3_OTGTUNE_Pos           (8)                                               /*!< HSOTG_T::PHY3: OTGTUNE Position        */
#define HSOTG_PHY3_OTGTUNE_Msk           (0x7ul << HSOTG_PHY3_OTGTUNE_Pos)                 /*!< HSOTG_T::PHY3: OTGTUNE Mask            */

#define HSOTG_PHY3_TXHSXVTUNE_Pos        (11)                                              /*!< HSOTG_T::PHY3: TXHSXVTUNE Position     */
#define HSOTG_PHY3_TXHSXVTUNE_Msk        (0x3ul << HSOTG_PHY3_TXHSXVTUNE_Pos)              /*!< HSOTG_T::PHY3: TXHSXVTUNE Mask         */

#define HSOTG_PHY3_TXFSLSTUNE_Pos        (13)                                              /*!< HSOTG_T::PHY3: TXFSLSTUNE Position     */
#define HSOTG_PHY3_TXFSLSTUNE_Msk        (0xful << HSOTG_PHY3_TXFSLSTUNE_Pos)              /*!< HSOTG_T::PHY3: TXFSLSTUNE Mask         */

#define HSOTG_PHY3_TXVREFTUNE_Pos        (17)                                              /*!< HSOTG_T::PHY3: TXVREFTUNE Position     */
#define HSOTG_PHY3_TXVREFTUNE_Msk        (0xful << HSOTG_PHY3_TXVREFTUNE_Pos)              /*!< HSOTG_T::PHY3: TXVREFTUNE Mask         */

#define HSOTG_PHY3_TXRISETUNE_Pos        (21)                                              /*!< HSOTG_T::PHY3: TXRISETUNE Position     */
#define HSOTG_PHY3_TXRISETUNE_Msk        (0x3ul << HSOTG_PHY3_TXRISETUNE_Pos)              /*!< HSOTG_T::PHY3: TXRISETUNE Mask         */

#define HSOTG_PHY3_TXRESTUNE_Pos         (23)                                              /*!< HSOTG_T::PHY3: TXRESTUNE Position      */
#define HSOTG_PHY3_TXRESTUNE_Msk         (0x3ul << HSOTG_PHY3_TXRESTUNE_Pos)               /*!< HSOTG_T::PHY3: TXRESTUNE Mask          */

#define HSOTG_PHY3_TXPREEMPAMPTUNE_Pos   (25)                                              /*!< HSOTG_T::PHY3: TXPREEMPAMPTUNE Position*/
#define HSOTG_PHY3_TXPREEMPAMPTUNE_Msk   (0x3ul << HSOTG_PHY3_TXPREEMPAMPTUNE_Pos)         /*!< HSOTG_T::PHY3: TXPREEMPAMPTUNE Mask    */

#define HSOTG_PHY3_TXPREEMPPULSETUNE_Pos (27)                                              /*!< HSOTG_T::PHY3: TXPREEMPPULSETUNE Position*/
#define HSOTG_PHY3_TXPREEMPPULSETUNE_Msk (0x1ul << HSOTG_PHY3_TXPREEMPPULSETUNE_Pos)       /*!< HSOTG_T::PHY3: TXPREEMPPULSETUNE Mask  */

#define HSOTG_PHY4_ATERESET_Pos          (0)                                               /*!< HSOTG_T::PHY4: ATERESET Position       */
#define HSOTG_PHY4_ATERESET_Msk          (0x1ul << HSOTG_PHY4_ATERESET_Pos)                /*!< HSOTG_T::PHY4: ATERESET Mask           */

#define HSOTG_PHY4_TESTCLK_Pos           (1)                                               /*!< HSOTG_T::PHY4: TESTCLK Position        */
#define HSOTG_PHY4_TESTCLK_Msk           (0x1ul << HSOTG_PHY4_TESTCLK_Pos)                 /*!< HSOTG_T::PHY4: TESTCLK Mask            */

#define HSOTG_PHY4_TESTDATAIN_Pos        (2)                                               /*!< HSOTG_T::PHY4: TESTDATAIN Position     */
#define HSOTG_PHY4_TESTDATAIN_Msk        (0xfful << HSOTG_PHY4_TESTDATAIN_Pos)             /*!< HSOTG_T::PHY4: TESTDATAIN Mask         */

#define HSOTG_PHY4_TESTADDR_Pos          (10)                                              /*!< HSOTG_T::PHY4: TESTADDR Position       */
#define HSOTG_PHY4_TESTADDR_Msk          (0xful << HSOTG_PHY4_TESTADDR_Pos)                /*!< HSOTG_T::PHY4: TESTADDR Mask           */

#define HSOTG_PHY4_TESTDATAOUTSEL_Pos    (14)                                              /*!< HSOTG_T::PHY4: TESTDATAOUTSEL Position */
#define HSOTG_PHY4_TESTDATAOUTSEL_Msk    (0x1ul << HSOTG_PHY4_TESTDATAOUTSEL_Pos)          /*!< HSOTG_T::PHY4: TESTDATAOUTSEL Mask     */

#define HSOTG_PHY4_VATESTENB_Pos         (15)                                              /*!< HSOTG_T::PHY4: VATESTENB Position      */
#define HSOTG_PHY4_VATESTENB_Msk         (0x3ul << HSOTG_PHY4_VATESTENB_Pos)               /*!< HSOTG_T::PHY4: VATESTENB Mask          */

#define HSOTG_PHY4_SIDDQ_Pos             (17)                                              /*!< HSOTG_T::PHY4: SIDDQ Position          */
#define HSOTG_PHY4_SIDDQ_Msk             (0x1ul << HSOTG_PHY4_SIDDQ_Pos)                   /*!< HSOTG_T::PHY4: SIDDQ Mask              */

#define HSOTG_PHY4_LOOPBACKENB_Pos       (18)                                              /*!< HSOTG_T::PHY4: LOOPBACKENB Position    */
#define HSOTG_PHY4_LOOPBACKENB_Msk       (0x1ul << HSOTG_PHY4_LOOPBACKENB_Pos)             /*!< HSOTG_T::PHY4: LOOPBACKENB Mask        */

#define HSOTG_PHY4_SLEEPM_Pos            (19)                                              /*!< HSOTG_T::PHY4: SLEEPM Position         */
#define HSOTG_PHY4_SLEEPM_Msk            (0x1ul << HSOTG_PHY4_SLEEPM_Pos)                  /*!< HSOTG_T::PHY4: SLEEPM Mask             */

#define HSOTG_PHY4_OTGDISABLE_Pos        (20)                                              /*!< HSOTG_T::PHY4: OTGDISABLE Position     */
#define HSOTG_PHY4_OTGDISABLE_Msk        (0x1ul << HSOTG_PHY4_OTGDISABLE_Pos)              /*!< HSOTG_T::PHY4: OTGDISABLE Mask         */

#define HSOTG_PHY4_VBUSVLDEXTSEL_Pos     (21)                                              /*!< HSOTG_T::PHY4: VBUSVLDEXTSEL Position  */
#define HSOTG_PHY4_VBUSVLDEXTSEL_Msk     (0x1ul << HSOTG_PHY4_VBUSVLDEXTSEL_Pos)           /*!< HSOTG_T::PHY4: VBUSVLDEXTSEL Mask      */

#define HSOTG_PHY4_VBUSVLDEXT_Pos        (22)                                              /*!< HSOTG_T::PHY4: VBUSVLDEXT Position     */
#define HSOTG_PHY4_VBUSVLDEXT_Msk        (0x1ul << HSOTG_PHY4_VBUSVLDEXT_Pos)              /*!< HSOTG_T::PHY4: VBUSVLDEXT Mask         */

#define HSOTG_PHY5_TESTDATAOUT_Pos       (0)                                               /*!< HSOTG_T::PHY5: TESTDATAOUT Position    */
#define HSOTG_PHY5_TESTDATAOUT_Msk       (0xful << HSOTG_PHY5_TESTDATAOUT_Pos)             /*!< HSOTG_T::PHY5: TESTDATAOUT Mask        */

#define HSOTG_PHY6_EFUSESEL0_Pos         (0)                                               /*!< HSOTG_T::PHY6: EFUSESEL0 Position      */
#define HSOTG_PHY6_EFUSESEL0_Msk         (0x1ul << HSOTG_PHY6_EFUSESEL0_Pos)               /*!< HSOTG_T::PHY6: EFUSESEL0 Mask          */

#define HSOTG_PHY6_EFUSEHSPB0_Pos        (4)                                               /*!< HSOTG_T::PHY6: EFUSEHSPB0 Position     */
#define HSOTG_PHY6_EFUSEHSPB0_Msk        (0xful << HSOTG_PHY6_EFUSEHSPB0_Pos)              /*!< HSOTG_T::PHY6: EFUSEHSPB0 Mask         */

#define HSOTG_PHY6_EQBYPASSENB0_Pos      (8)                                               /*!< HSOTG_T::PHY6: EQBYPASSENB0 Position   */
#define HSOTG_PHY6_EQBYPASSENB0_Msk      (0x1ul << HSOTG_PHY6_EQBYPASSENB0_Pos)            /*!< HSOTG_T::PHY6: EQBYPASSENB0 Mask       */

#define HSOTG_PHY6_PLLITUNE_Pos          (12)                                              /*!< HSOTG_T::PHY6: PLLITUNE Position       */
#define HSOTG_PHY6_PLLITUNE_Msk          (0x3ul << HSOTG_PHY6_PLLITUNE_Pos)                /*!< HSOTG_T::PHY6: PLLITUNE Mask           */

#define HSOTG_PHY6_PLLPTUNE_Pos          (16)                                              /*!< HSOTG_T::PHY6: PLLPTUNE Position       */
#define HSOTG_PHY6_PLLPTUNE_Msk          (0xful << HSOTG_PHY6_PLLPTUNE_Pos)                /*!< HSOTG_T::PHY6: PLLPTUNE Mask           */

#define HSOTG_VERSION_MINOR_Pos          (0)                                               /*!< HSOTG_T::VERSION: MINOR Position       */
#define HSOTG_VERSION_MINOR_Msk          (0xfffful << HSOTG_VERSION_MINOR_Pos)             /*!< HSOTG_T::VERSION: MINOR Mask           */

#define HSOTG_VERSION_SUB_Pos            (16)                                              /*!< HSOTG_T::VERSION: SUB Position         */
#define HSOTG_VERSION_SUB_Msk            (0xfful << HSOTG_VERSION_SUB_Pos)                 /*!< HSOTG_T::VERSION: SUB Mask             */

#define HSOTG_VERSION_MAJOR_Pos          (24)                                              /*!< HSOTG_T::VERSION: MAJOR Position       */
#define HSOTG_VERSION_MAJOR_Msk          (0xfful << HSOTG_VERSION_MAJOR_Pos)               /*!< HSOTG_T::VERSION: MAJOR Mask           */

/**@}*/ /* HSOTG_CONST */

/**@}*/ /* end of HSOTG register group */

/**@}*/ /* end of REGISTER group */

#endif /* __HSOTG_REG_H__ */