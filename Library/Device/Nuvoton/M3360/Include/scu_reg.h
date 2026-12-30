/**************************************************************************//**
 * @file     scu_reg.h
 * @version  V1.00
 * @brief    SCU register definition header file
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/
#ifndef __SCU_REG_H__
#define __SCU_REG_H__

/******************************************************************************/
/*                Device Specific Peripheral registers structures             */
/******************************************************************************/

/** @addtogroup REGISTER Control Register
    @{
*/

/*---------------------- Booting Flag -------------------------*/
/**
    @addtogroup BTF Booting Flag
    Memory Mapped Structure for BTF Controller
    @{
*/

typedef struct
{


/**
 * @var BTF_T::BTF
 * Offset: 0x00  Booting Flag Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |BL2       |BL2 Flag
 * |        |          |Indicating the CPU is running at BL2
 */
    __IO uint32_t BOOT_FLAG;                   /*!< [0x0000] Booting Flag Register                                            */

} BTF_T;

/**
    @addtogroup BTF_CONST BTF Bit Field Definition
    Constant Definitions for BTF Controller
@{ */

#define BTF_BTF_BL2_Pos                  (0)                                               /*!< BTF_T::BTF: BL2 Position               */
#define BTF_BTF_BL2_Msk                  (0x1ul << BTF_BTF_BL2_Pos)                        /*!< BTF_T::BTF: BL2 Mask                   */

/**@}*/ /* BTF_CONST */
/**@}*/ /* end of BTF register group */


/*---------------------- Debug Protection Mechanism -------------------------*/
/**
    @addtogroup DPM Debug Protection Mechanism (DPM)
    Memory Mapped Structure for DPM Controller
    @{
*/

typedef struct
{
/**
 * @var DPM_T::CTL
 * Offset: 0x00  Secure DPM Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |DBGDIS    |Set Secure DPM Debug Disable Bit
 * |        |          |When this bit is read as 0, it can be written to 1 to configure the Secure DPM DBGDIS bit (DBGDISS).
 * |        |          |When written:
 * |        |          |0 = No operation.
 * |        |          |1 = Trigger the process to set DBGDISS configuration bit.
 * |        |          |Note: This bit can be set to 1 but cannot be cleared to 0.
 * |[1]     |LOCK      |Set Secure DPM Debug Lock Bit
 * |        |          |When this bit is read as 0, it can be written to 1 to configure the Secure DPM LOCK bit (LOCKS).
 * |        |          |When written:
 * |        |          |0 = No operation.
 * |        |          |1 = Trigger the process to set LOCKS configuration bit.
 * |        |          |Note: This bit can be set to 1 but cannot be cleared to 0.
 * |[2]     |PWCMP     |Secure DPM Password Compare Bit
 * |        |          |Set to enter the process of compare Secure DPM password.
 * |        |          |0 = No operation.
 * |        |          |1 = Compare Secure DPM password.
 * |        |          |Note: This bit will be cleared after the comparison process is finished.
 * |[3]     |PWUPD     |Secure DPM Password Update Bit
 * |        |          |Set to enter the process of updating Secure DPM password.
 * |        |          |0 = No operation.
 * |        |          |1 = Update Secure DPM password.
 * |        |          |Note 1: This bit should be set with PWCMP equal to 0.
 * |        |          |Note 2: This bit will be cleared after the update process is finished.
 * |[8]     |INTEN     |DPM Interrupt Enable Bit
 * |        |          |0 = DPM interrupt function Enabled.
 * |        |          |1 = DPM interrupt function Disabled.
 * |[12]    |DACCWDIS  |Secure DPM Debug Write Access Disable Bit
 * |        |          |This bit disables the ability of external debugger to set Secure DPM registers for debug authentication.
 * |        |          |0 = External debugger can set Secure DPM registers.
 * |        |          |1 = External debugger cannot set Secure DPM registers.
 * |        |          |This bit disables the writability of external debugger to Secure DPM Portal registers.
 * |        |          |The writability of DPM_MISCEXT is included.
 * |        |          |0 = External debugger can write Secure DPM registers.
 * |        |          |1 = External debugger cannot write Secure DPM registers.
 * |        |          |Note: The Secure DPM Portal registers include DPM_PCTL, DPM_PSTS, DPM_PSPW0~3.
 * |[13]    |DACCDIS   |Debug Access Disable Bit
 * |        |          |This bit disables the accessibility of external debugger to all DPM registers.
 * |        |          |0 = External debugger can read/write DPM registers.
 * |        |          |1 = External debugger cannot read/write DPM registers.
 * |        |          |Except DPM_MISCEXT, DPM_ID registers, read accessibility of all other registers is controlled by DPM_CTL.DACCDIS
 * |        |          |Note: The DPM registers include Secure DPM portal registers (DPM_PCTL, DPM_PSTS, DPM_PSPW0~3) and Non-secure DPM registers (DPM_PNSCTL, DPM_PNSSTS, DPM_PNSPW0~3) Note: Expect DPM_MISCEXT and DPM_IDEXT, but includes DPM_MISCEXT.SBS
 * |        |          |and DPM_MISCEXT
 * |        |          |XOMEXE.
 * |[31:24] |RWVCODE   |Write Verify Code and Read Verify Code
 * |        |          |Read operation:
 * |        |          |0xA5 = The read access for DPM_CTL is correct.
 * |        |          |Others = The read access for DPM_CTL is incorrect.
 * |        |          |Write operation:
 * |        |          |0x5A = The write verify code, 0x5A, is needed to do a valid write to DPM_CTL.
 * |        |          |Others = Invalid write verify code.
 * @var DPM_T::STS
 * Offset: 0x04  Secure DPM Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |BUSY      |DPM Busy Flag (Read Only)
 * |        |          |This bit indicates the DPM is busy.
 * |        |          |0 = DPM is not busy and writing to any register is accepted.
 * |        |          |1 = DPM is busy and other bits in DPM_STS register are not valid and writing to any register is ignored.
 * |[1]     |INT       |DPM Interrupt Flag (Read Only)
 * |        |          |This bit indicates the interrupt is triggered.
 * |        |          |0 = Interrupt is not enabled or no password comparison flag is set.
 * |        |          |1 = Interrupt is enabled and PWCERR flag in either DPM_STS or DPM_NSSTS register is not cleared.
 * |        |          |Note: This bit is cleared automatically when PWCERR flag in both DPM_STS and DPM_NSSTS are 0.
 * |[4]     |PWCERR    |Secure DPM Password Compared Error Flag
 * |        |          |This bit indicates the result of Secure DPM password comparison.
 * |        |          |When read:
 * |        |          |0 = The result of Secure DPM password is correct.
 * |        |          |1 = The result of Secure DPM password is incorrect.
 * |        |          |Note: This flag is write-one-clear.
 * |[5]     |PWUOK     |Secure DPM Password Updated Flag
 * |        |          |This bit indicates Secure DPM password has been updated successfully.
 * |        |          |When read:
 * |        |          |0 = No successful updating process has happened.
 * |        |          |1 = There is at least one successful updating process since last clearing of this bit.
 * |        |          |Note: This flag is write-one-clear.
 * |[6]     |PWFMAX    |Secure DPM Password Fail Times Maximum Reached Flag (Read Only)
 * |        |          |This bit indicates if the fail times of comparing Secure DPM password reached max times.
 * |        |          |0 = Max time has not reached and Secure DPM password comparison can be triggered.
 * |        |          |1 = Max time reached and Secure DPM password comparison cannot be processed anymore.
 * |[10:8]  |PWUCNT    |Secure DPM Password Updated Times (Read Only)
 * |        |          |This bit indicates how many times of secure password has been updated.
 * |        |          |The max value is 7. If PWUCNT reached the max value, Secure DPM password cannot be updated anymore.
 * |[16]    |DBGDIS    |Secure Debug Disable Flag (Read Only)
 * |        |          |This bit indicates the value of DPM_S_DBGDIS loaded from Flash.
 * |        |          |This bit indicates the current value of DBGDISS bit.
 * |        |          |{PWOK, LOCK, DBGDIS} bits define the current state of DPM.
 * |        |          |x00 = DEFAULT state.
 * |        |          |x1x = LOCKED state.
 * |        |          |001 = CLOSE state.
 * |        |          |101 = OPEN state.
 * |        |          |Others = Unknown.
 * |[17]    |LOCK      |Secure Debug Lock Flag (Read Only)
 * |        |          |This bit indicates the value of DPM_S_LOCK loaded from Flash.
 * |        |          |This bit indicates the current value of LOCKS bit.
 * |[18]    |PWOK      |Secure Password OK Flag (Read Only)
 * |        |          |This bit indicates the Secure DPM password has been checked and is correct.
 * |        |          |0 = The Secure DPM password has not been checked pass, yet.
 * |        |          |1 = The Secure DPM password has been checked pass since last cold reset.
 * @var DPM_T::SPW0
 * Offset: 0x10  Secure DPM Password 0
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[31:0] to this register to update or compare Secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::SPW1
 * Offset: 0x14  Secure DPM Password 1
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[63:32] to this register to update or compare Secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::SPW2
 * Offset: 0x18  Secure DPM Password 2
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[95:64] to this register to update or compare Secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::SPW3
 * Offset: 0x1C  Secure DPM Password 3
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[127:96] to this register to update or compare Secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::NSCTL
 * Offset: 0x50  Non-secure DPM Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |DBGDIS    |Set Non-secure DPM Debug Disable Bit
 * |        |          |When this bit is read as 0, it can be written to 1 to configure the Non-secure DPM DBGDIS bit (DBGDISNS).
 * |        |          |When written:
 * |        |          |0 = No operation.
 * |        |          |1 = Trigger the process to set DBGDISNS configuration bit.
 * |        |          |Note: This bit can be set to 1 but cannot be cleared to 0.
 * |[1]     |LOCK      |Set Non-secure DPM Debug Lock Bit
 * |        |          |When this bit is read as 0, it can be written to 1 to configure the Non-secure DPM LOCK bit (LOCKNS).
 * |        |          |When written:
 * |        |          |0 = No operation.
 * |        |          |1 = Trigger the process to set LOCKNS configuration bit.
 * |        |          |Note: This bit can be set to 1 but cannot be cleared to 0.
 * |[2]     |PWCMP     |Non-secure DPM Password Compare Bit
 * |        |          |Set to enter the process of compare Non-secure DPM password.
 * |        |          |0 = No operation.
 * |        |          |1 = Compare Non-secure DPM password.
 * |        |          |Note: This bit will be cleared after the comparison process is finished.
 * |[3]     |PWUPD     |Non-secure DPM Password Update Bit
 * |        |          |Set to enter the process of updating Non-secure DPM password.
 * |        |          |0 = No operation.
 * |        |          |1 = Update Non-secure DPM password.
 * |        |          |Note 1: This bit should be set with PWCMP equal to 0.
 * |        |          |Note 2: This bit will be cleared after the update process is finished.
 * |[12]    |DACCWDIS  |Debug Write Access Disable Bit
 * |        |          |This bit disables the ability of external debugger to set Non-secure DPM registers for debug authentication.
 * |        |          |This bit disables the writability of external debugger to all DPM_NS registers (DPM_NSCTL, DPM_NSSTS and DPM_NSPW0~3).
 * |        |          |0 = External debugger can set Non-secure DPM registers.
 * |        |          |1 = External debugger cannot set Non-secure DPM registers.
 * |        |          |Note: The DPM_NS registers include DPM_NSCTL, DPM_NSSTS, DPM_NSPW0~3, but not include those Non-secure DPM share registers
 * |        |          |To disable the accessibility to share registers, user should use SCUSIAEN bit in SCU_SIAEN register.
 * |        |          |This bit disables the writability of external debugger to Non-secure DPM Portal registers.
 * |        |          |Note: The Non-secure DPM Portal registers include DPM_PNSCTL, DPM_PNSSTS, DPM_PNSPW0~3.
 * |[31:24] |RWVCODE   |Write Verify Code and Read Verify Code
 * |        |          |Read operation:
 * |        |          |0xA5 = The read access for DPM_NSCTL is correct.
 * |        |          |Others = The read access for DPM_NSCTL is incorrect.
 * |        |          |Write operation:
 * |        |          |0x5A = The write verify code, 0x5A, is needed to do a valid write to DPM_NSCTL.
 * |        |          |Others = Invalid write verify code.
 * @var DPM_T::NSSTS
 * Offset: 0x54  Non-secure DPM Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |BUSY      |DPM Busy Flag (Read Only)
 * |        |          |This bit indicates the DPM is busy.
 * |        |          |0 = DPM is not busy and writing to any register is accepted.
 * |        |          |1 = DPM is busy and other bits in DPM_NSSTS register are not valid and writing to any register is ignored.
 * |[4]     |PWCERR    |Non-secure DPM Password Compared Error Flag
 * |        |          |This bit indicates the result of Non-secure DPM password comparison.
 * |        |          |0 = The result of Non-secure DPM password is correct.
 * |        |          |1 = The result of Non-secure DPM password is incorrect.
 * |        |          |Note: This flag is write-one-clear.
 * |[5]     |PWUOK     |Non-secure DPM Password Updated Flag
 * |        |          |This bit indicates Non-secure DPM password has been updated correctly.
 * |        |          |When read:
 * |        |          |0 = No successful updating process has happened.
 * |        |          |1 = There is at least one successful updating process since last clearing of this bit.
 * |        |          |Note: This flag is write-one-clear.
 * |[6]     |PWFMAX    |Non-secure DPM Password Fail Times Maximum Reached Flag (Read Only)
 * |        |          |This bit indicates if the fail times of comparing Non-secure DPM password reached max times.
 * |        |          |0 = Max time has not reached and Non-secure DPM password comparison can be triggered.
 * |        |          |1 = Max time reached and Non-secure DPM password comparison cannot be processed anymore.
 * |[10:8]  |PWUCNT    |Non-secure DPM Password Updated Times (Read Only)
 * |        |          |This bit indicates how many times of non-secure password has been updated.
 * |        |          |The max value is 7. If PWUCNT reached the max value, Non-secure DPM password cannot be updated anymore.
 * |[16]    |DBGDIS    |Non-secure Debug Disable Flag (Read Only)
 * |        |          |This bit indicates the value of DPM_NS_DBGDIS loaded from Flash.
 * |        |          |This bit indicates the current value of DBGDISNS bit.
 * |        |          |{PWOK, LOCK, DBGDIS} bits define the current state of DPM.
 * |        |          |x00 = DEFAULT state.
 * |        |          |x1x = LOCKED state.
 * |        |          |001 = CLOSE state.
 * |        |          |101 = OPEN state.
 * |        |          |Others = Unknown.
 * |[17]    |LOCK      |Non-secure Debug Lock Flag (Read Only)
 * |        |          |This bit indicates the value of DPM_NS_LOCK loaded from Flash.
 * |        |          |This bit indicates the current value of LOCKNS bit.
 * |[18]    |PWOK      |Non-secure Password OK Flag (Read Only)
 * |        |          |This bit indicates the Non-secure DPM password has been checked and is correct.
 * |        |          |0 = The Non-secure DPM password has not been checked pass, yet.
 * |        |          |1 = The Non-secure DPM password has been checked pass since last cold reset.
 * @var DPM_T::NSPW0
 * Offset: 0x60  Non-secure DPM Password 0
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[31:0] to this register to update or compare Non-secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::NSPW1
 * Offset: 0x64  Non-secure DPM Password 1
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[63:32] to this register to update or compare Non-secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::NSPW2
 * Offset: 0x68  Non-secure DPM Password 2
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[95:64] to this register to update or compare Non-secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::NSPW3
 * Offset: 0x6C  Non-secure DPM Password 3
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PW        |Password
 * |        |          |Write password[127:96] to this register to update or compare Non-secure DPM password
 * |        |          |It is write-only and always read as 0xFFFFFFFF.
 * @var DPM_T::MISC
 * Offset: 0xF0  DPM Miscellaneous Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[23:16] |SBS       |Secure Boot Status
 * |        |          |Register for secure code to set boot status.
 * |[31:24] |RWVCODE   |Write Verify Code and Read Verify Code
 * |        |          |When write,
 * |        |          |the WVCODE is 0x5A.
 * |        |          |When read,
 * |        |          |The RVCODE is 0xA5.
 * @var DPM_T::ID
 * Offset: 0xFC  DPM Identification Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |Checksum  |Checksum
 * |        |          |Checksum value of ID and Version
 * |        |          |The value is 0xF. (Sum of all nibbles)
 * |[7:4]   |Version   |DPM Version
 * |        |          |The value is 0x1
 * |[31:8]  |ID        |DPM ID
 * |        |          |The value is 0x44504D
 */
    __IO uint32_t CTL;                   /*!< [0x0000] Secure DPM Control Register                                      */
    __IO uint32_t STS;                   /*!< [0x0004] Secure DPM Status Register                                       */
    __I  uint32_t RESERVE0[2];
    __O  uint32_t SPW[4];                /*!< [0x0010-0x001c] Secure DPM Password 0-3                                   */    
    __I  uint32_t RESERVE1[12];
    __IO uint32_t NSCTL;                 /*!< [0x0050] Non-secure DPM Control Register                                  */
    __IO uint32_t NSSTS;                 /*!< [0x0054] Non-secure DPM Status Register                                   */
    __I  uint32_t RESERVE2[2];
    __O  uint32_t NSPW[4];               /*!< [0x0060-0x006c] Non-secure DPM Password 0-3                               */
    __I  uint32_t RESERVE3[32];
    __IO uint32_t MISC;                  /*!< [0x00f0] DPM Miscellaneous Register                                       */
    __I  uint32_t RESERVE4[2];
    __I  uint32_t ID;                    /*!< [0x00fc] DPM Identification Register                                      */
} DPM_T;

/**
    @addtogroup DPM_CONST DPM Bit Field Definition
    Constant Definitions for DPM Controller
    @{
*/

#define DPM_CTL_DBGDIS_Pos               (0)                                               /*!< DPM_T::CTL: DBGDIS Position            */
#define DPM_CTL_DBGDIS_Msk               (0x1ul << DPM_CTL_DBGDIS_Pos)                     /*!< DPM_T::CTL: DBGDIS Mask                */

#define DPM_CTL_LOCK_Pos                 (1)                                               /*!< DPM_T::CTL: LOCK Position              */
#define DPM_CTL_LOCK_Msk                 (0x1ul << DPM_CTL_LOCK_Pos)                       /*!< DPM_T::CTL: LOCK Mask                  */

#define DPM_CTL_PWCMP_Pos                (2)                                               /*!< DPM_T::CTL: PWCMP Position             */
#define DPM_CTL_PWCMP_Msk                (0x1ul << DPM_CTL_PWCMP_Pos)                      /*!< DPM_T::CTL: PWCMP Mask                 */

#define DPM_CTL_PWUPD_Pos                (3)                                               /*!< DPM_T::CTL: PWUPD Position             */
#define DPM_CTL_PWUPD_Msk                (0x1ul << DPM_CTL_PWUPD_Pos)                      /*!< DPM_T::CTL: PWUPD Mask                 */

#define DPM_CTL_INTEN_Pos                (8)                                               /*!< DPM_T::CTL: INTEN Position             */
#define DPM_CTL_INTEN_Msk                (0x1ul << DPM_CTL_INTEN_Pos)                      /*!< DPM_T::CTL: INTEN Mask                 */

#define DPM_CTL_DACCWDIS_Pos             (12)                                              /*!< DPM_T::CTL: DACCWDIS Position          */
#define DPM_CTL_DACCWDIS_Msk             (0x1ul << DPM_CTL_DACCWDIS_Pos)                   /*!< DPM_T::CTL: DACCWDIS Mask              */

#define DPM_CTL_DACCDIS_Pos              (13)                                              /*!< DPM_T::CTL: DACCDIS Position           */
#define DPM_CTL_DACCDIS_Msk              (0x1ul << DPM_CTL_DACCDIS_Pos)                    /*!< DPM_T::CTL: DACCDIS Mask               */

#define DPM_CTL_RWVCODE_Pos              (24)                                              /*!< DPM_T::CTL: RWVCODE Position           */
#define DPM_CTL_RWVCODE_Msk              (0xfful << DPM_CTL_RWVCODE_Pos)                   /*!< DPM_T::CTL: RWVCODE Mask               */

#define DPM_STS_BUSY_Pos                 (0)                                               /*!< DPM_T::STS: BUSY Position              */
#define DPM_STS_BUSY_Msk                 (0x1ul << DPM_STS_BUSY_Pos)                       /*!< DPM_T::STS: BUSY Mask                  */

#define DPM_STS_INT_Pos                  (1)                                               /*!< DPM_T::STS: INT Position               */
#define DPM_STS_INT_Msk                  (0x1ul << DPM_STS_INT_Pos)                        /*!< DPM_T::STS: INT Mask                   */

#define DPM_STS_PWCERR_Pos               (4)                                               /*!< DPM_T::STS: PWCERR Position            */
#define DPM_STS_PWCERR_Msk               (0x1ul << DPM_STS_PWCERR_Pos)                     /*!< DPM_T::STS: PWCERR Mask                */

#define DPM_STS_PWUOK_Pos                (5)                                               /*!< DPM_T::STS: PWUOK Position             */
#define DPM_STS_PWUOK_Msk                (0x1ul << DPM_STS_PWUOK_Pos)                      /*!< DPM_T::STS: PWUOK Mask                 */

#define DPM_STS_PWFMAX_Pos               (6)                                               /*!< DPM_T::STS: PWFMAX Position            */
#define DPM_STS_PWFMAX_Msk               (0x1ul << DPM_STS_PWFMAX_Pos)                     /*!< DPM_T::STS: PWFMAX Mask                */

#define DPM_STS_PWUCNT_Pos               (8)                                               /*!< DPM_T::STS: PWUCNT Position            */
#define DPM_STS_PWUCNT_Msk               (0x7ul << DPM_STS_PWUCNT_Pos)                     /*!< DPM_T::STS: PWUCNT Mask                */

#define DPM_STS_DBGDIS_Pos               (16)                                              /*!< DPM_T::STS: DBGDIS Position            */
#define DPM_STS_DBGDIS_Msk               (0x1ul << DPM_STS_DBGDIS_Pos)                     /*!< DPM_T::STS: DBGDIS Mask                */

#define DPM_STS_LOCK_Pos                 (17)                                              /*!< DPM_T::STS: LOCK Position              */
#define DPM_STS_LOCK_Msk                 (0x1ul << DPM_STS_LOCK_Pos)                       /*!< DPM_T::STS: LOCK Mask                  */

#define DPM_STS_PWOK_Pos                 (18)                                              /*!< DPM_T::STS: PWOK Position              */
#define DPM_STS_PWOK_Msk                 (0x1ul << DPM_STS_PWOK_Pos)                       /*!< DPM_T::STS: PWOK Mask                  */

#define DPM_SPW0_PW_Pos                  (0)                                               /*!< DPM_T::SPW0: PW Position               */
#define DPM_SPW0_PW_Msk                  (0xfffffffful << DPM_SPW0_PW_Pos)                 /*!< DPM_T::SPW0: PW Mask                   */

#define DPM_SPW1_PW_Pos                  (0)                                               /*!< DPM_T::SPW1: PW Position               */
#define DPM_SPW1_PW_Msk                  (0xfffffffful << DPM_SPW1_PW_Pos)                 /*!< DPM_T::SPW1: PW Mask                   */

#define DPM_SPW2_PW_Pos                  (0)                                               /*!< DPM_T::SPW2: PW Position               */
#define DPM_SPW2_PW_Msk                  (0xfffffffful << DPM_SPW2_PW_Pos)                 /*!< DPM_T::SPW2: PW Mask                   */

#define DPM_SPW3_PW_Pos                  (0)                                               /*!< DPM_T::SPW3: PW Position               */
#define DPM_SPW3_PW_Msk                  (0xfffffffful << DPM_SPW3_PW_Pos)                 /*!< DPM_T::SPW3: PW Mask                   */

#define DPM_NSCTL_DBGDIS_Pos             (0)                                               /*!< DPM_T::NSCTL: DBGDIS Position          */
#define DPM_NSCTL_DBGDIS_Msk             (0x1ul << DPM_NSCTL_DBGDIS_Pos)                   /*!< DPM_T::NSCTL: DBGDIS Mask              */

#define DPM_NSCTL_LOCK_Pos               (1)                                               /*!< DPM_T::NSCTL: LOCK Position            */
#define DPM_NSCTL_LOCK_Msk               (0x1ul << DPM_NSCTL_LOCK_Pos)                     /*!< DPM_T::NSCTL: LOCK Mask                */

#define DPM_NSCTL_PWCMP_Pos              (2)                                               /*!< DPM_T::NSCTL: PWCMP Position           */
#define DPM_NSCTL_PWCMP_Msk              (0x1ul << DPM_NSCTL_PWCMP_Pos)                    /*!< DPM_T::NSCTL: PWCMP Mask               */

#define DPM_NSCTL_PWUPD_Pos              (3)                                               /*!< DPM_T::NSCTL: PWUPD Position           */
#define DPM_NSCTL_PWUPD_Msk              (0x1ul << DPM_NSCTL_PWUPD_Pos)                    /*!< DPM_T::NSCTL: PWUPD Mask               */

#define DPM_NSCTL_DACCWDIS_Pos           (12)                                              /*!< DPM_T::NSCTL: DACCWDIS Position        */
#define DPM_NSCTL_DACCWDIS_Msk           (0x1ul << DPM_NSCTL_DACCWDIS_Pos)                 /*!< DPM_T::NSCTL: DACCWDIS Mask            */

#define DPM_NSCTL_RWVCODE_Pos            (24)                                              /*!< DPM_T::NSCTL: RWVCODE Position         */
#define DPM_NSCTL_RWVCODE_Msk            (0xfful << DPM_NSCTL_RWVCODE_Pos)                 /*!< DPM_T::NSCTL: RWVCODE Mask             */

#define DPM_NSSTS_BUSY_Pos               (0)                                               /*!< DPM_T::NSSTS: BUSY Position            */
#define DPM_NSSTS_BUSY_Msk               (0x1ul << DPM_NSSTS_BUSY_Pos)                     /*!< DPM_T::NSSTS: BUSY Mask                */

#define DPM_NSSTS_PWCERR_Pos             (4)                                               /*!< DPM_T::NSSTS: PWCERR Position          */
#define DPM_NSSTS_PWCERR_Msk             (0x1ul << DPM_NSSTS_PWCERR_Pos)                   /*!< DPM_T::NSSTS: PWCERR Mask              */

#define DPM_NSSTS_PWUOK_Pos              (5)                                               /*!< DPM_T::NSSTS: PWUOK Position           */
#define DPM_NSSTS_PWUOK_Msk              (0x1ul << DPM_NSSTS_PWUOK_Pos)                    /*!< DPM_T::NSSTS: PWUOK Mask               */

#define DPM_NSSTS_PWFMAX_Pos             (6)                                               /*!< DPM_T::NSSTS: PWFMAX Position          */
#define DPM_NSSTS_PWFMAX_Msk             (0x1ul << DPM_NSSTS_PWFMAX_Pos)                   /*!< DPM_T::NSSTS: PWFMAX Mask              */

#define DPM_NSSTS_PWUCNT_Pos             (8)                                               /*!< DPM_T::NSSTS: PWUCNT Position          */
#define DPM_NSSTS_PWUCNT_Msk             (0x7ul << DPM_NSSTS_PWUCNT_Pos)                   /*!< DPM_T::NSSTS: PWUCNT Mask              */

#define DPM_NSSTS_DBGDIS_Pos             (16)                                              /*!< DPM_T::NSSTS: DBGDIS Position          */
#define DPM_NSSTS_DBGDIS_Msk             (0x1ul << DPM_NSSTS_DBGDIS_Pos)                   /*!< DPM_T::NSSTS: DBGDIS Mask              */

#define DPM_NSSTS_LOCK_Pos               (17)                                              /*!< DPM_T::NSSTS: LOCK Position            */
#define DPM_NSSTS_LOCK_Msk               (0x1ul << DPM_NSSTS_LOCK_Pos)                     /*!< DPM_T::NSSTS: LOCK Mask                */

#define DPM_NSSTS_PWOK_Pos               (18)                                              /*!< DPM_T::NSSTS: PWOK Position            */
#define DPM_NSSTS_PWOK_Msk               (0x1ul << DPM_NSSTS_PWOK_Pos)                     /*!< DPM_T::NSSTS: PWOK Mask                */

#define DPM_NSPW0_PW_Pos                 (0)                                               /*!< DPM_T::NSPW0: PW Position              */
#define DPM_NSPW0_PW_Msk                 (0xfffffffful << DPM_NSPW0_PW_Pos)                /*!< DPM_T::NSPW0: PW Mask                  */

#define DPM_NSPW1_PW_Pos                 (0)                                               /*!< DPM_T::NSPW1: PW Position              */
#define DPM_NSPW1_PW_Msk                 (0xfffffffful << DPM_NSPW1_PW_Pos)                /*!< DPM_T::NSPW1: PW Mask                  */

#define DPM_NSPW2_PW_Pos                 (0)                                               /*!< DPM_T::NSPW2: PW Position              */
#define DPM_NSPW2_PW_Msk                 (0xfffffffful << DPM_NSPW2_PW_Pos)                /*!< DPM_T::NSPW2: PW Mask                  */

#define DPM_NSPW3_PW_Pos                 (0)                                               /*!< DPM_T::NSPW3: PW Position              */
#define DPM_NSPW3_PW_Msk                 (0xfffffffful << DPM_NSPW3_PW_Pos)                /*!< DPM_T::NSPW3: PW Mask                  */

#define DPM_MISC_SBS_Pos                 (16)                                              /*!< DPM_T::MISC: SBS Position              */
#define DPM_MISC_SBS_Msk                 (0xfful << DPM_MISC_SBS_Pos)                      /*!< DPM_T::MISC: SBS Mask                  */

#define DPM_MISC_RWVCODE_Pos             (24)                                              /*!< DPM_T::MISC: RWVCODE Position          */
#define DPM_MISC_RWVCODE_Msk             (0xfful << DPM_MISC_RWVCODE_Pos)                  /*!< DPM_T::MISC: RWVCODE Mask              */

#define DPM_ID_Checksum_Pos              (0)                                               /*!< DPM_T::ID: Checksum Position           */
#define DPM_ID_Checksum_Msk              (0xful << DPM_ID_Checksum_Pos)                    /*!< DPM_T::ID: Checksum Mask               */

#define DPM_ID_Version_Pos               (4)                                               /*!< DPM_T::ID: Version Position            */
#define DPM_ID_Version_Msk               (0xful << DPM_ID_Version_Pos)                     /*!< DPM_T::ID: Version Mask                */

#define DPM_ID_ID_Pos                    (8)                                               /*!< DPM_T::ID: ID Position                 */
#define DPM_ID_ID_Msk                    (0xfffffful << DPM_ID_ID_Pos)                     /*!< DPM_T::ID: ID Mask                     */

/** @} DPM_CONST */
/** @} end of DPM register group */

/*---------------------- Firmware Version Counter -------------------------*/
/**
    @addtogroup FVC Firmware Version Counter(FVC)
    Memory Mapped Structure for FVC Controller
@{ */
 
typedef struct
{


/**
 * @var FVC_T::CTL
 * Offset: 0x00  FVC Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |INIT      |FVC Init Bit
 * |        |          |Set to 1 to enable FVC
 * |        |          |This bit is writable when FVC is at Reset state.
 * |        |          |Note: After set to 1, this bit is cleared to 0 automatically when FVC is back to Reset state.
 * |[1]     |MONOEN    |Monotonic Enable Bit
 * |        |          |Set to 1 to enable the monotonic mechanism of FVC.
 * |        |          |Note: This bit can be set to1 but cannot be cleared to 0.
 * |[31:16] |WVCODE    |Verification Code
 * |        |          |When written, this field must be 0x7710
 * @var FVC_T::STS
 * Offset: 0x04  FVC Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |BUSY      |FVC Busy Bit
 * |        |          |Indicates the FVC is at busy state.
 * |[1]     |RDY       |FVC Ready Bit
 * |        |          |Indicates the FVC is ready after the initial process.
 * @var FVC_T::NVC0
 * Offset: 0x10  Non-volatile Version Counter Control Register0 BL2 Firmware
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |FWVER     |Firmware Version
 * |        |          |Read: Indicates the current firmware version of NVC0.
 * |        |          |Write: Updates the firmware version of NVC0.
 * |        |          |The maximum value of this field is 63.
 * |        |          |Indicating number of 1 in Fuse OTP or number of 0 in Flash
 * |[31:16] |WVCODE    |Verification Code
 * |        |          |When written, this field must be the current firmware version number
 * @var FVC_T::NVC1
 * Offset: 0x14  Non-volatile Version Counter Control Register1 BL32 Firmware
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |FWVER     |Firmware Version
 * |        |          |Read: Indicates the current firmware version of NVC1.
 * |        |          |Write: Updates the firmware version of NVC1.
 * |        |          |The maximum value of this field is 63.
 * |        |          |Indicating number of 1 in Fuse OTP or number of 0 in Flash
 * |[31:16] |WVCODE    |Verification Code
 * |        |          |When written, this field must be the current firmware version number
 * @var FVC_T::NVC4
 * Offset: 0x20  Non-volatile Version Counter Control Register4 BL33 Firmware
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |FWVER     |Firmware Version
 * |        |          |Read: Indicates the current firmware version of NVC4.
 * |        |          |Write: Updates the firmware version of NVC4.
 * |        |          |The maximum value of this field is 255.
 * |        |          |Indicating number of 1 in Fuse OTP or number of 0 in Flash
 * |[31:16] |WVCODE    |Verification Code
 * |        |          |When written, this field must be the current firmware version number
 * @var FVC_T::NVC5
 * Offset: 0x24  Non-volatile Version Counter Control Register5 User-defined Firmware
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |FWVER     |Firmware Version
 * |        |          |Read: Indicates the current firmware version of NVC5.
 * |        |          |Write: Updates the firmware version of NVC5.
 * |        |          |The maximum value of this field is 255.
 * |        |          |Indicating number of 1 in Fuse OTP or number of 0 in Flash
 * |[31:16] |WVCODE    |Verification Code
 * |        |          |When written, this field must be the current firmware version number
 */
    __IO uint32_t CTL;                   /*!< [0x0000] FVC Control Register                                             */
    __I  uint32_t STS;                   /*!< [0x0004] FVC Status Register                                              */
    __I  uint32_t RESERVE0[2];
    __IO uint32_t NVC0;                  /*!< [0x0010] Non-volatile Version Counter Control Register0 BL2 Firmware      */
    __IO uint32_t NVC1;                  /*!< [0x0014] Non-volatile Version Counter Control Register1 BL32 Firmware     */
    __I  uint32_t RESERVE1[2];
    __IO uint32_t NVC4;                  /*!< [0x0020] Non-volatile Version Counter Control Register4 BL33 Firmware     */
    __IO uint32_t NVC5;                  /*!< [0x0024] Non-volatile Version Counter Control Register5 User-defined Firmware */

} FVC_T;

/**
    @addtogroup FVC_CONST FVC Bit Field Definition
    Constant Definitions for FVC Controller
@{ */

#define FVC_CTL_INIT_Pos                 (0)                                               /*!< FVC_T::CTL: INIT Position              */
#define FVC_CTL_INIT_Msk                 (0x1ul << FVC_CTL_INIT_Pos)                       /*!< FVC_T::CTL: INIT Mask                  */

#define FVC_CTL_MONOEN_Pos               (1)                                               /*!< FVC_T::CTL: MONOEN Position            */
#define FVC_CTL_MONOEN_Msk               (0x1ul << FVC_CTL_MONOEN_Pos)                     /*!< FVC_T::CTL: MONOEN Mask                */

#define FVC_CTL_WVCODE_Pos               (16)                                              /*!< FVC_T::CTL: WVCODE Position            */
#define FVC_CTL_WVCODE_Msk               (0xfffful << FVC_CTL_WVCODE_Pos)                  /*!< FVC_T::CTL: WVCODE Mask                */

#define FVC_STS_BUSY_Pos                 (0)                                               /*!< FVC_T::STS: BUSY Position              */
#define FVC_STS_BUSY_Msk                 (0x1ul << FVC_STS_BUSY_Pos)                       /*!< FVC_T::STS: BUSY Mask                  */

#define FVC_STS_RDY_Pos                  (1)                                               /*!< FVC_T::STS: RDY Position               */
#define FVC_STS_RDY_Msk                  (0x1ul << FVC_STS_RDY_Pos)                        /*!< FVC_T::STS: RDY Mask                   */

#define FVC_NVC0_FWVER_Pos               (0)                                               /*!< FVC_T::NVC0: FWVER Position            */
#define FVC_NVC0_FWVER_Msk               (0xfffful << FVC_NVC0_FWVER_Pos)                  /*!< FVC_T::NVC0: FWVER Mask                */

#define FVC_NVC0_WVCODE_Pos              (16)                                              /*!< FVC_T::NVC0: WVCODE Position           */
#define FVC_NVC0_WVCODE_Msk              (0xfffful << FVC_NVC0_WVCODE_Pos)                 /*!< FVC_T::NVC0: WVCODE Mask               */

#define FVC_NVC1_FWVER_Pos               (0)                                               /*!< FVC_T::NVC1: FWVER Position            */
#define FVC_NVC1_FWVER_Msk               (0xfffful << FVC_NVC1_FWVER_Pos)                  /*!< FVC_T::NVC1: FWVER Mask                */

#define FVC_NVC1_WVCODE_Pos              (16)                                              /*!< FVC_T::NVC1: WVCODE Position           */
#define FVC_NVC1_WVCODE_Msk              (0xfffful << FVC_NVC1_WVCODE_Pos)                 /*!< FVC_T::NVC1: WVCODE Mask               */

#define FVC_NVC4_FWVER_Pos               (0)                                               /*!< FVC_T::NVC4: FWVER Position            */
#define FVC_NVC4_FWVER_Msk               (0xfffful << FVC_NVC4_FWVER_Pos)                  /*!< FVC_T::NVC4: FWVER Mask                */

#define FVC_NVC4_WVCODE_Pos              (16)                                              /*!< FVC_T::NVC4: WVCODE Position           */
#define FVC_NVC4_WVCODE_Msk              (0xfffful << FVC_NVC4_WVCODE_Pos)                 /*!< FVC_T::NVC4: WVCODE Mask               */

#define FVC_NVC5_FWVER_Pos               (0)                                               /*!< FVC_T::NVC5: FWVER Position            */
#define FVC_NVC5_FWVER_Msk               (0xfffful << FVC_NVC5_FWVER_Pos)                  /*!< FVC_T::NVC5: FWVER Mask                */

#define FVC_NVC5_WVCODE_Pos              (16)                                              /*!< FVC_T::NVC5: WVCODE Position           */
#define FVC_NVC5_WVCODE_Msk              (0xfffful << FVC_NVC5_WVCODE_Pos)                 /*!< FVC_T::NVC5: WVCODE Mask               */

/**@}*/ /* FVC_CONST */
/**@}*/ /* end of FVC register group */

/*---------------------- Product Life-cycle Manager -------------------------*/
/**
    @addtogroup PLM Product Life-cycle Manager(PLM)
    Memory Mapped Structure for PLM Controller
@{ */
 
typedef struct
{


/**
 * @var PLM_T::CTL
 * Offset: 0x00  Product Life-cycle Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[2:0]   |STAGE     |Life-cycle Stage Update Bits
 * |        |          |Bits to update PLM stage. All bits can be set to one but cannot be cleared to 0.
 * |        |          |001 = progress to OEM stage.
 * |        |          |011 = progress to Deployed stage.
 * |        |          |111 = progress to RMA stage.
 * |        |          |Other value will be ignored.
 * |[31:16] |WVCODE    |Write Verify Code
 * |        |          |The code is 0x475A for a valid write to this register.
 * @var PLM_T::STS
 * Offset: 0x04  Product Life-cycle Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[2:0]   |STAGE     |Life-cycle Stage (Read Only)
 * |        |          |Indicates the current stage of PLM.
 * |        |          |000 = Vendor Stage.
 * |        |          |001 = OEM Stage.
 * |        |          |011 = Deployed Stage.
 * |        |          |111 = RMA Stage.
 * |        |          |Others = ERROR Stage.
 * |[8]     |DIRTY     |DIRTY Bit (Read Only)
 * |        |          |Indicate the life-cycle stage has been progressed after last cold-reset
 * |        |          |Value of STAGE bits is not Current stage of PLM
 * |        |          |It needs a cold reset to make it work.
 */
    __IO uint32_t CTL;                   /*!< [0x0000] Product Life-cycle Control Register                              */
    __I  uint32_t STS;                   /*!< [0x0004] Product Life-cycle Status Register                               */

} PLM_T;

/**
    @addtogroup PLM_CONST PLM Bit Field Definition
    Constant Definitions for PLM Controller
@{ */

#define PLM_CTL_STAGE_Pos                (0)                                               /*!< PLM_T::CTL: STAGE Position             */
#define PLM_CTL_STAGE_Msk                (0x7ul << PLM_CTL_STAGE_Pos)                      /*!< PLM_T::CTL: STAGE Mask                 */

#define PLM_CTL_WVCODE_Pos               (16)                                              /*!< PLM_T::CTL: WVCODE Position            */
#define PLM_CTL_WVCODE_Msk               (0xfffful << PLM_CTL_WVCODE_Pos)                  /*!< PLM_T::CTL: WVCODE Mask                */

#define PLM_STS_STAGE_Pos                (0)                                               /*!< PLM_T::STS: STAGE Position             */
#define PLM_STS_STAGE_Msk                (0x7ul << PLM_STS_STAGE_Pos)                      /*!< PLM_T::STS: STAGE Mask                 */

#define PLM_STS_DIRTY_Pos                (8)                                               /*!< PLM_T::STS: DIRTY Position             */
#define PLM_STS_DIRTY_Msk                (0x1ul << PLM_STS_DIRTY_Pos)                      /*!< PLM_T::STS: DIRTY Mask                 */

/**@}*/ /* PLM_CONST */
/**@}*/ /* end of PLM register group */


/*---------------------- Secure configuration Unit -------------------------*/
/**
    @addtogroup SCU Secure configuration Unit(SCU)
    Memory Mapped Structure for SCU Controller
@{ */
 
typedef struct
{


/**
 * @var SCU_T::PNSSET0
 * Offset: 0x00  Peripheral Non-secure Attribution Set Register0 (0x4000_0000~0x4001_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[8]     |PDMA0     |Set PDMA0 to Non-secure State
 * |        |          |Write 1 to set PDMA0 to non-secure state.
 * |        |          |0 = PDMA0 is a secure module (default).
 * |        |          |1 = PDMA0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[13]    |SDH0      |Set SDH0 to Non-secure State
 * |        |          |Write 1 to set SDH0 to non-secure state.
 * |        |          |0 = SDH0 is a secure module (default).
 * |        |          |1 = SDH0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[18]    |EMAC      |Set EMAC to Non-secure State
 * |        |          |Write 1 to set EMAC to non-secure state.
 * |        |          |0 = EMAC is a secure module (default).
 * |        |          |1 = EMAC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |PDMA1     |Set PDMA1 to Non-secure State
 * |        |          |Write 1 to set PDMA1 to non-secure state.
 * |        |          |0 = PDMA1 is a secure module (default).
 * |        |          |1 = PDMA1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |HSUSBD    |Set HSUSBD to Non-secure State
 * |        |          |Write 1 to set HSUSBD to non-secure state.
 * |        |          |0 = HSUSBD is a secure module (default).
 * |        |          |1 = HSUSBD is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[26]    |HSUSBH    |Set HSUSBH to Non-secure State
 * |        |          |Write 1 to set HSUSBH to non-secure state.
 * |        |          |0 = HSUSBH is a secure module (default).
 * |        |          |1 = HSUSBH is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[28]    |CRC       |Set CRC to Non-secure State
 * |        |          |Write 1 to set CRC to non-secure state.
 * |        |          |0 = CRC is a secure module (default).
 * |        |          |1 = CRC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[29]    |CACHE     |Set CACHE to Non-secure State
 * |        |          |Write 1 to set CACHE to non-secure state.
 * |        |          |0 = CACHE is a secure module (default).
 * |        |          |1 = CACHE is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNSSET1
 * Offset: 0x04  Peripheral Non-secure Attribution Set Register1 (0x4002_0000~0x4003_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |CANFD0    |Set CANFD0 to Non-secure State
 * |        |          |Write 1 to set CANFD0 to non-secure state.
 * |        |          |0 = CANFD0 is a secure module (default).
 * |        |          |1 = CANFD0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[4]     |CANFD1    |Set CANFD1 to Non-secure State
 * |        |          |Write 1 to set CANFD1 to non-secure state.
 * |        |          |0 = CANFD1 is a secure module (default).
 * |        |          |1 = CANFD1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[11]    |PQC       |Set PQC to Non-secure State
 * |        |          |Write 1 to set PQC to non-secure state.
 * |        |          |0 = PQC is a secure module (default).
 * |        |          |1 = PQC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[12]    |CRYPTO    |Set CRYPTO to Non-secure State
 * |        |          |Write 1 to set CRYPTO to non-secure state.
 * |        |          |0 = CRYPTO is a secure module (default).
 * |        |          |1 = CRYPTO is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[13]    |KS        |Set KS to Non-secure State
 * |        |          |Write 1 to set KS to non-secure state.
 * |        |          |0 = KS is a secure module (default).
 * |        |          |1 = KS is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[14]    |KDF       |Set KDF to Non-secure State
 * |        |          |Write 1 to set KDF to non-secure state.
 * |        |          |0 = KDF is a secure module (default).
 * |        |          |1 = KDF is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |EBI       |Set EBI to Non-secure State
 * |        |          |Write 1 to set EBI to non-secure state.
 * |        |          |0 = EBI is a secure module (default).
 * |        |          |1 = EBI is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP. 
 * @var SCU_T::PNSSET2
 * Offset: 0x08  Peripheral Non-secure Attribution Set Register2 (0x4004_0000~0x4005_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[1]     |RTC       |Set RTC to Non-secure State
 * |        |          |Write 1 to set RTC to non-secure state.
 * |        |          |0 = RTC is a secure module (default).
 * |        |          |1 = RTC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[2]     |WDT1      |Set WDT1 to Non-secure State
 * |        |          |Write 1 to set WDT1 to non-secure state.
 * |        |          |0 = WDT1 is a secure module (default).
 * |        |          |1 = WDT1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[3]     |EADC0     |Set EADC0 to Non-secure State
 * |        |          |Write 1 to set EADC0 to non-secure state.
 * |        |          |0 = EADC0 is a secure module (default).
 * |        |          |1 = EADC0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[5]     |ACMP01    |Set ACMP01 to Non-secure State
 * |        |          |Write 1 to set ACMP01 to non-secure state.
 * |        |          |0 = ACMP01 is a secure module (default).
 * |        |          |1 = ACMP01 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[7]     |DAC       |Set DAC to Non-secure State
 * |        |          |Write 1 to set DAC to non-secure state.
 * |        |          |0 = DAC is a secure module (default).
 * |        |          |1 = DAC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[15]    |HSOTG     |Set HSOTG to Non-secure State
 * |        |          |Write 1 to set HSOTG to non-secure state.
 * |        |          |0 = HSOTG is a secure module (default).
 * |        |          |1 = HSOTG is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |TIMER01   |Set TIMER01 to Non-secure State
 * |        |          |Write 1 to set TIMER01 to non-secure state.
 * |        |          |0 = TIMER01 is a secure module (default).
 * |        |          |1 = TIMER01 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[17]    |TIMER23   |Set TIMER23 to Non-secure State
 * |        |          |Write 1 to set TIMER23 to non-secure state.
 * |        |          |0 = TIMER23 is a secure module (default).
 * |        |          |1 = TIMER23 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |EPWM0     |Set EPWM0 to Non-secure State
 * |        |          |Write 1 to set EPWM0 to non-secure state.
 * |        |          |0 = EPWM0 is a secure module (default).
 * |        |          |1 = EPWM0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |EPWM1     |Set EPWM1 to Non-secure State
 * |        |          |Write 1 to set EPWM1 to non-secure state.
 * |        |          |0 = EPWM1 is a secure module (default).
 * |        |          |1 = EPWM1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[26]    |BPWM0     |Set BPWM0 to Non-secure State
 * |        |          |Write 1 to set BPWM0 to non-secure state.
 * |        |          |0 = BPWM0 is a secure module (default).
 * |        |          |1 = BPWM0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNSSET3
 * Offset: 0x0C  Peripheral Non-secure Attribution Set Register3 (0x4006_0000~0x4007_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |QSPI0     |Set QSPI0 to Non-secure State
 * |        |          |Write 1 to set QSPI0 to non-secure state.
 * |        |          |0 = QSPI0 is a secure module (default).
 * |        |          |1 = QSPI0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |SPI0      |Set SPI0 to Non-secure State Write 1 to set SPI0 to non-secure state
 * |        |          |0 = SPI0 is a secure module (default).
 * |        |          |1 = SPI0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[2]     |SPI1      |Set SPI1 to Non-secure State
 * |        |          |Write 1 to set SPI1 to non-secure state.
 * |        |          |0 = SPI1 is a secure module (default).
 * |        |          |1 = SPI1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[3]     |SPI2      |Set SPI2 to Non-secure State
 * |        |          |Write 1 to set SPI2 to non-secure state.
 * |        |          |0 = SPI2 is a secure module (default).
 * |        |          |1 = SPI2 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[9]     |QSPI1     |Set QSPI1 to Non-secure State
 * |        |          |Write 1 to set QSPI1 to non-secure state.
 * |        |          |0 = QSPI1 is a secure module (default).
 * |        |          |1 = QSPI1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |UART0     |Set UART0 to Non-secure State
 * |        |          |Write 1 to set UART0 to non-secure state.
 * |        |          |0 = UART0 is a secure module (default).
 * |        |          |1 = UART0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[17]    |UART1     |Set UART1 to Non-secure State Write 1 to set UART1 to non-secure state
 * |        |          |0 = UART1 is a secure module (default).
 * |        |          |1 = UART1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[18]    |UART2     |Set UART2 to Non-secure State
 * |        |          |Write 1 to set UART2 to non-secure state.
 * |        |          |0 = UART2 is a secure module (default).
 * |        |          |1 = UART2 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[19]    |UART3     |Set UART3 to Non-secure State
 * |        |          |Write 1 to set UART3 to non-secure state.
 * |        |          |0 = UART3 is a secure module (default).
 * |        |          |1 = UART3 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[20]    |UART4     |Set UART4 to Non-secure State
 * |        |          |Write 1 to set UART4 to non-secure state.
 * |        |          |0 = UART4 is a secure module (default).
 * |        |          |1 = UART4 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNSSET4
 * Offset: 0x10  Peripheral Non-secure Attribution Set Register4 (0x4008_0000~0x4009_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |I2C0      |Set I2C0 to Non-secure State
 * |        |          |Write 1 to set I2C0 to non-secure state.
 * |        |          |0 = I2C0 is a secure module (default).
 * |        |          |1 = I2C0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |I2C1      |Set I2C1 to Non-secure State
 * |        |          |Write 1 to set I2C1 to non-secure state.
 * |        |          |0 = I2C1 is a secure module (default).
 * |        |          |1 = I2C1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[6]     |I3C0      |Set I3C0 to Non-secure State
 * |        |          |Write 1 to set I3C0 to non-secure state.
 * |        |          |0 = I3C0 is a secure module (default).
 * |        |          |1 = I3C0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[7]     |I3C1      |Set I3C1 to Non-secure State
 * |        |          |Write 1 to set I3C1 to non-secure state.
 * |        |          |0 = I3C1 is a secure module (default).
 * |        |          |1 = I3C1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[8]     |LLSI0     |Set LLSI0/2/4/6/8 to Non-secure State
 * |        |          |Write 1 to set LLSI0/2/4/6/8 to non-secure state.
 * |        |          |0 = LLSI0/2/4/6/8 is a secure module (default).
 * |        |          |1 = LLSI0/2/4/6/8 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[9]     |LLSI1     |Set LLSI1/3/5/7/9 to Non-secure State
 * |        |          |Write 1 to set LLSI1/3/5/7/9 to non-secure state.
 * |        |          |0 = LLSI1/3/5/7/9 is a secure module (default).
 * |        |          |1 = LLSI1/3/5/7/9 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[10]    |ELLSI0    |Set ELLSI0 to Non-secure State
 * |        |          |Write 1 to set ELLSI0 to non-secure state.
 * |        |          |0 = ELLSI0 is a secure module (default).
 * |        |          |1 = ELLSI0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[11]    |ELLSI1    |Set ELLSI1 to Non-secure State
 * |        |          |Write 1 to set ELLSI1 to non-secure state.
 * |        |          |0 = ELLSI1 is a secure module (default).
 * |        |          |1 = ELLSI1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |SC        |Set SC to Non-secure State
 * |        |          |Write 1 to set SC to non-secure state.
 * |        |          |0 = SC is a secure module (default).
 * |        |          |1 = SC is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |WWDT1     |Set WWDT1 to Non-secure State
 * |        |          |Write 1 to set WWDT1 to non-secure state.
 * |        |          |0 = WWDT1 is a secure module (default).
 * |        |          |1 = WWDT1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNSSET5
 * Offset: 0x14  Peripheral Non-secure Attribution Set Register5 (0x400A_0000~0x400B_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[20]    |ECAP0     |Set ECAP0 to Non-secure State
 * |        |          |Write 1 to set ECAP0 to non-secure state.
 * |        |          |0 = ECAP0 is a secure module (default).
 * |        |          |1 = ECAP0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[21]    |ECAP1     |Set ECAP1 to Non-secure State
 * |        |          |Write 1 to set ECAP1 to non-secure state.
 * |        |          |0 = ECAP1 is a secure module (default).
 * |        |          |1 = ECAP1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |TRNG      |Set TRNG to Non-secure State
 * |        |          |Write 1 to set TRNG to non-secure state.
 * |        |          |0 = TRNG is a secure module (default).
 * |        |          |1 = TRNG is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[27]    |LCD       |Set LCD to Non-secure State
 * |        |          |Write 1 to set LCD to non-secure state.
 * |        |          |0 = LCD is a secure module (default).
 * |        |          |1 = LCD is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[29]    |TAMPER    |Set TAMPER to Non-secure State
 * |        |          |Write 1 to set TAMPER to non-secure state.
 * |        |          |0 = TAMPER is a secure module (default).
 * |        |          |1 = TAMPER is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNSSET6
 * Offset: 0x18  Peripheral Non-secure Attribution Set Register6 (0x400C_0000~0x400D_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3]     |PSIO      |Set PSIO to Non-secure State
 * |        |          |Write 1 to set PSIO to non-secure state.
 * |        |          |0 = PSIO is a secure module (default).
 * |        |          |1 = PSIO is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |USCI0     |Set USCI0 to Non-secure State
 * |        |          |Write 1 to set USCI0 to non-secure state.
 * |        |          |0 = USCI0 is a secure module (default).
 * |        |          |1 = USCI0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::SRAMNSSET0
 * Offset: 0x20  SRAM Non-secure Attribution Set Register 0
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |SECn      |Set SRAM Section n to Non-secure State
 * |        |          |Write 1 to set SRAM section n to non-secure state.
 * |        |          |0 = SRAM Section n is secure (default).
 * |        |          |1 = SRAM Section n is non-secure.
 * |        |          |For bit 0 to bit 15, it configures the size per section is 8 Kbytes, ranging from 0x2000_0000 to 0x2000_0000 +16 * 0x2000-1.
 * |        |          |For bit 16 to bit 31, it configures the size per section is 16 Kbytes, ranging from 0x2002_0000 to 0x2002_0000 +16 * 0x4000-1.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::SRAMNSSET1
 * Offset: 0x24  SRAM Non-secure Attribution Set Register 1
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |SECn      |Set SRAM Section n to Non-secure State
 * |        |          |Write 1 to set SRAM section n to non-secure state.
 * |        |          |0 = SRAM Section n is secure (default).
 * |        |          |1 = SRAM Section n is non-secure.
 * |        |          |For bit0 to bit3, it configures the size per section is 32 Kbytes, ranging from 0x2006_0000 to 0x2006_0000 + 4 * 0x8000-1.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::FNSADDR
 * Offset: 0x2C  Flash Non-secure Boundary Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |FNSADDR   |Flash Non-secure Boundary Address
 * |        |          |Indicate the base address of Non-secure region set in user configuration, NSCBA
 * |        |          |Refer to FMC section for more details.
 * @var SCU_T::SVIEN
 * Offset: 0x30  Security Violation Interrupt Enable Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |FLASHIEN  |FLASH Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of FLASH Disabled.
 * |        |          |1 = Interrupt triggered from security violation of FLASH Enabled.
 * |[1]     |SRAM0IEN  |SRAM0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SRAM0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SRAM0 Enabled.
 * |[2]     |SRAM1IEN  |SRAM1 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SRAM1 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SRAM1 Enabled.
 * |[3]     |SRAM2IEN  |SRAM2 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SRAM2 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SRAM2 Enabled.
 * |[4]     |APB0IEN   |APB0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of APB0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of APB0 Enabled.
 * |[5]     |APB1IEN   |APB1 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of APB1 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of APB1 Enabled.
 * |[6]     |EBIIEN    |EBI Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of EBI Disabled.
 * |        |          |1 = Interrupt triggered from security violation of EBI Enabled.
 * |[7]     |SYSIEN    |SYS Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SYS Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SYS Enabled.
 * |[8]     |GPIOIEN   |GPIO Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of GPIO Disabled.
 * |        |          |1 = Interrupt triggered from security violation of GPIO Enabled.
 * |[9]     |FMCIEN    |FMC Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of FMC Disabled.
 * |        |          |1 = Interrupt triggered from security violation of FMC Enabled.
 * |[10]    |PDMA0IEN  |PDMA0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of PDMA0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of PDMA0 Enabled.
 * |[11]    |PDMA1IEN  |PDMA1 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of PDMA1 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of PDMA1 Enabled.
 * |[12]    |HSUSBHIEN |HSUSBH Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of HSUSBH Disabled.
 * |        |          |1 = Interrupt triggered from security violation of HSUSBH Enabled.
 * |[13]    |HSUSBDIEN |HSUSBD Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of HSUSBD Disabled.
 * |        |          |1 = Interrupt triggered from security violation of HSUSBD Enabled.
 * |[14]    |SDH0IEN   |SDH0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SDH0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SDH0 Enabled.
 * |[15]    |EMAC0IEN  |EMAC0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of EMAC0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of EMAC0 Enabled.
 * |[16]    |CRCIEN    |CRC Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of CRC Disabled.
 * |        |          |1 = Interrupt triggered from security violation of CRC Enabled.
 * |[17]    |CACHEIEN  |CACHE Controller Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of Cache Controller Disabled.
 * |        |          |1 = Interrupt triggered from security violation of Cache Controller Enabled.
 * |[18]    |CANFD0IEN |CANFD0 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of CANFD0 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of CANFD0 Enabled.
 * |[19]    |CANFD1IEN |CANFD1 Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of CANFD1 Disabled.
 * |        |          |1 = Interrupt triggered from security violation of CANFD1 Enabled.
 * |[20]    |PQCIEN    |PQC Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of PQC Disabled.
 * |        |          |1 = Interrupt triggered from security violation of PQC Enabled.
 * |[21]    |CRYPTOIEN |CRYPTO Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of CRYPTO Disabled.
 * |        |          |1 = Interrupt triggered from security violation of CRYPTO Enabled.
 * |[22]    |SCUIEN    |SCU Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of SCU Disabled.
 * |        |          |1 = Interrupt triggered from security violation of SCU Enabled.
 * |[23]    |KSIEN     |KS Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of KS Disabled.
 * |        |          |1 = Interrupt triggered from security violation of KS Enabled.
 * |[24]    |KDFIEN    |KDF Security Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from security violation of KDF Disabled.
 * |        |          |1 = Interrupt triggered from security violation of KDF Enabled.
 * @var SCU_T::SVINTSTS
 * Offset: 0x34  Security Violation Interrupt Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |FLASHIF   |FLASH Security Violation Interrupt Status
 * |        |          |0 = No FLASH violation interrupt event.
 * |        |          |1 = There is at least a FLASH violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[1]     |SRAM0IF   |SRAM0 Security Violation Interrupt Status
 * |        |          |0 = No SRAM0 violation interrupt event.
 * |        |          |1 = There is at least a SRAM0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[2]     |SRAM1IF   |SRAM1 Security Violation Interrupt Status
 * |        |          |0 = No SRAM1 violation interrupt event.
 * |        |          |1 = There is at least a SRAM1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[3]     |SRAM2IF   |SRAM2 Security Violation Interrupt Status
 * |        |          |0 = No SRAM2 violation interrupt event.
 * |        |          |1 = There is at least a SRAM2 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[4]     |APB0IF    |APB0 Security Violation Interrupt Status
 * |        |          |0 = No APB0 violation interrupt event.
 * |        |          |1 = There is at least a APB0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[5]     |APB1IF    |APB1 Security Violation Interrupt Status
 * |        |          |0 = No APB1 violation interrupt event.
 * |        |          |1 = There is at least a APB1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[6]     |EBIIF     |EBI Security Violation Interrupt Status
 * |        |          |0 = No EBI violation interrupt event.
 * |        |          |1 = There is at least EBI violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[7]     |SYSIF     |SYS Security Violation Interrupt Status
 * |        |          |0 = No SYS violation interrupt event.
 * |        |          |1 = There is at least SYS violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[8]     |GPIOIF    |GPIO Security Violation Interrupt Status
 * |        |          |0 = No GPIO violation interrupt event.
 * |        |          |1 = There is at least a GPIO violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[9]     |FMCIF     |FMC Security Violation Interrupt Status
 * |        |          |0 = No FMC violation interrupt event.
 * |        |          |1 = There is at least FMC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[10]    |PDMA0IF   |PDMA0 Security Violation Interrupt Status
 * |        |          |0 = No PDMA0 violation interrupt event.
 * |        |          |1 = There is at least a PDMA0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[11]    |PDMA1IF   |PDMA1 Security Violation Interrupt Status
 * |        |          |0 = No PDMA1 violation interrupt event.
 * |        |          |1 = There is at least a PDMA1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[12]    |HSUSBHIF  |HSUSBH Security Violation Interrupt Status
 * |        |          |0 = No HSUSBH violation interrupt event.
 * |        |          |1 = There is at least a HSUSBH violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[13]    |HSUSBDIF  |HSUSBD Security Violation Interrupt Status
 * |        |          |0 = No HSUSBD violation interrupt event.
 * |        |          |1 = There is at least a HSUSBD violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[14]    |SDH0IF    |SDH0 Security Violation Interrupt Status
 * |        |          |0 = No SDH0 violation interrupt event.
 * |        |          |1 = There is at least a SDH0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[15]    |EMAC0IF   |EMAC0 Security Violation Interrupt Status
 * |        |          |0 = No EMAC0 violation interrupt event.
 * |        |          |1 = There is at least a EMAC0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[16]    |CRCIF     |CRC Security Violation Interrupt Status
 * |        |          |0 = No CRC violation interrupt event.
 * |        |          |1 = There is at least CRC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[17]    |CACHEIF   |CACHE Controller Security Violation Interrupt Status
 * |        |          |0 = No Cache Controller violation interrupt event.
 * |        |          |1 = There is at least a Cache Controller violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[18]    |CANFD0IF  |CANFD0 Security Violation Interrupt Status
 * |        |          |0 = No CANFD0 violation interrupt event.
 * |        |          |1 = There is at least a CANFD0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[19]    |CANFD1IF  |CANFD1 Security Violation Interrupt Status
 * |        |          |0 = No CANFD1 violation interrupt event.
 * |        |          |1 = There is at least a CANFD1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[20]    |PQCIF     |PQC Security Violation Interrupt Status
 * |        |          |0 = No PQC violation interrupt event.
 * |        |          |1 = There is at least a PQC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[21]    |CRYPTOIF  |CRYPTO Security Violation Interrupt Status
 * |        |          |0 = No CRYPTO violation interrupt event.
 * |        |          |1 = There is at least a CRYPTO violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[22]    |SCUIF     |SCU Security Violation Interrupt Status
 * |        |          |0 = No SCU violation interrupt event.
 * |        |          |1 = There is at least a SCU violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[23]    |KSIF      |KSIF Security Violation Interrupt Status
 * |        |          |0 = No KS violation interrupt event.
 * |        |          |1 = There is at least a KS violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[24]    |KDFIF     |KDF Security Violation Interrupt Status
 * |        |          |0 = No KDF violation interrupt event.
 * |        |          |1 = There is at least a KDF violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * @var SCU_T::FLASHVSRC
 * Offset: 0x40  FLASH Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::FLASHVA
 * Offset: 0x44  FLASH Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SRAM0VSRC
 * Offset: 0x48  SRAM0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SRAM0VA
 * Offset: 0x4C  SRAM0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SRAM1VSRC
 * Offset: 0x50  SRAM1 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SRAM1VA
 * Offset: 0x54  SRAM1 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SRAM2VSRC
 * Offset: 0x58  SRAM2 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SRAM2VA
 * Offset: 0x5C  SRAM2 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::APB0VSRC
 * Offset: 0x60  APB0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::APB0VA
 * Offset: 0x64  APB0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::APB1VSRC
 * Offset: 0x68  APB1 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::APB1VA
 * Offset: 0x6C  APB1 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::EBIVSRC
 * Offset: 0x70  EBI Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::EBIVA
 * Offset: 0x74  EBI Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SYSVSRC
 * Offset: 0x78  SYS Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SYSVA
 * Offset: 0x7C  SYS Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::GPIOVSRC
 * Offset: 0x80  GPIO Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::GPIOVA
 * Offset: 0x84  GPIO Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::FMCVSRC
 * Offset: 0x88  FMC Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::FMCVA
 * Offset: 0x8C  FMC Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::PDMA0VSRC
 * Offset: 0x90  PDMA0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::PDMA0VA
 * Offset: 0x94  PDMA0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::PDMA1VSRC
 * Offset: 0x98  PDMA1 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::PDMA1VA
 * Offset: 0x9C  PDMA1 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::HSUSBHVSRC
 * Offset: 0xA0  HSUSBH Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::HSUSBHVA
 * Offset: 0xA4  HSUSBH Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::HSUSBDVSRC
 * Offset: 0xA8  HSUSBD Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::HSUSBDVA
 * Offset: 0xAC  HSUSBD Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SDH0VSRC
 * Offset: 0xB0  SDH0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SDH0VA
 * Offset: 0xB4  SDH0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::EMAC0VSRC
 * Offset: 0xB8  EMAC0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::EMAC0VA
 * Offset: 0xBC  EMAC0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::CRCVSRC
 * Offset: 0xC0  CRC Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::CRCVA
 * Offset: 0xC4  CRC Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::CACHEVSRC
 * Offset: 0xC8  CACHE Controller Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::CACHEVA
 * Offset: 0xCC  CACHE Controller Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::CANFD0VSRC
 * Offset: 0xD0  CANFD0 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::CANFD0VA
 * Offset: 0xD4  CANFD0 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::CANFD1VSRC
 * Offset: 0xD8  CANFD1 Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::CANFD1VA
 * Offset: 0xDC  CANFD1 Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::PQCVSRC
 * Offset: 0xE0  PQC Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::PQCVA
 * Offset: 0xE4  PQC Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::CRYPTOVSRC
 * Offset: 0xE8  CRYPTO Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::CRYPTOVA
 * Offset: 0xEC  CRYPTO Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SCUVSRC
 * Offset: 0xF0  SCU Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::SCUVA
 * Offset: 0xF4  SCU Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::KSVSRC
 * Offset: 0xF8  KS Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::KSVA
 * Offset: 0xFC  KS Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::KDFVSRC
 * Offset: 0x100  KDF Security Policy Violation Source
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |MASTER    |Master Violating Security Policy
 * |        |          |Indicate which master invokes the security violation.
 * |        |          |0x0 = Core processor.
 * |        |          |0x1 = Crypto Accelerator.
 * |        |          |0x2 = PDMA0.
 * |        |          |0x3 = PDMA1.
 * |        |          |0x4 = Secure Digital Host Controller (SDH0).
 * |        |          |0x5 = High-speed USB Device Controller (HSUSBD).
 * |        |          |0x6 = High-speed USB Host Controller (HSUSBH).
 * |        |          |0x7 = CRC.
 * |        |          |0x8 = EMAC.
 * |        |          |0x9 = PQC
 * |        |          |Others are undefined.
 * @var SCU_T::KDFVA
 * Offset: 0x104  KDF Violation Address
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |VIOADDR   |Violation Address
 * |        |          |Indicate the target address of the access, which invokes the security violation.
 * @var SCU_T::SINFAEN
 * Offset: 0x108  Shared Information Access Enable Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |SCUSIAEN  |SCU Shared Information Access Enable Bit
 * |        |          |0 = Non-secure CPU access SCU Shared information Disabled.
 * |        |          |1 = Non-secure CPU access SCU Shared information Enabled.
 * |[1]     |SYSSIAEN  |SYS Shared Information Access Enable Bit
 * |        |          |0 = Non-secure CPU access SYS Shared information Disabled.
 * |        |          |1 = Non-secure CPU access SYS Shared information Enabled.
 * |        |          |Note: Include clock information.
 * |[2]     |FMCSIAEN  |FMC Shared Information Access Enable Bit
 * |        |          |0 = Non-secure CPU access FMC Shared information Disabled.
 * |        |          |1 = Non-secure CPU access FMC Shared information Enabled.
 * @var SCU_T::SCWP
 * Offset: 0x134  Security Configuration Write Protect Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[1]     |LOCK      |Enable Write Protect Lock Bit
 * |        |          |0 = Write Protect lock Disabled.
 * |        |          |1 = Write Protect Enabled and locked.
 * |        |          |Note: This bit cannot be cleared to 0 without a system-level reset after set to one.
 * |[31:16] |WVCODE    |Write Verify Code
 * |        |          |Read operation:
 * |        |          |Reserved, all zeros.
 * |        |          |Write operation:
 * |        |          |0x475A = The write verify code, 0x475A, is needed to do a valid write to SCU_SCWP.
 * |        |          |Others = Invalid write verify code.
 * @var SCU_T::EINTNS
 * Offset: 0x13C  EINT Non-secure Attribution Set Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |EINT0     |Set EINT0 to Non-secure State
 * |        |          |0 = EINT0 is a secure module (default).
 * |        |          |1 = EINT0 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |EINT1     |Set EINT1 to Non-secure State
 * |        |          |0 = EINT1 is a secure module (default).
 * |        |          |1 = EINT1 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[2]     |EINT2     |Set EINT2 to Non-secure State
 * |        |          |0 = EINT2 is a secure module (default).
 * |        |          |1 = EINT2 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[3]     |EINT3     |Set EINT3 to Non-secure State
 * |        |          |0 = EINT3 is a secure module (default).
 * |        |          |1 = EINT3 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[4]     |EINT4     |Set EINT4 to Non-secure State
 * |        |          |0 = EINT4 is a secure module (default).
 * |        |          |1 = EINT4 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[5]     |EINT5     |Set EINT5 to Non-secure State
 * |        |          |0 = EINT5 is a secure module (default).
 * |        |          |1 = EINT5 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[6]     |EINT6     |Set EINT6 to Non-secure State
 * |        |          |0 = EINT6 is a secure module (default).
 * |        |          |1 = EINT6 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[7]     |EINT7     |Set EINT7 to Non-secure State
 * |        |          |0 = EINT7 is a secure module (default).
 * |        |          |1 = EINT7 is a non-secure module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET0
 * Offset: 0x140  I/O Non-secure Attribution Set Register0
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PA        |Set GPIO Port A to Non-secure State
 * |        |          |Write 1 to set PA to non-secure state. Each bit configures one pin in GPIO port A.
 * |        |          |0 = GPIO port A is secure (default).
 * |        |          |1 = GPIO port A is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET1
 * Offset: 0x144  I/O Non-secure Attribution Set Register1
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PB        |Set GPIO Port B to Non-secure State
 * |        |          |Write 1 to set PB to non-secure state. Each bit configures one pin in GPIO port B.
 * |        |          |0 = GPIO port B is secure (default).
 * |        |          |1 = GPIO port B is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET2
 * Offset: 0x148  I/O Non-secure Attribution Set Register2
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PC        |Set GPIO Port C to Non-secure State
 * |        |          |Write 1 to set PC to non-secure state. Each bit configures one pin in GPIO port C.
 * |        |          |0 = GPIO port C is secure (default).
 * |        |          |1 = GPIO port C is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET3
 * Offset: 0x14C  I/O Non-secure Attribution Set Register3
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PD        |Set GPIO Port D to Non-secure State
 * |        |          |Write 1 to set PD to non-secure state. Each bit configures one pin in GPIO port D.
 * |        |          |0 = GPIO port D is secure (default).
 * |        |          |1 = GPIO port D is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET4
 * Offset: 0x150  I/O Non-secure Attribution Set Register4
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PE        |Set GPIO Port E to Non-secure State
 * |        |          |Write 1 to set PE to non-secure state. Each bit configures one pin in GPIO port E.
 * |        |          |0 = GPIO port E is secure (default).
 * |        |          |1 = GPIO port E is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET5
 * Offset: 0x154  I/O Non-secure Attribution Set Register5
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PF        |Set GPIO Port F to Non-secure State
 * |        |          |Write 1 to set PF to non-secure state. Each bit configures one pin in GPIO port F.
 * |        |          |0 = GPIO port F is secure (default).
 * |        |          |1 = GPIO port F is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET6
 * Offset: 0x158  I/O Non-secure Attribution Set Register6
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PG        |Set GPIO Port G to Non-secure State
 * |        |          |Write 1 to set PG to non-secure state. Each bit configures one pin in GPIO port G.
 * |        |          |0 = GPIO port G is secure (default).
 * |        |          |1 = GPIO port G is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONSSET7
 * Offset: 0x15C  I/O Non-secure Attribution Set Register7
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |PH        |Set GPIO Port H to Non-secure State
 * |        |          |Write 1 to set PH to non-secure state. Each bit configures one pin in GPIO port H.
 * |        |          |0 = GPIO port H is secure (default).
 * |        |          |1 = GPIO port H is non-secure.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::NSMCTL
 * Offset: 0x200  Non-secure State Monitor Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[7:0]   |PRESCALE  |Pre-scale Value of Non-secure State Monitor Counter
 * |        |          |0 = Counter Disabled.
 * |        |          |Others = Counter Enabled and the counter clock source = HCLK/PRESCALE.
 * |[8]     |NSMIEN    |Non-secure State Monitor Interrupt Enable Bit
 * |        |          |0 = Non-secure state monitor interrupt Disabled.
 * |        |          |1 = Non-secure state monitor interrupt Enabled.
 * |[9]     |AUTORLD   |Auto Reload Non-secure State Monitor Counter When CURRNS Changing to 1
 * |        |          |0 = Disable clearing non-secure state monitor counter automatically (default).
 * |        |          |1 = Enable clearing non-secure state monitor counter automatically when the core processor changes from secure state to non-secure state
 * |        |          |(i.e
 * |        |          |when CURRNS changed from 0 to 1).
 * |[10]    |TMRMOD    |Non-secure Monitor Mode Enable Bit
 * |        |          |0 = Monitor mode. The counter will count down when the core processor is in non-secure state. (default)
 * |        |          |1 = Free-counting mode
 * |        |          |The counter will keep counting no matter the core processor is in secure or non-secure state.
 * |[12]    |IDLEON    |Monitor Counter Keep Counting When the Chip Is in Idle Mode Enable Bit
 * |        |          |0 = The counter will be halted when the chip is in idle mode.
 * |        |          |1 = The counter will keep counting when the chip is in idle mode. (default)
 * |        |          |Note: In monitor mode, the counter is always halted when the core processor is in secure state.
 * |[13]    |DBGON     |Monitor Counter Keep Counting When the Chip Is in Debug Mode Enable Bit
 * |        |          |0 = The counter will be halted when the core processor is halted by ICE. (default)
 * |        |          |1 = The counter will keep counting when the core processor is halted by ICE.
 * @var SCU_T::NSMLOAD
 * Offset: 0x204  Non-secure State Monitor Reload Value Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[23:0]  |RELOAD    |Reload Value for Non-secure State Monitor Counter
 * |        |          |The RELOAD value will be reloaded to the counter whenever the counter counts down to 0.
 * @var SCU_T::NSMVAL
 * Offset: 0x208  Non-secure State Monitor Counter Value Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[23:0]  |VALUE     |Counter Value of Non-secure State Monitor Counter
 * |        |          |Current value of non-secure state monitor counter
 * |        |          |This is down counter and counts down only when CURRNS(SCU_NSMSTS[0]) = 1
 * |        |          |When counting down to 0, VALUE will automatically be reloaded from SCU_NSMLOAD register.
 * |        |          |A write of any value clears the VALUE to 0 and also clears NSMIF(SCU_NSMSTS[1]).
 * @var SCU_T::NSMSTS
 * Offset: 0x20C  Non-secure State Monitor Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |CURRNS    |Current Core Processor Secure/Non-secure State (Read Only)
 * |        |          |0 = Core processor is in secure state.
 * |        |          |1 = Core processor is in non-secure state.
 * |        |          |Note: This bit can be used to monitor the current secure/non-secure state of the core processor, even if the non-secure state monitor counter is disabled.
 * |[1]     |NSMIF     |Non-secure State Monitor Interrupt Flag
 * |        |          |0 = Counter does not count down to 0 since the last NSMIF has been cleared.
 * |        |          |1 = Counter counts down to 0.
 * |        |          |Note: This bit is cleared by writing 1.
 * @var SCU_T::BBE
 * Offset: 0x300  Block Bus Error Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |BBEEN     |Block Bus-error Enable Bit
 * |        |          |0 = Disable Blocking Bus Error to the core processor.
 * |        |          |1 = Enable Blocking Bus Error to the core processor.
 * |        |          |This bit is double write-protected, WRVERY and SYS_REGLCTL register.
 * |[31:8]  |WVERY     |Write Verify Code
 * |        |          |In order to write BBEEN bit, the code should be set as 0x59475A.
 * |        |          |When read access, the return value of this field is always 0.
 * @var SCU_T::IDAUANS
 * Offset: 0x304  IDAU All Non-secure Set Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |IDAUANSEN |IDAU All Non-secure Enable Bit
 * |        |          |0 = Disable IDAU sets all region Non-secure.
 * |        |          |1 = Enable IDAU sets all region Non-secure.
 * |        |          |This bit is double write-protected, WRVERY and SYS_REGLCTL register.
 * |[31:8]  |WVERY     |Write Verify Code
 * |        |          |In order to write BBEEN bit, the code should be set as 0x59475A.
 * |        |          |When read access, the return value of this field is always 0.
 * @var SCU_T::PNPSET0
 * Offset: 0x400  Peripheral Non-privileged Attribution Set Register0 (0x4000_0000~0x4001_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |SYS       |Set SYS to Non-privileged State
 * |        |          |Write 1 to set SYS to non-privileged state.
 * |        |          |0 = SYS is a privileged module (default).
 * |        |          |1 = SYS is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[8]     |PDMA0     |Set PDMA0 to Non-privileged State
 * |        |          |Write 1 to set PDMA0 to non-privileged state.
 * |        |          |0 = PDMA0 is a privileged module (default).
 * |        |          |1 = PDMA0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[12]    |FMC       |Set FMC to Non-privileged State
 * |        |          |Write 1 to set FMC to non-privileged state.
 * |        |          |0 = FMC is a privileged module (default).
 * |        |          |1 = FMC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[13]    |SDH0      |Set SDH0 to Non-privileged State
 * |        |          |Write 1 to set SDH0 to non-privileged state.
 * |        |          |0 = SDH0 is a privileged module (default).
 * |        |          |1 = SDH0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[18]    |EMAC      |Set EMAC to Non-privileged State
 * |        |          |Write 1 to set EMAC to non-privileged state.
 * |        |          |0 = EMAC is a privileged module (default).
 * |        |          |1 = EMAC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |PDMA1     |Set PDMA1 to Non-privileged State
 * |        |          |Write 1 to set PDMA1 to non-privileged state.
 * |        |          |0 = PDMA1 is a privileged module (default).
 * |        |          |1 = PDMA1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |HSUSBD    |Set HSUSBD to Non-privileged State
 * |        |          |Write 1 to set HSUSBD to non-privileged state.
 * |        |          |0 = HSUSBD is a privileged module (default).
 * |        |          |1 = HSUSBD is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[26]    |HSUSBH    |Set HSUSBH to Non-privileged State
 * |        |          |Write 1 to set HSUSBH to non-privileged state.
 * |        |          |0 = HSUSBH is a privileged module (default).
 * |        |          |1 = HSUSBH is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[28]    |CRC       |Set CRC to Non-privileged State
 * |        |          |Write 1 to set CRC to non-privileged state.
 * |        |          |0 = CRC is a privileged module (default).
 * |        |          |1 = CRC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[29]    |CACHE     |Set CACHE to Non-privileged State
 * |        |          |Write 1 to set CACHE to non-privileged state.
 * |        |          |0 = CACHE is a privileged module (default).
 * |        |          |1 = CACHE is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNPSET1
 * Offset: 0x404  Peripheral Non-privileged Attribution Set Register1 (0x4002_0000~0x4003_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |CANFD0    |Set CANFD0 to Non-privileged State
 * |        |          |Write 1 to set CANFD0 to non-privileged state.
 * |        |          |0 = CANFD0 is a privileged module (default).
 * |        |          |1 = CANFD0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[4]     |CANFD1    |Set CANFD1 to Non-privileged State
 * |        |          |Write 1 to set CANFD1 to non-privileged state.
 * |        |          |0 = CANFD1 is a privileged module (default).
 * |        |          |1 = CANFD1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[11]    |PQC       |Set PQC to Non-privileged State
 * |        |          |Write 1 to set PQC to non-privileged state.
 * |        |          |0 = PQC is a privileged module (default).
 * |        |          |1 = PQC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[12]    |CRYPTO    |Set CRYPTO to Non-privileged State
 * |        |          |Write 1 to set CRYPTO to non-privileged state.
 * |        |          |0 = CRYPTO is a privileged module (default).
 * |        |          |1 = CRYPTO is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[13]    |KS        |Set KS to Non-privileged State
 * |        |          |Write 1 to set KS to non-privileged state.
 * |        |          |0 = KS is a privileged module (default).
 * |        |          |1 = KS is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[14]    |KDF       |Set KDF to Non-privileged State
 * |        |          |Write 1 to set KDF to non-privileged state.
 * |        |          |0 = KDF is a privileged module (default).
 * |        |          |1 = KDF is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[15]    |SCU       |Set SCU to Non-privileged State
 * |        |          |Write 1 to set SCU to non-privileged state.
 * |        |          |0 = SCU is a privileged module (default).
 * |        |          |1 = SCU is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP. 
 * |[16]    |EBI       |Set EBI to Non-privileged State
 * |        |          |Write 1 to set EBI to non-privileged state.
 * |        |          |0 = EBI is a privileged module (default).
 * |        |          |1 = EBI is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP. 
 * @var SCU_T::PNPSET2
 * Offset: 0x408  Peripheral Non-privileged Attribution Set Register2 (0x4004_0000~0x4005_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |WDT0      |Set WDT0 to Non-privileged State
 * |        |          |Write 1 to set WDT0 to non-privileged state.
 * |        |          |0 = WDT0 is a privileged module (default).
 * |        |          |1 = WDT0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |RTC       |Set RTC to Non-privileged State
 * |        |          |Write 1 to set RTC to non-privileged state.
 * |        |          |0 = RTC is a privileged module (default).
 * |        |          |1 = RTC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[2]     |WDT1      |Set WDT1 to Non-privileged State
 * |        |          |Write 1 to set WDT1 to non-privileged state.
 * |        |          |0 = WDT1 is a privileged module (default).
 * |        |          |1 = WDT1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[3]     |EADC0     |Set EADC0 to Non-privileged State
 * |        |          |Write 1 to set EADC0 to non-privileged state.
 * |        |          |0 = EADC0 is a privileged module (default).
 * |        |          |1 = EADC0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[5]     |ACMP01    |Set ACMP01 to Non-privileged State
 * |        |          |Write 1 to set ACMP01 to non-privileged state.
 * |        |          |0 = ACMP01 is a privileged module (default).
 * |        |          |1 = ACMP01 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[7]     |DAC       |Set DAC to Non-privileged State
 * |        |          |Write 1 to set DAC to non-privileged state.
 * |        |          |0 = DAC is a privileged module (default).
 * |        |          |1 = DAC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[15]    |HSOTG     |Set HSOTG to Non-privileged State
 * |        |          |Write 1 to set HSOTG to non-privileged state.
 * |        |          |0 = HSOTG is a privileged module (default).
 * |        |          |1 = HSOTG is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |TIMER01   |Set TIMER01 to Non-privileged State
 * |        |          |Write 1 to set TIMER01 to non-privileged state.
 * |        |          |0 = TIMER01 is a privileged module (default).
 * |        |          |1 = TIMER01 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[17]    |TIMER23   |Set TIMER23 to Non-privileged State
 * |        |          |Write 1 to set TIMER23 to non-privileged state.
 * |        |          |0 = TIMER23 is a privileged module (default).
 * |        |          |1 = TIMER23 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |EPWM0     |Set EPWM0 to Non-privileged State
 * |        |          |Write 1 to set EPWM0 to non-privileged state.
 * |        |          |0 = EPWM0 is a privileged module (default).
 * |        |          |1 = EPWM0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |EPWM1     |Set EPWM1 to Non-privileged State
 * |        |          |Write 1 to set EPWM1 to non-privileged state.
 * |        |          |0 = EPWM1 is a privileged module (default).
 * |        |          |1 = EPWM1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[26]    |BPWM0     |Set BPWM0 to Non-privileged State
 * |        |          |Write 1 to set BPWM0 to non-privileged state.
 * |        |          |0 = BPWM0 is a privileged module (default).
 * |        |          |1 = BPWM0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNPSET3
 * Offset: 0x40C  Peripheral Non-privileged Attribution Set Register3 (0x4006_0000~0x4007_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |QSPI0     |Set QSPI0 to Non-privileged State
 * |        |          |Write 1 to set QSPI0 to non-privileged state.
 * |        |          |0 = QSPI0 is a privileged module (default).
 * |        |          |1 = QSPI0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |SPI0      |Set SPI0 to Non-privileged State Write 1 to set SPI0 to non-privileged state
 * |        |          |0 = SPI0 is a privileged module (default).
 * |        |          |1 = SPI0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[2]     |SPI1      |Set SPI1 to Non-privileged State
 * |        |          |Write 1 to set SPI1 to non-privileged state.
 * |        |          |0 = SPI1 is a privileged module (default).
 * |        |          |1 = SPI1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[3]     |SPI2      |Set SPI2 to Non-privileged State
 * |        |          |Write 1 to set SPI2 to non-privileged state.
 * |        |          |0 = SPI2 is a privileged module (default).
 * |        |          |1 = SPI2 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[8]     |QSPI1     |Set QSPI1 to Non-privileged State
 * |        |          |Write 1 to set QSPI1 to non-privileged state.
 * |        |          |0 = QSPI1 is a privileged module (default).
 * |        |          |1 = QSPI1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |UART0     |Set UART0 to Non-privileged State
 * |        |          |Write 1 to set UART0 to non-privileged state.
 * |        |          |0 = UART0 is a privileged module (default).
 * |        |          |1 = UART0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[17]    |UART1     |Set UART1 to Non-privileged State Write 1 to set UART1 to non-privileged state
 * |        |          |0 = UART1 is a privileged module (default).
 * |        |          |1 = UART1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[18]    |UART2     |Set UART2 to Non-privileged State
 * |        |          |Write 1 to set UART2 to non-privileged state.
 * |        |          |0 = UART2 is a privileged module (default).
 * |        |          |1 = UART2 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[19]    |UART3     |Set UART3 to Non-privileged State
 * |        |          |Write 1 to set UART3 to non-privileged state.
 * |        |          |0 = UART3 is a privileged module (default).
 * |        |          |1 = UART3 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[20]    |UART4     |Set UART4 to Non-privileged State
 * |        |          |Write 1 to set UART4 to non-privileged state.
 * |        |          |0 = UART4 is a privileged module (default).
 * |        |          |1 = UART4 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNPSET4
 * Offset: 0x410  Peripheral Non-privileged Attribution Set Register4 (0x4008_0000~0x4009_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |I2C0      |Set I2C0 to Non-privileged State
 * |        |          |Write 1 to set I2C0 to non-privileged state.
 * |        |          |0 = I2C0 is a privileged module (default).
 * |        |          |1 = I2C0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[1]     |I2C1      |Set I2C1 to Non-privileged State
 * |        |          |Write 1 to set I2C1 to non-privileged state.
 * |        |          |0 = I2C1 is a privileged module (default).
 * |        |          |1 = I2C1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[6]     |I3C0      |Set I3C0 to Non-privileged State
 * |        |          |Write 1 to set I3C0 to non-privileged state.
 * |        |          |0 = I3C0 is a privileged module (default).
 * |        |          |1 = I3C0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[7]     |I3C1      |Set I3C1 to Non-privileged State
 * |        |          |Write 1 to set I3C1 to non-privileged state.
 * |        |          |0 = I3C1 is a privileged module (default).
 * |        |          |1 = I3C1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[8]     |LLSI0     |Set LLSI0/2/4/6/8 to Non-privileged State
 * |        |          |Write 1 to set LLSI0/2/4/6/8 to non-privileged state.
 * |        |          |0 = LLSI0/2/4/6/8 is a privileged module (default).
 * |        |          |1 = LLSI0/2/4/6/8 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[9]     |LLSI1     |Set LLSI1/3/5/7/9 to Non-privileged State
 * |        |          |Write 1 to set LLSI1/3/5/7/9 to non-privileged state.
 * |        |          |0 = LLSI1/3/5/7/9 is a privileged module (default).
 * |        |          |1 = LLSI1/3/5/7/9 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[10]    |ELLSI0    |Set ELLSI0 to Non-privileged State
 * |        |          |Write 1 to set ELLSI0 to non-privileged state.
 * |        |          |0 = ELLSI0 is a privileged module (default).
 * |        |          |1 = ELLSI0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[11]    |ELLSI1    |Set ELLSI1 to Non-privileged State
 * |        |          |Write 1 to set ELLSI1 to non-privileged state.
 * |        |          |0 = ELLSI1 is a privileged module (default).
 * |        |          |1 = ELLSI1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |SC        |Set SC to Non-privileged State
 * |        |          |Write 1 to set SC to non-privileged state.
 * |        |          |0 = SC is a privileged module (default).
 * |        |          |1 = SC is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[22]    |WWDT0     |Set WWDT0 to Non-privileged State
 * |        |          |Write 1 to set WWDT0 to non-privileged state.
 * |        |          |0 = WWDT0 is a privileged module (default).
 * |        |          |1 = WWDT0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[24]    |WWDT1     |Set WWDT1 to Non-privileged State
 * |        |          |Write 1 to set WWDT1 to non-privileged state.
 * |        |          |0 = WWDT1 is a privileged module (default).
 * |        |          |1 = WWDT1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNPSET5
 * Offset: 0x414  Peripheral Non-privileged Attribution Set Register5 (0x400A_0000~0x400B_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[20]    |ECAP0     |Set ECAP0 to Non-privileged State
 * |        |          |Write 1 to set ECAP0 to non-privileged state.
 * |        |          |0 = ECAP0 is a privileged module (default).
 * |        |          |1 = ECAP0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[21]    |ECAP1     |Set ECAP1 to Non-privileged State
 * |        |          |Write 1 to set ECAP1 to non-privileged state.
 * |        |          |0 = ECAP1 is a privileged module (default).
 * |        |          |1 = ECAP1 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[25]    |TRNG      |Set TRNG to Non-privileged State
 * |        |          |Write 1 to set TRNG to non-privileged state.
 * |        |          |0 = TRNG is a privileged module (default).
 * |        |          |1 = TRNG is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[27]    |LCD       |Set LCD to Non-privileged State
 * |        |          |Write 1 to set LCD to non-privileged state.
 * |        |          |0 = LCD is a privileged module (default).
 * |        |          |1 = LCD is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[29]    |TAMPER    |Set TAMPER to Non-privileged State
 * |        |          |Write 1 to set TAMPER to non-privileged state.
 * |        |          |0 = TAMPER is a privileged module (default).
 * |        |          |1 = TAMPER is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::PNPSET6
 * Offset: 0x418  Peripheral Non-privileged Attribution Set Register6 (0x400C_0000~0x400D_FFFF)
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3]     |PSIO      |Set PSIO to Non-privileged State
 * |        |          |Write 1 to set PSIO to non-privileged state.
 * |        |          |0 = PSIO is a privileged module (default).
 * |        |          |1 = PSIO is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * |[16]    |USCI0     |Set USCI0 to Non-privileged State
 * |        |          |Write 1 to set USCI0 to non-privileged state.
 * |        |          |0 = USCI0 is a privileged module (default).
 * |        |          |1 = USCI0 is a non-privileged module.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::IONPSET
 * Offset: 0x420  I/O Non-privileged Attribution Set Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |PA        |Set GPIO Port a to Non-privileged State
 * |        |          |0 = GPIO port A is privileged (default).
 * |        |          |1 = GPIO port A is non-privileged.
 * |[1]     |PB        |Set GPIO Port B to Non-privileged State
 * |        |          |0 = GPIO port B is privileged (default).
 * |        |          |1 = GPIO port B is non-privileged.
 * |[2]     |PC        |Set GPIO Port C to Non-privileged State
 * |        |          |0 = GPIO port C is privileged (default).
 * |        |          |1 = GPIO port C is non-privileged.
 * |[3]     |PD        |Set GPIO Port D to Non-privileged State
 * |        |          |0 = GPIO port D is privileged (default).
 * |        |          |1 = GPIO port D is non-privileged.
 * |[4]     |PE        |Set GPIO Port E to Non-privileged State
 * |        |          |0 = GPIO port E is privileged (default).
 * |        |          |1 = GPIO port E is non-privileged.
 * |[5]     |PF        |Set GPIO Port F to Non-privileged State
 * |        |          |0 = GPIO port F is privileged (default).
 * |        |          |1 = GPIO port F is non-privileged.
 * |[6]     |PG        |Set GPIO Port G to Non-privileged State
 * |        |          |0 = GPIO port G is privileged (default).
 * |        |          |1 = GPIO port G is non-privileged.
 * |[7]     |PH        |Set GPIO Port H to Non-privileged State
 * |        |          |0 = GPIO port H is privileged (default).
 * |        |          |1 = GPIO port H is non-privileged.
 * @var SCU_T::SRAMNPSET0
 * Offset: 0x424  SRAM Non-privileged Attribution Set Register 0
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |SECn      |Set SRAM Section n to Non-privileged State
 * |        |          |Write 1 to set SRAM section n to non-privileged state.
 * |        |          |0 = SRAM Section n is privileged (default).
 * |        |          |1 = SRAM Section n is non-privileged.
 * |        |          |For bit 0 to bit 15, it configures the size per section is 8 Kbytes, ranging from 0x2000_0000 to 0x2000_0000 +16 * 0x2000-1.
 * |        |          |For bit 16 to bit 31, it configures the size per section is 16 Kbytes, ranging from 0x2002_0000 to 0x2002_0000 +16 * 0x4000-1.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::SRAMNPSET1
 * Offset: 0x428  SRAM Non-privileged Attribution Set Register 1
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[3:0]   |SECn      |Set SRAM Section n to Non-privileged State
 * |        |          |Write 1 to set SRAM section n to non-privileged state.
 * |        |          |0 = SRAM Section n is privileged (default).
 * |        |          |1 = SRAM Section n is non-privileged.
 * |        |          |For bit0 to bit3, it configures the size per section is 32 Kbytes, ranging from 0x2006_0000 to 0x2006_0000 + 4 * 0x8000-1.
 * |        |          |Note: This bit is write-protected by SCU_SCWP.
 * @var SCU_T::MEMNPSET
 * Offset: 0x430  Other Memory Non-privileged Attribution Set Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |FLASH     |Set Flash to Non-privileged State
 * |        |          |Set the privileged state of memory ranging from 0x0000_0000 to 0x1FFF_FFFF.
 * |        |          |0 = Flash is set to privileged (default).
 * |        |          |1 = Flash is set to non-privileged.
 * |[1]     |EXTMEM    |Set External Memory to Non-privileged State
 * |        |          |Set the privileged state of memory ranging from 0x6000_0000 to 0x7FFF_FFFF.
 * |        |          |0 = External Memory is set to privileged (default).
 * |        |          |1 = External Memory is set to non-privileged.
 * @var SCU_T::PVIEN
 * Offset: 0x434  Privileged Violation Interrupt Enable Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |FLASHIEN  |FLASH Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of FLASH Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of FLASH Enabled.
 * |[1]     |SRAM0IEN  |SRAM0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SRAM0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SRAM0 Enabled.
 * |[2]     |SRAM1IEN  |SRAM1 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SRAM1 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SRAM1 Enabled.
 * |[3]     |SRAM2IEN  |SRAM2 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SRAM2 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SRAM2 Enabled.
 * |[4]     |APB0IEN   |APB0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of APB0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of APB0 Enabled.
 * |[5]     |APB1IEN   |APB1 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of APB1 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of APB1 Enabled.
 * |[6]     |EBIIEN    |EBI Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of EBI Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of EBI Enabled.
 * |[7]     |SYSIEN    |SYS Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SYS Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SYS Enabled.
 * |[8]     |GPIOIEN   |GPIO Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of GPIO Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of GPIO Enabled.
 * |[9]     |FMCIEN    |FMC Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of FMC Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of FMC Enabled.
 * |[10]    |PDMA0IEN  |PDMA0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of PDMA0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of PDMA0 Enabled.
 * |[11]    |PDMA1IEN  |PDMA1 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of PDMA1 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of PDMA1 Enabled.
 * |[12]    |HSUSBHIEN |HSUSBH Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of HSUSBH Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of HSUSBH Enabled.
 * |[13]    |HSUSBDIEN |HSUSBD Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of HSUSBD Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of HSUSBD Enabled.
 * |[14]    |SDH0IEN   |SDH0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SDH0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SDH0 Enabled.
 * |[15]    |EMAC0IEN  |EMAC0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of EMAC0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of EMAC0 Enabled.
 * |[16]    |CRCIEN    |CRC Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of CRC Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of CRC Enabled.
 * |[17]    |CACHEIEN  |CACHE Controller Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of Cache Controller Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of Cache Controller Enabled.
 * |[18]    |CANFD0IEN |CANFD0 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of CANFD0 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of CANFD0 Enabled.
 * |[19]    |CANFD1IEN |CANFD1 Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of CANFD1 Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of CANFD1 Enabled.
 * |[20]    |PQCIEN    |PQC Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of PQC Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of PQC Enabled.
 * |[21]    |CRYPTOIEN |CRYPTO Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of CRYPTO Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of CRYPTO Enabled.
 * |[22]    |SCUIEN    |SCU Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of SCU Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of SCU Enabled.
 * |[23]    |KSIEN     |KS Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of KS Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of KS Enabled.
 * |[24]    |KDFIEN    |KDF Privileged Violation Interrupt Enable Bit
 * |        |          |0 = Interrupt triggered from privileged violation of KDF Disabled.
 * |        |          |1 = Interrupt triggered from privileged violation of KDF Enabled.
 * @var SCU_T::PVINTSTS
 * Offset: 0x438  Privileged Violation Interrupt Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |FLASHIF   |FLASH Privileged Violation Interrupt Status
 * |        |          |0 = No FLASH violation interrupt event.
 * |        |          |1 = There is at least a FLASH violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[1]     |SRAM0IF   |SRAM0 Privileged Violation Interrupt Status
 * |        |          |0 = No SRAM0 violation interrupt event.
 * |        |          |1 = There is at least a SRAM0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[2]     |SRAM1IF   |SRAM1 Privileged Violation Interrupt Status
 * |        |          |0 = No SRAM1 violation interrupt event.
 * |        |          |1 = There is at least a SRAM1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[3]     |SRAM2IF   |SRAM2 Privileged Violation Interrupt Status
 * |        |          |0 = No SRAM2 violation interrupt event.
 * |        |          |1 = There is at least a SRAM2 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[4]     |APB0IF    |APB0 Privileged Violation Interrupt Status
 * |        |          |0 = No APB0 violation interrupt event.
 * |        |          |1 = There is at least a APB0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[5]     |APB1IF    |APB1 Privileged Violation Interrupt Status
 * |        |          |0 = No APB1 violation interrupt event.
 * |        |          |1 = There is at least a APB1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[6]     |EBIIF     |EBI Privileged Violation Interrupt Status
 * |        |          |0 = No EBI violation interrupt event.
 * |        |          |1 = There is at least EBI violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[7]     |SYSIF     |SYS Privileged Violation Interrupt Status
 * |        |          |0 = No SYS violation interrupt event.
 * |        |          |1 = There is at least SYS violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[8]     |GPIOIF    |GPIO Privileged Violation Interrupt Status
 * |        |          |0 = No GPIO violation interrupt event.
 * |        |          |1 = There is at least a GPIO violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[9]     |FMCIF     |FMC Privileged Violation Interrupt Status
 * |        |          |0 = No FMC violation interrupt event.
 * |        |          |1 = There is at least FMC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[10]    |PDMA0IF   |PDMA0 Privileged Violation Interrupt Status
 * |        |          |0 = No PDMA0 violation interrupt event.
 * |        |          |1 = There is at least a PDMA0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[11]    |PDMA1IF   |PDMA1 Privileged Violation Interrupt Status
 * |        |          |0 = No PDMA1 violation interrupt event.
 * |        |          |1 = There is at least a PDMA1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[12]    |HSUSBHIF  |HSUSBH Privileged Violation Interrupt Status
 * |        |          |0 = No HSUSBH violation interrupt event.
 * |        |          |1 = There is at least a HSUSBH violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[13]    |HSUSBDIF  |HSUSBD Privileged Violation Interrupt Status
 * |        |          |0 = No HSUSBD violation interrupt event.
 * |        |          |1 = There is at least a HSUSBD violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[14]    |SDH0IF    |SDH0 Privileged Violation Interrupt Status
 * |        |          |0 = No SDH0 violation interrupt event.
 * |        |          |1 = There is at least a SDH0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[15]    |EMAC0IF   |EMAC0 Privileged Violation Interrupt Status
 * |        |          |0 = No EMAC0 violation interrupt event.
 * |        |          |1 = There is at least a EMAC0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[16]    |CRCIF     |CRC Privileged Violation Interrupt Status
 * |        |          |0 = No CRC violation interrupt event.
 * |        |          |1 = There is at least CRC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[17]    |CACHEIF   |CACHE Controller Privileged Violation Interrupt Status
 * |        |          |0 = No Cache Controller violation interrupt event.
 * |        |          |1 = There is at least a Cache Controller violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[18]    |CANFD0IF  |CANFD0 Privileged Violation Interrupt Status
 * |        |          |0 = No CANFD0 violation interrupt event.
 * |        |          |1 = There is at least a CANFD0 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[19]    |CANFD1IF  |CANFD1 Privileged Violation Interrupt Status
 * |        |          |0 = No CANFD1 violation interrupt event.
 * |        |          |1 = There is at least a CANFD1 violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[20]    |PQCIF     |PQC Privileged Violation Interrupt Status
 * |        |          |0 = No PQC violation interrupt event.
 * |        |          |1 = There is at least a PQC violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[21]    |CRYPTOIF  |CRYPTO Privileged Violation Interrupt Status
 * |        |          |0 = No CRYPTO violation interrupt event.
 * |        |          |1 = There is at least a CRYPTO violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[22]    |SCUIF     |SCU Privileged Violation Interrupt Status
 * |        |          |0 = No SCU violation interrupt event.
 * |        |          |1 = There is at least a SCU violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[23]    |KSIF      |KSIF Privileged Violation Interrupt Status
 * |        |          |0 = No KS violation interrupt event.
 * |        |          |1 = There is at least a KS violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * |[24]    |KDFIF     |KDF Privileged Violation Interrupt Status
 * |        |          |0 = No KDF violation interrupt event.
 * |        |          |1 = There is at least a KDF violation interrupt event.
 * |        |          |Note: Write 1 to clear the interrupt flag.
 * @var SCU_T::VERSION
 * Offset: 0xFFC  SCU RTL Design Version Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |MINOR     |SCU RTL Design Minor Version
 * |        |          |Minor version number is dependent on ECO version control.
 * |[23:16] |SUB       |SCU RTL Design Sub Version Number
 * |        |          |Major version number is correlated to product line.
 * |[31:24] |MAJOR     |SCU RTL Design Major Version Number
 * |        |          |Major version number is correlated to product line.
 */
    union {
        __IO uint32_t PNSSET[7];
        struct {
            __IO uint32_t PNSSET0;               /*!< [0x0000] Peripheral Non-secure Attribution Set Register0 (0x4000_0000~0x4001_FFFF) */
            __IO uint32_t PNSSET1;               /*!< [0x0004] Peripheral Non-secure Attribution Set Register1 (0x4002_0000~0x4003_FFFF) */
            __IO uint32_t PNSSET2;               /*!< [0x0008] Peripheral Non-secure Attribution Set Register2 (0x4004_0000~0x4005_FFFF) */
            __IO uint32_t PNSSET3;               /*!< [0x000c] Peripheral Non-secure Attribution Set Register3 (0x4006_0000~0x4007_FFFF) */
            __IO uint32_t PNSSET4;               /*!< [0x0010] Peripheral Non-secure Attribution Set Register4 (0x4008_0000~0x4009_FFFF) */
            __IO uint32_t PNSSET5;               /*!< [0x0014] Peripheral Non-secure Attribution Set Register5 (0x400A_0000~0x400B_FFFF) */
            __IO uint32_t PNSSET6;               /*!< [0x0018] Peripheral Non-secure Attribution Set Register6 (0x400C_0000~0x400D_FFFF) */
        };
    };
    __I  uint32_t RESERVE0[1];
    __IO uint32_t SRAMNSSET0;            /*!< [0x0020] SRAM Non-secure Attribution Set Register 0                       */
    __IO uint32_t SRAMNSSET1;            /*!< [0x0024] SRAM Non-secure Attribution Set Register 1                       */
    __I  uint32_t RESERVE1[1];
    __I  uint32_t FNSADDR;               /*!< [0x002c] Flash Non-secure Boundary Address Register                       */
    __IO uint32_t SVIEN;                 /*!< [0x0030] Security Violation Interrupt Enable Register                     */
    __IO uint32_t SVINTSTS;              /*!< [0x0034] Security Violation Interrupt Status Register                     */
    __I  uint32_t RESERVE2[2];
    __I  uint32_t FLASHVSRC;             /*!< [0x0040] FLASH Security Policy Violation Source                           */
    __I  uint32_t FLASHVA;               /*!< [0x0044] FLASH Violation Address                                          */
    __I  uint32_t SRAM0VSRC;             /*!< [0x0048] SRAM0 Security Policy Violation Source                           */
    __I  uint32_t SRAM0VA;               /*!< [0x004c] SRAM0 Violation Address                                          */
    __I  uint32_t SRAM1VSRC;             /*!< [0x0050] SRAM1 Security Policy Violation Source                           */
    __I  uint32_t SRAM1VA;               /*!< [0x0054] SRAM1 Violation Address                                          */
    __I  uint32_t SRAM2VSRC;             /*!< [0x0058] SRAM2 Security Policy Violation Source                           */
    __I  uint32_t SRAM2VA;               /*!< [0x005c] SRAM2 Violation Address                                          */
    __I  uint32_t APB0VSRC;              /*!< [0x0060] APB0 Security Policy Violation Source                            */
    __I  uint32_t APB0VA;                /*!< [0x0064] APB0 Violation Address                                           */
    __I  uint32_t APB1VSRC;              /*!< [0x0068] APB1 Security Policy Violation Source                            */
    __I  uint32_t APB1VA;                /*!< [0x006c] APB1 Violation Address                                           */
    __I  uint32_t EBIVSRC;               /*!< [0x0070] EBI Security Policy Violation Source                             */
    __I  uint32_t EBIVA;                 /*!< [0x0074] EBI Violation Address                                            */
    __I  uint32_t SYSVSRC;               /*!< [0x0078] SYS Security Policy Violation Source                             */
    __I  uint32_t SYSVA;                 /*!< [0x007c] SYS Violation Address                                            */
    __I  uint32_t GPIOVSRC;              /*!< [0x0080] GPIO Security Policy Violation Source                            */
    __I  uint32_t GPIOVA;                /*!< [0x0084] GPIO Violation Address                                           */
    __I  uint32_t FMCVSRC;               /*!< [0x0088] FMC Security Policy Violation Source                             */
    __I  uint32_t FMCVA;                 /*!< [0x008c] FMC Violation Address                                            */
    __I  uint32_t PDMA0VSRC;             /*!< [0x0090] PDMA0 Security Policy Violation Source                           */
    __I  uint32_t PDMA0VA;               /*!< [0x0094] PDMA0 Violation Address                                          */
    __I  uint32_t PDMA1VSRC;             /*!< [0x0098] PDMA1 Security Policy Violation Source                           */
    __I  uint32_t PDMA1VA;               /*!< [0x009c] PDMA1 Violation Address                                          */
    __I  uint32_t HSUSBHVSRC;            /*!< [0x00a0] HSUSBH Security Policy Violation Source                          */
    __I  uint32_t HSUSBHVA;              /*!< [0x00a4] HSUSBH Violation Address                                         */
    __I  uint32_t HSUSBDVSRC;            /*!< [0x00a8] HSUSBD Security Policy Violation Source                          */
    __I  uint32_t HSUSBDVA;              /*!< [0x00ac] HSUSBD Violation Address                                         */
    __I  uint32_t SDH0VSRC;              /*!< [0x00b0] SDH0 Security Policy Violation Source                            */
    __I  uint32_t SDH0VA;                /*!< [0x00b4] SDH0 Violation Address                                           */
    __I  uint32_t EMAC0VSRC;             /*!< [0x00b8] EMAC0 Security Policy Violation Source                           */
    __I  uint32_t EMAC0VA;               /*!< [0x00bc] EMAC0 Violation Address                                          */
    __I  uint32_t CRCVSRC;               /*!< [0x00c0] CRC Security Policy Violation Source                             */
    __I  uint32_t CRCVA;                 /*!< [0x00c4] CRC Violation Address                                            */
    __I  uint32_t CACHEVSRC;             /*!< [0x00c8] CACHE Controller Security Policy Violation Source                */
    __I  uint32_t CACHEVA;               /*!< [0x00cc] CACHE Controller Violation Address                               */
    __I  uint32_t CANFD0VSRC;            /*!< [0x00d0] CANFD0 Security Policy Violation Source                          */
    __I  uint32_t CANFD0VA;              /*!< [0x00d4] CANFD0 Violation Address                                         */
    __I  uint32_t CANFD1VSRC;            /*!< [0x00d8] CANFD1 Security Policy Violation Source                          */
    __I  uint32_t CANFD1VA;              /*!< [0x00dc] CANFD1 Violation Address                                         */
    __I  uint32_t PQCVSRC;               /*!< [0x00e0] PQC Security Policy Violation Source                             */
    __I  uint32_t PQCVA;                 /*!< [0x00e4] PQC Violation Address                                            */
    __I  uint32_t CRYPTOVSRC;            /*!< [0x00e8] CRYPTO Security Policy Violation Source                          */
    __I  uint32_t CRYPTOVA;              /*!< [0x00ec] CRYPTO Violation Address                                         */
    __I  uint32_t SCUVSRC;               /*!< [0x00f0] SCU Security Policy Violation Source                             */
    __I  uint32_t SCUVA;                 /*!< [0x00f4] SCU Violation Address                                            */
    __I  uint32_t KSVSRC;                /*!< [0x00f8] KS Security Policy Violation Source                              */
    __I  uint32_t KSVA;                  /*!< [0x00fc] KS Violation Address                                             */
    __I  uint32_t KDFVSRC;               /*!< [0x0100] KDF Security Policy Violation Source                             */
    __I  uint32_t KDFVA;                 /*!< [0x0104] KDF Violation Address                                            */
    __IO uint32_t SINFAEN;               /*!< [0x0108] Shared Information Access Enable Register                        */
    __I  uint32_t RESERVE3[10];
    __IO uint32_t SCWP;                  /*!< [0x0134] Security Configuration Write Protect Register                    */
    __I  uint32_t RESERVE4[1];
    __IO uint32_t EINTNS;                /*!< [0x013c] EINT Non-secure Attribution Set Register                         */
    union {
        __IO uint32_t IONSSET[8];
        struct {
            __IO uint32_t IONSSET0;              /*!< [0x0140] I/O Non-secure Attribution Set Register0                         */
            __IO uint32_t IONSSET1;              /*!< [0x0144] I/O Non-secure Attribution Set Register1                         */
            __IO uint32_t IONSSET2;              /*!< [0x0148] I/O Non-secure Attribution Set Register2                         */
            __IO uint32_t IONSSET3;              /*!< [0x014c] I/O Non-secure Attribution Set Register3                         */
            __IO uint32_t IONSSET4;              /*!< [0x0150] I/O Non-secure Attribution Set Register4                         */
            __IO uint32_t IONSSET5;              /*!< [0x0154] I/O Non-secure Attribution Set Register5                         */
            __IO uint32_t IONSSET6;              /*!< [0x0158] I/O Non-secure Attribution Set Register6                         */
            __IO uint32_t IONSSET7;              /*!< [0x015c] I/O Non-secure Attribution Set Register7                         */
        };
    };
    __I  uint32_t RESERVE5[40];
    __IO uint32_t NSMCTL;                /*!< [0x0200] Non-secure State Monitor Control Register                        */
    __IO uint32_t NSMLOAD;               /*!< [0x0204] Non-secure State Monitor Reload Value Register                   */
    __IO uint32_t NSMVAL;                /*!< [0x0208] Non-secure State Monitor Counter Value Register                  */
    __IO uint32_t NSMSTS;                /*!< [0x020c] Non-secure State Monitor Status Register                         */
    __I  uint32_t RESERVE6[60];
    __IO uint32_t BBE;                   /*!< [0x0300] Block Bus Error Register                                         */
    __IO uint32_t IDAUANS;               /*!< [0x0304] IDAU All Non-secure Set Register                                 */
    __I  uint32_t RESERVE7[62];
    union {
        __IO uint32_t PNPSET[7];
        struct {
            __IO uint32_t PNPSET0;               /*!< [0x0400] Peripheral Non-privileged Attribution Set Register0 (0x4000_0000~0x4001_FFFF) */
            __IO uint32_t PNPSET1;               /*!< [0x0404] Peripheral Non-privileged Attribution Set Register1 (0x4002_0000~0x4003_FFFF) */
            __IO uint32_t PNPSET2;               /*!< [0x0408] Peripheral Non-privileged Attribution Set Register2 (0x4004_0000~0x4005_FFFF) */
            __IO uint32_t PNPSET3;               /*!< [0x040c] Peripheral Non-privileged Attribution Set Register3 (0x4006_0000~0x4007_FFFF) */
            __IO uint32_t PNPSET4;               /*!< [0x0410] Peripheral Non-privileged Attribution Set Register4 (0x4008_0000~0x4009_FFFF) */
            __IO uint32_t PNPSET5;               /*!< [0x0414] Peripheral Non-privileged Attribution Set Register5 (0x400A_0000~0x400B_FFFF) */
            __IO uint32_t PNPSET6;               /*!< [0x0418] Peripheral Non-privileged Attribution Set Register6 (0x400C_0000~0x400D_FFFF) */
        };
    };
    __I  uint32_t RESERVE8[1];
    __IO uint32_t IONPSET;               /*!< [0x0420] I/O Non-privileged Attribution Set Register                      */
    __IO uint32_t SRAMNPSET0;            /*!< [0x0424] SRAM Non-privileged Attribution Set Register 0                   */
    __IO uint32_t SRAMNPSET1;            /*!< [0x0428] SRAM Non-privileged Attribution Set Register 1                   */
    __I  uint32_t RESERVE9[1];
    __IO uint32_t MEMNPSET;              /*!< [0x0430] Other Memory Non-privileged Attribution Set Register             */
    __IO uint32_t PVIEN;                 /*!< [0x0434] Privileged Violation Interrupt Enable Register                   */
    __IO uint32_t PVINTSTS;              /*!< [0x0438] Privileged Violation Interrupt Status Register                   */
    __I  uint32_t RESERVE10[752];
    __I  uint32_t VERSION;               /*!< [0x0ffc] SCU RTL Design Version Register                                  */

} SCU_T;

/**
    @addtogroup SCU_CONST SCU Bit Field Definition
    Constant Definitions for SCU Controller
@{ */

#define SCU_PNSSET0_PDMA0_Pos            (8)                                               /*!< SCU_T::PNSSET0: PDMA0 Position         */
#define SCU_PNSSET0_PDMA0_Msk            (0x1ul << SCU_PNSSET0_PDMA0_Pos)                  /*!< SCU_T::PNSSET0: PDMA0 Mask             */

#define SCU_PNSSET0_SDH0_Pos             (13)                                              /*!< SCU_T::PNSSET0: SDH0 Position          */
#define SCU_PNSSET0_SDH0_Msk             (0x1ul << SCU_PNSSET0_SDH0_Pos)                   /*!< SCU_T::PNSSET0: SDH0 Mask              */

#define SCU_PNSSET0_EMAC_Pos             (18)                                              /*!< SCU_T::PNSSET0: EMAC Position          */
#define SCU_PNSSET0_EMAC_Msk             (0x1ul << SCU_PNSSET0_EMAC_Pos)                   /*!< SCU_T::PNSSET0: EMAC Mask              */

#define SCU_PNSSET0_PDMA1_Pos            (24)                                              /*!< SCU_T::PNSSET0: PDMA1 Position         */
#define SCU_PNSSET0_PDMA1_Msk            (0x1ul << SCU_PNSSET0_PDMA1_Pos)                  /*!< SCU_T::PNSSET0: PDMA1 Mask             */

#define SCU_PNSSET0_HSUSBD_Pos           (25)                                              /*!< SCU_T::PNSSET0: HSUSBD Position        */
#define SCU_PNSSET0_HSUSBD_Msk           (0x1ul << SCU_PNSSET0_HSUSBD_Pos)                 /*!< SCU_T::PNSSET0: HSUSBD Mask            */

#define SCU_PNSSET0_HSUSBH_Pos           (26)                                              /*!< SCU_T::PNSSET0: HSUSBH Position        */
#define SCU_PNSSET0_HSUSBH_Msk           (0x1ul << SCU_PNSSET0_HSUSBH_Pos)                 /*!< SCU_T::PNSSET0: HSUSBH Mask            */

#define SCU_PNSSET0_CRC_Pos              (28)                                              /*!< SCU_T::PNSSET0: CRC Position           */
#define SCU_PNSSET0_CRC_Msk              (0x1ul << SCU_PNSSET0_CRC_Pos)                    /*!< SCU_T::PNSSET0: CRC Mask               */

#define SCU_PNSSET0_CACHE_Pos            (29)                                              /*!< SCU_T::PNSSET0: CACHE Position         */
#define SCU_PNSSET0_CACHE_Msk            (0x1ul << SCU_PNSSET0_CACHE_Pos)                  /*!< SCU_T::PNSSET0: CACHE Mask             */

#define SCU_PNSSET1_CANFD0_Pos           (0)                                               /*!< SCU_T::PNSSET1: CANFD0 Position        */
#define SCU_PNSSET1_CANFD0_Msk           (0x1ul << SCU_PNSSET1_CANFD0_Pos)                 /*!< SCU_T::PNSSET1: CANFD0 Mask            */

#define SCU_PNSSET1_CANFD1_Pos           (4)                                               /*!< SCU_T::PNSSET1: CANFD1 Position        */
#define SCU_PNSSET1_CANFD1_Msk           (0x1ul << SCU_PNSSET1_CANFD1_Pos)                 /*!< SCU_T::PNSSET1: CANFD1 Mask            */

#define SCU_PNSSET1_PQC_Pos              (11)                                              /*!< SCU_T::PNSSET1: PQC Position           */
#define SCU_PNSSET1_PQC_Msk              (0x1ul << SCU_PNSSET1_PQC_Pos)                    /*!< SCU_T::PNSSET1: PQC Mask               */

#define SCU_PNSSET1_CRYPTO_Pos           (12)                                              /*!< SCU_T::PNSSET1: CRYPTO Position        */
#define SCU_PNSSET1_CRYPTO_Msk           (0x1ul << SCU_PNSSET1_CRYPTO_Pos)                 /*!< SCU_T::PNSSET1: CRYPTO Mask            */

#define SCU_PNSSET1_KDF_Pos              (14)                                              /*!< SCU_T::PNSSET1: KDF Position           */
#define SCU_PNSSET1_KDF_Msk              (0x1ul << SCU_PNSSET1_KDF_Pos)                    /*!< SCU_T::PNSSET1: KDF Mask               */

#define SCU_PNSSET1_EBI_Pos              (16)                                              /*!< SCU_T::PNSSET1: EBI Position           */
#define SCU_PNSSET1_EBI_Msk              (0x1ul << SCU_PNSSET1_EBI_Pos)                    /*!< SCU_T::PNSSET1: EBI Mask               */

#define SCU_PNSSET2_RTC_Pos              (1)                                               /*!< SCU_T::PNSSET2: RTC Position           */
#define SCU_PNSSET2_RTC_Msk              (0x1ul << SCU_PNSSET2_RTC_Pos)                    /*!< SCU_T::PNSSET2: RTC Mask               */

#define SCU_PNSSET2_WDT1_Pos             (2)                                               /*!< SCU_T::PNSSET2: WDT1 Position          */
#define SCU_PNSSET2_WDT1_Msk             (0x1ul << SCU_PNSSET2_WDT1_Pos)                   /*!< SCU_T::PNSSET2: WDT1 Mask              */

#define SCU_PNSSET2_EADC0_Pos            (3)                                               /*!< SCU_T::PNSSET2: EADC0 Position         */
#define SCU_PNSSET2_EADC0_Msk            (0x1ul << SCU_PNSSET2_EADC0_Pos)                  /*!< SCU_T::PNSSET2: EADC0 Mask             */

#define SCU_PNSSET2_ACMP01_Pos           (5)                                               /*!< SCU_T::PNSSET2: ACMP01 Position        */
#define SCU_PNSSET2_ACMP01_Msk           (0x1ul << SCU_PNSSET2_ACMP01_Pos)                 /*!< SCU_T::PNSSET2: ACMP01 Mask            */

#define SCU_PNSSET2_DAC_Pos              (7)                                               /*!< SCU_T::PNSSET2: DAC Position           */
#define SCU_PNSSET2_DAC_Msk              (0x1ul << SCU_PNSSET2_DAC_Pos)                    /*!< SCU_T::PNSSET2: DAC Mask               */

#define SCU_PNSSET2_HSOTG_Pos            (15)                                              /*!< SCU_T::PNSSET2: HSOTG Position         */
#define SCU_PNSSET2_HSOTG_Msk            (0x1ul << SCU_PNSSET2_HSOTG_Pos)                  /*!< SCU_T::PNSSET2: HSOTG Mask             */

#define SCU_PNSSET2_TIMER01_Pos          (16)                                              /*!< SCU_T::PNSSET2: TIMER01 Position       */
#define SCU_PNSSET2_TIMER01_Msk          (0x1ul << SCU_PNSSET2_TIMER01_Pos)                /*!< SCU_T::PNSSET2: TIMER01 Mask           */

#define SCU_PNSSET2_TIMER23_Pos          (17)                                              /*!< SCU_T::PNSSET2: TIMER23 Position       */
#define SCU_PNSSET2_TIMER23_Msk          (0x1ul << SCU_PNSSET2_TIMER23_Pos)                /*!< SCU_T::PNSSET2: TIMER23 Mask           */

#define SCU_PNSSET2_EPWM0_Pos            (24)                                              /*!< SCU_T::PNSSET2: EPWM0 Position         */
#define SCU_PNSSET2_EPWM0_Msk            (0x1ul << SCU_PNSSET2_EPWM0_Pos)                  /*!< SCU_T::PNSSET2: EPWM0 Mask             */

#define SCU_PNSSET2_EPWM1_Pos            (25)                                              /*!< SCU_T::PNSSET2: EPWM1 Position         */
#define SCU_PNSSET2_EPWM1_Msk            (0x1ul << SCU_PNSSET2_EPWM1_Pos)                  /*!< SCU_T::PNSSET2: EPWM1 Mask             */

#define SCU_PNSSET2_BPWM0_Pos            (26)                                              /*!< SCU_T::PNSSET2: BPWM0 Position         */
#define SCU_PNSSET2_BPWM0_Msk            (0x1ul << SCU_PNSSET2_BPWM0_Pos)                  /*!< SCU_T::PNSSET2: BPWM0 Mask             */

#define SCU_PNSSET3_QSPI0_Pos            (0)                                               /*!< SCU_T::PNSSET3: QSPI0 Position         */
#define SCU_PNSSET3_QSPI0_Msk            (0x1ul << SCU_PNSSET3_QSPI0_Pos)                  /*!< SCU_T::PNSSET3: QSPI0 Mask             */

#define SCU_PNSSET3_SPI0_Pos             (1)                                               /*!< SCU_T::PNSSET3: SPI0 Position          */
#define SCU_PNSSET3_SPI0_Msk             (0x1ul << SCU_PNSSET3_SPI0_Pos)                   /*!< SCU_T::PNSSET3: SPI0 Mask              */

#define SCU_PNSSET3_SPI1_Pos             (2)                                               /*!< SCU_T::PNSSET3: SPI1 Position          */
#define SCU_PNSSET3_SPI1_Msk             (0x1ul << SCU_PNSSET3_SPI1_Pos)                   /*!< SCU_T::PNSSET3: SPI1 Mask              */

#define SCU_PNSSET3_SPI2_Pos             (3)                                               /*!< SCU_T::PNSSET3: SPI2 Position          */
#define SCU_PNSSET3_SPI2_Msk             (0x1ul << SCU_PNSSET3_SPI2_Pos)                   /*!< SCU_T::PNSSET3: SPI2 Mask              */

#define SCU_PNSSET3_QSPI1_Pos            (9)                                               /*!< SCU_T::PNSSET3: QSPI1 Position         */
#define SCU_PNSSET3_QSPI1_Msk            (0x1ul << SCU_PNSSET3_QSPI1_Pos)                  /*!< SCU_T::PNSSET3: QSPI1 Mask             */

#define SCU_PNSSET3_UART0_Pos            (16)                                              /*!< SCU_T::PNSSET3: UART0 Position         */
#define SCU_PNSSET3_UART0_Msk            (0x1ul << SCU_PNSSET3_UART0_Pos)                  /*!< SCU_T::PNSSET3: UART0 Mask             */

#define SCU_PNSSET3_UART1_Pos            (17)                                              /*!< SCU_T::PNSSET3: UART1 Position         */
#define SCU_PNSSET3_UART1_Msk            (0x1ul << SCU_PNSSET3_UART1_Pos)                  /*!< SCU_T::PNSSET3: UART1 Mask             */

#define SCU_PNSSET3_UART2_Pos            (18)                                              /*!< SCU_T::PNSSET3: UART2 Position         */
#define SCU_PNSSET3_UART2_Msk            (0x1ul << SCU_PNSSET3_UART2_Pos)                  /*!< SCU_T::PNSSET3: UART2 Mask             */

#define SCU_PNSSET3_UART3_Pos            (19)                                              /*!< SCU_T::PNSSET3: UART3 Position         */
#define SCU_PNSSET3_UART3_Msk            (0x1ul << SCU_PNSSET3_UART3_Pos)                  /*!< SCU_T::PNSSET3: UART3 Mask             */

#define SCU_PNSSET3_UART4_Pos            (20)                                              /*!< SCU_T::PNSSET3: UART4 Position         */
#define SCU_PNSSET3_UART4_Msk            (0x1ul << SCU_PNSSET3_UART4_Pos)                  /*!< SCU_T::PNSSET3: UART4 Mask             */

#define SCU_PNSSET4_I2C0_Pos             (0)                                               /*!< SCU_T::PNSSET4: I2C0 Position          */
#define SCU_PNSSET4_I2C0_Msk             (0x1ul << SCU_PNSSET4_I2C0_Pos)                   /*!< SCU_T::PNSSET4: I2C0 Mask              */

#define SCU_PNSSET4_I2C1_Pos             (1)                                               /*!< SCU_T::PNSSET4: I2C1 Position          */
#define SCU_PNSSET4_I2C1_Msk             (0x1ul << SCU_PNSSET4_I2C1_Pos)                   /*!< SCU_T::PNSSET4: I2C1 Mask              */

#define SCU_PNSSET4_I3C0_Pos             (6)                                               /*!< SCU_T::PNSSET4: I3C0 Position          */
#define SCU_PNSSET4_I3C0_Msk             (0x1ul << SCU_PNSSET4_I3C0_Pos)                   /*!< SCU_T::PNSSET4: I3C0 Mask              */

#define SCU_PNSSET4_I3C1_Pos             (7)                                               /*!< SCU_T::PNSSET4: I3C1 Position          */
#define SCU_PNSSET4_I3C1_Msk             (0x1ul << SCU_PNSSET4_I3C1_Pos)                   /*!< SCU_T::PNSSET4: I3C1 Mask              */

#define SCU_PNSSET4_LLSI0_Pos            (8)                                               /*!< SCU_T::PNSSET4: LLSI0 Position         */
#define SCU_PNSSET4_LLSI0_Msk            (0x1ul << SCU_PNSSET4_LLSI0_Pos)                  /*!< SCU_T::PNSSET4: LLSI0 Mask             */

#define SCU_PNSSET4_LLSI1_Pos            (9)                                               /*!< SCU_T::PNSSET4: LLSI1 Position         */
#define SCU_PNSSET4_LLSI1_Msk            (0x1ul << SCU_PNSSET4_LLSI1_Pos)                  /*!< SCU_T::PNSSET4: LLSI1 Mask             */

#define SCU_PNSSET4_ELLSI0_Pos           (10)                                              /*!< SCU_T::PNSSET4: ELLSI0 Position        */
#define SCU_PNSSET4_ELLSI0_Msk           (0x1ul << SCU_PNSSET4_ELLSI0_Pos)                 /*!< SCU_T::PNSSET4: ELLSI0 Mask            */

#define SCU_PNSSET4_ELLSI1_Pos           (11)                                              /*!< SCU_T::PNSSET4: ELLSI1 Position        */
#define SCU_PNSSET4_ELLSI1_Msk           (0x1ul << SCU_PNSSET4_ELLSI1_Pos)                 /*!< SCU_T::PNSSET4: ELLSI1 Mask            */

#define SCU_PNSSET4_SC_Pos               (16)                                              /*!< SCU_T::PNSSET4: SC Position            */
#define SCU_PNSSET4_SC_Msk               (0x1ul << SCU_PNSSET4_SC_Pos)                     /*!< SCU_T::PNSSET4: SC Mask                */

#define SCU_PNSSET4_WWDT1_Pos            (24)                                              /*!< SCU_T::PNSSET4: WWDT1 Position         */
#define SCU_PNSSET4_WWDT1_Msk            (0x1ul << SCU_PNSSET4_WWDT1_Pos)                  /*!< SCU_T::PNSSET4: WWDT1 Mask             */

#define SCU_PNSSET5_ECAP0_Pos            (20)                                              /*!< SCU_T::PNSSET5: ECAP0 Position         */
#define SCU_PNSSET5_ECAP0_Msk            (0x1ul << SCU_PNSSET5_ECAP0_Pos)                  /*!< SCU_T::PNSSET5: ECAP0 Mask             */

#define SCU_PNSSET5_ECAP1_Pos            (21)                                              /*!< SCU_T::PNSSET5: ECAP1 Position         */
#define SCU_PNSSET5_ECAP1_Msk            (0x1ul << SCU_PNSSET5_ECAP1_Pos)                  /*!< SCU_T::PNSSET5: ECAP1 Mask             */

#define SCU_PNSSET5_TRNG_Pos             (25)                                              /*!< SCU_T::PNSSET5: TRNG Position          */
#define SCU_PNSSET5_TRNG_Msk             (0x1ul << SCU_PNSSET5_TRNG_Pos)                   /*!< SCU_T::PNSSET5: TRNG Mask              */

#define SCU_PNSSET5_LCD_Pos              (27)                                              /*!< SCU_T::PNSSET5: LCD Position           */
#define SCU_PNSSET5_LCD_Msk              (0x1ul << SCU_PNSSET5_LCD_Pos)                    /*!< SCU_T::PNSSET5: LCD Mask               */

#define SCU_PNSSET6_PSIO_Pos             (3)                                               /*!< SCU_T::PNSSET6: PSIO Position          */
#define SCU_PNSSET6_PSIO_Msk             (0x1ul << SCU_PNSSET6_PSIO_Pos)                   /*!< SCU_T::PNSSET6: PSIO Mask              */

#define SCU_PNSSET6_USCI0_Pos            (16)                                              /*!< SCU_T::PNSSET6: USCI0 Position         */
#define SCU_PNSSET6_USCI0_Msk            (0x1ul << SCU_PNSSET6_USCI0_Pos)                  /*!< SCU_T::PNSSET6: USCI0 Mask             */

#define SCU_SRAMNSSET0_SECn_Pos          (0)                                               /*!< SCU_T::SRAMNSSET0: SECn Position       */
#define SCU_SRAMNSSET0_SECn_Msk          (0xfffffffful << SCU_SRAMNSSET0_SECn_Pos)         /*!< SCU_T::SRAMNSSET0: SECn Mask           */

#define SCU_SRAMNSSET1_SECn_Pos          (0)                                               /*!< SCU_T::SRAMNSSET1: SECn Position       */
#define SCU_SRAMNSSET1_SECn_Msk          (0xful << SCU_SRAMNSSET1_SECn_Pos)                /*!< SCU_T::SRAMNSSET1: SECn Mask           */

#define SCU_FNSADDR_FNSADDR_Pos          (0)                                               /*!< SCU_T::FNSADDR: FNSADDR Position       */
#define SCU_FNSADDR_FNSADDR_Msk          (0xfffffffful << SCU_FNSADDR_FNSADDR_Pos)         /*!< SCU_T::FNSADDR: FNSADDR Mask           */

#define SCU_SVIEN_FLASHIEN_Pos           (0)                                               /*!< SCU_T::SVIEN: FLASHIEN Position        */
#define SCU_SVIEN_FLASHIEN_Msk           (0x1ul << SCU_SVIEN_FLASHIEN_Pos)                 /*!< SCU_T::SVIEN: FLASHIEN Mask            */

#define SCU_SVIEN_SRAM0IEN_Pos           (1)                                               /*!< SCU_T::SVIEN: SRAM0IEN Position        */
#define SCU_SVIEN_SRAM0IEN_Msk           (0x1ul << SCU_SVIEN_SRAM0IEN_Pos)                 /*!< SCU_T::SVIEN: SRAM0IEN Mask            */

#define SCU_SVIEN_SRAM1IEN_Pos           (2)                                               /*!< SCU_T::SVIEN: SRAM1IEN Position        */
#define SCU_SVIEN_SRAM1IEN_Msk           (0x1ul << SCU_SVIEN_SRAM1IEN_Pos)                 /*!< SCU_T::SVIEN: SRAM1IEN Mask            */

#define SCU_SVIEN_SRAM2IEN_Pos           (3)                                               /*!< SCU_T::SVIEN: SRAM2IEN Position        */
#define SCU_SVIEN_SRAM2IEN_Msk           (0x1ul << SCU_SVIEN_SRAM2IEN_Pos)                 /*!< SCU_T::SVIEN: SRAM2IEN Mask            */

#define SCU_SVIEN_APB0IEN_Pos            (4)                                               /*!< SCU_T::SVIEN: APB0IEN Position         */
#define SCU_SVIEN_APB0IEN_Msk            (0x1ul << SCU_SVIEN_APB0IEN_Pos)                  /*!< SCU_T::SVIEN: APB0IEN Mask             */

#define SCU_SVIEN_APB1IEN_Pos            (5)                                               /*!< SCU_T::SVIEN: APB1IEN Position         */
#define SCU_SVIEN_APB1IEN_Msk            (0x1ul << SCU_SVIEN_APB1IEN_Pos)                  /*!< SCU_T::SVIEN: APB1IEN Mask             */

#define SCU_SVIEN_EBIIEN_Pos             (6)                                               /*!< SCU_T::SVIEN: EBIIEN Position          */
#define SCU_SVIEN_EBIIEN_Msk             (0x1ul << SCU_SVIEN_EBIIEN_Pos)                   /*!< SCU_T::SVIEN: EBIIEN Mask              */

#define SCU_SVIEN_SYSIEN_Pos             (7)                                               /*!< SCU_T::SVIEN: SYSIEN Position          */
#define SCU_SVIEN_SYSIEN_Msk             (0x1ul << SCU_SVIEN_SYSIEN_Pos)                   /*!< SCU_T::SVIEN: SYSIEN Mask              */

#define SCU_SVIEN_GPIOIEN_Pos            (8)                                               /*!< SCU_T::SVIEN: GPIOIEN Position         */
#define SCU_SVIEN_GPIOIEN_Msk            (0x1ul << SCU_SVIEN_GPIOIEN_Pos)                  /*!< SCU_T::SVIEN: GPIOIEN Mask             */

#define SCU_SVIEN_FMCIEN_Pos             (9)                                               /*!< SCU_T::SVIEN: FMCIEN Position          */
#define SCU_SVIEN_FMCIEN_Msk             (0x1ul << SCU_SVIEN_FMCIEN_Pos)                   /*!< SCU_T::SVIEN: FMCIEN Mask              */

#define SCU_SVIEN_PDMA0IEN_Pos           (10)                                              /*!< SCU_T::SVIEN: PDMA0IEN Position        */
#define SCU_SVIEN_PDMA0IEN_Msk           (0x1ul << SCU_SVIEN_PDMA0IEN_Pos)                 /*!< SCU_T::SVIEN: PDMA0IEN Mask            */

#define SCU_SVIEN_PDMA1IEN_Pos           (11)                                              /*!< SCU_T::SVIEN: PDMA1IEN Position        */
#define SCU_SVIEN_PDMA1IEN_Msk           (0x1ul << SCU_SVIEN_PDMA1IEN_Pos)                 /*!< SCU_T::SVIEN: PDMA1IEN Mask            */

#define SCU_SVIEN_HSUSBHIEN_Pos          (12)                                              /*!< SCU_T::SVIEN: HSUSBHIEN Position       */
#define SCU_SVIEN_HSUSBHIEN_Msk          (0x1ul << SCU_SVIEN_HSUSBHIEN_Pos)                /*!< SCU_T::SVIEN: HSUSBHIEN Mask           */

#define SCU_SVIEN_HSUSBDIEN_Pos          (13)                                              /*!< SCU_T::SVIEN: HSUSBDIEN Position       */
#define SCU_SVIEN_HSUSBDIEN_Msk          (0x1ul << SCU_SVIEN_HSUSBDIEN_Pos)                /*!< SCU_T::SVIEN: HSUSBDIEN Mask           */

#define SCU_SVIEN_SDH0IEN_Pos            (14)                                              /*!< SCU_T::SVIEN: SDH0IEN Position         */
#define SCU_SVIEN_SDH0IEN_Msk            (0x1ul << SCU_SVIEN_SDH0IEN_Pos)                  /*!< SCU_T::SVIEN: SDH0IEN Mask             */

#define SCU_SVIEN_EMAC0IEN_Pos           (15)                                              /*!< SCU_T::SVIEN: EMAC0IEN Position        */
#define SCU_SVIEN_EMAC0IEN_Msk           (0x1ul << SCU_SVIEN_EMAC0IEN_Pos)                 /*!< SCU_T::SVIEN: EMAC0IEN Mask            */

#define SCU_SVIEN_CRCIEN_Pos             (16)                                              /*!< SCU_T::SVIEN: CRCIEN Position          */
#define SCU_SVIEN_CRCIEN_Msk             (0x1ul << SCU_SVIEN_CRCIEN_Pos)                   /*!< SCU_T::SVIEN: CRCIEN Mask              */

#define SCU_SVIEN_CACHEIEN_Pos           (17)                                              /*!< SCU_T::SVIEN: CACHEIEN Position        */
#define SCU_SVIEN_CACHEIEN_Msk           (0x1ul << SCU_SVIEN_CACHEIEN_Pos)                 /*!< SCU_T::SVIEN: CACHEIEN Mask            */

#define SCU_SVIEN_CANFD0IEN_Pos          (18)                                              /*!< SCU_T::SVIEN: CANFD0IEN Position       */
#define SCU_SVIEN_CANFD0IEN_Msk          (0x1ul << SCU_SVIEN_CANFD0IEN_Pos)                /*!< SCU_T::SVIEN: CANFD0IEN Mask           */

#define SCU_SVIEN_CANFD1IEN_Pos          (19)                                              /*!< SCU_T::SVIEN: CANFD1IEN Position       */
#define SCU_SVIEN_CANFD1IEN_Msk          (0x1ul << SCU_SVIEN_CANFD1IEN_Pos)                /*!< SCU_T::SVIEN: CANFD1IEN Mask           */

#define SCU_SVIEN_PQCIEN_Pos             (20)                                              /*!< SCU_T::SVIEN: PQCIEN Position          */
#define SCU_SVIEN_PQCIEN_Msk             (0x1ul << SCU_SVIEN_PQCIEN_Pos)                   /*!< SCU_T::SVIEN: PQCIEN Mask              */

#define SCU_SVIEN_CRYPTOIEN_Pos          (21)                                              /*!< SCU_T::SVIEN: CRYPTOIEN Position       */
#define SCU_SVIEN_CRYPTOIEN_Msk          (0x1ul << SCU_SVIEN_CRYPTOIEN_Pos)                /*!< SCU_T::SVIEN: CRYPTOIEN Mask           */

#define SCU_SVIEN_SCUIEN_Pos             (22)                                              /*!< SCU_T::SVIEN: SCUIEN Position          */
#define SCU_SVIEN_SCUIEN_Msk             (0x1ul << SCU_SVIEN_SCUIEN_Pos)                   /*!< SCU_T::SVIEN: SCUIEN Mask              */

#define SCU_SVIEN_KSIEN_Pos              (23)                                              /*!< SCU_T::SVIEN: KSIEN Position           */
#define SCU_SVIEN_KSIEN_Msk              (0x1ul << SCU_SVIEN_KSIEN_Pos)                    /*!< SCU_T::SVIEN: KSIEN Mask               */

#define SCU_SVIEN_KDFIEN_Pos             (24)                                              /*!< SCU_T::SVIEN: KDFIEN Position          */
#define SCU_SVIEN_KDFIEN_Msk             (0x1ul << SCU_SVIEN_KDFIEN_Pos)                   /*!< SCU_T::SVIEN: KDFIEN Mask              */

#define SCU_SVINTSTS_FLASHIF_Pos         (0)                                               /*!< SCU_T::SVINTSTS: FLASHIF Position      */
#define SCU_SVINTSTS_FLASHIF_Msk         (0x1ul << SCU_SVINTSTS_FLASHIF_Pos)               /*!< SCU_T::SVINTSTS: FLASHIF Mask          */

#define SCU_SVINTSTS_SRAM0IF_Pos         (1)                                               /*!< SCU_T::SVINTSTS: SRAM0IF Position      */
#define SCU_SVINTSTS_SRAM0IF_Msk         (0x1ul << SCU_SVINTSTS_SRAM0IF_Pos)               /*!< SCU_T::SVINTSTS: SRAM0IF Mask          */

#define SCU_SVINTSTS_SRAM1IF_Pos         (2)                                               /*!< SCU_T::SVINTSTS: SRAM1IF Position      */
#define SCU_SVINTSTS_SRAM1IF_Msk         (0x1ul << SCU_SVINTSTS_SRAM1IF_Pos)               /*!< SCU_T::SVINTSTS: SRAM1IF Mask          */

#define SCU_SVINTSTS_SRAM2IF_Pos         (3)                                               /*!< SCU_T::SVINTSTS: SRAM2IF Position      */
#define SCU_SVINTSTS_SRAM2IF_Msk         (0x1ul << SCU_SVINTSTS_SRAM2IF_Pos)               /*!< SCU_T::SVINTSTS: SRAM2IF Mask          */

#define SCU_SVINTSTS_APB0IF_Pos          (4)                                               /*!< SCU_T::SVINTSTS: APB0IF Position       */
#define SCU_SVINTSTS_APB0IF_Msk          (0x1ul << SCU_SVINTSTS_APB0IF_Pos)                /*!< SCU_T::SVINTSTS: APB0IF Mask           */

#define SCU_SVINTSTS_APB1IF_Pos          (5)                                               /*!< SCU_T::SVINTSTS: APB1IF Position       */
#define SCU_SVINTSTS_APB1IF_Msk          (0x1ul << SCU_SVINTSTS_APB1IF_Pos)                /*!< SCU_T::SVINTSTS: APB1IF Mask           */

#define SCU_SVINTSTS_EBIIF_Pos           (6)                                               /*!< SCU_T::SVINTSTS: EBIIF Position        */
#define SCU_SVINTSTS_EBIIF_Msk           (0x1ul << SCU_SVINTSTS_EBIIF_Pos)                 /*!< SCU_T::SVINTSTS: EBIIF Mask            */

#define SCU_SVINTSTS_SYSIF_Pos           (7)                                               /*!< SCU_T::SVINTSTS: SYSIF Position        */
#define SCU_SVINTSTS_SYSIF_Msk           (0x1ul << SCU_SVINTSTS_SYSIF_Pos)                 /*!< SCU_T::SVINTSTS: SYSIF Mask            */

#define SCU_SVINTSTS_GPIOIF_Pos          (8)                                               /*!< SCU_T::SVINTSTS: GPIOIF Position       */
#define SCU_SVINTSTS_GPIOIF_Msk          (0x1ul << SCU_SVINTSTS_GPIOIF_Pos)                /*!< SCU_T::SVINTSTS: GPIOIF Mask           */

#define SCU_SVINTSTS_FMCIF_Pos           (9)                                               /*!< SCU_T::SVINTSTS: FMCIF Position        */
#define SCU_SVINTSTS_FMCIF_Msk           (0x1ul << SCU_SVINTSTS_FMCIF_Pos)                 /*!< SCU_T::SVINTSTS: FMCIF Mask            */

#define SCU_SVINTSTS_PDMA0IF_Pos         (10)                                              /*!< SCU_T::SVINTSTS: PDMA0IF Position      */
#define SCU_SVINTSTS_PDMA0IF_Msk         (0x1ul << SCU_SVINTSTS_PDMA0IF_Pos)               /*!< SCU_T::SVINTSTS: PDMA0IF Mask          */

#define SCU_SVINTSTS_PDMA1IF_Pos         (11)                                              /*!< SCU_T::SVINTSTS: PDMA1IF Position      */
#define SCU_SVINTSTS_PDMA1IF_Msk         (0x1ul << SCU_SVINTSTS_PDMA1IF_Pos)               /*!< SCU_T::SVINTSTS: PDMA1IF Mask          */

#define SCU_SVINTSTS_HSUSBHIF_Pos        (12)                                              /*!< SCU_T::SVINTSTS: HSUSBHIF Position     */
#define SCU_SVINTSTS_HSUSBHIF_Msk        (0x1ul << SCU_SVINTSTS_HSUSBHIF_Pos)              /*!< SCU_T::SVINTSTS: HSUSBHIF Mask         */

#define SCU_SVINTSTS_HSUSBDIF_Pos        (13)                                              /*!< SCU_T::SVINTSTS: HSUSBDIF Position     */
#define SCU_SVINTSTS_HSUSBDIF_Msk        (0x1ul << SCU_SVINTSTS_HSUSBDIF_Pos)              /*!< SCU_T::SVINTSTS: HSUSBDIF Mask         */

#define SCU_SVINTSTS_SDH0IF_Pos          (14)                                              /*!< SCU_T::SVINTSTS: SDH0IF Position       */
#define SCU_SVINTSTS_SDH0IF_Msk          (0x1ul << SCU_SVINTSTS_SDH0IF_Pos)                /*!< SCU_T::SVINTSTS: SDH0IF Mask           */

#define SCU_SVINTSTS_EMAC0IF_Pos         (15)                                              /*!< SCU_T::SVINTSTS: EMAC0IF Position      */
#define SCU_SVINTSTS_EMAC0IF_Msk         (0x1ul << SCU_SVINTSTS_EMAC0IF_Pos)               /*!< SCU_T::SVINTSTS: EMAC0IF Mask          */

#define SCU_SVINTSTS_CRCIF_Pos           (16)                                              /*!< SCU_T::SVINTSTS: CRCIF Position        */
#define SCU_SVINTSTS_CRCIF_Msk           (0x1ul << SCU_SVINTSTS_CRCIF_Pos)                 /*!< SCU_T::SVINTSTS: CRCIF Mask            */

#define SCU_SVINTSTS_CACHEIF_Pos         (17)                                              /*!< SCU_T::SVINTSTS: CACHEIF Position      */
#define SCU_SVINTSTS_CACHEIF_Msk         (0x1ul << SCU_SVINTSTS_CACHEIF_Pos)               /*!< SCU_T::SVINTSTS: CACHEIF Mask          */

#define SCU_SVINTSTS_CANFD0IF_Pos        (18)                                              /*!< SCU_T::SVINTSTS: CANFD0IF Position     */
#define SCU_SVINTSTS_CANFD0IF_Msk        (0x1ul << SCU_SVINTSTS_CANFD0IF_Pos)              /*!< SCU_T::SVINTSTS: CANFD0IF Mask         */

#define SCU_SVINTSTS_CANFD1IF_Pos        (19)                                              /*!< SCU_T::SVINTSTS: CANFD1IF Position     */
#define SCU_SVINTSTS_CANFD1IF_Msk        (0x1ul << SCU_SVINTSTS_CANFD1IF_Pos)              /*!< SCU_T::SVINTSTS: CANFD1IF Mask         */

#define SCU_SVINTSTS_PQCIF_Pos           (20)                                              /*!< SCU_T::SVINTSTS: PQCIF Position        */
#define SCU_SVINTSTS_PQCIF_Msk           (0x1ul << SCU_SVINTSTS_PQCIF_Pos)                 /*!< SCU_T::SVINTSTS: PQCIF Mask            */

#define SCU_SVINTSTS_CRYPTOIF_Pos        (21)                                              /*!< SCU_T::SVINTSTS: CRYPTOIF Position     */
#define SCU_SVINTSTS_CRYPTOIF_Msk        (0x1ul << SCU_SVINTSTS_CRYPTOIF_Pos)              /*!< SCU_T::SVINTSTS: CRYPTOIF Mask         */

#define SCU_SVINTSTS_SCUIF_Pos           (22)                                              /*!< SCU_T::SVINTSTS: SCUIF Position        */
#define SCU_SVINTSTS_SCUIF_Msk           (0x1ul << SCU_SVINTSTS_SCUIF_Pos)                 /*!< SCU_T::SVINTSTS: SCUIF Mask            */

#define SCU_SVINTSTS_KSIF_Pos            (23)                                              /*!< SCU_T::SVINTSTS: KSIF Position         */
#define SCU_SVINTSTS_KSIF_Msk            (0x1ul << SCU_SVINTSTS_KSIF_Pos)                  /*!< SCU_T::SVINTSTS: KSIF Mask             */

#define SCU_SVINTSTS_KDFIF_Pos           (24)                                              /*!< SCU_T::SVINTSTS: KDFIF Position        */
#define SCU_SVINTSTS_KDFIF_Msk           (0x1ul << SCU_SVINTSTS_KDFIF_Pos)                 /*!< SCU_T::SVINTSTS: KDFIF Mask            */

#define SCU_FLASHVSRC_MASTER_Pos         (0)                                               /*!< SCU_T::FLASHVSRC: MASTER Position      */
#define SCU_FLASHVSRC_MASTER_Msk         (0xful << SCU_FLASHVSRC_MASTER_Pos)               /*!< SCU_T::FLASHVSRC: MASTER Mask          */

#define SCU_FLASHVA_VIOADDR_Pos          (0)                                               /*!< SCU_T::FLASHVA: VIOADDR Position       */
#define SCU_FLASHVA_VIOADDR_Msk          (0xfffffffful << SCU_FLASHVA_VIOADDR_Pos)         /*!< SCU_T::FLASHVA: VIOADDR Mask           */

#define SCU_SRAM0VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::SRAM0VSRC: MASTER Position      */
#define SCU_SRAM0VSRC_MASTER_Msk         (0xful << SCU_SRAM0VSRC_MASTER_Pos)               /*!< SCU_T::SRAM0VSRC: MASTER Mask          */

#define SCU_SRAM0VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::SRAM0VA: VIOADDR Position       */
#define SCU_SRAM0VA_VIOADDR_Msk          (0xfffffffful << SCU_SRAM0VA_VIOADDR_Pos)         /*!< SCU_T::SRAM0VA: VIOADDR Mask           */

#define SCU_SRAM1VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::SRAM1VSRC: MASTER Position      */
#define SCU_SRAM1VSRC_MASTER_Msk         (0xful << SCU_SRAM1VSRC_MASTER_Pos)               /*!< SCU_T::SRAM1VSRC: MASTER Mask          */

#define SCU_SRAM1VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::SRAM1VA: VIOADDR Position       */
#define SCU_SRAM1VA_VIOADDR_Msk          (0xfffffffful << SCU_SRAM1VA_VIOADDR_Pos)         /*!< SCU_T::SRAM1VA: VIOADDR Mask           */

#define SCU_SRAM2VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::SRAM2VSRC: MASTER Position      */
#define SCU_SRAM2VSRC_MASTER_Msk         (0xful << SCU_SRAM2VSRC_MASTER_Pos)               /*!< SCU_T::SRAM2VSRC: MASTER Mask          */

#define SCU_SRAM2VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::SRAM2VA: VIOADDR Position       */
#define SCU_SRAM2VA_VIOADDR_Msk          (0xfffffffful << SCU_SRAM2VA_VIOADDR_Pos)         /*!< SCU_T::SRAM2VA: VIOADDR Mask           */

#define SCU_APB0VSRC_MASTER_Pos          (0)                                               /*!< SCU_T::APB0VSRC: MASTER Position       */
#define SCU_APB0VSRC_MASTER_Msk          (0xful << SCU_APB0VSRC_MASTER_Pos)                /*!< SCU_T::APB0VSRC: MASTER Mask           */

#define SCU_APB0VA_VIOADDR_Pos           (0)                                               /*!< SCU_T::APB0VA: VIOADDR Position        */
#define SCU_APB0VA_VIOADDR_Msk           (0xfffffffful << SCU_APB0VA_VIOADDR_Pos)          /*!< SCU_T::APB0VA: VIOADDR Mask            */

#define SCU_APB1VSRC_MASTER_Pos          (0)                                               /*!< SCU_T::APB1VSRC: MASTER Position       */
#define SCU_APB1VSRC_MASTER_Msk          (0xful << SCU_APB1VSRC_MASTER_Pos)                /*!< SCU_T::APB1VSRC: MASTER Mask           */

#define SCU_APB1VA_VIOADDR_Pos           (0)                                               /*!< SCU_T::APB1VA: VIOADDR Position        */
#define SCU_APB1VA_VIOADDR_Msk           (0xfffffffful << SCU_APB1VA_VIOADDR_Pos)          /*!< SCU_T::APB1VA: VIOADDR Mask            */

#define SCU_EBIVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::EBIVSRC: MASTER Position        */
#define SCU_EBIVSRC_MASTER_Msk           (0xful << SCU_EBIVSRC_MASTER_Pos)                 /*!< SCU_T::EBIVSRC: MASTER Mask            */

#define SCU_EBIVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::EBIVA: VIOADDR Position         */
#define SCU_EBIVA_VIOADDR_Msk            (0xfffffffful << SCU_EBIVA_VIOADDR_Pos)           /*!< SCU_T::EBIVA: VIOADDR Mask             */

#define SCU_SYSVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::SYSVSRC: MASTER Position        */
#define SCU_SYSVSRC_MASTER_Msk           (0xful << SCU_SYSVSRC_MASTER_Pos)                 /*!< SCU_T::SYSVSRC: MASTER Mask            */

#define SCU_SYSVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::SYSVA: VIOADDR Position         */
#define SCU_SYSVA_VIOADDR_Msk            (0xfffffffful << SCU_SYSVA_VIOADDR_Pos)           /*!< SCU_T::SYSVA: VIOADDR Mask             */

#define SCU_GPIOVSRC_MASTER_Pos          (0)                                               /*!< SCU_T::GPIOVSRC: MASTER Position       */
#define SCU_GPIOVSRC_MASTER_Msk          (0xful << SCU_GPIOVSRC_MASTER_Pos)                /*!< SCU_T::GPIOVSRC: MASTER Mask           */

#define SCU_GPIOVA_VIOADDR_Pos           (0)                                               /*!< SCU_T::GPIOVA: VIOADDR Position        */
#define SCU_GPIOVA_VIOADDR_Msk           (0xfffffffful << SCU_GPIOVA_VIOADDR_Pos)          /*!< SCU_T::GPIOVA: VIOADDR Mask            */

#define SCU_FMCVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::FMCVSRC: MASTER Position        */
#define SCU_FMCVSRC_MASTER_Msk           (0xful << SCU_FMCVSRC_MASTER_Pos)                 /*!< SCU_T::FMCVSRC: MASTER Mask            */

#define SCU_FMCVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::FMCVA: VIOADDR Position         */
#define SCU_FMCVA_VIOADDR_Msk            (0xfffffffful << SCU_FMCVA_VIOADDR_Pos)           /*!< SCU_T::FMCVA: VIOADDR Mask             */

#define SCU_PDMA0VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::PDMA0VSRC: MASTER Position      */
#define SCU_PDMA0VSRC_MASTER_Msk         (0xful << SCU_PDMA0VSRC_MASTER_Pos)               /*!< SCU_T::PDMA0VSRC: MASTER Mask          */

#define SCU_PDMA0VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::PDMA0VA: VIOADDR Position       */
#define SCU_PDMA0VA_VIOADDR_Msk          (0xfffffffful << SCU_PDMA0VA_VIOADDR_Pos)         /*!< SCU_T::PDMA0VA: VIOADDR Mask           */

#define SCU_PDMA1VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::PDMA1VSRC: MASTER Position      */
#define SCU_PDMA1VSRC_MASTER_Msk         (0xful << SCU_PDMA1VSRC_MASTER_Pos)               /*!< SCU_T::PDMA1VSRC: MASTER Mask          */

#define SCU_PDMA1VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::PDMA1VA: VIOADDR Position       */
#define SCU_PDMA1VA_VIOADDR_Msk          (0xfffffffful << SCU_PDMA1VA_VIOADDR_Pos)         /*!< SCU_T::PDMA1VA: VIOADDR Mask           */

#define SCU_HSUSBHVSRC_MASTER_Pos        (0)                                               /*!< SCU_T::HSUSBHVSRC: MASTER Position     */
#define SCU_HSUSBHVSRC_MASTER_Msk        (0xful << SCU_HSUSBHVSRC_MASTER_Pos)              /*!< SCU_T::HSUSBHVSRC: MASTER Mask         */

#define SCU_HSUSBHVA_VIOADDR_Pos         (0)                                               /*!< SCU_T::HSUSBHVA: VIOADDR Position      */
#define SCU_HSUSBHVA_VIOADDR_Msk         (0xfffffffful << SCU_HSUSBHVA_VIOADDR_Pos)        /*!< SCU_T::HSUSBHVA: VIOADDR Mask          */

#define SCU_HSUSBDVSRC_MASTER_Pos        (0)                                               /*!< SCU_T::HSUSBDVSRC: MASTER Position     */
#define SCU_HSUSBDVSRC_MASTER_Msk        (0xful << SCU_HSUSBDVSRC_MASTER_Pos)              /*!< SCU_T::HSUSBDVSRC: MASTER Mask         */

#define SCU_HSUSBDVA_VIOADDR_Pos         (0)                                               /*!< SCU_T::HSUSBDVA: VIOADDR Position      */
#define SCU_HSUSBDVA_VIOADDR_Msk         (0xfffffffful << SCU_HSUSBDVA_VIOADDR_Pos)        /*!< SCU_T::HSUSBDVA: VIOADDR Mask          */

#define SCU_SDH0VSRC_MASTER_Pos          (0)                                               /*!< SCU_T::SDH0VSRC: MASTER Position       */
#define SCU_SDH0VSRC_MASTER_Msk          (0xful << SCU_SDH0VSRC_MASTER_Pos)                /*!< SCU_T::SDH0VSRC: MASTER Mask           */

#define SCU_SDH0VA_VIOADDR_Pos           (0)                                               /*!< SCU_T::SDH0VA: VIOADDR Position        */
#define SCU_SDH0VA_VIOADDR_Msk           (0xfffffffful << SCU_SDH0VA_VIOADDR_Pos)          /*!< SCU_T::SDH0VA: VIOADDR Mask            */

#define SCU_EMAC0VSRC_MASTER_Pos         (0)                                               /*!< SCU_T::EMAC0VSRC: MASTER Position      */
#define SCU_EMAC0VSRC_MASTER_Msk         (0xful << SCU_EMAC0VSRC_MASTER_Pos)               /*!< SCU_T::EMAC0VSRC: MASTER Mask          */

#define SCU_EMAC0VA_VIOADDR_Pos          (0)                                               /*!< SCU_T::EMAC0VA: VIOADDR Position       */
#define SCU_EMAC0VA_VIOADDR_Msk          (0xfffffffful << SCU_EMAC0VA_VIOADDR_Pos)         /*!< SCU_T::EMAC0VA: VIOADDR Mask           */

#define SCU_CRCVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::CRCVSRC: MASTER Position        */
#define SCU_CRCVSRC_MASTER_Msk           (0xful << SCU_CRCVSRC_MASTER_Pos)                 /*!< SCU_T::CRCVSRC: MASTER Mask            */

#define SCU_CRCVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::CRCVA: VIOADDR Position         */
#define SCU_CRCVA_VIOADDR_Msk            (0xfffffffful << SCU_CRCVA_VIOADDR_Pos)           /*!< SCU_T::CRCVA: VIOADDR Mask             */

#define SCU_CACHEVSRC_MASTER_Pos         (0)                                               /*!< SCU_T::CACHEVSRC: MASTER Position      */
#define SCU_CACHEVSRC_MASTER_Msk         (0xful << SCU_CACHEVSRC_MASTER_Pos)               /*!< SCU_T::CACHEVSRC: MASTER Mask          */

#define SCU_CACHEVA_VIOADDR_Pos          (0)                                               /*!< SCU_T::CACHEVA: VIOADDR Position       */
#define SCU_CACHEVA_VIOADDR_Msk          (0xfffffffful << SCU_CACHEVA_VIOADDR_Pos)         /*!< SCU_T::CACHEVA: VIOADDR Mask           */

#define SCU_CANFD0VSRC_MASTER_Pos        (0)                                               /*!< SCU_T::CANFD0VSRC: MASTER Position     */
#define SCU_CANFD0VSRC_MASTER_Msk        (0xful << SCU_CANFD0VSRC_MASTER_Pos)              /*!< SCU_T::CANFD0VSRC: MASTER Mask         */

#define SCU_CANFD0VA_VIOADDR_Pos         (0)                                               /*!< SCU_T::CANFD0VA: VIOADDR Position      */
#define SCU_CANFD0VA_VIOADDR_Msk         (0xfffffffful << SCU_CANFD0VA_VIOADDR_Pos)        /*!< SCU_T::CANFD0VA: VIOADDR Mask          */

#define SCU_CANFD1VSRC_MASTER_Pos        (0)                                               /*!< SCU_T::CANFD1VSRC: MASTER Position     */
#define SCU_CANFD1VSRC_MASTER_Msk        (0xful << SCU_CANFD1VSRC_MASTER_Pos)              /*!< SCU_T::CANFD1VSRC: MASTER Mask         */

#define SCU_CANFD1VA_VIOADDR_Pos         (0)                                               /*!< SCU_T::CANFD1VA: VIOADDR Position      */
#define SCU_CANFD1VA_VIOADDR_Msk         (0xfffffffful << SCU_CANFD1VA_VIOADDR_Pos)        /*!< SCU_T::CANFD1VA: VIOADDR Mask          */

#define SCU_PQCVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::PQCVSRC: MASTER Position        */
#define SCU_PQCVSRC_MASTER_Msk           (0xful << SCU_PQCVSRC_MASTER_Pos)                 /*!< SCU_T::PQCVSRC: MASTER Mask            */

#define SCU_PQCVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::PQCVA: VIOADDR Position         */
#define SCU_PQCVA_VIOADDR_Msk            (0xfffffffful << SCU_PQCVA_VIOADDR_Pos)           /*!< SCU_T::PQCVA: VIOADDR Mask             */

#define SCU_CRYPTOVSRC_MASTER_Pos        (0)                                               /*!< SCU_T::CRYPTOVSRC: MASTER Position     */
#define SCU_CRYPTOVSRC_MASTER_Msk        (0xful << SCU_CRYPTOVSRC_MASTER_Pos)              /*!< SCU_T::CRYPTOVSRC: MASTER Mask         */

#define SCU_CRYPTOVA_VIOADDR_Pos         (0)                                               /*!< SCU_T::CRYPTOVA: VIOADDR Position      */
#define SCU_CRYPTOVA_VIOADDR_Msk         (0xfffffffful << SCU_CRYPTOVA_VIOADDR_Pos)        /*!< SCU_T::CRYPTOVA: VIOADDR Mask          */

#define SCU_SCUVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::SCUVSRC: MASTER Position        */
#define SCU_SCUVSRC_MASTER_Msk           (0xful << SCU_SCUVSRC_MASTER_Pos)                 /*!< SCU_T::SCUVSRC: MASTER Mask            */

#define SCU_SCUVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::SCUVA: VIOADDR Position         */
#define SCU_SCUVA_VIOADDR_Msk            (0xfffffffful << SCU_SCUVA_VIOADDR_Pos)           /*!< SCU_T::SCUVA: VIOADDR Mask             */

#define SCU_KSVSRC_MASTER_Pos            (0)                                               /*!< SCU_T::KSVSRC: MASTER Position         */
#define SCU_KSVSRC_MASTER_Msk            (0xful << SCU_KSVSRC_MASTER_Pos)                  /*!< SCU_T::KSVSRC: MASTER Mask             */

#define SCU_KSVA_VIOADDR_Pos             (0)                                               /*!< SCU_T::KSVA: VIOADDR Position          */
#define SCU_KSVA_VIOADDR_Msk             (0xfffffffful << SCU_KSVA_VIOADDR_Pos)            /*!< SCU_T::KSVA: VIOADDR Mask              */

#define SCU_KDFVSRC_MASTER_Pos           (0)                                               /*!< SCU_T::KDFVSRC: MASTER Position        */
#define SCU_KDFVSRC_MASTER_Msk           (0xful << SCU_KDFVSRC_MASTER_Pos)                 /*!< SCU_T::KDFVSRC: MASTER Mask            */

#define SCU_KDFVA_VIOADDR_Pos            (0)                                               /*!< SCU_T::KDFVA: VIOADDR Position         */
#define SCU_KDFVA_VIOADDR_Msk            (0xfffffffful << SCU_KDFVA_VIOADDR_Pos)           /*!< SCU_T::KDFVA: VIOADDR Mask             */

#define SCU_SINFAEN_SCUSIAEN_Pos         (0)                                               /*!< SCU_T::SINFAEN: SCUSIAEN Position      */
#define SCU_SINFAEN_SCUSIAEN_Msk         (0x1ul << SCU_SINFAEN_SCUSIAEN_Pos)               /*!< SCU_T::SINFAEN: SCUSIAEN Mask          */

#define SCU_SINFAEN_SYSSIAEN_Pos         (1)                                               /*!< SCU_T::SINFAEN: SYSSIAEN Position      */
#define SCU_SINFAEN_SYSSIAEN_Msk         (0x1ul << SCU_SINFAEN_SYSSIAEN_Pos)               /*!< SCU_T::SINFAEN: SYSSIAEN Mask          */

#define SCU_SINFAEN_FMCSIAEN_Pos         (2)                                               /*!< SCU_T::SINFAEN: FMCSIAEN Position      */
#define SCU_SINFAEN_FMCSIAEN_Msk         (0x1ul << SCU_SINFAEN_FMCSIAEN_Pos)               /*!< SCU_T::SINFAEN: FMCSIAEN Mask          */

#define SCU_SCWP_LOCK_Pos                (1)                                               /*!< SCU_T::SCWP: LOCK Position             */
#define SCU_SCWP_LOCK_Msk                (0x1ul << SCU_SCWP_LOCK_Pos)                      /*!< SCU_T::SCWP: LOCK Mask                 */

#define SCU_SCWP_WVCODE_Pos              (16)                                              /*!< SCU_T::SCWP: WVCODE Position           */
#define SCU_SCWP_WVCODE_Msk              (0xfffful << SCU_SCWP_WVCODE_Pos)                 /*!< SCU_T::SCWP: WVCODE Mask               */

#define SCU_EINTNS_EINT0_Pos             (0)                                               /*!< SCU_T::EINTNS: EINT0 Position          */
#define SCU_EINTNS_EINT0_Msk             (0x1ul << SCU_EINTNS_EINT0_Pos)                   /*!< SCU_T::EINTNS: EINT0 Mask              */

#define SCU_EINTNS_EINT1_Pos             (1)                                               /*!< SCU_T::EINTNS: EINT1 Position          */
#define SCU_EINTNS_EINT1_Msk             (0x1ul << SCU_EINTNS_EINT1_Pos)                   /*!< SCU_T::EINTNS: EINT1 Mask              */

#define SCU_EINTNS_EINT2_Pos             (2)                                               /*!< SCU_T::EINTNS: EINT2 Position          */
#define SCU_EINTNS_EINT2_Msk             (0x1ul << SCU_EINTNS_EINT2_Pos)                   /*!< SCU_T::EINTNS: EINT2 Mask              */

#define SCU_EINTNS_EINT3_Pos             (3)                                               /*!< SCU_T::EINTNS: EINT3 Position          */
#define SCU_EINTNS_EINT3_Msk             (0x1ul << SCU_EINTNS_EINT3_Pos)                   /*!< SCU_T::EINTNS: EINT3 Mask              */

#define SCU_EINTNS_EINT4_Pos             (4)                                               /*!< SCU_T::EINTNS: EINT4 Position          */
#define SCU_EINTNS_EINT4_Msk             (0x1ul << SCU_EINTNS_EINT4_Pos)                   /*!< SCU_T::EINTNS: EINT4 Mask              */

#define SCU_EINTNS_EINT5_Pos             (5)                                               /*!< SCU_T::EINTNS: EINT5 Position          */
#define SCU_EINTNS_EINT5_Msk             (0x1ul << SCU_EINTNS_EINT5_Pos)                   /*!< SCU_T::EINTNS: EINT5 Mask              */

#define SCU_EINTNS_EINT6_Pos             (6)                                               /*!< SCU_T::EINTNS: EINT6 Position          */
#define SCU_EINTNS_EINT6_Msk             (0x1ul << SCU_EINTNS_EINT6_Pos)                   /*!< SCU_T::EINTNS: EINT6 Mask              */

#define SCU_EINTNS_EINT7_Pos             (7)                                               /*!< SCU_T::EINTNS: EINT7 Position          */
#define SCU_EINTNS_EINT7_Msk             (0x1ul << SCU_EINTNS_EINT7_Pos)                   /*!< SCU_T::EINTNS: EINT7 Mask              */

#define SCU_IONSSET0_PA_Pos              (0)                                               /*!< SCU_T::IONSSET0: PA Position           */
#define SCU_IONSSET0_PA_Msk              (0xfffful << SCU_IONSSET0_PA_Pos)                 /*!< SCU_T::IONSSET0: PA Mask               */

#define SCU_IONSSET1_PB_Pos              (0)                                               /*!< SCU_T::IONSSET1: PB Position           */
#define SCU_IONSSET1_PB_Msk              (0xfffful << SCU_IONSSET1_PB_Pos)                 /*!< SCU_T::IONSSET1: PB Mask               */

#define SCU_IONSSET2_PC_Pos              (0)                                               /*!< SCU_T::IONSSET2: PC Position           */
#define SCU_IONSSET2_PC_Msk              (0xfffful << SCU_IONSSET2_PC_Pos)                 /*!< SCU_T::IONSSET2: PC Mask               */

#define SCU_IONSSET3_PD_Pos              (0)                                               /*!< SCU_T::IONSSET3: PD Position           */
#define SCU_IONSSET3_PD_Msk              (0xfffful << SCU_IONSSET3_PD_Pos)                 /*!< SCU_T::IONSSET3: PD Mask               */

#define SCU_IONSSET4_PE_Pos              (0)                                               /*!< SCU_T::IONSSET4: PE Position           */
#define SCU_IONSSET4_PE_Msk              (0xfffful << SCU_IONSSET4_PE_Pos)                 /*!< SCU_T::IONSSET4: PE Mask               */

#define SCU_IONSSET5_PF_Pos              (0)                                               /*!< SCU_T::IONSSET5: PF Position           */
#define SCU_IONSSET5_PF_Msk              (0xfffful << SCU_IONSSET5_PF_Pos)                 /*!< SCU_T::IONSSET5: PF Mask               */

#define SCU_IONSSET6_PG_Pos              (0)                                               /*!< SCU_T::IONSSET6: PG Position           */
#define SCU_IONSSET6_PG_Msk              (0xfffful << SCU_IONSSET6_PG_Pos)                 /*!< SCU_T::IONSSET6: PG Mask               */

#define SCU_IONSSET7_PH_Pos              (0)                                               /*!< SCU_T::IONSSET7: PH Position           */
#define SCU_IONSSET7_PH_Msk              (0xfffful << SCU_IONSSET7_PH_Pos)                 /*!< SCU_T::IONSSET7: PH Mask               */

#define SCU_NSMCTL_PRESCALE_Pos          (0)                                               /*!< SCU_T::NSMCTL: PRESCALE Position       */
#define SCU_NSMCTL_PRESCALE_Msk          (0xfful << SCU_NSMCTL_PRESCALE_Pos)               /*!< SCU_T::NSMCTL: PRESCALE Mask           */

#define SCU_NSMCTL_NSMIEN_Pos            (8)                                               /*!< SCU_T::NSMCTL: NSMIEN Position         */
#define SCU_NSMCTL_NSMIEN_Msk            (0x1ul << SCU_NSMCTL_NSMIEN_Pos)                  /*!< SCU_T::NSMCTL: NSMIEN Mask             */

#define SCU_NSMCTL_AUTORLD_Pos           (9)                                               /*!< SCU_T::NSMCTL: AUTORLD Position        */
#define SCU_NSMCTL_AUTORLD_Msk           (0x1ul << SCU_NSMCTL_AUTORLD_Pos)                 /*!< SCU_T::NSMCTL: AUTORLD Mask            */

#define SCU_NSMCTL_TMRMOD_Pos            (10)                                              /*!< SCU_T::NSMCTL: TMRMOD Position         */
#define SCU_NSMCTL_TMRMOD_Msk            (0x1ul << SCU_NSMCTL_TMRMOD_Pos)                  /*!< SCU_T::NSMCTL: TMRMOD Mask             */

#define SCU_NSMCTL_IDLEON_Pos            (12)                                              /*!< SCU_T::NSMCTL: IDLEON Position         */
#define SCU_NSMCTL_IDLEON_Msk            (0x1ul << SCU_NSMCTL_IDLEON_Pos)                  /*!< SCU_T::NSMCTL: IDLEON Mask             */

#define SCU_NSMCTL_DBGON_Pos             (13)                                              /*!< SCU_T::NSMCTL: DBGON Position          */
#define SCU_NSMCTL_DBGON_Msk             (0x1ul << SCU_NSMCTL_DBGON_Pos)                   /*!< SCU_T::NSMCTL: DBGON Mask              */

#define SCU_NSMLOAD_RELOAD_Pos           (0)                                               /*!< SCU_T::NSMLOAD: RELOAD Position        */
#define SCU_NSMLOAD_RELOAD_Msk           (0xfffffful << SCU_NSMLOAD_RELOAD_Pos)            /*!< SCU_T::NSMLOAD: RELOAD Mask            */

#define SCU_NSMVAL_VALUE_Pos             (0)                                               /*!< SCU_T::NSMVAL: VALUE Position          */
#define SCU_NSMVAL_VALUE_Msk             (0xfffffful << SCU_NSMVAL_VALUE_Pos)              /*!< SCU_T::NSMVAL: VALUE Mask              */

#define SCU_NSMSTS_CURRNS_Pos            (0)                                               /*!< SCU_T::NSMSTS: CURRNS Position         */
#define SCU_NSMSTS_CURRNS_Msk            (0x1ul << SCU_NSMSTS_CURRNS_Pos)                  /*!< SCU_T::NSMSTS: CURRNS Mask             */

#define SCU_NSMSTS_NSMIF_Pos             (1)                                               /*!< SCU_T::NSMSTS: NSMIF Position          */
#define SCU_NSMSTS_NSMIF_Msk             (0x1ul << SCU_NSMSTS_NSMIF_Pos)                   /*!< SCU_T::NSMSTS: NSMIF Mask              */

#define SCU_BBE_BBEEN_Pos                (0)                                               /*!< SCU_T::BBE: BBEEN Position             */
#define SCU_BBE_BBEEN_Msk                (0x1ul << SCU_BBE_BBEEN_Pos)                      /*!< SCU_T::BBE: BBEEN Mask                 */

#define SCU_BBE_WVERY_Pos                (8)                                               /*!< SCU_T::BBE: WVERY Position             */
#define SCU_BBE_WVERY_Msk                (0xfffffful << SCU_BBE_WVERY_Pos)                 /*!< SCU_T::BBE: WVERY Mask                 */

#define SCU_IDAUANS_IDAUANSEN_Pos        (0)                                               /*!< SCU_T::IDAUANS: IDAUANSEN Position     */
#define SCU_IDAUANS_IDAUANSEN_Msk        (0x1ul << SCU_IDAUANS_IDAUANSEN_Pos)              /*!< SCU_T::IDAUANS: IDAUANSEN Mask         */

#define SCU_IDAUANS_WVERY_Pos            (8)                                               /*!< SCU_T::IDAUANS: WVERY Position         */
#define SCU_IDAUANS_WVERY_Msk            (0xfffffful << SCU_IDAUANS_WVERY_Pos)             /*!< SCU_T::IDAUANS: WVERY Mask             */

#define SCU_PNPSET0_SYS_Pos              (0)                                               /*!< SCU_T::PNPSET0: SYS Position           */
#define SCU_PNPSET0_SYS_Msk              (0x1ul << SCU_PNPSET0_SYS_Pos)                    /*!< SCU_T::PNPSET0: SYS Mask               */

#define SCU_PNPSET0_PDMA0_Pos            (8)                                               /*!< SCU_T::PNPSET0: PDMA0 Position         */
#define SCU_PNPSET0_PDMA0_Msk            (0x1ul << SCU_PNPSET0_PDMA0_Pos)                  /*!< SCU_T::PNPSET0: PDMA0 Mask             */

#define SCU_PNPSET0_FMC_Pos              (12)                                              /*!< SCU_T::PNPSET0: FMC Position           */
#define SCU_PNPSET0_FMC_Msk              (0x1ul << SCU_PNPSET0_FMC_Pos)                    /*!< SCU_T::PNPSET0: FMC Mask               */

#define SCU_PNPSET0_SDH0_Pos             (13)                                              /*!< SCU_T::PNPSET0: SDH0 Position          */
#define SCU_PNPSET0_SDH0_Msk             (0x1ul << SCU_PNPSET0_SDH0_Pos)                   /*!< SCU_T::PNPSET0: SDH0 Mask              */

#define SCU_PNPSET0_EMAC_Pos             (18)                                              /*!< SCU_T::PNPSET0: EMAC Position          */
#define SCU_PNPSET0_EMAC_Msk             (0x1ul << SCU_PNPSET0_EMAC_Pos)                   /*!< SCU_T::PNPSET0: EMAC Mask              */

#define SCU_PNPSET0_PDMA1_Pos            (24)                                              /*!< SCU_T::PNPSET0: PDMA1 Position         */
#define SCU_PNPSET0_PDMA1_Msk            (0x1ul << SCU_PNPSET0_PDMA1_Pos)                  /*!< SCU_T::PNPSET0: PDMA1 Mask             */

#define SCU_PNPSET0_HSUSBD_Pos           (25)                                              /*!< SCU_T::PNPSET0: HSUSBD Position        */
#define SCU_PNPSET0_HSUSBD_Msk           (0x1ul << SCU_PNPSET0_HSUSBD_Pos)                 /*!< SCU_T::PNPSET0: HSUSBD Mask            */

#define SCU_PNPSET0_HSUSBH_Pos           (26)                                              /*!< SCU_T::PNPSET0: HSUSBH Position        */
#define SCU_PNPSET0_HSUSBH_Msk           (0x1ul << SCU_PNPSET0_HSUSBH_Pos)                 /*!< SCU_T::PNPSET0: HSUSBH Mask            */

#define SCU_PNPSET0_CRC_Pos              (28)                                              /*!< SCU_T::PNPSET0: CRC Position           */
#define SCU_PNPSET0_CRC_Msk              (0x1ul << SCU_PNPSET0_CRC_Pos)                    /*!< SCU_T::PNPSET0: CRC Mask               */

#define SCU_PNPSET0_CACHE_Pos            (29)                                              /*!< SCU_T::PNPSET0: CACHE Position         */
#define SCU_PNPSET0_CACHE_Msk            (0x1ul << SCU_PNPSET0_CACHE_Pos)                  /*!< SCU_T::PNPSET0: CACHE Mask             */

#define SCU_PNPSET1_CANFD0_Pos           (0)                                               /*!< SCU_T::PNPSET1: CANFD0 Position        */
#define SCU_PNPSET1_CANFD0_Msk           (0x1ul << SCU_PNPSET1_CANFD0_Pos)                 /*!< SCU_T::PNPSET1: CANFD0 Mask            */

#define SCU_PNPSET1_CANFD1_Pos           (4)                                               /*!< SCU_T::PNPSET1: CANFD1 Position        */
#define SCU_PNPSET1_CANFD1_Msk           (0x1ul << SCU_PNPSET1_CANFD1_Pos)                 /*!< SCU_T::PNPSET1: CANFD1 Mask            */

#define SCU_PNPSET1_PQC_Pos              (11)                                              /*!< SCU_T::PNPSET1: PQC Position           */
#define SCU_PNPSET1_PQC_Msk              (0x1ul << SCU_PNPSET1_PQC_Pos)                    /*!< SCU_T::PNPSET1: PQC Mask               */

#define SCU_PNPSET1_CRYPTO_Pos           (12)                                              /*!< SCU_T::PNPSET1: CRYPTO Position        */
#define SCU_PNPSET1_CRYPTO_Msk           (0x1ul << SCU_PNPSET1_CRYPTO_Pos)                 /*!< SCU_T::PNPSET1: CRYPTO Mask            */

#define SCU_PNPSET1_KS_Pos               (13)                                              /*!< SCU_T::PNPSET1: KS Position            */
#define SCU_PNPSET1_KS_Msk               (0x1ul << SCU_PNPSET1_KS_Pos)                     /*!< SCU_T::PNPSET1: KS Mask                */

#define SCU_PNPSET1_KDF_Pos              (14)                                              /*!< SCU_T::PNPSET1: KDF Position           */
#define SCU_PNPSET1_KDF_Msk              (0x1ul << SCU_PNPSET1_KDF_Pos)                    /*!< SCU_T::PNPSET1: KDF Mask               */

#define SCU_PNPSET1_SCU_Pos              (15)                                              /*!< SCU_T::PNPSET1: SCU Position           */
#define SCU_PNPSET1_SCU_Msk              (0x1ul << SCU_PNPSET1_SCU_Pos)                    /*!< SCU_T::PNPSET1: SCU Mask               */

#define SCU_PNPSET1_EBI_Pos              (16)                                              /*!< SCU_T::PNPSET1: EBI Position           */
#define SCU_PNPSET1_EBI_Msk              (0x1ul << SCU_PNPSET1_EBI_Pos)                    /*!< SCU_T::PNPSET1: EBI Mask               */

#define SCU_PNPSET2_WDT0_Pos             (0)                                               /*!< SCU_T::PNPSET2: WDT0 Position          */
#define SCU_PNPSET2_WDT0_Msk             (0x1ul << SCU_PNPSET2_WDT0_Pos)                   /*!< SCU_T::PNPSET2: WDT0 Mask              */

#define SCU_PNPSET2_RTC_Pos              (1)                                               /*!< SCU_T::PNPSET2: RTC Position           */
#define SCU_PNPSET2_RTC_Msk              (0x1ul << SCU_PNPSET2_RTC_Pos)                    /*!< SCU_T::PNPSET2: RTC Mask               */

#define SCU_PNPSET2_WDT1_Pos             (2)                                               /*!< SCU_T::PNPSET2: WDT1 Position          */
#define SCU_PNPSET2_WDT1_Msk             (0x1ul << SCU_PNPSET2_WDT1_Pos)                   /*!< SCU_T::PNPSET2: WDT1 Mask              */

#define SCU_PNPSET2_EADC0_Pos            (3)                                               /*!< SCU_T::PNPSET2: EADC0 Position         */
#define SCU_PNPSET2_EADC0_Msk            (0x1ul << SCU_PNPSET2_EADC0_Pos)                  /*!< SCU_T::PNPSET2: EADC0 Mask             */

#define SCU_PNPSET2_ACMP01_Pos           (5)                                               /*!< SCU_T::PNPSET2: ACMP01 Position        */
#define SCU_PNPSET2_ACMP01_Msk           (0x1ul << SCU_PNPSET2_ACMP01_Pos)                 /*!< SCU_T::PNPSET2: ACMP01 Mask            */

#define SCU_PNPSET2_DAC_Pos              (7)                                               /*!< SCU_T::PNPSET2: DAC Position           */
#define SCU_PNPSET2_DAC_Msk              (0x1ul << SCU_PNPSET2_DAC_Pos)                    /*!< SCU_T::PNPSET2: DAC Mask               */

#define SCU_PNPSET2_HSOTG_Pos            (15)                                              /*!< SCU_T::PNPSET2: HSOTG Position         */
#define SCU_PNPSET2_HSOTG_Msk            (0x1ul << SCU_PNPSET2_HSOTG_Pos)                  /*!< SCU_T::PNPSET2: HSOTG Mask             */

#define SCU_PNPSET2_TIMER01_Pos          (16)                                              /*!< SCU_T::PNPSET2: TIMER01 Position       */
#define SCU_PNPSET2_TIMER01_Msk          (0x1ul << SCU_PNPSET2_TIMER01_Pos)                /*!< SCU_T::PNPSET2: TIMER01 Mask           */

#define SCU_PNPSET2_TIMER23_Pos          (17)                                              /*!< SCU_T::PNPSET2: TIMER23 Position       */
#define SCU_PNPSET2_TIMER23_Msk          (0x1ul << SCU_PNPSET2_TIMER23_Pos)                /*!< SCU_T::PNPSET2: TIMER23 Mask           */

#define SCU_PNPSET2_EPWM0_Pos            (24)                                              /*!< SCU_T::PNPSET2: EPWM0 Position         */
#define SCU_PNPSET2_EPWM0_Msk            (0x1ul << SCU_PNPSET2_EPWM0_Pos)                  /*!< SCU_T::PNPSET2: EPWM0 Mask             */

#define SCU_PNPSET2_EPWM1_Pos            (25)                                              /*!< SCU_T::PNPSET2: EPWM1 Position         */
#define SCU_PNPSET2_EPWM1_Msk            (0x1ul << SCU_PNPSET2_EPWM1_Pos)                  /*!< SCU_T::PNPSET2: EPWM1 Mask             */

#define SCU_PNPSET2_BPWM0_Pos            (26)                                              /*!< SCU_T::PNPSET2: BPWM0 Position         */
#define SCU_PNPSET2_BPWM0_Msk            (0x1ul << SCU_PNPSET2_BPWM0_Pos)                  /*!< SCU_T::PNPSET2: BPWM0 Mask             */

#define SCU_PNPSET3_QSPI0_Pos            (0)                                               /*!< SCU_T::PNPSET3: QSPI0 Position         */
#define SCU_PNPSET3_QSPI0_Msk            (0x1ul << SCU_PNPSET3_QSPI0_Pos)                  /*!< SCU_T::PNPSET3: QSPI0 Mask             */

#define SCU_PNPSET3_SPI0_Pos             (1)                                               /*!< SCU_T::PNPSET3: SPI0 Position          */
#define SCU_PNPSET3_SPI0_Msk             (0x1ul << SCU_PNPSET3_SPI0_Pos)                   /*!< SCU_T::PNPSET3: SPI0 Mask              */

#define SCU_PNPSET3_SPI1_Pos             (2)                                               /*!< SCU_T::PNPSET3: SPI1 Position          */
#define SCU_PNPSET3_SPI1_Msk             (0x1ul << SCU_PNPSET3_SPI1_Pos)                   /*!< SCU_T::PNPSET3: SPI1 Mask              */

#define SCU_PNPSET3_SPI2_Pos             (3)                                               /*!< SCU_T::PNPSET3: SPI2 Position          */
#define SCU_PNPSET3_SPI2_Msk             (0x1ul << SCU_PNPSET3_SPI2_Pos)                   /*!< SCU_T::PNPSET3: SPI2 Mask              */

#define SCU_PNPSET3_QSPI1_Pos            (8)                                               /*!< SCU_T::PNPSET3: QSPI1 Position         */
#define SCU_PNPSET3_QSPI1_Msk            (0x1ul << SCU_PNPSET3_QSPI1_Pos)                  /*!< SCU_T::PNPSET3: QSPI1 Mask             */

#define SCU_PNPSET3_UART0_Pos            (16)                                              /*!< SCU_T::PNPSET3: UART0 Position         */
#define SCU_PNPSET3_UART0_Msk            (0x1ul << SCU_PNPSET3_UART0_Pos)                  /*!< SCU_T::PNPSET3: UART0 Mask             */

#define SCU_PNPSET3_UART1_Pos            (17)                                              /*!< SCU_T::PNPSET3: UART1 Position         */
#define SCU_PNPSET3_UART1_Msk            (0x1ul << SCU_PNPSET3_UART1_Pos)                  /*!< SCU_T::PNPSET3: UART1 Mask             */

#define SCU_PNPSET3_UART2_Pos            (18)                                              /*!< SCU_T::PNPSET3: UART2 Position         */
#define SCU_PNPSET3_UART2_Msk            (0x1ul << SCU_PNPSET3_UART2_Pos)                  /*!< SCU_T::PNPSET3: UART2 Mask             */

#define SCU_PNPSET3_UART3_Pos            (19)                                              /*!< SCU_T::PNPSET3: UART3 Position         */
#define SCU_PNPSET3_UART3_Msk            (0x1ul << SCU_PNPSET3_UART3_Pos)                  /*!< SCU_T::PNPSET3: UART3 Mask             */

#define SCU_PNPSET3_UART4_Pos            (20)                                              /*!< SCU_T::PNPSET3: UART4 Position         */
#define SCU_PNPSET3_UART4_Msk            (0x1ul << SCU_PNPSET3_UART4_Pos)                  /*!< SCU_T::PNPSET3: UART4 Mask             */

#define SCU_PNPSET4_I2C0_Pos             (0)                                               /*!< SCU_T::PNPSET4: I2C0 Position          */
#define SCU_PNPSET4_I2C0_Msk             (0x1ul << SCU_PNPSET4_I2C0_Pos)                   /*!< SCU_T::PNPSET4: I2C0 Mask              */

#define SCU_PNPSET4_I2C1_Pos             (1)                                               /*!< SCU_T::PNPSET4: I2C1 Position          */
#define SCU_PNPSET4_I2C1_Msk             (0x1ul << SCU_PNPSET4_I2C1_Pos)                   /*!< SCU_T::PNPSET4: I2C1 Mask              */

#define SCU_PNPSET4_I3C0_Pos             (6)                                               /*!< SCU_T::PNPSET4: I3C0 Position          */
#define SCU_PNPSET4_I3C0_Msk             (0x1ul << SCU_PNPSET4_I3C0_Pos)                   /*!< SCU_T::PNPSET4: I3C0 Mask              */

#define SCU_PNPSET4_I3C1_Pos             (7)                                               /*!< SCU_T::PNPSET4: I3C1 Position          */
#define SCU_PNPSET4_I3C1_Msk             (0x1ul << SCU_PNPSET4_I3C1_Pos)                   /*!< SCU_T::PNPSET4: I3C1 Mask              */

#define SCU_PNPSET4_LLSI0_Pos            (8)                                               /*!< SCU_T::PNPSET4: LLSI0 Position         */
#define SCU_PNPSET4_LLSI0_Msk            (0x1ul << SCU_PNPSET4_LLSI0_Pos)                  /*!< SCU_T::PNPSET4: LLSI0 Mask             */

#define SCU_PNPSET4_LLSI1_Pos            (9)                                               /*!< SCU_T::PNPSET4: LLSI1 Position         */
#define SCU_PNPSET4_LLSI1_Msk            (0x1ul << SCU_PNPSET4_LLSI1_Pos)                  /*!< SCU_T::PNPSET4: LLSI1 Mask             */

#define SCU_PNPSET4_ELLSI0_Pos           (10)                                              /*!< SCU_T::PNPSET4: ELLSI0 Position        */
#define SCU_PNPSET4_ELLSI0_Msk           (0x1ul << SCU_PNPSET4_ELLSI0_Pos)                 /*!< SCU_T::PNPSET4: ELLSI0 Mask            */

#define SCU_PNPSET4_ELLSI1_Pos           (11)                                              /*!< SCU_T::PNPSET4: ELLSI1 Position        */
#define SCU_PNPSET4_ELLSI1_Msk           (0x1ul << SCU_PNPSET4_ELLSI1_Pos)                 /*!< SCU_T::PNPSET4: ELLSI1 Mask            */

#define SCU_PNPSET4_SC_Pos               (16)                                              /*!< SCU_T::PNPSET4: SC Position            */
#define SCU_PNPSET4_SC_Msk               (0x1ul << SCU_PNPSET4_SC_Pos)                     /*!< SCU_T::PNPSET4: SC Mask                */

#define SCU_PNPSET4_WWDT0_Pos            (22)                                              /*!< SCU_T::PNPSET4: WWDT0 Position         */
#define SCU_PNPSET4_WWDT0_Msk            (0x1ul << SCU_PNPSET4_WWDT0_Pos)                  /*!< SCU_T::PNPSET4: WWDT0 Mask             */

#define SCU_PNPSET4_WWDT1_Pos            (24)                                              /*!< SCU_T::PNPSET4: WWDT1 Position         */
#define SCU_PNPSET4_WWDT1_Msk            (0x1ul << SCU_PNPSET4_WWDT1_Pos)                  /*!< SCU_T::PNPSET4: WWDT1 Mask             */

#define SCU_PNPSET5_ECAP0_Pos            (20)                                              /*!< SCU_T::PNPSET5: ECAP0 Position         */
#define SCU_PNPSET5_ECAP0_Msk            (0x1ul << SCU_PNPSET5_ECAP0_Pos)                  /*!< SCU_T::PNPSET5: ECAP0 Mask             */

#define SCU_PNPSET5_ECAP1_Pos            (21)                                              /*!< SCU_T::PNPSET5: ECAP1 Position         */
#define SCU_PNPSET5_ECAP1_Msk            (0x1ul << SCU_PNPSET5_ECAP1_Pos)                  /*!< SCU_T::PNPSET5: ECAP1 Mask             */

#define SCU_PNPSET5_TRNG_Pos             (25)                                              /*!< SCU_T::PNPSET5: TRNG Position          */
#define SCU_PNPSET5_TRNG_Msk             (0x1ul << SCU_PNPSET5_TRNG_Pos)                   /*!< SCU_T::PNPSET5: TRNG Mask              */

#define SCU_PNPSET5_LCD_Pos              (27)                                              /*!< SCU_T::PNPSET5: LCD Position           */
#define SCU_PNPSET5_LCD_Msk              (0x1ul << SCU_PNPSET5_LCD_Pos)                    /*!< SCU_T::PNPSET5: LCD Mask               */

#define SCU_PNPSET5_TAMPER_Pos           (29)                                              /*!< SCU_T::PNPSET5: TAMPER Position        */
#define SCU_PNPSET5_TAMPER_Msk           (0x1ul << SCU_PNPSET5_TAMPER_Pos)                 /*!< SCU_T::PNPSET5: TAMPER Mask            */

#define SCU_PNPSET6_PSIO_Pos             (3)                                               /*!< SCU_T::PNPSET6: PSIO Position          */
#define SCU_PNPSET6_PSIO_Msk             (0x1ul << SCU_PNPSET6_PSIO_Pos)                   /*!< SCU_T::PNPSET6: PSIO Mask              */

#define SCU_PNPSET6_USCI0_Pos            (16)                                              /*!< SCU_T::PNPSET6: USCI0 Position         */
#define SCU_PNPSET6_USCI0_Msk            (0x1ul << SCU_PNPSET6_USCI0_Pos)                  /*!< SCU_T::PNPSET6: USCI0 Mask             */

#define SCU_IONPSET_PA_Pos               (0)                                               /*!< SCU_T::IONPSET: PA Position            */
#define SCU_IONPSET_PA_Msk               (0x1ul << SCU_IONPSET_PA_Pos)                     /*!< SCU_T::IONPSET: PA Mask                */

#define SCU_IONPSET_PB_Pos               (1)                                               /*!< SCU_T::IONPSET: PB Position            */
#define SCU_IONPSET_PB_Msk               (0x1ul << SCU_IONPSET_PB_Pos)                     /*!< SCU_T::IONPSET: PB Mask                */

#define SCU_IONPSET_PC_Pos               (2)                                               /*!< SCU_T::IONPSET: PC Position            */
#define SCU_IONPSET_PC_Msk               (0x1ul << SCU_IONPSET_PC_Pos)                     /*!< SCU_T::IONPSET: PC Mask                */

#define SCU_IONPSET_PD_Pos               (3)                                               /*!< SCU_T::IONPSET: PD Position            */
#define SCU_IONPSET_PD_Msk               (0x1ul << SCU_IONPSET_PD_Pos)                     /*!< SCU_T::IONPSET: PD Mask                */

#define SCU_IONPSET_PE_Pos               (4)                                               /*!< SCU_T::IONPSET: PE Position            */
#define SCU_IONPSET_PE_Msk               (0x1ul << SCU_IONPSET_PE_Pos)                     /*!< SCU_T::IONPSET: PE Mask                */

#define SCU_IONPSET_PF_Pos               (5)                                               /*!< SCU_T::IONPSET: PF Position            */
#define SCU_IONPSET_PF_Msk               (0x1ul << SCU_IONPSET_PF_Pos)                     /*!< SCU_T::IONPSET: PF Mask                */

#define SCU_IONPSET_PG_Pos               (6)                                               /*!< SCU_T::IONPSET: PG Position            */
#define SCU_IONPSET_PG_Msk               (0x1ul << SCU_IONPSET_PG_Pos)                     /*!< SCU_T::IONPSET: PG Mask                */

#define SCU_IONPSET_PH_Pos               (7)                                               /*!< SCU_T::IONPSET: PH Position            */
#define SCU_IONPSET_PH_Msk               (0x1ul << SCU_IONPSET_PH_Pos)                     /*!< SCU_T::IONPSET: PH Mask                */

#define SCU_SRAMNPSET0_SECn_Pos          (0)                                               /*!< SCU_T::SRAMNPSET0: SECn Position       */
#define SCU_SRAMNPSET0_SECn_Msk          (0xfffffffful << SCU_SRAMNPSET0_SECn_Pos)         /*!< SCU_T::SRAMNPSET0: SECn Mask           */

#define SCU_SRAMNPSET1_SECn_Pos          (0)                                               /*!< SCU_T::SRAMNPSET1: SECn Position       */
#define SCU_SRAMNPSET1_SECn_Msk          (0xful << SCU_SRAMNPSET1_SECn_Pos)                /*!< SCU_T::SRAMNPSET1: SECn Mask           */

#define SCU_MEMNPSET_FLASH_Pos           (0)                                               /*!< SCU_T::MEMNPSET: FLASH Position        */
#define SCU_MEMNPSET_FLASH_Msk           (0x1ul << SCU_MEMNPSET_FLASH_Pos)                 /*!< SCU_T::MEMNPSET: FLASH Mask            */

#define SCU_MEMNPSET_EXTMEM_Pos          (1)                                               /*!< SCU_T::MEMNPSET: EXTMEM Position       */
#define SCU_MEMNPSET_EXTMEM_Msk          (0x1ul << SCU_MEMNPSET_EXTMEM_Pos)                /*!< SCU_T::MEMNPSET: EXTMEM Mask           */

#define SCU_PVIEN_FLASHIEN_Pos           (0)                                               /*!< SCU_T::PVIEN: FLASHIEN Position        */
#define SCU_PVIEN_FLASHIEN_Msk           (0x1ul << SCU_PVIEN_FLASHIEN_Pos)                 /*!< SCU_T::PVIEN: FLASHIEN Mask            */

#define SCU_PVIEN_SRAM0IEN_Pos           (1)                                               /*!< SCU_T::PVIEN: SRAM0IEN Position        */
#define SCU_PVIEN_SRAM0IEN_Msk           (0x1ul << SCU_PVIEN_SRAM0IEN_Pos)                 /*!< SCU_T::PVIEN: SRAM0IEN Mask            */

#define SCU_PVIEN_SRAM1IEN_Pos           (2)                                               /*!< SCU_T::PVIEN: SRAM1IEN Position        */
#define SCU_PVIEN_SRAM1IEN_Msk           (0x1ul << SCU_PVIEN_SRAM1IEN_Pos)                 /*!< SCU_T::PVIEN: SRAM1IEN Mask            */

#define SCU_PVIEN_SRAM2IEN_Pos           (3)                                               /*!< SCU_T::PVIEN: SRAM2IEN Position        */
#define SCU_PVIEN_SRAM2IEN_Msk           (0x1ul << SCU_PVIEN_SRAM2IEN_Pos)                 /*!< SCU_T::PVIEN: SRAM2IEN Mask            */

#define SCU_PVIEN_APB0IEN_Pos            (4)                                               /*!< SCU_T::PVIEN: APB0IEN Position         */
#define SCU_PVIEN_APB0IEN_Msk            (0x1ul << SCU_PVIEN_APB0IEN_Pos)                  /*!< SCU_T::PVIEN: APB0IEN Mask             */

#define SCU_PVIEN_APB1IEN_Pos            (5)                                               /*!< SCU_T::PVIEN: APB1IEN Position         */
#define SCU_PVIEN_APB1IEN_Msk            (0x1ul << SCU_PVIEN_APB1IEN_Pos)                  /*!< SCU_T::PVIEN: APB1IEN Mask             */

#define SCU_PVIEN_EBIIEN_Pos             (6)                                               /*!< SCU_T::PVIEN: EBIIEN Position          */
#define SCU_PVIEN_EBIIEN_Msk             (0x1ul << SCU_PVIEN_EBIIEN_Pos)                   /*!< SCU_T::PVIEN: EBIIEN Mask              */

#define SCU_PVIEN_SYSIEN_Pos             (7)                                               /*!< SCU_T::PVIEN: SYSIEN Position          */
#define SCU_PVIEN_SYSIEN_Msk             (0x1ul << SCU_PVIEN_SYSIEN_Pos)                   /*!< SCU_T::PVIEN: SYSIEN Mask              */

#define SCU_PVIEN_GPIOIEN_Pos            (8)                                               /*!< SCU_T::PVIEN: GPIOIEN Position         */
#define SCU_PVIEN_GPIOIEN_Msk            (0x1ul << SCU_PVIEN_GPIOIEN_Pos)                  /*!< SCU_T::PVIEN: GPIOIEN Mask             */

#define SCU_PVIEN_FMCIEN_Pos             (9)                                               /*!< SCU_T::PVIEN: FMCIEN Position          */
#define SCU_PVIEN_FMCIEN_Msk             (0x1ul << SCU_PVIEN_FMCIEN_Pos)                   /*!< SCU_T::PVIEN: FMCIEN Mask              */

#define SCU_PVIEN_PDMA0IEN_Pos           (10)                                              /*!< SCU_T::PVIEN: PDMA0IEN Position        */
#define SCU_PVIEN_PDMA0IEN_Msk           (0x1ul << SCU_PVIEN_PDMA0IEN_Pos)                 /*!< SCU_T::PVIEN: PDMA0IEN Mask            */

#define SCU_PVIEN_PDMA1IEN_Pos           (11)                                              /*!< SCU_T::PVIEN: PDMA1IEN Position        */
#define SCU_PVIEN_PDMA1IEN_Msk           (0x1ul << SCU_PVIEN_PDMA1IEN_Pos)                 /*!< SCU_T::PVIEN: PDMA1IEN Mask            */

#define SCU_PVIEN_HSUSBHIEN_Pos          (12)                                              /*!< SCU_T::PVIEN: HSUSBHIEN Position       */
#define SCU_PVIEN_HSUSBHIEN_Msk          (0x1ul << SCU_PVIEN_HSUSBHIEN_Pos)                /*!< SCU_T::PVIEN: HSUSBHIEN Mask           */

#define SCU_PVIEN_HSUSBDIEN_Pos          (13)                                              /*!< SCU_T::PVIEN: HSUSBDIEN Position       */
#define SCU_PVIEN_HSUSBDIEN_Msk          (0x1ul << SCU_PVIEN_HSUSBDIEN_Pos)                /*!< SCU_T::PVIEN: HSUSBDIEN Mask           */

#define SCU_PVIEN_SDH0IEN_Pos            (14)                                              /*!< SCU_T::PVIEN: SDH0IEN Position         */
#define SCU_PVIEN_SDH0IEN_Msk            (0x1ul << SCU_PVIEN_SDH0IEN_Pos)                  /*!< SCU_T::PVIEN: SDH0IEN Mask             */

#define SCU_PVIEN_EMAC0IEN_Pos           (15)                                              /*!< SCU_T::PVIEN: EMAC0IEN Position        */
#define SCU_PVIEN_EMAC0IEN_Msk           (0x1ul << SCU_PVIEN_EMAC0IEN_Pos)                 /*!< SCU_T::PVIEN: EMAC0IEN Mask            */

#define SCU_PVIEN_CRCIEN_Pos             (16)                                              /*!< SCU_T::PVIEN: CRCIEN Position          */
#define SCU_PVIEN_CRCIEN_Msk             (0x1ul << SCU_PVIEN_CRCIEN_Pos)                   /*!< SCU_T::PVIEN: CRCIEN Mask              */

#define SCU_PVIEN_CACHEIEN_Pos           (17)                                              /*!< SCU_T::PVIEN: CACHEIEN Position        */
#define SCU_PVIEN_CACHEIEN_Msk           (0x1ul << SCU_PVIEN_CACHEIEN_Pos)                 /*!< SCU_T::PVIEN: CACHEIEN Mask            */

#define SCU_PVIEN_CANFD0IEN_Pos          (18)                                              /*!< SCU_T::PVIEN: CANFD0IEN Position       */
#define SCU_PVIEN_CANFD0IEN_Msk          (0x1ul << SCU_PVIEN_CANFD0IEN_Pos)                /*!< SCU_T::PVIEN: CANFD0IEN Mask           */

#define SCU_PVIEN_CANFD1IEN_Pos          (19)                                              /*!< SCU_T::PVIEN: CANFD1IEN Position       */
#define SCU_PVIEN_CANFD1IEN_Msk          (0x1ul << SCU_PVIEN_CANFD1IEN_Pos)                /*!< SCU_T::PVIEN: CANFD1IEN Mask           */

#define SCU_PVIEN_PQCIEN_Pos             (20)                                              /*!< SCU_T::PVIEN: PQCIEN Position          */
#define SCU_PVIEN_PQCIEN_Msk             (0x1ul << SCU_PVIEN_PQCIEN_Pos)                   /*!< SCU_T::PVIEN: PQCIEN Mask              */

#define SCU_PVIEN_CRYPTOIEN_Pos          (21)                                              /*!< SCU_T::PVIEN: CRYPTOIEN Position       */
#define SCU_PVIEN_CRYPTOIEN_Msk          (0x1ul << SCU_PVIEN_CRYPTOIEN_Pos)                /*!< SCU_T::PVIEN: CRYPTOIEN Mask           */

#define SCU_PVIEN_SCUIEN_Pos             (22)                                              /*!< SCU_T::PVIEN: SCUIEN Position          */
#define SCU_PVIEN_SCUIEN_Msk             (0x1ul << SCU_PVIEN_SCUIEN_Pos)                   /*!< SCU_T::PVIEN: SCUIEN Mask              */

#define SCU_PVIEN_KSIEN_Pos              (23)                                              /*!< SCU_T::PVIEN: KSIEN Position           */
#define SCU_PVIEN_KSIEN_Msk              (0x1ul << SCU_PVIEN_KSIEN_Pos)                    /*!< SCU_T::PVIEN: KSIEN Mask               */

#define SCU_PVIEN_KDFIEN_Pos             (24)                                              /*!< SCU_T::PVIEN: KDFIEN Position          */
#define SCU_PVIEN_KDFIEN_Msk             (0x1ul << SCU_PVIEN_KDFIEN_Pos)                   /*!< SCU_T::PVIEN: KDFIEN Mask              */

#define SCU_PVINTSTS_FLASHIF_Pos         (0)                                               /*!< SCU_T::PVINTSTS: FLASHIF Position      */
#define SCU_PVINTSTS_FLASHIF_Msk         (0x1ul << SCU_PVINTSTS_FLASHIF_Pos)               /*!< SCU_T::PVINTSTS: FLASHIF Mask          */

#define SCU_PVINTSTS_SRAM0IF_Pos         (1)                                               /*!< SCU_T::PVINTSTS: SRAM0IF Position      */
#define SCU_PVINTSTS_SRAM0IF_Msk         (0x1ul << SCU_PVINTSTS_SRAM0IF_Pos)               /*!< SCU_T::PVINTSTS: SRAM0IF Mask          */

#define SCU_PVINTSTS_SRAM1IF_Pos         (2)                                               /*!< SCU_T::PVINTSTS: SRAM1IF Position      */
#define SCU_PVINTSTS_SRAM1IF_Msk         (0x1ul << SCU_PVINTSTS_SRAM1IF_Pos)               /*!< SCU_T::PVINTSTS: SRAM1IF Mask          */

#define SCU_PVINTSTS_SRAM2IF_Pos         (3)                                               /*!< SCU_T::PVINTSTS: SRAM2IF Position      */
#define SCU_PVINTSTS_SRAM2IF_Msk         (0x1ul << SCU_PVINTSTS_SRAM2IF_Pos)               /*!< SCU_T::PVINTSTS: SRAM2IF Mask          */

#define SCU_PVINTSTS_APB0IF_Pos          (4)                                               /*!< SCU_T::PVINTSTS: APB0IF Position       */
#define SCU_PVINTSTS_APB0IF_Msk          (0x1ul << SCU_PVINTSTS_APB0IF_Pos)                /*!< SCU_T::PVINTSTS: APB0IF Mask           */

#define SCU_PVINTSTS_APB1IF_Pos          (5)                                               /*!< SCU_T::PVINTSTS: APB1IF Position       */
#define SCU_PVINTSTS_APB1IF_Msk          (0x1ul << SCU_PVINTSTS_APB1IF_Pos)                /*!< SCU_T::PVINTSTS: APB1IF Mask           */

#define SCU_PVINTSTS_EBIIF_Pos           (6)                                               /*!< SCU_T::PVINTSTS: EBIIF Position        */
#define SCU_PVINTSTS_EBIIF_Msk           (0x1ul << SCU_PVINTSTS_EBIIF_Pos)                 /*!< SCU_T::PVINTSTS: EBIIF Mask            */

#define SCU_PVINTSTS_SYSIF_Pos           (7)                                               /*!< SCU_T::PVINTSTS: SYSIF Position        */
#define SCU_PVINTSTS_SYSIF_Msk           (0x1ul << SCU_PVINTSTS_SYSIF_Pos)                 /*!< SCU_T::PVINTSTS: SYSIF Mask            */

#define SCU_PVINTSTS_GPIOIF_Pos          (8)                                               /*!< SCU_T::PVINTSTS: GPIOIF Position       */
#define SCU_PVINTSTS_GPIOIF_Msk          (0x1ul << SCU_PVINTSTS_GPIOIF_Pos)                /*!< SCU_T::PVINTSTS: GPIOIF Mask           */

#define SCU_PVINTSTS_FMCIF_Pos           (9)                                               /*!< SCU_T::PVINTSTS: FMCIF Position        */
#define SCU_PVINTSTS_FMCIF_Msk           (0x1ul << SCU_PVINTSTS_FMCIF_Pos)                 /*!< SCU_T::PVINTSTS: FMCIF Mask            */

#define SCU_PVINTSTS_PDMA0IF_Pos         (10)                                              /*!< SCU_T::PVINTSTS: PDMA0IF Position      */
#define SCU_PVINTSTS_PDMA0IF_Msk         (0x1ul << SCU_PVINTSTS_PDMA0IF_Pos)               /*!< SCU_T::PVINTSTS: PDMA0IF Mask          */

#define SCU_PVINTSTS_PDMA1IF_Pos         (11)                                              /*!< SCU_T::PVINTSTS: PDMA1IF Position      */
#define SCU_PVINTSTS_PDMA1IF_Msk         (0x1ul << SCU_PVINTSTS_PDMA1IF_Pos)               /*!< SCU_T::PVINTSTS: PDMA1IF Mask          */

#define SCU_PVINTSTS_HSUSBHIF_Pos        (12)                                              /*!< SCU_T::PVINTSTS: HSUSBHIF Position     */
#define SCU_PVINTSTS_HSUSBHIF_Msk        (0x1ul << SCU_PVINTSTS_HSUSBHIF_Pos)              /*!< SCU_T::PVINTSTS: HSUSBHIF Mask         */

#define SCU_PVINTSTS_HSUSBDIF_Pos        (13)                                              /*!< SCU_T::PVINTSTS: HSUSBDIF Position     */
#define SCU_PVINTSTS_HSUSBDIF_Msk        (0x1ul << SCU_PVINTSTS_HSUSBDIF_Pos)              /*!< SCU_T::PVINTSTS: HSUSBDIF Mask         */

#define SCU_PVINTSTS_SDH0IF_Pos          (14)                                              /*!< SCU_T::PVINTSTS: SDH0IF Position       */
#define SCU_PVINTSTS_SDH0IF_Msk          (0x1ul << SCU_PVINTSTS_SDH0IF_Pos)                /*!< SCU_T::PVINTSTS: SDH0IF Mask           */

#define SCU_PVINTSTS_EMAC0IF_Pos         (15)                                              /*!< SCU_T::PVINTSTS: EMAC0IF Position      */
#define SCU_PVINTSTS_EMAC0IF_Msk         (0x1ul << SCU_PVINTSTS_EMAC0IF_Pos)               /*!< SCU_T::PVINTSTS: EMAC0IF Mask          */

#define SCU_PVINTSTS_CRCIF_Pos           (16)                                              /*!< SCU_T::PVINTSTS: CRCIF Position        */
#define SCU_PVINTSTS_CRCIF_Msk           (0x1ul << SCU_PVINTSTS_CRCIF_Pos)                 /*!< SCU_T::PVINTSTS: CRCIF Mask            */

#define SCU_PVINTSTS_CACHEIF_Pos         (17)                                              /*!< SCU_T::PVINTSTS: CACHEIF Position      */
#define SCU_PVINTSTS_CACHEIF_Msk         (0x1ul << SCU_PVINTSTS_CACHEIF_Pos)               /*!< SCU_T::PVINTSTS: CACHEIF Mask          */

#define SCU_PVINTSTS_CANFD0IF_Pos        (18)                                              /*!< SCU_T::PVINTSTS: CANFD0IF Position     */
#define SCU_PVINTSTS_CANFD0IF_Msk        (0x1ul << SCU_PVINTSTS_CANFD0IF_Pos)              /*!< SCU_T::PVINTSTS: CANFD0IF Mask         */

#define SCU_PVINTSTS_CANFD1IF_Pos        (19)                                              /*!< SCU_T::PVINTSTS: CANFD1IF Position     */
#define SCU_PVINTSTS_CANFD1IF_Msk        (0x1ul << SCU_PVINTSTS_CANFD1IF_Pos)              /*!< SCU_T::PVINTSTS: CANFD1IF Mask         */

#define SCU_PVINTSTS_PQCIF_Pos           (20)                                              /*!< SCU_T::PVINTSTS: PQCIF Position        */
#define SCU_PVINTSTS_PQCIF_Msk           (0x1ul << SCU_PVINTSTS_PQCIF_Pos)                 /*!< SCU_T::PVINTSTS: PQCIF Mask            */

#define SCU_PVINTSTS_CRYPTOIF_Pos        (21)                                              /*!< SCU_T::PVINTSTS: CRYPTOIF Position     */
#define SCU_PVINTSTS_CRYPTOIF_Msk        (0x1ul << SCU_PVINTSTS_CRYPTOIF_Pos)              /*!< SCU_T::PVINTSTS: CRYPTOIF Mask         */

#define SCU_PVINTSTS_SCUIF_Pos           (22)                                              /*!< SCU_T::PVINTSTS: SCUIF Position        */
#define SCU_PVINTSTS_SCUIF_Msk           (0x1ul << SCU_PVINTSTS_SCUIF_Pos)                 /*!< SCU_T::PVINTSTS: SCUIF Mask            */

#define SCU_PVINTSTS_KSIF_Pos            (23)                                              /*!< SCU_T::PVINTSTS: KSIF Position         */
#define SCU_PVINTSTS_KSIF_Msk            (0x1ul << SCU_PVINTSTS_KSIF_Pos)                  /*!< SCU_T::PVINTSTS: KSIF Mask             */

#define SCU_PVINTSTS_KDFIF_Pos           (24)                                              /*!< SCU_T::PVINTSTS: KDFIF Position        */
#define SCU_PVINTSTS_KDFIF_Msk           (0x1ul << SCU_PVINTSTS_KDFIF_Pos)                 /*!< SCU_T::PVINTSTS: KDFIF Mask            */

#define SCU_VERSION_MINOR_Pos            (0)                                               /*!< SCU_T::VERSION: MINOR Position         */
#define SCU_VERSION_MINOR_Msk            (0xfffful << SCU_VERSION_MINOR_Pos)               /*!< SCU_T::VERSION: MINOR Mask             */

#define SCU_VERSION_SUB_Pos              (16)                                              /*!< SCU_T::VERSION: SUB Position           */
#define SCU_VERSION_SUB_Msk              (0xfful << SCU_VERSION_SUB_Pos)                   /*!< SCU_T::VERSION: SUB Mask               */

#define SCU_VERSION_MAJOR_Pos            (24)                                              /*!< SCU_T::VERSION: MAJOR Position         */
#define SCU_VERSION_MAJOR_Msk            (0xfful << SCU_VERSION_MAJOR_Pos)                 /*!< SCU_T::VERSION: MAJOR Mask             */

/**@}*/ /* SCU_CONST */
/**@}*/ /* end of SCU register group */

/**@}*/ /* end of REGISTER group */
#endif /* __SCU_REG_H__ */
