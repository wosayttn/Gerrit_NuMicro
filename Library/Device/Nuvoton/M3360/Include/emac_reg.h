/**************************************************************************//**
 * @file     emac_reg.h
 * @version  V1.00
 * @brief    NUC990 EMAC driver header file
 *
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef __EMAC_REG_H__
#define __EMAC_REG_H__

#ifdef __cplusplus
extern "C"
{
#endif

/*---------------------- Ethernet MAC Controller -------------------------*/
/**
    @addtogroup EMAC Ethernet MAC Controller(EMAC)
    Memory Mapped Structure for EMAC Controller
@{ */
 
typedef struct
{


/**
 * @var EMAC_T::CAMCMR
 * Offset: 0x00  EMAC n CAM Command Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |AUP       |Accept Unicast Packet
 * |        |          |The AUP controls the unicast packet reception
 * |        |          |If AUP is enabled, EMAC receives all incoming packet its destination MAC address is a unicast address.
 * |        |          |0 = EMAC receives packet depends on the CAM comparison result.
 * |        |          |1 = EMAC receives all unicast packets.
 * |[1]     |AMP       |Accept Multicast Packet
 * |        |          |The AMP controls the multicast packet reception
 * |        |          |If AMP is enabled, EMAC receives all incoming packet its destination MAC address is a multicast address.
 * |        |          |0 = EMAC receives packet depends on the CAM comparison result.
 * |        |          |1 = EMAC receives all multicast packets.
 * |[2]     |ABP       |Accept Broadcast Packet
 * |        |          |The ABP controls the broadcast packet reception
 * |        |          |If ABP is enabled, EMAC receives all incoming packet its destination MAC address is a broadcast address.
 * |        |          |0 = EMAC receives packet depends on the CAM comparison result.
 * |        |          |1 = EMAC receives all broadcast packets.
 * |[3]     |CCAM      |Complement CAM Compare
 * |        |          |The CCAM controls the complement of the CAM comparison result
 * |        |          |If the ECMP and CCAM are both enabled, the incoming packet with specific destination MAC address configured in CAM entry will be dropped
 * |        |          |And the incoming packet with destination MAC address does not configured in any CAM entry will be received.
 * |        |          |0 = The CAM comparison result does not complement.
 * |        |          |1 = The CAM comparison result complemented.
 * |        |          |Note: When CCAM is set high, both AHMP and AHUP must be reset low.
 * |[4]     |ECMP      |CAM Compare Enable Bit
 * |        |          |The ECMP controls the enable of CAM comparison function for destination MAC address recognition
 * |        |          |If software wants to receive a packet with specific destination MAC address, configures the MAC address into CAM 12~0, then enables that CAM entry and set ECMP to 1.
 * |        |          |0 = CAM comparison function for destination MAC address recognition Disabled.
 * |        |          |1 = CAM comparison function for destination MAC address recognition Enabled.
 * |[8]     |AHUP      |Accept Hash Unicast Packet
 * |        |          |The AHUP controls the hash unicast packet reception
 * |        |          |If AHUP is enabled, EMAC receives all incoming packet its destination MAC address is a unicast address according to the hash table.
 * |        |          |0 = EMAC receives packet depends on the CAM comparison result.
 * |        |          |1 = EMAC receives all unicast packets that match the hash table.
 * |        |          |Note: AHUP is only valid when AUP is reset low.
 * |[9]     |AHMP      |Accept Hash Multicast Packet
 * |        |          |The AHMP controls the hash multicast packet reception
 * |        |          |If AHMP is enabled, EMAC receives all incoming packet its destination MAC address is a multicast address according to the hash table.
 * |        |          |0 = EMAC receives packet depends on the CAM comparison result.
 * |        |          |1 = EMAC receives all multicast packets that match the hash table.
 * |        |          |Note: AHMP is only valid when AMP is reset low.
 * @var EMAC_T::CAMEN
 * Offset: 0x04  EMAC n CAM Enable Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |CAMxEN    |CAM Entry X Enable Bit
 * |        |          |The CAMxEN controls the validation of CAM entry x. The x can be 0 to 15.
 * |        |          |The CAM entry 13, 14 and 15 are for PAUSE control frame transmission
 * |        |          |If software wants to transmit a PAUSE control frame out to network, the enable bits of these three CAM entries all must be enabled first.
 * |        |          |0 = CAM entry x Disabled.
 * |        |          |1 = CAM entry x Enabled.
 * @var EMAC_T::CAM0M
 * Offset: 0x08  EMAC n CAM 0 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM0L
 * Offset: 0x0C  EMAC n CAM 0 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM1M
 * Offset: 0x10  EMAC n CAM 1 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM1L
 * Offset: 0x14  EMAC n CAM 1 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM2M
 * Offset: 0x18  EMAC n CAM 2 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM2L
 * Offset: 0x1C  EMAC n CAM 2 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM3M
 * Offset: 0x20  EMAC n CAM 3 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM3L
 * Offset: 0x24  EMAC n CAM 3 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM4M
 * Offset: 0x28  EMAC n CAM 4 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM4L
 * Offset: 0x2C  EMAC n CAM 4 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM5M
 * Offset: 0x30  EMAC n CAM 5 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM5L
 * Offset: 0x34  EMAC n CAM 5 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM6M
 * Offset: 0x38  EMAC n CAM 6 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM6L
 * Offset: 0x3C  EMAC n CAM 6 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM7M
 * Offset: 0x40  EMAC n CAM 7 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM7L
 * Offset: 0x44  EMAC n CAM 7 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM8M
 * Offset: 0x48  EMAC n CAM 8 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM8L
 * Offset: 0x4C  EMAC n CAM 8 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM9M
 * Offset: 0x50  EMAC n CAM 9 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM9L
 * Offset: 0x54  EMAC n CAM 9 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM10M
 * Offset: 0x58  EMAC n CAM 10 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM10L
 * Offset: 0x5C  EMAC n CAM 10 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM11M
 * Offset: 0x60  EMAC n CAM 11 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM11L
 * Offset: 0x64  EMAC n CAM 11 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM12M
 * Offset: 0x68  EMAC n CAM 12 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM12L
 * Offset: 0x6C  EMAC n CAM 12 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM13M
 * Offset: 0x70  EMAC n CAM 13 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM13L
 * Offset: 0x74  EMAC n CAM 13 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM14M
 * Offset: 0x78  EMAC n CAM 14 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CAMxM     |CAMx Most Significant Word
 * |        |          |The CAMxM keeps the bit 47~16 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM14L
 * Offset: 0x7C  EMAC n CAM 14 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:16] |CAMxL     |CAMx Least Significant Word
 * |        |          |The CAMxL keeps the bit 15~0 of MAC address
 * |        |          |The x can be the 0~14
 * |        |          |The register pair {EMACn_CAMxM, EMACn_CAMxL} represents a CAM entry and keeps a MAC address.
 * |        |          |For example, if the MAC address 00-50-BA-33-BA-44 kept in CAM entry 1, the register EMACn_CAM1M is 32'h0050_BA33 and EMACn_CAM1L is 32'hBA44_0000.
 * @var EMAC_T::CAM15M
 * Offset: 0x80  EMAC n CAM 15 Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |OPCode    |OP Code Field of PAUSE Control Frame
 * |        |          |In the PAUSE control frame, an op code field defined and is 16'h0001.
 * |[31:16] |LenType   |Length/Type Field of PAUSE Control Frame
 * |        |          |In the PAUSE control frame, a length/type field defined and is 16'h8808.
 * @var EMAC_T::CAM15L
 * Offset: 0x84  EMAC n CAM 15 Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:24] |Operand   |Pause Parameter
 * |        |          |In the PAUSE control frame, an operand field defined and controls how much time the destination Ethernet MAC Controller paused
 * |        |          |The unit of the operand is a slot time, the 512 bits time.
 * @var EMAC_T::TXDLSA
 * Offset: 0x88  EMAC n Transmit Descriptor Link List Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |TXDLSA    |Transmit Descriptor Link-list Start Address
 * |        |          |The TXDLSA keeps the start address of transmit descriptor link-list
 * |        |          |If the software enables the bit TXON (EMACn_MCMDR[8]), the content of TXDLSA will be loaded into the current transmit descriptor start address register (EMACn_CTXDSA)
 * |        |          |The TXDLSA does not be updated by EMAC
 * |        |          |During the operation, EMAC will ignore the bits [1:0] of TXDLSA
 * |        |          |This means that each TX descriptor always must locate at word boundary memory address.
 * |        |          |Note: After TXON (EMACn_MCMDR[8]) is enabled, if the user wants to modify TXDLSA, SWR needs to be executed first.
 * @var EMAC_T::RXDLSA
 * Offset: 0x8C  EMAC n Receive Descriptor Link List Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |RXDLSA    |Receive Descriptor Link-list Start Address
 * |        |          |The RXDLSA keeps the start address of receive descriptor link-list
 * |        |          |If the SOFTWARE enables the bit RXON (EMACn_MCMDR[0]), the content of RXDLSA will be loaded into the current receive descriptor start address register (EMACn_CRXDSA)
 * |        |          |The RXDLSA does not be updated by EMAC
 * |        |          |During the operation, EMAC will ignore the bits [1:0] of RXDLSA
 * |        |          |This means that each RX descriptor always must locate at word boundary memory address.
 * |        |          |After RXON (EMACn_MCMDR[0]) is enabled, if the user wants to modify RXDLSA, SWR needs to be executed first.
 * @var EMAC_T::MCMDR
 * Offset: 0x90  EMAC n MAC Command Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |RXON      |Frame Reception ON
 * |        |          |The RXON controls the normal packet reception of EMAC
 * |        |          |If the RXON is set to high, the EMAC starts the packet reception process, including the RX descriptor fetching, packet reception and RX descriptor modification.
 * |        |          |It is necessary to finish EMAC initial sequence before enable RXON
 * |        |          |Otherwise, the EMAC operation is undefined.
 * |        |          |If the RXON is disabled during EMAC is receiving an incoming packet, the EMAC stops the packet reception process after the current packet reception finished.
 * |        |          |0 = Packet reception process stopped.
 * |        |          |1 = Packet reception process started.
 * |[1]     |ALP       |Accept Long Packet
 * |        |          |The ALP controls the long packet, which packet length is greater than 1518 bytes, reception
 * |        |          |If the ALP is set to high, the EMAC will accept the long packet.
 * |        |          |Otherwise, the long packet will be dropped.
 * |        |          |0 = Ethernet MAC controller dropped the long packet.
 * |        |          |1 = Ethernet MAC controller received the long packet.
 * |[2]     |ARP       |Accept Runt Packet
 * |        |          |The ARP controls the runt packet, which length is less than 64 bytes, reception
 * |        |          |If the ARP is set to high, the EMAC will accept the runt packet.
 * |        |          |Otherwise, the runt packet will be dropped.
 * |        |          |0 = Ethernet MAC controller dropped the runt packet.
 * |        |          |1 = Ethernet MAC controller received the runt packet.
 * |[3]     |ACP       |Accept Control Packet
 * |        |          |The ACP controls the control frame reception
 * |        |          |When the ACP is set to high, the EMAC will accept the control frame if it is correct, and drop the control frame if it is incorrect
 * |        |          |When the ACP is reset to low, the control frame will be received as a normal frame and not considered a control frame
 * |        |          |It is recommended that SOFTWARE only enable ACP while EMAC is operating on full duplex mode.
 * |        |          |0 = Ethernet MAC controller received the control frame but considered it a normal frame.
 * |        |          |1 = Ethernet MAC controller received the control frame.
 * |[4]     |AEP       |Accept CRC Error Packet
 * |        |          |The AEP controls the EMAC accepts or drops the CRC error packet
 * |        |          |If the AEP is set to high, the incoming packet with CRC error will be received by EMAC as a good packet.
 * |        |          |0 = Ethernet MAC controller dropped the CRC error packet.
 * |        |          |1 = Ethernet MAC controller received the CRC error packet.
 * |[5]     |SPCRC     |Strip CRC Checksum
 * |        |          |The SPCRC controls if the length of incoming packet is calculated with 4 bytes CRC checksum
 * |        |          |If the SPCRC is set to high, 4 bytes CRC checksum is excluded from length calculation of incoming packet.
 * |        |          |0 = The 4 bytes CRC checksum is included in packet length calculation.
 * |        |          |1 = The 4 bytes CRC checksum is excluded in packet length calculation.
 * |[6]     |MGPWKEN   |Magic Packet Wake-up Enable Bit
 * |        |          |The MGPWKEN high enables the functionality that Ethernet MAC controller checked if the incoming packet is Magic Packet and wakeup system from Power-down mode.
 * |        |          |If incoming packet was a Magic Packet and the system was in Power-down, the Ethernet MAC controller would generate a wakeup event to wake system up from Power-down mode.
 * |        |          |0 = Wake-up by Magic Packet function Disabled.
 * |        |          |1 = Wake-up by Magic Packet function Enabled.
 * |[8]     |TXON      |Frame Transmission ON
 * |        |          |The TXON controls the normal packet transmission of EMAC
 * |        |          |If the TXON is set to high, the EMAC starts the packet transmission process, including the TX descriptor fetching, packet transmission and TX descriptor modification.
 * |        |          |It is must to finish EMAC initial sequence before enable TXON
 * |        |          |Otherwise, the EMAC operation is undefined.
 * |        |          |If the TXON is disabled during EMAC is transmitting a packet out, the EMAC stops the packet transmission process after the current packet transmission finished.
 * |        |          |0 = Packet transmission process stopped.
 * |        |          |1 = Packet transmission process started.
 * |[9]     |NDEF      |No Deferral
 * |        |          |The NDEF controls the enable of deferral exceed counter
 * |        |          |If NDEF is set to high, the deferral exceed counter is disabled
 * |        |          |The NDEF is only useful while EMAC is operating on half duplex mode.
 * |        |          |0 = The deferral exceed counter Enabled.
 * |        |          |1 = The deferral exceed counter Disabled.
 * |[10]    |ENTF      |RMII TX Falling-Edge Launch Enable Bit
 * |        |          |0 = TXD[1:0] and TX_EN are launched on the REFCLK rising edge.
 * |        |          |1 = TXD[1:0] and TX_EN are launched on the REFCLK falling edge.
 * |        |          |Note: Set ENTF to 1 only when the RMII transmit timing is marginal
 * |        |          |This bit must be configured during initialization and kept fixed
 * |        |          |Do not change it at run time.
 * |[11]    |RTIOEN    |RX TCP/IP Offload Engine Enable Bit
 * |        |          |The RTIOEN controls the RX TCP/IP checksum comparison and error detection.
 * |        |          |0 = RX TCP/IP Offload Engine Disabled.
 * |        |          |1 = IPv4 header checksum and payload checksum (TCP or UDP) comparison and IP header error detection Enabled.
 * |[16]    |SDPZ      |Send PAUSE Frame
 * |        |          |The SDPZ controls the PAUSE control frame transmission.
 * |        |          |If SOFTWARE wants to send a PAUSE control frame out, the CAM entry 13, 14 and 15 must be configured first and the corresponding CAM enable bit of CAMEN register also must be set
 * |        |          |Then, set SDPZ to 1 enables the PAUSE control frame transmission.
 * |        |          |The SDPZ is a self-clear bit
 * |        |          |This means after the PAUSE control frame transmission has completed, the SDPZ will be cleared automatically.
 * |        |          |It is recommended that only enabling SDPZ while EMAC is operating in Full Duplex mode.
 * |        |          |0 = PAUSE control frame transmission completed.
 * |        |          |1 = PAUSE control frame transmission Enabled.
 * |[17]    |SQECHKEN  |SQE Checking Enable Bit
 * |        |          |The SQECHKEN controls the enable of SQE checking
 * |        |          |The SQE checking is only available while EMAC is operating on 10M bps and half duplex mode
 * |        |          |In other words, the SQECHKEN cannot affect EMAC operation, if the EMAC is operating on 100M bps or full duplex mode.
 * |        |          |0 = SQE checking Disabled while EMAC is operating in 10Mbps and Half Duplex mode.
 * |        |          |1 = SQE checking Enabled while EMAC is operating in 10Mbps and Half Duplex mode.
 * |[18]    |FDUP      |Full Duplex Mode Selection
 * |        |          |The FDUP controls that if EMAC is operating on full or half duplex mode.
 * |        |          |0 = EMAC operates in half duplex mode.
 * |        |          |1 = EMAC operates in full duplex mode.
 * |[19]    |ENRF      |RMII RX Falling-Edge Launch Enable Bit
 * |        |          |0 = RXD[1:0] and RX_DV are sampled on the REFCLK rising edge.
 * |        |          |1 = RXD[1:0] and RX_DV are sampled on the REFCLK falling edge.
 * |        |          |Note: Set ENRF to 1 only when the RMII receive timing is marginal
 * |        |          |This bit must be configured during initialization and kept fixed
 * |        |          |Do not change it at run time.
 * |[20]    |OPMOD     |Operation Mode Selection
 * |        |          |The OPMOD defines that if the EMAC is operating on 10M or 100M bps mode.
 * |        |          |0 = EMAC operates in 10Mbps mode.
 * |        |          |1 = EMAC operates in 100Mbps mode.
 * |[24]    |SWR       |Software Reset
 * |        |          |The SWR implements a reset function to make the EMAC return default state
 * |        |          |The SWR is a self-clear bit
 * |        |          |This means after the software reset finished, the SWR will be cleared automatically
 * |        |          |Enable SWR can also reset all control and status registers.
 * |        |          |The EMAC re-initial is necessary after the software reset completed.
 * |        |          |0 = Software reset completed.
 * |        |          |1 = Software reset Enabled.
 * @var EMAC_T::MIID
 * Offset: 0x94  EMAC n MII Management Data Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |DATA      |MII Management Data
 * |        |          |The MIIData is the 16 bits data that will be written into the registers of external PHY for MII Management write command or the data from the registers of external PHY for MII Management read command.
 * @var EMAC_T::MIIDA
 * Offset: 0x98  EMAC n MII Management Control and Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[4:0]   |PHYRAD    |PHY Register Address
 * |        |          |The PHYRAD keeps the address to indicate which register of external PHY is the target of the MII management command.
 * |[12:8]  |PHYAD     |PHY Address
 * |        |          |The PHYAD keeps the address to differentiate which external PHY is the target of the MII management command.
 * |[16]    |WRITE     |Write Command
 * |        |          |The WRITE defines the MII management command is a read or write.
 * |        |          |0 = MII management command is a read command.
 * |        |          |1 = MII management command is a write command.
 * |[17]    |BUSY      |Busy Bit
 * |        |          |The BUSY controls the enable of the MII management frame generation
 * |        |          |If SOFTWARE wants to access registers of external PHY, it set BUSY to high and EMAC generates the MII management frame to external PHY through MII Management I/F
 * |        |          |The BUSY is a self-clear bit
 * |        |          |This means the BUSY will be cleared automatically after the MII management command finished.
 * |        |          |0 = MII management command generation finished.
 * |        |          |1 = MII management command generation Enabled.
 * |[18]    |PREAMSP   |Preamble Suppress
 * |        |          |The PREAMSP controls the preamble field generation of MII management frame
 * |        |          |If the PREAMSP is set to high, the preamble field generation of MII management frame is skipped.
 * |        |          |0 = Preamble field generation of MII management frame not skipped.
 * |        |          |1 = Preamble field generation of MII management frame skipped.
 * |[19]    |MDCON     |MDC Clock ON Always
 * |        |          |The MDC controls the MDC clock generation
 * |        |          |If the MDCON is set to high, the MDC clock actives always
 * |        |          |Otherwise, the MDC will only active while SOFTWARE issues a MII management command.
 * |        |          |0 = MDC clock only actives while SOFTWARE issues a MII management command.
 * |        |          |1 = MDC clock actives always.
 * @var EMAC_T::FFTCR
 * Offset: 0x9C  EMAC n FIFO Threshold Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[1:0]   |RXTHD     |RXFIFO Low Threshold
 * |        |          |The RXTHD controls when RXDMA requests internal arbiter for data transfer between RXFIFO and system memory
 * |        |          |The RXTHD defines not only the high threshold of RXFIFO, but also the low threshold
 * |        |          |The low threshold is the half of high threshold always
 * |        |          |During the packet reception, if the RXFIFO reaches the high threshold, the RXDMA starts to transfer frame data from RXFIFO to system memory
 * |        |          |If the frame data in RXFIFO is less than low threshold, RXDMA stops to transfer the frame data to system memory.
 * |        |          |00 = Depend on the burst length setting
 * |        |          |If the burst length is 8 words, high threshold is 8 words, too.
 * |        |          |01 = RXFIFO high threshold is 64B and low threshold is 32B.
 * |        |          |10 = RXFIFO high threshold is 128B and low threshold is 64B.
 * |        |          |11 = RXFIFO high threshold is 192B and low threshold is 96B.
 * |[9:8]   |TXTHD     |TXFIFO Low Threshold
 * |        |          |The TXTHD controls when TXDMA requests internal arbiter for data transfer between system memory and TXFIFO
 * |        |          |The TXTHD defines not only the low threshold of TXFIFO, but also the high threshold
 * |        |          |The high threshold is the twice of low threshold always
 * |        |          |During the packet transmission, if the TXFIFO reaches the high threshold, the TXDMA stops generate request to transfer frame data from system memory to TXFIFO
 * |        |          |If the frame data in TXFIFO is less than low threshold, TXDMA starts to transfer frame data from system memory to TXFIFO.
 * |        |          |The TXTHD also defines when the TXMAC starts to transmit frame out to network
 * |        |          |The TXMAC starts to transmit the frame out while the TXFIFO first time reaches the high threshold during the transmission of the frame
 * |        |          |If the frame data length is less than TXFIFO high threshold, the TXMAC starts to transmit the frame out after the frame data are all inside the TXFIFO.
 * |        |          |00 = Undefined.
 * |        |          |01 = TXFIFO low threshold is 64B and high threshold is 128B.
 * |        |          |10 = TXFIFO low threshold is 80B and high threshold is 160B.
 * |        |          |11 = TXFIFO low threshold is 96B and high threshold is 192B.
 * |[21:20] |BURSTLEN  |DMA Burst Length
 * |        |          |This defines the burst length of AHB bus cycle while EMAC accesses system memory.
 * |        |          |00 = 4 words.
 * |        |          |01 = 8 words.
 * |        |          |10 = 16 words.
 * |        |          |11 = 16 words.
 * @var EMAC_T::TSDR
 * Offset: 0xA0  EMAC n Transmit Start Demand Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |TSD       |Transmit Start Demand
 * |        |          |If the TX descriptor is not available for use of TXDMA after the TXON (EMACn_MCMDR[8]) is enabled, the FSM (Finite State Machine) of TXDMA enters the Halt state and the frame transmission is halted
 * |        |          |After the SOFTWARE has prepared the new TX descriptor for frame transmission, it must issue a write command to EMACn_TSDR register to make TXDMA to leave Halt state and continue the frame transmission.
 * |        |          |The EMACn_TSDR is a write only register and the value read from this register is undefined.
 * |        |          |The write to EMACn_TSDR register takes effect only when TXDMA stayed at Halt state.
 * @var EMAC_T::RSDR
 * Offset: 0xA4  EMAC n Receive Start Demand Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |RSD       |Receive Start Demand
 * |        |          |If the RX descriptor is not available for use of RXDMA after the RXON (EMACn_MCMDR[0]) is enabled, the FSM (Finite State Machine) of RXDMA enters the Halt state and the frame reception is halted
 * |        |          |After the SOFTWARE has prepared the new RX descriptor for frame reception, it must issue a write command to EMACn_RSDR register to make RXDMA to leave Halt state and continue the frame reception.
 * |        |          |The EMACn_RSDR is a write only register and the value read from this register is undefined.
 * |        |          |The write to EMACn_RSDR register takes effect only when RXDMA stayed at Halt state.
 * @var EMAC_T::DMARFC
 * Offset: 0xA8  EMAC n Maximum Receive Frame Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |RXMS      |Maximum Receive Frame Length
 * |        |          |The RXMS defines the maximum frame length for received frame
 * |        |          |If the frame length of received frame is greater than RXMS, and bit MFLEIEN (EMACn_MIEN[8]) is also enabled, the bit DFO (EMACn_MISTA[8]) is set and the RX interrupt is triggered.
 * |        |          |It is recommended that only use RXMS to qualify the length of received frame while SOFTWARE wants to receive a frame which length is greater than 1518 bytes.
 * @var EMAC_T::MIEN
 * Offset: 0xAC  EMAC n MAC Interrupt Enable Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |RXIEN     |Receive Interrupt Enable Bit
 * |        |          |The RXIEN controls the RX interrupt generation.
 * |        |          |If RXIEN is enabled and RXINTR (EMACn_MISTA[0]) is high, EMAC generates the RX interrupt to CPU
 * |        |          |If RXIEN is disabled, no RX interrupt is generated to CPU even any status bit EMACn_MISTA[15:1] is set and the corresponding bit of EMACn_MIEN is enabled
 * |        |          |In other words, if SOFTWARE wants to receive RX interrupt from EMAC, this bit must be enabled
 * |        |          |And, if SOFTWARE doesn't want to receive any RX interrupt from EMAC, disables this bit.
 * |        |          |0 = RXINTR (EMACn_MISTA[0]) is masked and RX interrupt generation Disabled.
 * |        |          |1 = RXINTR (EMACn_MISTA[0]) is not masked and RX interrupt generation Enabled.
 * |[1]     |CRCEIEN   |CRC Error Interrupt Enable Bit
 * |        |          |The CRCEIEN controls the CRCE (EMACn_MISTA[1]) interrupt generation
 * |        |          |If CRCE (EMACn_MISTA[1]) is set, and both CRCEIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If CRCEIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the CRCE (EMACn_MISTA[1]) is set.
 * |        |          |0 = CRCE (EMACn_MISTA[1]) trigger RX interrupt Disabled.
 * |        |          |1 = CRCE (EMACn_MISTA[1]) trigger RX interrupt Enabled.
 * |[2]     |RXOVIEN   |Receive FIFO Overflow Interrupt Enable Bit
 * |        |          |The RXOVIEN controls the RXOV (EMACn_MISTA[2]) interrupt generation
 * |        |          |If RXOV (EMACn_MISTA[2]) is set, and both RXOVIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If RXOVIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the RXOV (EMACn_MISTA[2]) is set.
 * |        |          |0 = RXOV (EMACn_MISTA[2]) trigger RX interrupt Disabled.
 * |        |          |1 = RXOV (EMACn_MISTA[2]) trigger RX interrupt Enabled.
 * |[3]     |LPIEN     |Long Packet Interrupt Enable Bit
 * |        |          |The LPIEN controls the PTLE (EMACn_MISTA[3]) interrupt generation
 * |        |          |If PTLE (EMACn_MISTA[3]) is set, and both LPIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If LPIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the PTLE (EMACn_MISTA[3]) is set.
 * |        |          |0 = PTLE (EMACn_MISTA[3]) trigger RX interrupt Disabled.
 * |        |          |1 = PTLE (EMACn_MISTA[3]) trigger RX interrupt Enabled.
 * |[4]     |RXGDIEN   |Receive Good Interrupt Enable Bit
 * |        |          |The RXGDIEN controls the RXGD (EMACn_MISTA[4]) interrupt generation
 * |        |          |If RXGD (EMACn_MISTA[4]) is set, and both RXGDIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If RXGDIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the RXGD (EMACn_MISTA[4]) is set.
 * |        |          |0 = RXGD (EMACn_MISTA[4]) trigger RX interrupt Disabled.
 * |        |          |1 = RXGD (EMACn_MISTA[4]) trigger RX interrupt Enabled.
 * |[5]     |ALIEIEN   |Alignment Error Interrupt Enable Bit
 * |        |          |The ALIEIEN controls the ALIE (EMACn_MISTA[5]) interrupt generation
 * |        |          |If ALIE (EMACn_MISTA[5]) is set, and both ALIEIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If ALIEIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the ALIE (EMACn_MISTA[5]) is set.
 * |        |          |0 = ALIE (EMACn_MISTA[5]) trigger RX interrupt Disabled.
 * |        |          |1 = ALIE (EMACn_MISTA[5]) trigger RX interrupt Enabled.
 * |[6]     |RPIEN     |Runt Packet Interrupt Enable Bit
 * |        |          |The RPIEN controls the RP (EMACn_MISTA[6]) interrupt generation
 * |        |          |If RP (EMACn_MISTA[6]) is set, and both RPIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If RPIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the RP (EMACn_MISTA[6]) is set.
 * |        |          |0 = RP (EMACn_MISTA[6]) trigger RX interrupt Disabled.
 * |        |          |1 = RP (EMACn_MISTA[6]) trigger RX interrupt Enabled.
 * |[7]     |MMPIEN    |Miss Packet Counter Overrun Interrupt Enable Bit
 * |        |          |The MMPIEN controls the MMP (EMACn_MISTA[7]) interrupt generation
 * |        |          |If MMP (EMACn_MISTA[7]) is set, and both MMPIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If MMPIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the MMP (EMACn_MISTA[7]) is set.
 * |        |          |0 = MMP (EMACn_MISTA[7]) trigger RX interrupt Disabled.
 * |        |          |1 = MMP (EMACn_MISTA[7]) trigger RX interrupt Enabled.
 * |[8]     |MFLEIEN   |Maximum Frame Length Exceed Interrupt Enable Bit
 * |        |          |The MFLEIEN controls the DFO (EMACn_MISTA[8]) interrupt generation
 * |        |          |If DFO (EMACn_MISTA[8]) is set, and both MFLEIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If MFLEIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the DFO (EMACn_MISTA[8]) is set.
 * |        |          |0 = DFO (EMACn_MISTA[8]) trigger RX interrupt Disabled.
 * |        |          |1 = DFO (EMACn_MISTA[8]) trigger RX interrupt Enabled.
 * |[9]     |DENIEN    |DMA Early Notification Interrupt Enable Bit
 * |        |          |The DENIEN controls the DEN (EMACn_MISTA[9]) interrupt generation
 * |        |          |If DEN (EMACn_MISTA[9]) is set, and both DENIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If DENIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the DEN (EMACn_MISTA[9]) is set.
 * |        |          |0 = DEN (EMACn_MISTA[9]) trigger RX interrupt Disabled.
 * |        |          |1 = DEN (EMACn_MISTA[9]) trigger RX interrupt Enabled.
 * |[10]    |RDUIEN    |Receive Descriptor Unavailable Interrupt Enable Bit
 * |        |          |The RDUIEN controls the RDU (EMACn_MISTA[10]) interrupt generation
 * |        |          |If RDU (EMACn_MISTA[10]) is set, and both RDUIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If RDUIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the RDU (EMACn_MISTA[10]) is set.
 * |        |          |0 = RDU (EMACn_MISTA[10]) trigger RX interrupt Disabled.
 * |        |          |1 = RDU (EMACn_MISTA[10]) trigger RX interrupt Enabled.
 * |[11]    |RXBEIEN   |Receive Bus Error Interrupt Enable Bit
 * |        |          |The RXBEIEN controls the RXBERR (EMACn_MISTA[11]) interrupt generation
 * |        |          |If RXBERR (EMACn_MISTA[11]) is set, and both RXBEIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If RXBEIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the RXBERR (EMACn_MISTA[11]) is set.
 * |        |          |0 = RXBERR (EMACn_MISTA[11]) trigger RX interrupt Disabled.
 * |        |          |1 = RXBERR (EMACn_MISTA[11]) trigger RX interrupt Enabled.
 * |[14]    |CFRIEN    |Control Frame Receive Interrupt Enable Bit
 * |        |          |The CFRIEN controls the CFR (EMACn_MISTA[14]) interrupt generation
 * |        |          |If CFR (EMACn_MISTA[14]) is set, and both CFRIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If CFRIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the CFR (EMACn_MISTA[14]) is set.
 * |        |          |0 = CFR (EMACn_MISTA[14]) trigger RX interrupt Disabled.
 * |        |          |1 = CFR (EMACn_MISTA[14]) trigger RX interrupt Enabled.
 * |[15]    |WOLIEN    |Magic Packet Receive Interrupt Enable Bit
 * |        |          |The WOLIEN controls the MGPR (EMACn_MISTA[15]) interrupt generation
 * |        |          |If MGPR (EMACn_MISTA[15]) is set, and both WOLIEN and RXIEN (EMACn_MIEN[0]) are enabled, the EMAC generates the RX interrupt to CPU
 * |        |          |If WOLIEN or RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated to CPU even the MGPR (EMACn_MISTA[15]) is set.
 * |        |          |0 = MGPR (EMACn_MISTA[15]) trigger RX interrupt Disabled.
 * |        |          |1 = MGPR (EMACn_MISTA[15]) trigger RX interrupt Enabled.
 * |[16]    |TXIEN     |Transmit Interrupt Enable Bit
 * |        |          |The TXIEN controls the TX interrupt generation.
 * |        |          |If TXIEN is enabled and TXINTR (EMACn_MISTA[16]) is high, EMAC generates the TX interrupt to CPU
 * |        |          |If TXIEN is disabled, no TX interrupt is generated to CPU even any status bit of EMACn_MISTA[24:17] is set and the corresponding bit of EMACn_MIEN is enabled
 * |        |          |In other words, if SOFTWARE wants to receive TX interrupt from EMAC, this bit must be enabled
 * |        |          |And, if SOFTWARE doesn't want to receive any TX interrupt from EMAC, disables this bit.
 * |        |          |0 = TXINTR (EMACn_MISTA[16]) is masked and TX interrupt generation Dsiabled.
 * |        |          |1 = TXINTR (EMACn_MISTA[16]) is not masked and TX interrupt generation Enabled.
 * |[17]    |TXUDIEN   |Transmit FIFO Underflow Interrupt Enable Bit
 * |        |          |The TXUDIEN controls the TXEMP (EMACn_MISTA[17]) interrupt generation
 * |        |          |If TXEMP (EMACn_MISTA[17]) is set, and both TXUDIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TXUDIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the TXEMP (EMACn_MISTA[17]) is set.
 * |        |          |0 = TXEMP (EMACn_MISTA[17]) trigger TX interrupt Disabled.
 * |        |          |1 = TXEMP (EMACn_MISTA[17]) trigger TX interrupt Enabled.
 * |[18]    |TXCPIEN   |Transmit Completion Interrupt Enable Bit
 * |        |          |The TXCPIEN controls the TXCP (EMACn_MISTA[18]) interrupt generation
 * |        |          |If TXCP (EMACn_MISTA[18]) is set, and both TXCPIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TXCPIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the TXCP (EMACn_MISTA[18]) is set.
 * |        |          |0 = TXCP (EMACn_MISTA[18]) trigger TX interrupt Disabled.
 * |        |          |1 = TXCP (EMACn_MISTA[18]) trigger TX interrupt Enabled.
 * |[19]    |EXDEFIEN  |Defer Exceed Interrupt Enable Bit
 * |        |          |The EXDEFIEN controls the EXDEF (EMACn_MISTA[19]) interrupt generation
 * |        |          |If EXDEF (EMACn_MISTA[19]) is set, and both EXDEFIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If EXDEFIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the EXDEF (EMACn_MISTA[19]) is set.
 * |        |          |0 = EXDEF (EMACn_MISTA[19]) trigger TX interrupt Disabled.
 * |        |          |1 = EXDEF (EMACn_MISTA[19]) trigger TX interrupt Enabled.
 * |[20]    |NCSIEN    |No Carrier Sense Interrupt Enable Bit
 * |        |          |The NCSIEN controls the NCS (EMACn_MISTA[20]) interrupt generation
 * |        |          |If NCS (EMACn_MISTA[20]) is set, and both NCSIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If NCSIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the NCS (EMACn_MISTA[20]) is set.
 * |        |          |0 = NCS (EMACn_MISTA[20]) trigger TX interrupt Disabled.
 * |        |          |1 = NCS (EMACn_MISTA[20]) trigger TX interrupt Enabled.
 * |[21]    |TXABTIEN  |Transmit Abort Interrupt Enable Bit
 * |        |          |The TXABTIEN controls the TXABT (EMACn_MISTA[21]) interrupt generation
 * |        |          |If TXABT (EMACn_MISTA[21]) is set, and both TXABTIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TXABTIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the TXABT (EMACn_MISTA[21]) is set.
 * |        |          |0 = TXABT (EMACn_MISTA[21]) trigger TX interrupt Disabled.
 * |        |          |1 = TXABT (EMACn_MISTA[21]) trigger TX interrupt Enabled.
 * |[22]    |LCIEN     |Late Collision Interrupt Enable Bit
 * |        |          |The LCIEN controls the LC (EMACn_MISTA[22]) interrupt generation
 * |        |          |If LC (EMACn_MISTA[22]) is set, and both LCIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If LCIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the LC (EMACn_MISTA[22]) is set.
 * |        |          |0 = LC (EMACn_MISTA[22]) trigger TX interrupt Disabled.
 * |        |          |1 = LC (EMACn_MISTA[22]) trigger TX interrupt Enabled.
 * |[23]    |TDUIEN    |Transmit Descriptor Unavailable Interrupt Enable Bit
 * |        |          |The TDUIEN controls the TDU (EMACn_MISTA[23]) interrupt generation
 * |        |          |If TDU (EMACn_MISTA[23]) is set, and both TDUIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TDUIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the TDU (EMACn_MISTA[23]) is set.
 * |        |          |0 = TDU (EMACn_MISTA[23]) trigger TX interrupt Disabled.
 * |        |          |1 = TDU (EMACn_MISTA[23]) trigger TX interrupt Enabled.
 * |[24]    |TXBEIEN   |Transmit Bus Error Interrupt Enable Bit
 * |        |          |The TXBEIEN controls the TXBERR (EMACn_MISTA[24]) interrupt generation
 * |        |          |If TXBERR (EMACn_MISTA[24]) is set, and both TXBEIEN and TXIEN (EMACn_MIEN[16]) are enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TXBEIEN or TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated to CPU even the TXBERR (EMACn_MISTA[24]) is set.
 * |        |          |0 = TXBERR (EMACn_MISTA[24]) trigger TX interrupt Disabled.
 * |        |          |1 = TXBERR (EMACn_MISTA[24]) trigger TX interrupt Enabled.
 * |[28]    |TSALMIEN  |Time Stamp Alarm Interrupt Enable Bit
 * |        |          |The TSALMIEN controls the TSALS (EMACn_MISTA[28]) interrupt generation
 * |        |          |If TSALS (EMACn_MISTA[28]) is set, and both TSALMIEN and TXIEN (EMACn_MIEN[16]) enabled, the EMAC generates the TX interrupt to CPU
 * |        |          |If TSALMIEN or TXIEN (EMACn_MIEN[16]) disabled, no TX interrupt generated to CPU even the TSALS (EMACn_MISTA[28]) is set.
 * |        |          |0 = TSALS (EMACn_MISTA[28]) trigger TX interrupt Disabled.
 * |        |          |1 = TSALS (EMACn_MISTA[28]) trigger TX interrupt Enabled.
 * @var EMAC_T::MISTA
 * Offset: 0xB0  EMAC n MAC Interrupt Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |RXINTR    |Receive Interrupt
 * |        |          |The RXINTR indicates the RX interrupt status.
 * |        |          |If RXINTR high and its corresponding enable bit, RXIEN (EMACn_MIEN[0]), is also high indicates the EMAC generates RX interrupt to CPU
 * |        |          |If RXINTR is high but RXIEN (EMACn_MIEN[0]) is disabled, no RX interrupt is generated.
 * |        |          |The RXINTR is logic OR result of bit logic AND result of EMACn_MISTA[15:1] and EMACn_MIEN[15:1]
 * |        |          |In other words, if any bit of EMACn_MISTA[15:1] is high and its corresponding enable bit in EMACn_MIEN[15:1] is also enabled, the RXINTR will be high.
 * |        |          |Because the RXINTR is a logic OR result, clears EMACn_MISTA[15:1] makes RXINTR be cleared, too.
 * |        |          |0 = No status bit in EMACn_MISTA[15:1] is set or no enable bit in EMACn_MIEN[15:1] is enabled.
 * |        |          |1 = At least one status in EMACn_MISTA[15:1] is set and its corresponding enable bit in EMACn_MIEN[15:1] is enabled, too.
 * |[1]     |CRCE      |CRC Error Interrupt
 * |        |          |The CRCE high indicates the incoming packet incurred the CRC error and the packet is dropped
 * |        |          |However, if the AEP (EMACn_MCMDR[4]) is set, the CRC error packet will be regarded as a good packet and will not be dropped.
 * |        |          |If the CRCE is high and CRCEIEN (EMACn_MIEN[1]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the CRCE status.
 * |        |          |0 = The frame does not incur CRC error.
 * |        |          |1 = The frame incurred CRC error.
 * |[2]     |RXOV      |Receive FIFO Overflow Interrupt
 * |        |          |The RXOV high indicates the RXFIFO overflow occurred during packet reception
 * |        |          |While the RXFIFO overflow occurred, the EMAC drops the current receiving packet
 * |        |          |If the RXFIFO overflow occurred often, it is recommended that modify RXFIFO threshold control, the RXTHD of FFTCR register, to higher level.
 * |        |          |If the RXOV is high and RXOVIEN (EMACn_MIEN[2]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the RXOV status.
 * |        |          |0 = No RXFIFO overflow occurred during packet reception.
 * |        |          |1 = RXFIFO overflow occurred during packet reception.
 * |[3]     |PTLE      |Packet Too Long Interrupt
 * |        |          |The PTLE high indicates the length of the incoming packet is greater than 1518 bytes and the incoming packet is dropped.
 * |        |          |If the PTLE is high and LPIEN(EMACn_MIEN[3]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the PTLE status.
 * |        |          |0 = The incoming frame is not a long frame.
 * |        |          |1 = The incoming frame is a long frame.
 * |[4]     |RXGD      |Receive Good Interrupt
 * |        |          |The RXGD high indicates the frame reception has completed.
 * |        |          |If the RXGD is high and RXGDIEN (EMACn_MIEN[4]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the RXGD status.
 * |        |          |0 = The frame reception has not complete yet.
 * |        |          |1 = The frame reception has completed.
 * |[5]     |ALIE      |Alignment Error Interrupt
 * |        |          |The ALIE high indicates the length of the incoming frame is not a multiple of byte
 * |        |          |If the ALIE is high and ALIEIEN (EMACn_MIEN[5]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the ALIE status.
 * |        |          |0 = The frame length is a multiple of byte.
 * |        |          |1 = The frame length is not a multiple of byte.
 * |        |          |Note: ALIE detects the half-byte level alignment error, not the nibble level alignment error
 * |        |          |For the nibble level alignment error, PHY will provide RX_ER as an output and cause CRCE.
 * |[6]     |RP        |Runt Packet Interrupt
 * |        |          |The RP high indicates the length of the incoming packet is less than 64 bytes and the packet is dropped
 * |        |          |However, if the ARP (EMACn_MCMDR[2]) is set, short packets will be treated as a good packets and will not be dropped.
 * |        |          |If the RP is high and RPIEN (EMACn_MIEN[6]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the RP status.
 * |        |          |0 = The incoming frame is not a short frame or SOFTWARE wants to receive a short frame.
 * |        |          |1 = The incoming frame is a short frame.
 * |[7]     |MMP       |More Missed Packet Interrupt
 * |        |          |The MMP high indicates the MPCNT, Missed Packet Count, has overflow
 * |        |          |If the MMP is high and MMPIEN (EMACn_MIEN[7]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the MMP status.
 * |        |          |0 = The MPCNT has not rolled over yet.
 * |        |          |1 = The MPCNT has rolled over yet.
 * |[8]     |DFO       |Maximum Frame Length Interrupt
 * |        |          |The DFO high indicates the length of the incoming packet has exceeded the length limitation configured in DMARFC register and the incoming packet is dropped
 * |        |          |If the DFO is high and MFLEIEN (EMACn_MIEN[8]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the DFO status.
 * |        |          |0 = The length of the incoming packet doesn't exceed the length limitation configured in DMARFC.
 * |        |          |1 = The length of the incoming packet has exceeded the length limitation configured in DMARFC.
 * |[9]     |DEN       |DMA Early Notification Interrupt
 * |        |          |The DEN high indicates the EMAC has received the Length/Type field of the incoming packet.
 * |        |          |If the DEN is high and DENIEN (EMACn_MIEN[9]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the DEN status.
 * |        |          |0 = The Length/Type field of incoming packet has not received yet.
 * |        |          |1 = The Length/Type field of incoming packet has received.
 * |[10]    |RDU       |Receive Descriptor Unavailable Interrupt
 * |        |          |The RDU high indicates that there is no available RX descriptor for packet reception and RXDMA will stay at Halt state
 * |        |          |Once, the RXDMA enters the Halt state, SOFTWARE must issues a write command to RSDR register to make RXDMA leave Halt state while new RX descriptor is available.
 * |        |          |If the RDU is high and RDUIEN (EMACn_MIEN[10]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the RDU status.
 * |        |          |0 = RX descriptor is available.
 * |        |          |1 = RX descriptor is unavailable.
 * |[11]    |RXBERR    |Receive Bus Error Interrupt
 * |        |          |The RXBERR high indicates the memory controller replies ERROR response while EMAC access system memory through RXDMA during packet reception process
 * |        |          |Reset EMAC is recommended while RXBERR status is high.
 * |        |          |If the RXBERR is high and RXBEIEN (EMACn_MIEN[11]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the RXBERR status.
 * |        |          |0 = No ERROR response is received.
 * |        |          |1 = ERROR response is received.
 * |[14]    |CFR       |Control Frame Receive Interrupt
 * |        |          |The CFR high indicates EMAC receives a flow control frame
 * |        |          |The CFR only available while EMAC is operating on full duplex mode.
 * |        |          |If the CFR is high and CFRIEN (EMACn_MIEN[14]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the CFR status.
 * |        |          |0 = The EMAC does not receive the flow control frame.
 * |        |          |1 = The EMAC receives a flow control frame.
 * |[15]    |MGPR      |Magic Packet Received Interrupt
 * |        |          |The MGPR high indicates EMAC receives a Magic Packet
 * |        |          |The CFR only available while system is in Power-down mode and MGPWKEN is set high.
 * |        |          |If the MGPR is high and WOLIEN (EMACn_MIEN[15]) is enabled, the RXINTR will be high
 * |        |          |Write 1 to this bit clears the MGPR status.
 * |        |          |0 = The EMAC does not receive the Magic Packet.
 * |        |          |1 = The EMAC receives a Magic Packet.
 * |[16]    |TXINTR    |Transmit Interrupt
 * |        |          |The TXINTR indicates the TX interrupt status.
 * |        |          |If TXINTR high and its corresponding enable bit, TXIEN (EMACn_MIEN[16]), is also high indicates the EMAC generates TX interrupt to CPU
 * |        |          |If TXINTR is high but TXIEN (EMACn_MIEN[16]) is disabled, no TX interrupt is generated.
 * |        |          |The TXINTR is logic OR result of bit logic AND result of EMACn_MISTA[28:17] and EMACn_MIEN[28:17]
 * |        |          |In other words, if any bit of EMACn_MISTA[28:17] is high and its corresponding enable bit in EMACn_MIEN[28:17] is also enabled, the TXINTR will be high
 * |        |          |Because the TXINTR is a logic OR result, clears EMACn_MISTA[28:17] makes TXINTR be cleared, too.
 * |        |          |0 = No status bit in EMACn_MISTA[28:17] is set or no enable bit in EMACn_MIEN[28:17] is enabled.
 * |        |          |1 = At least one status in EMACn_MISTA[28:17] is set and its corresponding enable bit in EMACn_MIEN[28:17] is enabled, too.
 * |[17]    |TXEMP     |Transmit FIFO Underflow Interrupt
 * |        |          |The TXEMP high indicates the TXFIFO underflow occurred during packet transmission
 * |        |          |While the TXFIFO underflow occurred, the EMAC will retransmit the packet automatically without SOFTWARE intervention
 * |        |          |If the TXFIFO underflow occurred often, it is recommended that modify TXFIFO threshold control, the TXTHD of FFTCR register, to higher level.
 * |        |          |If the TXEMP is high and TXUDIEN (EMACn_MIEN[17]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TXEMP status.
 * |        |          |0 = No TXFIFO underflow occurred during packet transmission.
 * |        |          |1 = TXFIFO underflow occurred during packet transmission.
 * |[18]    |TXCP      |Transmit Completion Interrupt
 * |        |          |The TXCP indicates the packet transmission has completed correctly.
 * |        |          |If the TXCP is high and TXCPIEN (EMACn_MIEN[18]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TXCP status.
 * |        |          |0 = The packet transmission not completed.
 * |        |          |1 = The packet transmission has completed.
 * |[19]    |EXDEF     |Defer Exceed Interrupt
 * |        |          |The EXDEF high indicates the frame waiting for transmission has deferred over 0.32768ms on 100Mbps mode, or 3.2768ms on 10Mbps mode
 * |        |          |The deferral exceed check will only be done while bit NDEF of MCMDR is disabled, and EMAC is operating on half-duplex mode.
 * |        |          |If the EXDEF is high and EXDEFIEN (EMACn_MIEN[19]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the EXDEF status.
 * |        |          |0 = Frame waiting for transmission has not deferred over 0.32768ms (100Mbps) or 3.2768ms (10Mbps).
 * |        |          |1 = Frame waiting for transmission has deferred over 0.32768ms (100Mbps) or 3.2768ms (10Mbps).
 * |[20]    |NCS       |No Carrier Sense Interrupt
 * |        |          |The NCS high indicates the MII I/F signal CRS does not active at the start of or during the packet transmission
 * |        |          |The NCS is only available while EMAC is operating on half-duplex mode
 * |        |          |If the NCS is high and NCSIEN (EMACn_MIEN[20]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the NCS status.
 * |        |          |0 = CRS signal actives correctly.
 * |        |          |1 = CRS signal does not active at the start of or during the packet transmission.
 * |[21]    |TXABT     |Transmit Abort Interrupt
 * |        |          |The TXABT high indicates the packet incurred 16 consecutive collisions during transmission, and then the transmission process for this packet is aborted
 * |        |          |The transmission abort is only available while EMAC is operating on half-duplex mode.
 * |        |          |If the TXABT is high and TXABTIEN (EMACn_MIEN[21]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TXABT status.
 * |        |          |0 = Packet does not incur 16 consecutive collisions during transmission.
 * |        |          |1 = Packet incurred 16 consecutive collisions during transmission.
 * |[22]    |LC        |Late Collision Interrupt
 * |        |          |The LC high indicates the collision occurred in the outside of 64 bytes collision window
 * |        |          |This means after the 64 bytes of a frame has been transmitted out to the network, the collision still occurred
 * |        |          |The late collision check will only be done while EMAC is operating on half-duplex mode
 * |        |          |If the LC is high and LCIEN (EMACn_MIEN[22]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the LC status.
 * |        |          |0 = No collision occurred in the outside of 64 bytes collision window.
 * |        |          |1 = Collision occurred in the outside of 64 bytes collision window.
 * |[23]    |TDU       |Transmit Descriptor Unavailable Interrupt
 * |        |          |The TDU high indicates that there is no available TX descriptor for packet transmission and TXDMA will stay at Halt state
 * |        |          |Once, the TXDMA enters the Halt state, SOFTWARE must issues a write command to TSDR register to make TXDMA leave Halt state while new TX descriptor is available.
 * |        |          |If the TDU is high and TDUIEN (EMACn_MIEN[23]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TDU status.
 * |        |          |0 = TX descriptor is available.
 * |        |          |1 = TX descriptor is unavailable.
 * |[24]    |TXBERR    |Transmit Bus Error Interrupt
 * |        |          |The TXBERR high indicates the memory controller replies ERROR response while EMAC access system memory through TXDMA during packet transmission process
 * |        |          |Reset EMAC is recommended while TXBERR status is high.
 * |        |          |If the TXBERR is high and TXBEIEN (EMACn_MIEN[24]) is enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TXBERR status.
 * |        |          |0 = No ERROR response is received.
 * |        |          |1 = ERROR response is received.
 * |[28]    |TSALS     |Time Stamp Alarm Interrupt
 * |        |          |The TSALS high indicates the SEC (EMACn_TSSEC[31:0]) register value equals to SECA (EMACn_ALMSEC[31:0]) register and SUBSEC (EMACn_TSSUBSEC[30:0]) register value equals to register SUBSECA (EMACn_ALMSSEC[30:0]).
 * |        |          |If TSALS is high and TSALMIEN (EMACn_MIEN[28]) enabled, the TXINTR (EMACn_MISTA[16]) will be high
 * |        |          |Write 1 to this bit clears the TSALS status.
 * |        |          |0 = SEC (EMACn_TSSEC[31:0]) did not equal SECA (EMACn_ALMSEC[31:0]) or SUBSEC (EMACn_TSSUBSEC[30:0]) did not equal SUBSECA (EMACn_ALMSSEC[30:0]).
 * |        |          |1 = SEC (EMACn_TSSEC[31:0]) equals SECA (EMACn_ALMSEC[31:0]) and SUBSEC (EMACn_TSSUBSEC[30:0]) equals SUBSECA (EMACn_ALMSSEC[30:0]).
 * @var EMAC_T::MGSTA
 * Offset: 0xB4  EMAC n MAC General Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |CFR       |Control Frame Received
 * |        |          |The CFR high indicates EMAC receives a flow control frame
 * |        |          |The CFR only available while EMAC is operating on full duplex mode.
 * |        |          |0 = The EMAC does not receive the flow control frame.
 * |        |          |1 = The EMAC receives a flow control frame.
 * |[1]     |RXHA      |Receive Halted
 * |        |          |The RXHA high indicates the next normal packet reception process will be halted because the bit RXON of MCMDR is disabled be SOFTWARE.
 * |        |          |0 = Next normal packet reception process will go on.
 * |        |          |1 = Next normal packet reception process will be halted.
 * |[2]     |RXFFULL   |RXFIFO Full
 * |        |          |The RXFFULL indicates the RXFIFO is full due to four packets are kept in RXFIFO and the following incoming packet will be dropped.
 * |        |          |0 = The RXFIFO is not full.
 * |        |          |1 = The RXFIFO is full and the following incoming packet will be dropped.
 * |[7:4]   |CCNT      |Collision Count
 * |        |          |The CCNT indicates that how many collisions occurred consecutively during a packet transmission
 * |        |          |If the packet incurred 16 consecutive collisions during transmission, the CCNT will be 4'h0 and bit TXABT will be set to 1.
 * |[8]     |DEF       |Deferred Transmission
 * |        |          |The DEF high indicates the packet transmission has deferred once
 * |        |          |The DEF is only available while EMAC is operating on half-duplex mode.
 * |        |          |0 = Packet transmission does not defer.
 * |        |          |1 = Packet transmission has deferred once.
 * |[9]     |PAU       |Transmission Paused
 * |        |          |The PAU high indicates the next normal packet transmission process will be paused temporally because EMAC received a PAUSE control frame.
 * |        |          |0 = Next normal packet transmission process will go on.
 * |        |          |1 = Next normal packet transmission process will be paused.
 * |[10]    |SQE       |Signal Quality Error
 * |        |          |The SQE high indicates the SQE error found at end of packet transmission on 10Mbps half-duplex mode
 * |        |          |The SQE error check will only be done while both bit EnSQE (EMACn_MCMDR[17]) is enabled and EMAC is operating on 10Mbps half-duplex mode.
 * |        |          |0 = No SQE error found at end of packet transmission.
 * |        |          |1 = SQE error found at end of packet transmission.
 * |[11]    |TXHA      |Transmission Halted
 * |        |          |The TXHA high indicates the next normal packet transmission process will be halted because the bit TXON (EMACn_MCMDR[8]) is disabled be SOFTWARE.
 * |        |          |0 = Next normal packet transmission process will go on.
 * |        |          |1 = Next normal packet transmission process will be halted.
 * |[12]    |RPAU      |Remote Pause Status
 * |        |          |The RPAU indicates that remote pause counter down counting actives.
 * |        |          |After Ethernet MAC controller sent PAUSE frame out successfully, it starts the remote pause counter down counting
 * |        |          |When this bit high, itu2019s predictable that remote Ethernet MAC controller wouldnu2019t start the packet transmission until the down counting done.
 * |        |          |0 = Remote pause counter down counting done.
 * |        |          |1 = Remote pause counter down counting actives.
 * @var EMAC_T::MPCNT
 * Offset: 0xB8  EMAC n Missed Packet Count Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |MPC       |Miss Packet Count
 * |        |          |The MPC indicates the number of packets that were dropped due to various types of receive errors
 * |        |          |The following type of receiving error makes missed packet counter increase:
 * |        |          |1. Incoming packet is incurred RXFIFO overflow.
 * |        |          |2. Incoming packet is incurred CRC error.
 * |        |          |3. Receiving packets during RXON is disabled.
 * |        |          |Note 1: Read MPC will reset the MPC counter.
 * |        |          |Note 2: when RXON is disabled, RXFIFO will retain up to 4 packets
 * |        |          |Users need to ensure that there are enough descriptors before RXON is enabled.
 * @var EMAC_T::MRPC
 * Offset: 0xBC  EMAC n MAC Receive Pause Count Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |MRPC      |MAC Receive Pause Count
 * |        |          |The MRPC keeps the operand field of the PAUSE control frame
 * |        |          |It indicates how many slot time (512 bit time) the TX of EMAC will be paused.
 * @var EMAC_T::DMARFS
 * Offset: 0xC8  EMAC n DMA Receive Frame Status Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[15:0]  |RXFLT     |Receive Frame Length/Type
 * |        |          |The RXFLT keeps the Length/Type field of each incoming Ethernet packet
 * |        |          |If the bit DENIEN (EMACn_MIEN[9]) is enabled and the Length/Type field of incoming packet has received, the bit DEN (EMACn_MISTA[9]) will be set and trigger interrupt
 * |        |          |And, the content of Length/Type field will be stored in RXFLT.
 * @var EMAC_T::CTXDSA
 * Offset: 0xCC  EMAC n Current Transmit Descriptor Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CTXDSA    |Current Transmit Descriptor Start Address
 * |        |          |The CTXDSA keeps the start address of TX descriptor that is used by TXDMA currently
 * |        |          |The EMACn_CTXDSA is read only and write to this register has no effect.
 * @var EMAC_T::CTXBSA
 * Offset: 0xD0  EMAC n Current Transmit Buffer Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CTXBSA    |Current Transmit Buffer Start Address
 * |        |          |The CTXDSA keeps the start address of TX frame buffer that is used by TXDMA currently
 * |        |          |The EMACn_CTXBSA is read only and write to this register has no effect.
 * @var EMAC_T::CRXDSA
 * Offset: 0xD4  EMAC n Current Receive Descriptor Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CRXDSA    |Current Receive Descriptor Start Address
 * |        |          |The CRXDSA keeps the start address of RX descriptor that is used by RXDMA currently
 * |        |          |The EMACn_CRXDSA is read only and write to this register has no effect.
 * @var EMAC_T::CRXBSA
 * Offset: 0xD8  EMAC n Current Receive Buffer Start Address Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |CRXBSA    |Current Receive Buffer Start Address
 * |        |          |The CRXBSA keeps the start address of RX frame buffer that is used by RXDMA currently
 * |        |          |The EMACn_CRXBSA is read only and write to this register has no effect.
 * @var EMAC_T::HTMR
 * Offset: 0xDC  EMAC n Hash Table Most Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |HTM       |Hash Table Most Significant Word
 * |        |          |The HTM keeps the bit 63~32 of Hash table
 * |        |          |The register pair {EMACn_HTMR, EMACn_HTLR} represents the Hash table for Hash filter recognition.
 * @var EMAC_T::HTLR
 * Offset: 0xE0  EMAC n Hash Table Least Significant Word Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |HTL       |Hash Table Least Significant Word
 * |        |          |The HTL keeps the bit 31~0 of Hash table
 * |        |          |The register pair {EMACn_HTMR, EMACn_HTLR} represents the Hash table for Hash filter recognition.
 * @var EMAC_T::TSCTL
 * Offset: 0x100  EMAC n Time Stamp Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[0]     |TSEN      |Time Stamp Function Enable Bit
 * |        |          |This bit controls if the IEEE 1588 PTP time stamp function is enabled or not.
 * |        |          |Set this bit high to enable IEEE 1588 PTP time stamp function while set this bit low to disable IEEE 1588 PTP time stamp function.
 * |        |          |0 = IEEE 1588 PTP time stamp function Disabled.
 * |        |          |1 = IEEE 1588 PTP time stamp function Enabled.
 * |[1]     |TSIEN     |Time Stamp Counter Initialization Enable Bit
 * |        |          |Set this bit high enables Ethernet MAC controller to load value of register EMACn_UPDSEC and EMACn_UPDSSEC to PTP time stamp counter.
 * |        |          |After the load operation finished, Ethernet MAC controller clear this bit to low automatically.
 * |        |          |0 = Time stamp counter initialization done.
 * |        |          |1 = Time stamp counter initialization Enabled.
 * |[2]     |TSMODE    |Time Stamp Fine Update Enable Bit
 * |        |          |This bit chooses the time stamp counter update mode.
 * |        |          |0 = Time stamp counter is in coarse update mode.
 * |        |          |1 = Time stamp counter is in fine update mode.
 * |[3]     |TSUPDATE  |Time Stamp Counter Time Update Enable Bit
 * |        |          |Set this bit high enables Ethernet MAC controller to add value of register EMACn_UPDSEC and EMACn_UPDSSEC to PTP time stamp counter.
 * |        |          |After the add operation finished, Ethernet MAC controller clear this bit to low automatically.
 * |        |          |0 = No action.
 * |        |          |1 = EMACn_UPDSEC updated to EMACn_TSSEC and EMACn_UPDSSEC updated to EMACn_TSSUBSEC.
 * |[5]     |TSALMEN   |Time Stamp Alarm Enable Bit
 * |        |          |Set this bit high enable Ethernet MAC controller to set TSALS (EMACn_MISTA[28]) high when EMACn_TSSEC equals to EMACn_ALMSEC and EMACn_TSSUBSEC equals to EMACn_ALMSSEC.
 * |        |          |0 = Alarm Disabled when EMACn_TSSEC equals to EMACn_ALMSEC and EMACn_TSSUBSEC equals to EMACn_ALMSSEC.
 * |        |          |1 = Alarm Enabled when EMACn_TSSEC equals to EMACn_ALMSEC and EMACn_TSSUBSEC equals to EMACn_ALMSSEC.
 * |[6]     |TSSNPEN   |Time Stamp Snapshot For PTP Packets Enable Bit
 * |        |          |Set this bit high would store the 63-bit reference timing value to enhanced descriptor for TX/RX PTP packets.
 * |        |          |0 = EMAC does not store the 63-bit reference timing value to enhanced descriptor for TX/RX PTP packets.
 * |        |          |1 = EMAC stores the 63-bit reference timing value to enhanced descriptor for TX/RX PTP packets.
 * |[7]     |TSSNAEN   |Time Stamp Snapshot For All Packets Enable Bit
 * |        |          |Set this bit high would store the 63-bit reference timing value to enhanced descriptor for all TX/RX packets.
 * |        |          |0 = EMAC does not store the 63-bit reference timing value to enhanced descriptor for all TX/RX packets.
 * |        |          |1 = EMAC stores the 63-bit reference timing value to enhanced descriptor for all TX/RX packets.
 * @var EMAC_T::TSSEC
 * Offset: 0x110  EMAC n Time Stamp Counter Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |SEC       |Time Stamp Counter Second
 * |        |          |This register reflects the second part of the 63-bit reference timing counter when TSEN (EMACn_TSCTL[0]) is high.
 * @var EMAC_T::TSSUBSEC
 * Offset: 0x114  EMAC n Time Stamp Counter Sub Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[30:0]  |SUBSEC    |Time Stamp Counter Sub-second
 * |        |          |This register reflects the nanosecond part of the 63-bit reference timing counter when TSEN (EMACn_TSCTL[0]) is high.
 * |        |          |This register should not exceed 0x3B9A_C9FF.
 * @var EMAC_T::TSINC
 * Offset: 0x118  EMAC n Time Stamp Increment Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[7:0]   |CNTINC    |Time Stamp Counter Increment
 * |        |          |Time stamp counter increment value.
 * |        |          |If TSEN (EMACn_TSCTL[0]) is high, EMAC adds EMACn_TSSUBSEC with this 8-bit value every time when it wants to increase the EMACn_TSSUBSEC value.
 * @var EMAC_T::TSADDEND
 * Offset: 0x11C  EMAC n Time Stamp Addend Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |ADDEND    |Time Stamp Counter Addend
 * |        |          |This register keeps a 32-bit value for accumulator to enable increment of EMACn_TSSUBSEC.
 * |        |          |If TSEN (EMACn_TSCTL[0]) and TSMODE (EMACn_TSCTL[2]) are both high, EMAC increases accumulator with this 32-bit value in each HCLK
 * |        |          |Once the accumulator is overflow, it generates an enable to increase EMACn_TSSUBSEC with an 8-bit value kept in register EMACn_TSINC.
 * @var EMAC_T::UPDSEC
 * Offset: 0x120  EMAC n Time Stamp Update Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |SECU      |Time Stamp Counter Second Update
 * |        |          |When TSIEN (EMACn_TSCTL[1]) is high
 * |        |          |EMAC loads this 32-bit value to EMACn_TSSEC directly
 * |        |          |When TSUPDATE (EMACn_TSCTL[3]) is high, EMAC increases EMACn_TSSEC with this 32-bit value.
 * @var EMAC_T::UPDSSEC
 * Offset: 0x124  EMAC n Time Stamp Update Sub Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[30:0]  |SUBSECU   |Time Stamp Counter Sub-second Update
 * |        |          |When TSIEN (EMACn_TSCTL[1]) is high
 * |        |          |EMAC loads this 31-bit value to EMACn_TSSUBSEC directly
 * |        |          |When TSUPDATE (EMACn_TSCTL[3]) is high, EMAC increases EMACn_TSSUBSEC with this 31-bit value.
 * |        |          |This register should not exceed 0x3B9A_C9FF.
 * |[31]    |ADDSUB    |Time Stamp Update Addition or Subtraction
 * |        |          |This control bit determines whether the time value is added or subtracted with the contents of the update register defined by SECU (EMACn_UPDSEC[31:0]) and SUBSECU (EMACn_UPDSSEC[30:0])
 * |        |          |When ADDSUB is set, the 63-bit reference timing counter is subtracted by the value in the update register
 * |        |          |Conversely, when this bit is reset, the 63-bit reference timing counter is added with the contents of the update register.
 * @var EMAC_T::ALMSEC
 * Offset: 0x128  EMAC n Time Stamp Alarm Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |SECA      |Time Stamp Counter Second Alarm
 * |        |          |Time stamp counter second part alarm value.
 * |        |          |This value is only useful when TSALMEN (EMACn_TSCTL[5]) high
 * |        |          |If TSALMEN (EMACn_TSCTL[5]) is high, SEC (EMACn_TSSEC[31:0]) equals to SECA (EMACn_ALMSEC[31:0]) and SUBSEC (EMACn_TSSUBSEC[30:0]) equals to SUBSECA (EMACn_ALMSSEC[30:0]), Ethernet MAC controller set TSALS (EMACn_MISTA[28]) high.
 * @var EMAC_T::ALMSSEC
 * Offset: 0x12C  EMAC n Time Stamp Alarm Sub Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[30:0]  |SUBSECA   |Time Stamp Counter Sub-second Alarm
 * |        |          |Time stamp counter sub-second part alarm value.
 * |        |          |This value is only useful when TSALMEN (EMACn_TSCTL[5]) high
 * |        |          |If TSALMEN (EMACn_TSCTL[5]) is high, SEC (EMACn_TSSEC[31:0]) equals to SECA (EMACn_ALMSEC[31:0]) and SUBSEC (EMACn_TSSUBSEC[30:0]) equals to SUBSECA (EMACn_ALMSSEC[30:0]), Ethernet MAC controller set TSALS (EMACn_MISTA[28]) high.
 * |        |          |This register should not exceed 0x3B9A_C9FF.
 * @var EMAC_T::PPSCTL
 * Offset: 0x130  EMAC n PPS Control Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[4:0]   |PPSCTL    |Multi-mode PPS Output Control
 * |        |          |The PPSCTL controls the PPS output mode selection
 * |        |          |The following list describes the various modes and commands available:
 * |        |          |00000 = The PPS output is 1 pulse per second with a 50% duty cycle.
 * |        |          |00001 = The PPS output is 2 pulse per second with a 50% duty cycle.
 * |        |          |00010 = The PPS output is 4 pulse per second with a 50% duty cycle.
 * |        |          |00011 = The PPS output is 8 pulse per second with a 50% duty cycle.
 * |        |          |00100 = The PPS output is 16 pulse per second with a 50% duty cycle.
 * |        |          |u2026
 * |        |          |01111 = The PPS output is 32768 pulse per second with a 50% duty cycle.
 * |        |          |10000 = No Command.
 * |        |          |10001 = START Pulse Sequence.
 * |        |          |This command initiates the generation of a pulse sequence immediately, with the duration defined by EMACn_PPSHW and EMACn_PPSLW.
 * |        |          |10010 = START Single Pulse at Time.
 * |        |          |This command initiates the generation of a single pulse at the start time defined by EMACn_PPSTSEC and EMACn_PPSTSSEC, with the duration defined by EMACn_PPSHW and EMACn_PPSLW
 * |        |          |After generating the one single pulse, PPSCTL will revert to the 10000 u201CNo Commandu201D command.
 * |        |          |10011 = START Pulse Sequence at Time.
 * |        |          |This command initiates the generation of a pulse sequence at the start time defined by EMACn_PPSTSEC and EMACn_PPSTSSEC, with the duration defined by EMACn_PPSHW and EMACn_PPSLW
 * |        |          |After the start time, PPSCTL will stop at 10001 u201CSTART Pulse Sequenceu201D command.
 * |        |          |10100 = STOP Pulse Sequence at Time.
 * |        |          |This command stops the pulse sequence at the time defined by EMACn_PPSTSEC and EMACn_PPSTSSEC
 * |        |          |After the pulse sequence is stopped, PPSCTL will revert to the 10000 u201CNo Commandu201D command.
 * |        |          |10101 - 11111 = Reserved.
 * @var EMAC_T::PPSHW
 * Offset: 0x134  EMAC n PPS High Width Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PPSHW     |PPS Output High-Level Width
 * |        |          |This register represents the duration of the high-level state of the PPS output signal
 * |        |          |It is measured in terms of the HCLK cycle counts -1 between the rising edge and the corresponding falling edge of the PPS output
 * |        |          |For example, if the HCLK frequency is 50 MHz (period of 20 ns), and desired high-level pulse width is 200 ns, then the PPSHW value should be set to 9 (10 - 1).
 * @var EMAC_T::PPSLW
 * Offset: 0x138  EMAC n PPS Low Width Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PPSLW     |PPS Output Low-Level Width
 * |        |          |This register represents the duration of the low-level state of the PPS output signal
 * |        |          |It is measured in terms of the HCLK cycle counts -1 between the falling edge and the corresponding rising edge of the PPS output
 * |        |          |For example, if the HCLK frequency is 50 MHz (period of 20 ns), and desired low-level pulse width is 200 ns, then the PPSLW value should be set to 9 (10 - 1).
 * @var EMAC_T::PPSTSEC
 * Offset: 0x13C  EMAC n PPS Target Time Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[31:0]  |PPSTSEC   |PPS Target Time Second
 * |        |          |This register stores the target time in seconds
 * |        |          |When the current timestamp value matches or exceeds the target timestamp defined by EMACn_PPSTSEC and EMACn_PPSTSSEC, the EMAC will initiate or stop the PPS output based on PPSCTL (EMACn_PPSCTL[4:0]).
 * @var EMAC_T::PPSTSSEC
 * Offset: 0x140  EMAC n PPS Target Time Sub Second Register
 * ---------------------------------------------------------------------------------------------------
 * |Bits    |Field     |Descriptions
 * | :----: | :----:   | :---- |
 * |[30:0]  |PPSTSSEC  |PPS Target Time Sub-second
 * |        |          |This register stores the target time in nanoseconds
 * |        |          |When the current timestamp value matches or exceeds the target timestamp defined by EMACn_PPSTSEC and EMACn_PPSTSSEC, the EMAC will initiate or stop the PPS output based on PPSCTL (EMACn_PPSCTL[4:0]).
 * |        |          |This register should not exceed 0x3B9A_C9FF
 * |        |          |The actual start or stop time of the PPS output may have an error margin up to one unit of CNTINC (EMACn_TSINC).
 */
    __IO uint32_t CAMCMR;                /*!< [0x0000] EMAC n CAM Command Register                                      */
    __IO uint32_t CAMEN;                 /*!< [0x0004] EMAC n CAM Enable Register                                       */
    __IO uint32_t CAM0M;                 /*!< [0x0008] EMAC n CAM 0 Most Significant Word Register                      */
    __IO uint32_t CAM0L;                 /*!< [0x000c] EMAC n CAM 0 Least Significant Word Register                     */
    __IO uint32_t CAM1M;                 /*!< [0x0010] EMAC n CAM 1 Most Significant Word Register                      */
    __IO uint32_t CAM1L;                 /*!< [0x0014] EMAC n CAM 1 Least Significant Word Register                     */
    __IO uint32_t CAM2M;                 /*!< [0x0018] EMAC n CAM 2 Most Significant Word Register                      */
    __IO uint32_t CAM2L;                 /*!< [0x001c] EMAC n CAM 2 Least Significant Word Register                     */
    __IO uint32_t CAM3M;                 /*!< [0x0020] EMAC n CAM 3 Most Significant Word Register                      */
    __IO uint32_t CAM3L;                 /*!< [0x0024] EMAC n CAM 3 Least Significant Word Register                     */
    __IO uint32_t CAM4M;                 /*!< [0x0028] EMAC n CAM 4 Most Significant Word Register                      */
    __IO uint32_t CAM4L;                 /*!< [0x002c] EMAC n CAM 4 Least Significant Word Register                     */
    __IO uint32_t CAM5M;                 /*!< [0x0030] EMAC n CAM 5 Most Significant Word Register                      */
    __IO uint32_t CAM5L;                 /*!< [0x0034] EMAC n CAM 5 Least Significant Word Register                     */
    __IO uint32_t CAM6M;                 /*!< [0x0038] EMAC n CAM 6 Most Significant Word Register                      */
    __IO uint32_t CAM6L;                 /*!< [0x003c] EMAC n CAM 6 Least Significant Word Register                     */
    __IO uint32_t CAM7M;                 /*!< [0x0040] EMAC n CAM 7 Most Significant Word Register                      */
    __IO uint32_t CAM7L;                 /*!< [0x0044] EMAC n CAM 7 Least Significant Word Register                     */
    __IO uint32_t CAM8M;                 /*!< [0x0048] EMAC n CAM 8 Most Significant Word Register                      */
    __IO uint32_t CAM8L;                 /*!< [0x004c] EMAC n CAM 8 Least Significant Word Register                     */
    __IO uint32_t CAM9M;                 /*!< [0x0050] EMAC n CAM 9 Most Significant Word Register                      */
    __IO uint32_t CAM9L;                 /*!< [0x0054] EMAC n CAM 9 Least Significant Word Register                     */
    __IO uint32_t CAM10M;                /*!< [0x0058] EMAC n CAM 10 Most Significant Word Register                     */
    __IO uint32_t CAM10L;                /*!< [0x005c] EMAC n CAM 10 Least Significant Word Register                    */
    __IO uint32_t CAM11M;                /*!< [0x0060] EMAC n CAM 11 Most Significant Word Register                     */
    __IO uint32_t CAM11L;                /*!< [0x0064] EMAC n CAM 11 Least Significant Word Register                    */
    __IO uint32_t CAM12M;                /*!< [0x0068] EMAC n CAM 12 Most Significant Word Register                     */
    __IO uint32_t CAM12L;                /*!< [0x006c] EMAC n CAM 12 Least Significant Word Register                    */
    __IO uint32_t CAM13M;                /*!< [0x0070] EMAC n CAM 13 Most Significant Word Register                     */
    __IO uint32_t CAM13L;                /*!< [0x0074] EMAC n CAM 13 Least Significant Word Register                    */
    __IO uint32_t CAM14M;                /*!< [0x0078] EMAC n CAM 14 Most Significant Word Register                     */
    __IO uint32_t CAM14L;                /*!< [0x007c] EMAC n CAM 14 Least Significant Word Register                    */
    __IO uint32_t CAM15M;                /*!< [0x0080] EMAC n CAM 15 Most Significant Word Register                     */
    __IO uint32_t CAM15L;                /*!< [0x0084] EMAC n CAM 15 Least Significant Word Register                    */
    __IO uint32_t TXDLSA;                /*!< [0x0088] EMAC n Transmit Descriptor Link List Start Address Register      */
    __IO uint32_t RXDLSA;                /*!< [0x008c] EMAC n Receive Descriptor Link List Start Address Register       */
    __IO uint32_t MCMDR;                 /*!< [0x0090] EMAC n MAC Command Register                                      */
    __IO uint32_t MIID;                  /*!< [0x0094] EMAC n MII Management Data Register                              */
    __IO uint32_t MIIDA;                 /*!< [0x0098] EMAC n MII Management Control and Address Register               */
    __IO uint32_t FFTCR;                 /*!< [0x009c] EMAC n FIFO Threshold Control Register                           */
    __O  uint32_t TSDR;                  /*!< [0x00a0] EMAC n Transmit Start Demand Register                            */
    __O  uint32_t RSDR;                  /*!< [0x00a4] EMAC n Receive Start Demand Register                             */
    __IO uint32_t DMARFC;                /*!< [0x00a8] EMAC n Maximum Receive Frame Control Register                    */
    __IO uint32_t MIEN;                  /*!< [0x00ac] EMAC n MAC Interrupt Enable Register                             */
    __IO uint32_t MISTA;                 /*!< [0x00b0] EMAC n MAC Interrupt Status Register                             */
    __IO uint32_t MGSTA;                 /*!< [0x00b4] EMAC n MAC General Status Register                               */
    __IO uint32_t MPCNT;                 /*!< [0x00b8] EMAC n Missed Packet Count Register                              */
    __I  uint32_t MRPC;                  /*!< [0x00bc] EMAC n MAC Receive Pause Count Register                          */
    __I  uint32_t RESERVE0[2];
    __IO uint32_t DMARFS;                /*!< [0x00c8] EMAC n DMA Receive Frame Status Register                         */
    __I  uint32_t CTXDSA;                /*!< [0x00cc] EMAC n Current Transmit Descriptor Start Address Register        */
    __I  uint32_t CTXBSA;                /*!< [0x00d0] EMAC n Current Transmit Buffer Start Address Register            */
    __I  uint32_t CRXDSA;                /*!< [0x00d4] EMAC n Current Receive Descriptor Start Address Register         */
    __I  uint32_t CRXBSA;                /*!< [0x00d8] EMAC n Current Receive Buffer Start Address Register             */
    __IO uint32_t HTMR;                  /*!< [0x00dc] EMAC n Hash Table Most Significant Word Register                 */
    __IO uint32_t HTLR;                  /*!< [0x00e0] EMAC n Hash Table Least Significant Word Register                */
    __I  uint32_t RESERVE1[7];
    __IO uint32_t TSCTL;                 /*!< [0x0100] EMAC n Time Stamp Control Register                               */
    __I  uint32_t RESERVE2[3];
    __I  uint32_t TSSEC;                 /*!< [0x0110] EMAC n Time Stamp Counter Second Register                        */
    __I  uint32_t TSSUBSEC;              /*!< [0x0114] EMAC n Time Stamp Counter Sub Second Register                    */
    __IO uint32_t TSINC;                 /*!< [0x0118] EMAC n Time Stamp Increment Register                             */
    __IO uint32_t TSADDEND;              /*!< [0x011c] EMAC n Time Stamp Addend Register                                */
    __IO uint32_t UPDSEC;                /*!< [0x0120] EMAC n Time Stamp Update Second Register                         */
    __IO uint32_t UPDSSEC;               /*!< [0x0124] EMAC n Time Stamp Update Sub Second Register                     */
    __IO uint32_t ALMSEC;                /*!< [0x0128] EMAC n Time Stamp Alarm Second Register                          */
    __IO uint32_t ALMSSEC;               /*!< [0x012c] EMAC n Time Stamp Alarm Sub Second Register                      */
    __IO uint32_t PPSCTL;                /*!< [0x0130] EMAC n PPS Control Register                                      */
    __IO uint32_t PPSHW;                 /*!< [0x0134] EMAC n PPS High Width Register                                   */
    __IO uint32_t PPSLW;                 /*!< [0x0138] EMAC n PPS Low Width Register                                    */
    __IO uint32_t PPSTSEC;               /*!< [0x013c] EMAC n PPS Target Time Second Register                           */
    __IO uint32_t PPSTSSEC;              /*!< [0x0140] EMAC n PPS Target Time Sub Second Register                       */

} EMAC_T;

/**
    @addtogroup EMAC_CONST EMAC Bit Field Definition
    Constant Definitions for EMAC Controller
@{ */

#define EMAC_CAMCMR_AUP_Pos              (0)                                               /*!< EMAC_T::CAMCMR: AUP Position           */
#define EMAC_CAMCMR_AUP_Msk              (0x1ul << EMAC_CAMCMR_AUP_Pos)                    /*!< EMAC_T::CAMCMR: AUP Mask               */

#define EMAC_CAMCMR_AMP_Pos              (1)                                               /*!< EMAC_T::CAMCMR: AMP Position           */
#define EMAC_CAMCMR_AMP_Msk              (0x1ul << EMAC_CAMCMR_AMP_Pos)                    /*!< EMAC_T::CAMCMR: AMP Mask               */

#define EMAC_CAMCMR_ABP_Pos              (2)                                               /*!< EMAC_T::CAMCMR: ABP Position           */
#define EMAC_CAMCMR_ABP_Msk              (0x1ul << EMAC_CAMCMR_ABP_Pos)                    /*!< EMAC_T::CAMCMR: ABP Mask               */

#define EMAC_CAMCMR_CCAM_Pos             (3)                                               /*!< EMAC_T::CAMCMR: CCAM Position          */
#define EMAC_CAMCMR_CCAM_Msk             (0x1ul << EMAC_CAMCMR_CCAM_Pos)                   /*!< EMAC_T::CAMCMR: CCAM Mask              */

#define EMAC_CAMCMR_ECMP_Pos             (4)                                               /*!< EMAC_T::CAMCMR: ECMP Position          */
#define EMAC_CAMCMR_ECMP_Msk             (0x1ul << EMAC_CAMCMR_ECMP_Pos)                   /*!< EMAC_T::CAMCMR: ECMP Mask              */

#define EMAC_CAMCMR_AHUP_Pos             (8)                                               /*!< EMAC_T::CAMCMR: AHUP Position          */
#define EMAC_CAMCMR_AHUP_Msk             (0x1ul << EMAC_CAMCMR_AHUP_Pos)                   /*!< EMAC_T::CAMCMR: AHUP Mask              */

#define EMAC_CAMCMR_AHMP_Pos             (9)                                               /*!< EMAC_T::CAMCMR: AHMP Position          */
#define EMAC_CAMCMR_AHMP_Msk             (0x1ul << EMAC_CAMCMR_AHMP_Pos)                   /*!< EMAC_T::CAMCMR: AHMP Mask              */

#define EMAC_CAMEN_CAMxEN_Pos            (0)                                               /*!< EMAC_T::CAMEN: CAMxEN Position         */
#define EMAC_CAMEN_CAMxEN_Msk            (0xfffful << EMAC_CAMEN_CAMxEN_Pos)               /*!< EMAC_T::CAMEN: CAMxEN Mask             */

#define EMAC_CAM0M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM0M: CAMxM Position          */
#define EMAC_CAM0M_CAMxM_Msk             (0xfffffffful << EMAC_CAM0M_CAMxM_Pos)            /*!< EMAC_T::CAM0M: CAMxM Mask              */

#define EMAC_CAM0L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM0L: CAMxL Position          */
#define EMAC_CAM0L_CAMxL_Msk             (0xfffful << EMAC_CAM0L_CAMxL_Pos)                /*!< EMAC_T::CAM0L: CAMxL Mask              */

#define EMAC_CAM1M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM1M: CAMxM Position          */
#define EMAC_CAM1M_CAMxM_Msk             (0xfffffffful << EMAC_CAM1M_CAMxM_Pos)            /*!< EMAC_T::CAM1M: CAMxM Mask              */

#define EMAC_CAM1L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM1L: CAMxL Position          */
#define EMAC_CAM1L_CAMxL_Msk             (0xfffful << EMAC_CAM1L_CAMxL_Pos)                /*!< EMAC_T::CAM1L: CAMxL Mask              */

#define EMAC_CAM2M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM2M: CAMxM Position          */
#define EMAC_CAM2M_CAMxM_Msk             (0xfffffffful << EMAC_CAM2M_CAMxM_Pos)            /*!< EMAC_T::CAM2M: CAMxM Mask              */

#define EMAC_CAM2L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM2L: CAMxL Position          */
#define EMAC_CAM2L_CAMxL_Msk             (0xfffful << EMAC_CAM2L_CAMxL_Pos)                /*!< EMAC_T::CAM2L: CAMxL Mask              */

#define EMAC_CAM3M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM3M: CAMxM Position          */
#define EMAC_CAM3M_CAMxM_Msk             (0xfffffffful << EMAC_CAM3M_CAMxM_Pos)            /*!< EMAC_T::CAM3M: CAMxM Mask              */

#define EMAC_CAM3L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM3L: CAMxL Position          */
#define EMAC_CAM3L_CAMxL_Msk             (0xfffful << EMAC_CAM3L_CAMxL_Pos)                /*!< EMAC_T::CAM3L: CAMxL Mask              */

#define EMAC_CAM4M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM4M: CAMxM Position          */
#define EMAC_CAM4M_CAMxM_Msk             (0xfffffffful << EMAC_CAM4M_CAMxM_Pos)            /*!< EMAC_T::CAM4M: CAMxM Mask              */

#define EMAC_CAM4L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM4L: CAMxL Position          */
#define EMAC_CAM4L_CAMxL_Msk             (0xfffful << EMAC_CAM4L_CAMxL_Pos)                /*!< EMAC_T::CAM4L: CAMxL Mask              */

#define EMAC_CAM5M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM5M: CAMxM Position          */
#define EMAC_CAM5M_CAMxM_Msk             (0xfffffffful << EMAC_CAM5M_CAMxM_Pos)            /*!< EMAC_T::CAM5M: CAMxM Mask              */

#define EMAC_CAM5L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM5L: CAMxL Position          */
#define EMAC_CAM5L_CAMxL_Msk             (0xfffful << EMAC_CAM5L_CAMxL_Pos)                /*!< EMAC_T::CAM5L: CAMxL Mask              */

#define EMAC_CAM6M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM6M: CAMxM Position          */
#define EMAC_CAM6M_CAMxM_Msk             (0xfffffffful << EMAC_CAM6M_CAMxM_Pos)            /*!< EMAC_T::CAM6M: CAMxM Mask              */

#define EMAC_CAM6L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM6L: CAMxL Position          */
#define EMAC_CAM6L_CAMxL_Msk             (0xfffful << EMAC_CAM6L_CAMxL_Pos)                /*!< EMAC_T::CAM6L: CAMxL Mask              */

#define EMAC_CAM7M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM7M: CAMxM Position          */
#define EMAC_CAM7M_CAMxM_Msk             (0xfffffffful << EMAC_CAM7M_CAMxM_Pos)            /*!< EMAC_T::CAM7M: CAMxM Mask              */

#define EMAC_CAM7L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM7L: CAMxL Position          */
#define EMAC_CAM7L_CAMxL_Msk             (0xfffful << EMAC_CAM7L_CAMxL_Pos)                /*!< EMAC_T::CAM7L: CAMxL Mask              */

#define EMAC_CAM8M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM8M: CAMxM Position          */
#define EMAC_CAM8M_CAMxM_Msk             (0xfffffffful << EMAC_CAM8M_CAMxM_Pos)            /*!< EMAC_T::CAM8M: CAMxM Mask              */

#define EMAC_CAM8L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM8L: CAMxL Position          */
#define EMAC_CAM8L_CAMxL_Msk             (0xfffful << EMAC_CAM8L_CAMxL_Pos)                /*!< EMAC_T::CAM8L: CAMxL Mask              */

#define EMAC_CAM9M_CAMxM_Pos             (0)                                               /*!< EMAC_T::CAM9M: CAMxM Position          */
#define EMAC_CAM9M_CAMxM_Msk             (0xfffffffful << EMAC_CAM9M_CAMxM_Pos)            /*!< EMAC_T::CAM9M: CAMxM Mask              */

#define EMAC_CAM9L_CAMxL_Pos             (16)                                              /*!< EMAC_T::CAM9L: CAMxL Position          */
#define EMAC_CAM9L_CAMxL_Msk             (0xfffful << EMAC_CAM9L_CAMxL_Pos)                /*!< EMAC_T::CAM9L: CAMxL Mask              */

#define EMAC_CAM10M_CAMxM_Pos            (0)                                               /*!< EMAC_T::CAM10M: CAMxM Position         */
#define EMAC_CAM10M_CAMxM_Msk            (0xfffffffful << EMAC_CAM10M_CAMxM_Pos)           /*!< EMAC_T::CAM10M: CAMxM Mask             */

#define EMAC_CAM10L_CAMxL_Pos            (16)                                              /*!< EMAC_T::CAM10L: CAMxL Position         */
#define EMAC_CAM10L_CAMxL_Msk            (0xfffful << EMAC_CAM10L_CAMxL_Pos)               /*!< EMAC_T::CAM10L: CAMxL Mask             */

#define EMAC_CAM11M_CAMxM_Pos            (0)                                               /*!< EMAC_T::CAM11M: CAMxM Position         */
#define EMAC_CAM11M_CAMxM_Msk            (0xfffffffful << EMAC_CAM11M_CAMxM_Pos)           /*!< EMAC_T::CAM11M: CAMxM Mask             */

#define EMAC_CAM11L_CAMxL_Pos            (16)                                              /*!< EMAC_T::CAM11L: CAMxL Position         */
#define EMAC_CAM11L_CAMxL_Msk            (0xfffful << EMAC_CAM11L_CAMxL_Pos)               /*!< EMAC_T::CAM11L: CAMxL Mask             */

#define EMAC_CAM12M_CAMxM_Pos            (0)                                               /*!< EMAC_T::CAM12M: CAMxM Position         */
#define EMAC_CAM12M_CAMxM_Msk            (0xfffffffful << EMAC_CAM12M_CAMxM_Pos)           /*!< EMAC_T::CAM12M: CAMxM Mask             */

#define EMAC_CAM12L_CAMxL_Pos            (16)                                              /*!< EMAC_T::CAM12L: CAMxL Position         */
#define EMAC_CAM12L_CAMxL_Msk            (0xfffful << EMAC_CAM12L_CAMxL_Pos)               /*!< EMAC_T::CAM12L: CAMxL Mask             */

#define EMAC_CAM13M_CAMxM_Pos            (0)                                               /*!< EMAC_T::CAM13M: CAMxM Position         */
#define EMAC_CAM13M_CAMxM_Msk            (0xfffffffful << EMAC_CAM13M_CAMxM_Pos)           /*!< EMAC_T::CAM13M: CAMxM Mask             */

#define EMAC_CAM13L_CAMxL_Pos            (16)                                              /*!< EMAC_T::CAM13L: CAMxL Position         */
#define EMAC_CAM13L_CAMxL_Msk            (0xfffful << EMAC_CAM13L_CAMxL_Pos)               /*!< EMAC_T::CAM13L: CAMxL Mask             */

#define EMAC_CAM14M_CAMxM_Pos            (0)                                               /*!< EMAC_T::CAM14M: CAMxM Position         */
#define EMAC_CAM14M_CAMxM_Msk            (0xfffffffful << EMAC_CAM14M_CAMxM_Pos)           /*!< EMAC_T::CAM14M: CAMxM Mask             */

#define EMAC_CAM14L_CAMxL_Pos            (16)                                              /*!< EMAC_T::CAM14L: CAMxL Position         */
#define EMAC_CAM14L_CAMxL_Msk            (0xfffful << EMAC_CAM14L_CAMxL_Pos)               /*!< EMAC_T::CAM14L: CAMxL Mask             */

#define EMAC_CAM15M_OPCode_Pos           (0)                                               /*!< EMAC_T::CAM15M: OPCode Position        */
#define EMAC_CAM15M_OPCode_Msk           (0xfffful << EMAC_CAM15M_OPCode_Pos)              /*!< EMAC_T::CAM15M: OPCode Mask            */

#define EMAC_CAM15M_LenType_Pos          (16)                                              /*!< EMAC_T::CAM15M: LenType Position       */
#define EMAC_CAM15M_LenType_Msk          (0xfffful << EMAC_CAM15M_LenType_Pos)             /*!< EMAC_T::CAM15M: LenType Mask           */

#define EMAC_CAM15L_Operand_Pos          (24)                                              /*!< EMAC_T::CAM15L: Operand Position       */
#define EMAC_CAM15L_Operand_Msk          (0xfful << EMAC_CAM15L_Operand_Pos)               /*!< EMAC_T::CAM15L: Operand Mask           */

#define EMAC_TXDLSA_TXDLSA_Pos           (0)                                               /*!< EMAC_T::TXDLSA: TXDLSA Position        */
#define EMAC_TXDLSA_TXDLSA_Msk           (0xfffffffful << EMAC_TXDLSA_TXDLSA_Pos)          /*!< EMAC_T::TXDLSA: TXDLSA Mask            */

#define EMAC_RXDLSA_RXDLSA_Pos           (0)                                               /*!< EMAC_T::RXDLSA: RXDLSA Position        */
#define EMAC_RXDLSA_RXDLSA_Msk           (0xfffffffful << EMAC_RXDLSA_RXDLSA_Pos)          /*!< EMAC_T::RXDLSA: RXDLSA Mask            */

#define EMAC_MCMDR_RXON_Pos              (0)                                               /*!< EMAC_T::MCMDR: RXON Position           */
#define EMAC_MCMDR_RXON_Msk              (0x1ul << EMAC_MCMDR_RXON_Pos)                    /*!< EMAC_T::MCMDR: RXON Mask               */

#define EMAC_MCMDR_ALP_Pos               (1)                                               /*!< EMAC_T::MCMDR: ALP Position            */
#define EMAC_MCMDR_ALP_Msk               (0x1ul << EMAC_MCMDR_ALP_Pos)                     /*!< EMAC_T::MCMDR: ALP Mask                */

#define EMAC_MCMDR_ARP_Pos               (2)                                               /*!< EMAC_T::MCMDR: ARP Position            */
#define EMAC_MCMDR_ARP_Msk               (0x1ul << EMAC_MCMDR_ARP_Pos)                     /*!< EMAC_T::MCMDR: ARP Mask                */

#define EMAC_MCMDR_ACP_Pos               (3)                                               /*!< EMAC_T::MCMDR: ACP Position            */
#define EMAC_MCMDR_ACP_Msk               (0x1ul << EMAC_MCMDR_ACP_Pos)                     /*!< EMAC_T::MCMDR: ACP Mask                */

#define EMAC_MCMDR_AEP_Pos               (4)                                               /*!< EMAC_T::MCMDR: AEP Position            */
#define EMAC_MCMDR_AEP_Msk               (0x1ul << EMAC_MCMDR_AEP_Pos)                     /*!< EMAC_T::MCMDR: AEP Mask                */

#define EMAC_MCMDR_SPCRC_Pos             (5)                                               /*!< EMAC_T::MCMDR: SPCRC Position          */
#define EMAC_MCMDR_SPCRC_Msk             (0x1ul << EMAC_MCMDR_SPCRC_Pos)                   /*!< EMAC_T::MCMDR: SPCRC Mask              */

#define EMAC_MCMDR_MGPWKEN_Pos           (6)                                               /*!< EMAC_T::MCMDR: MGPWKEN Position        */
#define EMAC_MCMDR_MGPWKEN_Msk           (0x1ul << EMAC_MCMDR_MGPWKEN_Pos)                 /*!< EMAC_T::MCMDR: MGPWKEN Mask            */

#define EMAC_MCMDR_TXON_Pos              (8)                                               /*!< EMAC_T::MCMDR: TXON Position           */
#define EMAC_MCMDR_TXON_Msk              (0x1ul << EMAC_MCMDR_TXON_Pos)                    /*!< EMAC_T::MCMDR: TXON Mask               */

#define EMAC_MCMDR_NDEF_Pos              (9)                                               /*!< EMAC_T::MCMDR: NDEF Position           */
#define EMAC_MCMDR_NDEF_Msk              (0x1ul << EMAC_MCMDR_NDEF_Pos)                    /*!< EMAC_T::MCMDR: NDEF Mask               */

#define EMAC_MCMDR_ENTF_Pos              (10)                                              /*!< EMAC_T::MCMDR: ENTF Position           */
#define EMAC_MCMDR_ENTF_Msk              (0x1ul << EMAC_MCMDR_ENTF_Pos)                    /*!< EMAC_T::MCMDR: ENTF Mask               */

#define EMAC_MCMDR_RTIOEN_Pos            (11)                                              /*!< EMAC_T::MCMDR: RTIOEN Position         */
#define EMAC_MCMDR_RTIOEN_Msk            (0x1ul << EMAC_MCMDR_RTIOEN_Pos)                  /*!< EMAC_T::MCMDR: RTIOEN Mask             */

#define EMAC_MCMDR_SDPZ_Pos              (16)                                              /*!< EMAC_T::MCMDR: SDPZ Position           */
#define EMAC_MCMDR_SDPZ_Msk              (0x1ul << EMAC_MCMDR_SDPZ_Pos)                    /*!< EMAC_T::MCMDR: SDPZ Mask               */

#define EMAC_MCMDR_SQECHKEN_Pos          (17)                                              /*!< EMAC_T::MCMDR: SQECHKEN Position       */
#define EMAC_MCMDR_SQECHKEN_Msk          (0x1ul << EMAC_MCMDR_SQECHKEN_Pos)                /*!< EMAC_T::MCMDR: SQECHKEN Mask           */

#define EMAC_MCMDR_FDUP_Pos              (18)                                              /*!< EMAC_T::MCMDR: FDUP Position           */
#define EMAC_MCMDR_FDUP_Msk              (0x1ul << EMAC_MCMDR_FDUP_Pos)                    /*!< EMAC_T::MCMDR: FDUP Mask               */

#define EMAC_MCMDR_ENRF_Pos              (19)                                              /*!< EMAC_T::MCMDR: ENRF Position           */
#define EMAC_MCMDR_ENRF_Msk              (0x1ul << EMAC_MCMDR_ENRF_Pos)                    /*!< EMAC_T::MCMDR: ENRF Mask               */

#define EMAC_MCMDR_OPMOD_Pos             (20)                                              /*!< EMAC_T::MCMDR: OPMOD Position          */
#define EMAC_MCMDR_OPMOD_Msk             (0x1ul << EMAC_MCMDR_OPMOD_Pos)                   /*!< EMAC_T::MCMDR: OPMOD Mask              */

#define EMAC_MCMDR_SWR_Pos               (24)                                              /*!< EMAC_T::MCMDR: SWR Position            */
#define EMAC_MCMDR_SWR_Msk               (0x1ul << EMAC_MCMDR_SWR_Pos)                     /*!< EMAC_T::MCMDR: SWR Mask                */

#define EMAC_MIID_DATA_Pos               (0)                                               /*!< EMAC_T::MIID: DATA Position            */
#define EMAC_MIID_DATA_Msk               (0xfffful << EMAC_MIID_DATA_Pos)                  /*!< EMAC_T::MIID: DATA Mask                */

#define EMAC_MIIDA_PHYRAD_Pos            (0)                                               /*!< EMAC_T::MIIDA: PHYRAD Position         */
#define EMAC_MIIDA_PHYRAD_Msk            (0x1ful << EMAC_MIIDA_PHYRAD_Pos)                 /*!< EMAC_T::MIIDA: PHYRAD Mask             */

#define EMAC_MIIDA_PHYAD_Pos             (8)                                               /*!< EMAC_T::MIIDA: PHYAD Position          */
#define EMAC_MIIDA_PHYAD_Msk             (0x1ful << EMAC_MIIDA_PHYAD_Pos)                  /*!< EMAC_T::MIIDA: PHYAD Mask              */

#define EMAC_MIIDA_WRITE_Pos             (16)                                              /*!< EMAC_T::MIIDA: WRITE Position          */
#define EMAC_MIIDA_WRITE_Msk             (0x1ul << EMAC_MIIDA_WRITE_Pos)                   /*!< EMAC_T::MIIDA: WRITE Mask              */

#define EMAC_MIIDA_BUSY_Pos              (17)                                              /*!< EMAC_T::MIIDA: BUSY Position           */
#define EMAC_MIIDA_BUSY_Msk              (0x1ul << EMAC_MIIDA_BUSY_Pos)                    /*!< EMAC_T::MIIDA: BUSY Mask               */

#define EMAC_MIIDA_PREAMSP_Pos           (18)                                              /*!< EMAC_T::MIIDA: PREAMSP Position        */
#define EMAC_MIIDA_PREAMSP_Msk           (0x1ul << EMAC_MIIDA_PREAMSP_Pos)                 /*!< EMAC_T::MIIDA: PREAMSP Mask            */

#define EMAC_MIIDA_MDCON_Pos             (19)                                              /*!< EMAC_T::MIIDA: MDCON Position          */
#define EMAC_MIIDA_MDCON_Msk             (0x1ul << EMAC_MIIDA_MDCON_Pos)                   /*!< EMAC_T::MIIDA: MDCON Mask              */

#define EMAC_FFTCR_RXTHD_Pos             (0)                                               /*!< EMAC_T::FFTCR: RXTHD Position          */
#define EMAC_FFTCR_RXTHD_Msk             (0x3ul << EMAC_FFTCR_RXTHD_Pos)                   /*!< EMAC_T::FFTCR: RXTHD Mask              */

#define EMAC_FFTCR_TXTHD_Pos             (8)                                               /*!< EMAC_T::FFTCR: TXTHD Position          */
#define EMAC_FFTCR_TXTHD_Msk             (0x3ul << EMAC_FFTCR_TXTHD_Pos)                   /*!< EMAC_T::FFTCR: TXTHD Mask              */

#define EMAC_FFTCR_BURSTLEN_Pos          (20)                                              /*!< EMAC_T::FFTCR: BURSTLEN Position       */
#define EMAC_FFTCR_BURSTLEN_Msk          (0x3ul << EMAC_FFTCR_BURSTLEN_Pos)                /*!< EMAC_T::FFTCR: BURSTLEN Mask           */

#define EMAC_TSDR_TSD_Pos                (0)                                               /*!< EMAC_T::TSDR: TSD Position             */
#define EMAC_TSDR_TSD_Msk                (0xfffffffful << EMAC_TSDR_TSD_Pos)               /*!< EMAC_T::TSDR: TSD Mask                 */

#define EMAC_RSDR_RSD_Pos                (0)                                               /*!< EMAC_T::RSDR: RSD Position             */
#define EMAC_RSDR_RSD_Msk                (0xfffffffful << EMAC_RSDR_RSD_Pos)               /*!< EMAC_T::RSDR: RSD Mask                 */

#define EMAC_DMARFC_RXMS_Pos             (0)                                               /*!< EMAC_T::DMARFC: RXMS Position          */
#define EMAC_DMARFC_RXMS_Msk             (0xfffful << EMAC_DMARFC_RXMS_Pos)                /*!< EMAC_T::DMARFC: RXMS Mask              */

#define EMAC_MIEN_RXIEN_Pos              (0)                                               /*!< EMAC_T::MIEN: RXIEN Position           */
#define EMAC_MIEN_RXIEN_Msk              (0x1ul << EMAC_MIEN_RXIEN_Pos)                    /*!< EMAC_T::MIEN: RXIEN Mask               */

#define EMAC_MIEN_CRCEIEN_Pos            (1)                                               /*!< EMAC_T::MIEN: CRCEIEN Position         */
#define EMAC_MIEN_CRCEIEN_Msk            (0x1ul << EMAC_MIEN_CRCEIEN_Pos)                  /*!< EMAC_T::MIEN: CRCEIEN Mask             */

#define EMAC_MIEN_RXOVIEN_Pos            (2)                                               /*!< EMAC_T::MIEN: RXOVIEN Position         */
#define EMAC_MIEN_RXOVIEN_Msk            (0x1ul << EMAC_MIEN_RXOVIEN_Pos)                  /*!< EMAC_T::MIEN: RXOVIEN Mask             */

#define EMAC_MIEN_LPIEN_Pos              (3)                                               /*!< EMAC_T::MIEN: LPIEN Position           */
#define EMAC_MIEN_LPIEN_Msk              (0x1ul << EMAC_MIEN_LPIEN_Pos)                    /*!< EMAC_T::MIEN: LPIEN Mask               */

#define EMAC_MIEN_RXGDIEN_Pos            (4)                                               /*!< EMAC_T::MIEN: RXGDIEN Position         */
#define EMAC_MIEN_RXGDIEN_Msk            (0x1ul << EMAC_MIEN_RXGDIEN_Pos)                  /*!< EMAC_T::MIEN: RXGDIEN Mask             */

#define EMAC_MIEN_ALIEIEN_Pos            (5)                                               /*!< EMAC_T::MIEN: ALIEIEN Position         */
#define EMAC_MIEN_ALIEIEN_Msk            (0x1ul << EMAC_MIEN_ALIEIEN_Pos)                  /*!< EMAC_T::MIEN: ALIEIEN Mask             */

#define EMAC_MIEN_RPIEN_Pos              (6)                                               /*!< EMAC_T::MIEN: RPIEN Position           */
#define EMAC_MIEN_RPIEN_Msk              (0x1ul << EMAC_MIEN_RPIEN_Pos)                    /*!< EMAC_T::MIEN: RPIEN Mask               */

#define EMAC_MIEN_MMPIEN_Pos             (7)                                               /*!< EMAC_T::MIEN: MMPIEN Position          */
#define EMAC_MIEN_MMPIEN_Msk             (0x1ul << EMAC_MIEN_MMPIEN_Pos)                   /*!< EMAC_T::MIEN: MMPIEN Mask              */

#define EMAC_MIEN_MFLEIEN_Pos            (8)                                               /*!< EMAC_T::MIEN: MFLEIEN Position         */
#define EMAC_MIEN_MFLEIEN_Msk            (0x1ul << EMAC_MIEN_MFLEIEN_Pos)                  /*!< EMAC_T::MIEN: MFLEIEN Mask             */

#define EMAC_MIEN_DENIEN_Pos             (9)                                               /*!< EMAC_T::MIEN: DENIEN Position          */
#define EMAC_MIEN_DENIEN_Msk             (0x1ul << EMAC_MIEN_DENIEN_Pos)                   /*!< EMAC_T::MIEN: DENIEN Mask              */

#define EMAC_MIEN_RDUIEN_Pos             (10)                                              /*!< EMAC_T::MIEN: RDUIEN Position          */
#define EMAC_MIEN_RDUIEN_Msk             (0x1ul << EMAC_MIEN_RDUIEN_Pos)                   /*!< EMAC_T::MIEN: RDUIEN Mask              */

#define EMAC_MIEN_RXBEIEN_Pos            (11)                                              /*!< EMAC_T::MIEN: RXBEIEN Position         */
#define EMAC_MIEN_RXBEIEN_Msk            (0x1ul << EMAC_MIEN_RXBEIEN_Pos)                  /*!< EMAC_T::MIEN: RXBEIEN Mask             */

#define EMAC_MIEN_CFRIEN_Pos             (14)                                              /*!< EMAC_T::MIEN: CFRIEN Position          */
#define EMAC_MIEN_CFRIEN_Msk             (0x1ul << EMAC_MIEN_CFRIEN_Pos)                   /*!< EMAC_T::MIEN: CFRIEN Mask              */

#define EMAC_MIEN_WOLIEN_Pos             (15)                                              /*!< EMAC_T::MIEN: WOLIEN Position          */
#define EMAC_MIEN_WOLIEN_Msk             (0x1ul << EMAC_MIEN_WOLIEN_Pos)                   /*!< EMAC_T::MIEN: WOLIEN Mask              */

#define EMAC_MIEN_TXIEN_Pos              (16)                                              /*!< EMAC_T::MIEN: TXIEN Position           */
#define EMAC_MIEN_TXIEN_Msk              (0x1ul << EMAC_MIEN_TXIEN_Pos)                    /*!< EMAC_T::MIEN: TXIEN Mask               */

#define EMAC_MIEN_TXUDIEN_Pos            (17)                                              /*!< EMAC_T::MIEN: TXUDIEN Position         */
#define EMAC_MIEN_TXUDIEN_Msk            (0x1ul << EMAC_MIEN_TXUDIEN_Pos)                  /*!< EMAC_T::MIEN: TXUDIEN Mask             */

#define EMAC_MIEN_TXCPIEN_Pos            (18)                                              /*!< EMAC_T::MIEN: TXCPIEN Position         */
#define EMAC_MIEN_TXCPIEN_Msk            (0x1ul << EMAC_MIEN_TXCPIEN_Pos)                  /*!< EMAC_T::MIEN: TXCPIEN Mask             */

#define EMAC_MIEN_EXDEFIEN_Pos           (19)                                              /*!< EMAC_T::MIEN: EXDEFIEN Position        */
#define EMAC_MIEN_EXDEFIEN_Msk           (0x1ul << EMAC_MIEN_EXDEFIEN_Pos)                 /*!< EMAC_T::MIEN: EXDEFIEN Mask            */

#define EMAC_MIEN_NCSIEN_Pos             (20)                                              /*!< EMAC_T::MIEN: NCSIEN Position          */
#define EMAC_MIEN_NCSIEN_Msk             (0x1ul << EMAC_MIEN_NCSIEN_Pos)                   /*!< EMAC_T::MIEN: NCSIEN Mask              */

#define EMAC_MIEN_TXABTIEN_Pos           (21)                                              /*!< EMAC_T::MIEN: TXABTIEN Position        */
#define EMAC_MIEN_TXABTIEN_Msk           (0x1ul << EMAC_MIEN_TXABTIEN_Pos)                 /*!< EMAC_T::MIEN: TXABTIEN Mask            */

#define EMAC_MIEN_LCIEN_Pos              (22)                                              /*!< EMAC_T::MIEN: LCIEN Position           */
#define EMAC_MIEN_LCIEN_Msk              (0x1ul << EMAC_MIEN_LCIEN_Pos)                    /*!< EMAC_T::MIEN: LCIEN Mask               */

#define EMAC_MIEN_TDUIEN_Pos             (23)                                              /*!< EMAC_T::MIEN: TDUIEN Position          */
#define EMAC_MIEN_TDUIEN_Msk             (0x1ul << EMAC_MIEN_TDUIEN_Pos)                   /*!< EMAC_T::MIEN: TDUIEN Mask              */

#define EMAC_MIEN_TXBEIEN_Pos            (24)                                              /*!< EMAC_T::MIEN: TXBEIEN Position         */
#define EMAC_MIEN_TXBEIEN_Msk            (0x1ul << EMAC_MIEN_TXBEIEN_Pos)                  /*!< EMAC_T::MIEN: TXBEIEN Mask             */

#define EMAC_MIEN_TSALMIEN_Pos           (28)                                              /*!< EMAC_T::MIEN: TSALMIEN Position        */
#define EMAC_MIEN_TSALMIEN_Msk           (0x1ul << EMAC_MIEN_TSALMIEN_Pos)                 /*!< EMAC_T::MIEN: TSALMIEN Mask            */

#define EMAC_MISTA_RXINTR_Pos            (0)                                               /*!< EMAC_T::MISTA: RXINTR Position         */
#define EMAC_MISTA_RXINTR_Msk            (0x1ul << EMAC_MISTA_RXINTR_Pos)                  /*!< EMAC_T::MISTA: RXINTR Mask             */

#define EMAC_MISTA_CRCE_Pos              (1)                                               /*!< EMAC_T::MISTA: CRCE Position           */
#define EMAC_MISTA_CRCE_Msk              (0x1ul << EMAC_MISTA_CRCE_Pos)                    /*!< EMAC_T::MISTA: CRCE Mask               */

#define EMAC_MISTA_RXOV_Pos              (2)                                               /*!< EMAC_T::MISTA: RXOV Position           */
#define EMAC_MISTA_RXOV_Msk              (0x1ul << EMAC_MISTA_RXOV_Pos)                    /*!< EMAC_T::MISTA: RXOV Mask               */

#define EMAC_MISTA_PTLE_Pos              (3)                                               /*!< EMAC_T::MISTA: PTLE Position           */
#define EMAC_MISTA_PTLE_Msk              (0x1ul << EMAC_MISTA_PTLE_Pos)                    /*!< EMAC_T::MISTA: PTLE Mask               */

#define EMAC_MISTA_RXGD_Pos              (4)                                               /*!< EMAC_T::MISTA: RXGD Position           */
#define EMAC_MISTA_RXGD_Msk              (0x1ul << EMAC_MISTA_RXGD_Pos)                    /*!< EMAC_T::MISTA: RXGD Mask               */

#define EMAC_MISTA_ALIE_Pos              (5)                                               /*!< EMAC_T::MISTA: ALIE Position           */
#define EMAC_MISTA_ALIE_Msk              (0x1ul << EMAC_MISTA_ALIE_Pos)                    /*!< EMAC_T::MISTA: ALIE Mask               */

#define EMAC_MISTA_RP_Pos                (6)                                               /*!< EMAC_T::MISTA: RP Position             */
#define EMAC_MISTA_RP_Msk                (0x1ul << EMAC_MISTA_RP_Pos)                      /*!< EMAC_T::MISTA: RP Mask                 */

#define EMAC_MISTA_MMP_Pos               (7)                                               /*!< EMAC_T::MISTA: MMP Position            */
#define EMAC_MISTA_MMP_Msk               (0x1ul << EMAC_MISTA_MMP_Pos)                     /*!< EMAC_T::MISTA: MMP Mask                */

#define EMAC_MISTA_DFO_Pos               (8)                                               /*!< EMAC_T::MISTA: DFO Position            */
#define EMAC_MISTA_DFO_Msk               (0x1ul << EMAC_MISTA_DFO_Pos)                     /*!< EMAC_T::MISTA: DFO Mask                */

#define EMAC_MISTA_DEN_Pos               (9)                                               /*!< EMAC_T::MISTA: DEN Position            */
#define EMAC_MISTA_DEN_Msk               (0x1ul << EMAC_MISTA_DEN_Pos)                     /*!< EMAC_T::MISTA: DEN Mask                */

#define EMAC_MISTA_RDU_Pos               (10)                                              /*!< EMAC_T::MISTA: RDU Position            */
#define EMAC_MISTA_RDU_Msk               (0x1ul << EMAC_MISTA_RDU_Pos)                     /*!< EMAC_T::MISTA: RDU Mask                */

#define EMAC_MISTA_RXBERR_Pos            (11)                                              /*!< EMAC_T::MISTA: RXBERR Position         */
#define EMAC_MISTA_RXBERR_Msk            (0x1ul << EMAC_MISTA_RXBERR_Pos)                  /*!< EMAC_T::MISTA: RXBERR Mask             */

#define EMAC_MISTA_CFR_Pos               (14)                                              /*!< EMAC_T::MISTA: CFR Position            */
#define EMAC_MISTA_CFR_Msk               (0x1ul << EMAC_MISTA_CFR_Pos)                     /*!< EMAC_T::MISTA: CFR Mask                */

#define EMAC_MISTA_MGPR_Pos              (15)                                              /*!< EMAC_T::MISTA: MGPR Position           */
#define EMAC_MISTA_MGPR_Msk              (0x1ul << EMAC_MISTA_MGPR_Pos)                    /*!< EMAC_T::MISTA: MGPR Mask               */

#define EMAC_MISTA_TXINTR_Pos            (16)                                              /*!< EMAC_T::MISTA: TXINTR Position         */
#define EMAC_MISTA_TXINTR_Msk            (0x1ul << EMAC_MISTA_TXINTR_Pos)                  /*!< EMAC_T::MISTA: TXINTR Mask             */

#define EMAC_MISTA_TXEMP_Pos             (17)                                              /*!< EMAC_T::MISTA: TXEMP Position          */
#define EMAC_MISTA_TXEMP_Msk             (0x1ul << EMAC_MISTA_TXEMP_Pos)                   /*!< EMAC_T::MISTA: TXEMP Mask              */

#define EMAC_MISTA_TXCP_Pos              (18)                                              /*!< EMAC_T::MISTA: TXCP Position           */
#define EMAC_MISTA_TXCP_Msk              (0x1ul << EMAC_MISTA_TXCP_Pos)                    /*!< EMAC_T::MISTA: TXCP Mask               */

#define EMAC_MISTA_EXDEF_Pos             (19)                                              /*!< EMAC_T::MISTA: EXDEF Position          */
#define EMAC_MISTA_EXDEF_Msk             (0x1ul << EMAC_MISTA_EXDEF_Pos)                   /*!< EMAC_T::MISTA: EXDEF Mask              */

#define EMAC_MISTA_NCS_Pos               (20)                                              /*!< EMAC_T::MISTA: NCS Position            */
#define EMAC_MISTA_NCS_Msk               (0x1ul << EMAC_MISTA_NCS_Pos)                     /*!< EMAC_T::MISTA: NCS Mask                */

#define EMAC_MISTA_TXABT_Pos             (21)                                              /*!< EMAC_T::MISTA: TXABT Position          */
#define EMAC_MISTA_TXABT_Msk             (0x1ul << EMAC_MISTA_TXABT_Pos)                   /*!< EMAC_T::MISTA: TXABT Mask              */

#define EMAC_MISTA_LC_Pos                (22)                                              /*!< EMAC_T::MISTA: LC Position             */
#define EMAC_MISTA_LC_Msk                (0x1ul << EMAC_MISTA_LC_Pos)                      /*!< EMAC_T::MISTA: LC Mask                 */

#define EMAC_MISTA_TDU_Pos               (23)                                              /*!< EMAC_T::MISTA: TDU Position            */
#define EMAC_MISTA_TDU_Msk               (0x1ul << EMAC_MISTA_TDU_Pos)                     /*!< EMAC_T::MISTA: TDU Mask                */

#define EMAC_MISTA_TXBERR_Pos            (24)                                              /*!< EMAC_T::MISTA: TXBERR Position         */
#define EMAC_MISTA_TXBERR_Msk            (0x1ul << EMAC_MISTA_TXBERR_Pos)                  /*!< EMAC_T::MISTA: TXBERR Mask             */

#define EMAC_MISTA_TSALS_Pos             (28)                                              /*!< EMAC_T::MISTA: TSALS Position          */
#define EMAC_MISTA_TSALS_Msk             (0x1ul << EMAC_MISTA_TSALS_Pos)                   /*!< EMAC_T::MISTA: TSALS Mask              */

#define EMAC_MGSTA_CFR_Pos               (0)                                               /*!< EMAC_T::MGSTA: CFR Position            */
#define EMAC_MGSTA_CFR_Msk               (0x1ul << EMAC_MGSTA_CFR_Pos)                     /*!< EMAC_T::MGSTA: CFR Mask                */

#define EMAC_MGSTA_RXHA_Pos              (1)                                               /*!< EMAC_T::MGSTA: RXHA Position           */
#define EMAC_MGSTA_RXHA_Msk              (0x1ul << EMAC_MGSTA_RXHA_Pos)                    /*!< EMAC_T::MGSTA: RXHA Mask               */

#define EMAC_MGSTA_RXFFULL_Pos           (2)                                               /*!< EMAC_T::MGSTA: RXFFULL Position        */
#define EMAC_MGSTA_RXFFULL_Msk           (0x1ul << EMAC_MGSTA_RXFFULL_Pos)                 /*!< EMAC_T::MGSTA: RXFFULL Mask            */

#define EMAC_MGSTA_CCNT_Pos              (4)                                               /*!< EMAC_T::MGSTA: CCNT Position           */
#define EMAC_MGSTA_CCNT_Msk              (0xful << EMAC_MGSTA_CCNT_Pos)                    /*!< EMAC_T::MGSTA: CCNT Mask               */

#define EMAC_MGSTA_DEF_Pos               (8)                                               /*!< EMAC_T::MGSTA: DEF Position            */
#define EMAC_MGSTA_DEF_Msk               (0x1ul << EMAC_MGSTA_DEF_Pos)                     /*!< EMAC_T::MGSTA: DEF Mask                */

#define EMAC_MGSTA_PAU_Pos               (9)                                               /*!< EMAC_T::MGSTA: PAU Position            */
#define EMAC_MGSTA_PAU_Msk               (0x1ul << EMAC_MGSTA_PAU_Pos)                     /*!< EMAC_T::MGSTA: PAU Mask                */

#define EMAC_MGSTA_SQE_Pos               (10)                                              /*!< EMAC_T::MGSTA: SQE Position            */
#define EMAC_MGSTA_SQE_Msk               (0x1ul << EMAC_MGSTA_SQE_Pos)                     /*!< EMAC_T::MGSTA: SQE Mask                */

#define EMAC_MGSTA_TXHA_Pos              (11)                                              /*!< EMAC_T::MGSTA: TXHA Position           */
#define EMAC_MGSTA_TXHA_Msk              (0x1ul << EMAC_MGSTA_TXHA_Pos)                    /*!< EMAC_T::MGSTA: TXHA Mask               */

#define EMAC_MGSTA_RPAU_Pos              (12)                                              /*!< EMAC_T::MGSTA: RPAU Position           */
#define EMAC_MGSTA_RPAU_Msk              (0x1ul << EMAC_MGSTA_RPAU_Pos)                    /*!< EMAC_T::MGSTA: RPAU Mask               */

#define EMAC_MPCNT_MPC_Pos               (0)                                               /*!< EMAC_T::MPCNT: MPC Position            */
#define EMAC_MPCNT_MPC_Msk               (0xfffful << EMAC_MPCNT_MPC_Pos)                  /*!< EMAC_T::MPCNT: MPC Mask                */

#define EMAC_MRPC_MRPC_Pos               (0)                                               /*!< EMAC_T::MRPC: MRPC Position            */
#define EMAC_MRPC_MRPC_Msk               (0xfffful << EMAC_MRPC_MRPC_Pos)                  /*!< EMAC_T::MRPC: MRPC Mask                */

#define EMAC_DMARFS_RXFLT_Pos            (0)                                               /*!< EMAC_T::DMARFS: RXFLT Position         */
#define EMAC_DMARFS_RXFLT_Msk            (0xfffful << EMAC_DMARFS_RXFLT_Pos)               /*!< EMAC_T::DMARFS: RXFLT Mask             */

#define EMAC_CTXDSA_CTXDSA_Pos           (0)                                               /*!< EMAC_T::CTXDSA: CTXDSA Position        */
#define EMAC_CTXDSA_CTXDSA_Msk           (0xfffffffful << EMAC_CTXDSA_CTXDSA_Pos)          /*!< EMAC_T::CTXDSA: CTXDSA Mask            */

#define EMAC_CTXBSA_CTXBSA_Pos           (0)                                               /*!< EMAC_T::CTXBSA: CTXBSA Position        */
#define EMAC_CTXBSA_CTXBSA_Msk           (0xfffffffful << EMAC_CTXBSA_CTXBSA_Pos)          /*!< EMAC_T::CTXBSA: CTXBSA Mask            */

#define EMAC_CRXDSA_CRXDSA_Pos           (0)                                               /*!< EMAC_T::CRXDSA: CRXDSA Position        */
#define EMAC_CRXDSA_CRXDSA_Msk           (0xfffffffful << EMAC_CRXDSA_CRXDSA_Pos)          /*!< EMAC_T::CRXDSA: CRXDSA Mask            */

#define EMAC_CRXBSA_CRXBSA_Pos           (0)                                               /*!< EMAC_T::CRXBSA: CRXBSA Position        */
#define EMAC_CRXBSA_CRXBSA_Msk           (0xfffffffful << EMAC_CRXBSA_CRXBSA_Pos)          /*!< EMAC_T::CRXBSA: CRXBSA Mask            */

#define EMAC_HTMR_HTM_Pos                (0)                                               /*!< EMAC_T::HTMR: HTM Position             */
#define EMAC_HTMR_HTM_Msk                (0xfffffffful << EMAC_HTMR_HTM_Pos)               /*!< EMAC_T::HTMR: HTM Mask                 */

#define EMAC_HTLR_HTL_Pos                (0)                                               /*!< EMAC_T::HTLR: HTL Position             */
#define EMAC_HTLR_HTL_Msk                (0xfffffffful << EMAC_HTLR_HTL_Pos)               /*!< EMAC_T::HTLR: HTL Mask                 */

#define EMAC_TSCTL_TSEN_Pos              (0)                                               /*!< EMAC_T::TSCTL: TSEN Position           */
#define EMAC_TSCTL_TSEN_Msk              (0x1ul << EMAC_TSCTL_TSEN_Pos)                    /*!< EMAC_T::TSCTL: TSEN Mask               */

#define EMAC_TSCTL_TSIEN_Pos             (1)                                               /*!< EMAC_T::TSCTL: TSIEN Position          */
#define EMAC_TSCTL_TSIEN_Msk             (0x1ul << EMAC_TSCTL_TSIEN_Pos)                   /*!< EMAC_T::TSCTL: TSIEN Mask              */

#define EMAC_TSCTL_TSMODE_Pos            (2)                                               /*!< EMAC_T::TSCTL: TSMODE Position         */
#define EMAC_TSCTL_TSMODE_Msk            (0x1ul << EMAC_TSCTL_TSMODE_Pos)                  /*!< EMAC_T::TSCTL: TSMODE Mask             */

#define EMAC_TSCTL_TSUPDATE_Pos          (3)                                               /*!< EMAC_T::TSCTL: TSUPDATE Position       */
#define EMAC_TSCTL_TSUPDATE_Msk          (0x1ul << EMAC_TSCTL_TSUPDATE_Pos)                /*!< EMAC_T::TSCTL: TSUPDATE Mask           */

#define EMAC_TSCTL_TSALMEN_Pos           (5)                                               /*!< EMAC_T::TSCTL: TSALMEN Position        */
#define EMAC_TSCTL_TSALMEN_Msk           (0x1ul << EMAC_TSCTL_TSALMEN_Pos)                 /*!< EMAC_T::TSCTL: TSALMEN Mask            */

#define EMAC_TSCTL_TSSNPEN_Pos           (6)                                               /*!< EMAC_T::TSCTL: TSSNPEN Position        */
#define EMAC_TSCTL_TSSNPEN_Msk           (0x1ul << EMAC_TSCTL_TSSNPEN_Pos)                 /*!< EMAC_T::TSCTL: TSSNPEN Mask            */

#define EMAC_TSCTL_TSSNAEN_Pos           (7)                                               /*!< EMAC_T::TSCTL: TSSNAEN Position        */
#define EMAC_TSCTL_TSSNAEN_Msk           (0x1ul << EMAC_TSCTL_TSSNAEN_Pos)                 /*!< EMAC_T::TSCTL: TSSNAEN Mask            */

#define EMAC_TSSEC_SEC_Pos               (0)                                               /*!< EMAC_T::TSSEC: SEC Position            */
#define EMAC_TSSEC_SEC_Msk               (0xfffffffful << EMAC_TSSEC_SEC_Pos)              /*!< EMAC_T::TSSEC: SEC Mask                */

#define EMAC_TSSUBSEC_SUBSEC_Pos         (0)                                               /*!< EMAC_T::TSSUBSEC: SUBSEC Position      */
#define EMAC_TSSUBSEC_SUBSEC_Msk         (0x7ffffffful << EMAC_TSSUBSEC_SUBSEC_Pos)        /*!< EMAC_T::TSSUBSEC: SUBSEC Mask          */

#define EMAC_TSINC_CNTINC_Pos            (0)                                               /*!< EMAC_T::TSINC: CNTINC Position         */
#define EMAC_TSINC_CNTINC_Msk            (0xfful << EMAC_TSINC_CNTINC_Pos)                 /*!< EMAC_T::TSINC: CNTINC Mask             */

#define EMAC_TSADDEND_ADDEND_Pos         (0)                                               /*!< EMAC_T::TSADDEND: ADDEND Position      */
#define EMAC_TSADDEND_ADDEND_Msk         (0xfffffffful << EMAC_TSADDEND_ADDEND_Pos)        /*!< EMAC_T::TSADDEND: ADDEND Mask          */

#define EMAC_UPDSEC_SECU_Pos             (0)                                               /*!< EMAC_T::UPDSEC: SECU Position          */
#define EMAC_UPDSEC_SECU_Msk             (0xfffffffful << EMAC_UPDSEC_SECU_Pos)            /*!< EMAC_T::UPDSEC: SECU Mask              */

#define EMAC_UPDSSEC_SUBSECU_Pos         (0)                                               /*!< EMAC_T::UPDSSEC: SUBSECU Position      */
#define EMAC_UPDSSEC_SUBSECU_Msk         (0x7ffffffful << EMAC_UPDSSEC_SUBSECU_Pos)        /*!< EMAC_T::UPDSSEC: SUBSECU Mask          */

#define EMAC_UPDSSEC_ADDSUB_Pos          (31)                                              /*!< EMAC_T::UPDSSEC: ADDSUB Position       */
#define EMAC_UPDSSEC_ADDSUB_Msk          (0x1ul << EMAC_UPDSSEC_ADDSUB_Pos)                /*!< EMAC_T::UPDSSEC: ADDSUB Mask           */

#define EMAC_ALMSEC_SECA_Pos             (0)                                               /*!< EMAC_T::ALMSEC: SECA Position          */
#define EMAC_ALMSEC_SECA_Msk             (0xfffffffful << EMAC_ALMSEC_SECA_Pos)            /*!< EMAC_T::ALMSEC: SECA Mask              */

#define EMAC_ALMSSEC_SUBSECA_Pos         (0)                                               /*!< EMAC_T::ALMSSEC: SUBSECA Position      */
#define EMAC_ALMSSEC_SUBSECA_Msk         (0x7ffffffful << EMAC_ALMSSEC_SUBSECA_Pos)        /*!< EMAC_T::ALMSSEC: SUBSECA Mask          */

#define EMAC_PPSCTL_PPSCTL_Pos           (0)                                               /*!< EMAC_T::PPSCTL: PPSCTL Position        */
#define EMAC_PPSCTL_PPSCTL_Msk           (0x1ful << EMAC_PPSCTL_PPSCTL_Pos)                /*!< EMAC_T::PPSCTL: PPSCTL Mask            */

#define EMAC_PPSHW_PPSHW_Pos             (0)                                               /*!< EMAC_T::PPSHW: PPSHW Position          */
#define EMAC_PPSHW_PPSHW_Msk             (0xfffffffful << EMAC_PPSHW_PPSHW_Pos)            /*!< EMAC_T::PPSHW: PPSHW Mask              */

#define EMAC_PPSLW_PPSLW_Pos             (0)                                               /*!< EMAC_T::PPSLW: PPSLW Position          */
#define EMAC_PPSLW_PPSLW_Msk             (0xfffffffful << EMAC_PPSLW_PPSLW_Pos)            /*!< EMAC_T::PPSLW: PPSLW Mask              */

#define EMAC_PPSTSEC_PPSTSEC_Pos         (0)                                               /*!< EMAC_T::PPSTSEC: PPSTSEC Position      */
#define EMAC_PPSTSEC_PPSTSEC_Msk         (0xfffffffful << EMAC_PPSTSEC_PPSTSEC_Pos)        /*!< EMAC_T::PPSTSEC: PPSTSEC Mask          */

#define EMAC_PPSTSSEC_PPSTSSEC_Pos       (0)                                               /*!< EMAC_T::PPSTSSEC: PPSTSSEC Position    */
#define EMAC_PPSTSSEC_PPSTSSEC_Msk       (0x7ffffffful << EMAC_PPSTSSEC_PPSTSSEC_Pos)      /*!< EMAC_T::PPSTSSEC: PPSTSSEC Mask        */

/**@}*/ /* EMAC_CONST */
/**@}*/ /* end of EMAC register group */


/**@}*/ /* end of REGISTER group */

#ifdef __cplusplus
}
#endif

#endif /* __EMAC_REG_H__ */

/*** (C) COPYRIGHT 2026 Nuvoton Technology Corp. ***/
