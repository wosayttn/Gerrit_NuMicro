/**************************************************************************//**
 * @file     hsusbh_reg.h
 * @version  V1.00
 * @brief    HSUSBH register definition header file
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 *****************************************************************************/

#ifndef __HSUSBH_REG_H__
#define __HSUSBH_REG_H__

#if defined ( __CC_ARM   )
    #pragma anon_unions
#endif

/**
    @addtogroup REGISTER Control Register
    @{
*/

/**
    @addtogroup HSUSBH High Speed USB Host Controller (HSUSBH)
    Memory Mapped Structure for HSUSBH Controller
    @{
*/

typedef struct
{
    /**
     * @var HSUSBH_CH_T::HCCHAR
     * Offset: 0x00/0x20/0x40/0x60/0x80/0xA0/0xC0/0xE0/0x100/0x120/0x140/0x160/0x180/0x1A0/0x1C0/0x1E0  Host Channel n Characteristics Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[10:0]  |MPS       |Maximum Packet Size
     * |        |          |Indicates the maximum packet size of the associated endpoint.
     * |[14:11] |EPNum     |Endpoint Number
     * |        |          |Indicates the endpoint number on the device serving as the data source or sink.
     * |        |          |0x0 = End point 0
     * |        |          |0x1 = End point 1
     * |        |          |0x2 = End point 2
     * |        |          |0x3 = End point 3
     * |        |          |0x4 = End point 4
     * |        |          |0x5 = End point 5
     * |        |          |0x6 = End point 6
     * |        |          |0x7 = End point 7
     * |        |          |0x8 = End point 8
     * |        |          |0x9 = End point 9
     * |        |          |0xa = End point 10
     * |        |          |0xb = End point 11
     * |        |          |0xc = End point 12
     * |        |          |0xd = End point 13
     * |        |          |0xe = End point 14
     * |        |          |0xf = End point 15
     * |[15]    |EPDir     |Endpoint Direction
     * |        |          |Indicates whether the transaction is IN or OUT.
     * |        |          |1'b0 = OUT
     * |        |          |1'b1= IN
     * |[17]    |LSpdDev   |Low-Speed Device
     * |        |          |This field is Set by the application to indicate that this channel is communicating to a low-speed device.
     * |        |          |The application must program this bit when a low speed device is connected to the host through an FS HUB
     * |        |          |The DWC_otg Host core uses this field to drive the XCVR_SELECT signal to 2'b11 while communicating to the LS Device through the FS hub.
     * |        |          |0 = Not Communicating with low speed device
     * |        |          |1 = Communicating with low speed device
     * |        |          |Note:In a peer to peer setup, the DWC_otg Host core ignores this bit even if it is set by the application software.
     * |[19:18] |EPType    |Endpoint
     * |        |          |Indicates the transfer type selected.
     * |        |          |2'b00 = Control
     * |        |          |2'b01 = Isochronous
     * |        |          |2'b10 = Bulk
     * |        |          |2'b11 = Interrupt
     * |[21:20] |EC        |Multi Count / Error Count
     * |        |          |When the Split Enable bit of the Host Channel-n Split Control register (HCSPLTn.SpltEna) is reset (1'b0), this field indicates to the host the number of transactions that must be executed per microframe for this periodic endpoint
     * |        |          |For non periodic transfers, this field is used only in DMA mode, and specifies the number packets to be fetched for this channel before the internal DMA engine changes arbitration.
     * |        |          |2'b00 =Reserved.
     * |        |          |2'b01 = 1 transaction
     * |        |          |2'b10 = 2 transactions to be issued for this endpoint per microframe
     * |        |          |2'b11 = 3 transactions to be issued for this endpoint per microframe
     * |        |          |When HCSPLTn.SpltEna is Set (1'b1), this field indicates the number of immediate retries to be performed for a periodic split transactions on transaction errors
     * |        |          |This field must be Set to at least 2'b01.
     * |        |          |2'b00 =Reserved.
     * |        |          |2'b01 = 1 transaction
     * |        |          |2'b10 = 2 transactions to be issued for this endpoint per microframe
     * |        |          |2'b11 = 3 transactions to be issued for this endpoint per microframe
     * |[28:22] |DevAddr   |Device Address
     * |        |          |This field selects the specific device serving as the data source or sink.
     * |[29]    |OddFrm    |Odd Frame
     * |        |          |This field is set (reset) by the application to indicate that the OTG host must perform a transfer in an odd (micro)Frame
     * |        |          |This field is applicable for only periodic (isochronous and interrupt) transactions.
     * |        |          |0 = Even Frame Transfer
     * |        |          |1 = Odd Frame Transfer
     * |[30]    |ChDis     |Channel Disable
     * |        |          |The application sets this bit to stop transmitting/receiving data on a channel, even before the transfer for that channel is complete
     * |        |          |The application must wait for the Channel Disabled interrupt before treating the channel as disabled.
     * |        |          |0 = Transmit/Recieve normal
     * |        |          |1 = Stop transmitting/receiving data on channel
     * |[31]    |ChEna     |Channel Enable
     * |        |          |This field is set by the application and cleared by the OTG host.
     * |        |          |1'b0 = Channel disabled
     * |        |          |1'b1 = Channel enabled
     * @var HSUSBH_CH_T::HCSPLT
     * Offset: 0x04/0x24/0x44/0x64/0x84/0xA4/0xC4/0xE4/0x104/0x124/0x144/0x164/0x184/0x1A4/0x1C4/0x1E4  Host Channel n Split Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[6:0]   |PrtAddr   |Port Address Host Channel Interrupt Register
     * |        |          |This field is the port number of the recipient transaction translator.
     * |[13:7]  |HubAddr   |Hub Address
     * |        |          |This field holds the device address of the transaction translator's hub.
     * |[15:14] |XactPos   |Transaction Position
     * |        |          |This field is used to determine whether to send all, first, middle, or last payloads with each OUT transaction.
     * |        |          |2'b00 = Mid. This is the middle payload of this transaction (which is larger than 188 bytes).
     * |        |          |2'b01 = End. This is the last payload of this transaction (which is larger than 188 bytes).
     * |        |          |2'b10 = Begin. This is the first data payload of this transaction (which is larger than 188 bytes).
     * |        |          |2'b11 = All
     * |        |          |This is the entire data payload is of this transaction (which is less than or equal to 188 bytes).
     * |[16]    |CompSplt  |Do Complete Split
     * |        |          |The application sets this field to request the OTG host to perform a complete split transaction.
     * |        |          |0 = No complete split transaction
     * |        |          |1 = Complete Split transaction
     * |[31]    |SpltEna   |Split Enable
     * |        |          |The application sets this field to indicate that this channel is enabled to perform split transactions.
     * |        |          |0 = Split not enabled
     * |        |          |1 = Split enabled
     * @var HSUSBH_CH_T::HCINT
     * Offset: 0x08/0x28/0x48/0x68/0x88/0xA8/0xC8/0xE8/0x108/0x128/0x148/0x168/0x188/0x1A8/0x1C8/0x1E8  Host Channel n Interrupt Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |XferCompl |Transfer Completed
     * |        |          |Transfer completed normally without any errors.This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |In non Scatter/Gather DMA mode, it indicates that Transfer completed normally without any errors.
     * |        |          |0 = Transfer in progress or No Active Transfer
     * |        |          |1 = Transfer completed normally without any errors
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[1]     |ChHltd    |Channel Halted
     * |        |          |In non Scatter/Gather DMA mode, it indicates the transfer completed abnormally either because of any USB transaction error or in response to disable request by the application or because of a completed transfer.
     * |        |          |0 = Channel not halted
     * |        |          |1 = Channel Halted
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[2]     |AHBErr    |AHB Error
     * |        |          |This is generated only in Internal DMA mode when there is an AHB error during AHB read/write
     * |        |          |The application can read the corresponding channel's DMA address register to get the error address
     * |        |          |For details, see "AHB Error Handling" in the Programming Guide.
     * |        |          |0 = No AHB error
     * |        |          |1 = AHB error during AHB read/write
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[3]     |STALL     |STALL Response Received Interrupt
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Stall Response Received Interrupt
     * |        |          |1 = Stall Response Received Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[4]     |NAK       |NAK Response Received Interrupt
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No NAK Response Received Interrupt
     * |        |          |1 = NAK Response Received Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[5]     |ACK       |ACK Response Received/Transmitted Interrupt
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No ACK Response Received or Transmitted Interrupt
     * |        |          |1 = ACK Response Received or Transmitted Interrup
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[6]     |NYET      |NYET Response Received Interrupt
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No NYET Response Received Interrupt
     * |        |          |1 = NYET Response Received Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[7]     |XactErr   |Transaction Error
     * |        |          |Indicates one of the following errors occurred on the USB.
     * |        |          |u00B7 CRC check failure
     * |        |          |u00B7 Timeout
     * |        |          |u00B7 Bit stuff error
     * |        |          |u00B7 False EOP
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Transaction Error
     * |        |          |1 = Transaction Error
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[8]     |BblErr    |Babble Error
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Babble Error
     * |        |          |1 = Babble Error
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[9]     |FrmOvrun  |Frame Overrun
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Frame Overrun
     * |        |          |1 = Frame Overrun
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[10]    |DataTglErr|Data Toggle Error
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Data Toggle Error
     * |        |          |1 = Data Toggle Error
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * @var HSUSBH_CH_T::HCINTMSK
     * Offset: 0x0C/0x2C/0x4C/0x6C/0x8C/0xAC/0xCC/0xEC/0x10C/0x12C/0x14C/0x16C/0x18C/0x1AC/0x1CC/0x1EC  Host Channel n Interrupt Mask Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |XferComplMsk|Transfer Completed Mask
     * |        |          |0 = Transfer Completed Mask
     * |        |          |1 = No Transfer Completed Mask
     * |[1]     |ChHltdMsk |Channel Halted Mask
     * |        |          |0 = Channel Halted Mask
     * |        |          |1 = No Channel Halted Mask
     * |[2]     |AHBErrMsk |AHB Error Mask
     * |        |          |0 = AHB Error Mask
     * |        |          |1 = No AHB Error Mask
     * |[3]     |StallMsk  |STALL Response Received Interrupt Mask
     * |        |          |0 = Mask STALL Response Received Interrupt
     * |        |          |1 = No STALL Response Received Interrupt Mask
     * |[4]     |NakMsk    |NAK Response Received Interrupt Mask
     * |        |          |0 = Mask NAK Response Received Interrupt
     * |        |          |1 = No NAK Response Received Interrupt Mask
     * |[5]     |AckMsk    |ACK Response Received/Transmitted Interrupt Mask
     * |        |          |0 = Mask ACK Response Received/Transmitted Interrupt
     * |        |          |1 = No ACK Response Received/Transmitted Interrupt Mask
     * |[6]     |NyetMsk   |NYET Response Received Interrupt Mask
     * |        |          |0 = Mask NYET Response Received Interrupt
     * |        |          |1 = No NYET Response Received Interrupt Mask
     * |[7]     |XactErrMsk|Transaction Error Mask
     * |        |          |0 = Mask Transaction Error
     * |        |          |1 = No Transaction Error Mask
     * |[8]     |BblErrMsk |Babble Error Mask
     * |        |          |0 = Mask Babble Error
     * |        |          |1 = No Babble Error Mask
     * |[9]     |FrmOvrunMsk|Frame Overrun Mask
     * |        |          |0 = Mask Overrun Mask
     * |        |          |1 = No Frame Overrun Mask
     * |[10]    |DataTglErrMsk|Data Toggle Error Mask
     * |        |          |0 = Mask Data Toggle Error
     * |        |          |1 = No Data Toggle Error Mask
     * @var HSUSBH_CH_T::HCTSIZ
     * Offset: 0x10/0x30/0x50/0x70/0x90/0xB0/0xD0/0xF0/0x110/0x130/0x150/0x170/0x190/0x1B0/0x1D0/0x1F0  Host Channel n Transfer Size Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[18:0]  |XferSize  |Transfer Size
     * |        |          |Non-Scatter/Gather DMA Mode:
     * |        |          |For an OUT, this field is the number of data bytes the host sends during the transfer.
     * |        |          |For an IN, this field is the buffer size that the application has Reserved for the transfer
     * |        |          |The application is expected to program this field as an integer multiple of the maximum packet size for IN transactions (periodic and non-periodic).
     * |        |          |The width of this counter is specified as Width of Transfer Size Counters during coreConsultant configuration (parameter OTG_TRANS_COUNT_WIDTH).
     * |[28:19] |PktCnt    |Packet Count
     * |        |          |This field is programmed by the application with the expected number of packets to be transmitted (OUT) or received (IN).
     * |        |          |The host decrements this count on every successful transmission or reception of an OUT/IN packet
     * |        |          |Once this count reaches zero, the application is interrupted to indicate normal completion.
     * |        |          |The width of this counter is specified as Width of Packet Counters during coreConsultant configuration (parameter OTG_PACKET_COUNT_WIDTH).
     * |[30:29] |Pid       |PID
     * |        |          |The application programs this field with the type of PID to use for the initial transaction
     * |        |          |The host maintains this field for the rest of the transfer.
     * |        |          |2'b00 = DATA0
     * |        |          |2'b01 = DATA2
     * |        |          |2'b10 = DATA1
     * |        |          |2'b11 = MDATA (non-control)/SETUP (control)
     * |[31]    |DoPng     |Do Ping
     * |        |          |This bit is used only for OUT transfers. Setting this field to 1 directs the host to do PING protocol.
     * |        |          |0 = No ping protocol
     * |        |          |1 = Ping protocol
     * |        |          |Note:Do not set this bit for IN transfers. If this bit is set for IN transfers it disables the channel.
     * @var HSUSBH_CH_T::HCDMA
     * Offset: 0x514  Host Channel n DMA Address Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[31:0]  |DMAAddr   |In Buffer DMA Mode:
     * |        |          |[31:0]: DMA Address (DMAAddr)
     * |        |          |This field holds the start address in the external memory from which the data for the endpoint must be fetched or to which it must be stored
     * |        |          |This register is incremented on every AHB transaction.
     * |        |          |Reset:X if not programmed as the register is in SPRAM.
     */
    __IO uint32_t HCCHAR;                /*!< [0x0000] Host Channel n Characteristics Register                       */
    __IO uint32_t HCSPLT;                /*!< [0x0004] Host Channel n Split Control Register                         */
    __IO uint32_t HCINT;                 /*!< [0x0008] Host Channel n Interrupt Register                             */
    __IO uint32_t HCINTMSK;              /*!< [0x000c] Host Channel n Interrupt Mask Register                        */
    __IO uint32_t HCTSIZ;                /*!< [0x0010] Host Channel n Transfer Size Register                         */
    __IO uint32_t HCDMA;                 /*!< [0x0014] Host Channel n DMA Address Register                           */
    __I  uint32_t RESERVE6[2];

} HSUSBH_CH_T;

typedef struct
{


    /**
     * @var HSUSBH_T::GOTGCTL
     * Offset: 0x00  Control and Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[2]     |VbvalidOvEn|VBUS Valid Override Enable
     * |        |          |This bit is used to enable/disable the software to override the Bvalid signal using the GOTGCTL.VbvalidOvVal.
     * |        |          |0 = Override is disabled and bvalid signal from the respective PHY selected is used internally by the controller
     * |        |          |1 = The vbus-valid signal received from the PHY is overridden with GOTGCTL.VbvalidOvVal
     * |[3]     |VbvalidOvVal|VBUS Valid OverrideValue
     * |        |          |This bit is used to set Override value for vbusvalid signal when GOTGCTL.VbvalidOvEn is set.
     * |        |          |0 = vbusvalid value when GOTGCTL.VbvalidOvEn = 1.
     * |        |          |1 = vbusvalid value when GOTGCTL.VbvalidOvEn is 1
     * |[4]     |AvalidOvEn|A-Peripheral Session Valid Override Enable
     * |        |          |This bit is used to enable/disable the software to override the Avalid signal using the GOTGCTL.AvalidOvVal.
     * |        |          |0 = Derive AValid from PHY
     * |        |          |1 = Derive Avalid from GOTGCTL.AvalidOvVal
     * |[5]     |AvalidOvVal|A-Peripheral Session Valid OverrideValue
     * |        |          |This bit is used to set Override value for Avalid signal when GOTGCTL.AvalidOvEn is set.
     * |        |          |0 = Avalid value is 1'b0 when GOTGCTL.AvalidOvEn =1.
     * |        |          |1 = Avalid value is 1'b1 when GOTGCTL.AvalidOvEn =1.
     * |[16]    |ConIDSts  |Connector ID Status (read only)
     * |        |          |Indicates the connector ID status on a connect event.
     * |        |          |0 = The core is in A-Device mode.
     * |        |          |1 = The core is in B-Device mode.
     * |        |          |Note:The reset value of this register field can be read only after the PHY clock is stable, or if IDDIG_FILTER is enabled, wait for the filter timer to expire to read the correct reset value which ever event is later.
     * |[17]    |DbncTime  |Long/Short Debounce Time (read only)
     * |        |          |Indicates the debounce time of a detected connection.
     * |        |          |0 = Long debounce time, used for physical connections (100 ms + 2.5 micro-sec)
     * |        |          |1 = Short debounce time, used for soft connections (2.5 micro-sec)
     * |[18]    |ASesVld   |A-Session Valid (read only)
     * |        |          |Indicates the Host mode transceiver status.
     * |        |          |0 = A-session is not valid.
     * |        |          |1 = A-session is valid.
     * |        |          |Note:If you do not enabled OTG features (such as SRP and HNP), the read reset value will be 1
     * |        |          |The vbus assigns the values internally for non-SRP or non-HNP configurations.
     * |[20]    |OTGVer    |OTG Version
     * |        |          |Indicates the OTG revision.
     * |        |          |0 = Supports OTG Version 1.3
     * |        |          |1 = Supports OTG Version 2.0
     * |[21]    |CurMod    |Current Mode of Operation (read only)
     * |        |          |Mode: Host and Device
     * |        |          |Indicates the current mode.
     * |        |          |0 = Current mode is device mode.
     * |        |          |1 = Current mode is host mode.
     * |        |          |Note:The reset value of this register field can be read only after the PHY clock is stable, or if IDDIG_FILTER is enabled, wait for the filter timer to expire to read the correct reset value which ever event is later.
     * @var HSUSBH_T::GOTGINT
     * Offset: 0x04  Interrupt Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[2]     |SesEndDet |Session End Detected
     * |        |          |The controller sets this bit when the utmiotg_bvalid signal is deasserted
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |Values:
     * |        |          |0 = Session is Active
     * |        |          |1 = SessionEnd utmiotg_bvalid signal is deasserted
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[8]     |SesReqSucStsChng|Session Request Success Status Change
     * |        |          |The core sets this bit on the success or failure of a session request
     * |        |          |The application must read the Session Request Success bit in the OTG Control and Status register (GOTGCTL.SesReqScs) to check for success or failure
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Change in Session Request Status
     * |        |          |1 = Session Request Status has changed
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[9]     |HstNegSucStsChng|Host Negotiation Success Status Change
     * |        |          |The core sets this bit on the success or failure of a USB host negotiation request
     * |        |          |The application must read the Host Negotiation Success bit of the OTG Control and Status register (GOTGCTL.HstNegScs) to check for success or failure
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |Values:
     * |        |          |0x0 = No Change
     * |        |          |0x1 = Host Negotiation Status Change
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[17]    |HstNegDet |Host Negotiation Detected
     * |        |          |The core sets this bit when it detects a host negotiation request on the USB
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Active HNP Request
     * |        |          |1 = Active HNP request detected
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[18]    |ADevTOUTChg|A-Device Timeout Change
     * |        |          |The core sets this bit to indicate that the A-device has timed out while waiting for the B-device to connect.This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No A-Device Timeout
     * |        |          |1 = A-Device Timeout
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[19]    |DbnceDone |Debounce
     * |        |          |The core sets this bit when the debounce is completed after the device connect
     * |        |          |The application can start driving USB reset after seeing this interrupt
     * |        |          |This bit is only valid when the HNP Capable or SRP Capable bit is SET in the Core USB Configuration register (GUSBCFG.HNPCap or GUSBCFG.SRPCap, respectively)
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = After Connect waiting for Debounce to complete
     * |        |          |1 = Debounce completed
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * @var HSUSBH_T::GAHBCFG
     * Offset: 0x08  AHB Configuration Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |GlblIntrMsk|Global Interrupt Mask
     * |        |          |The application uses this bit to mask or unmask the interrupt line assertion to itself
     * |        |          |Irrespective of this bit's setting, the interrupt status registers are updated by the controller.
     * |        |          |0 = Mask the interrupt assertion to the application
     * |        |          |1 = Unmask the interrupt assertion to the application.
     * |[4:1]   |HBstLen   |Burst Length/Type
     * |        |          |This field is used in Internal DMA modes.
     * |        |          |Internal DMA Mode AHB Requester burst type:
     * |        |          |4'b0000 = Single
     * |        |          |4'b0001 = INCR
     * |        |          |4'b0011 = INCR4
     * |        |          |4'b0101 = INCR8
     * |        |          |4'b0111 = INCR16
     * |        |          |Others = Reserved
     * |[5]     |DMAEn     |DMA Enable
     * |        |          |This bit is always 0 when Completer-Only mode has been selected.
     * |        |          |0 = Core operates in Completer mode
     * |        |          |1 = Core operates in a DMA mode
     * |[7]     |NPTxFEmpLvl|Non-Periodic TxFIFO Empty Level
     * |        |          |This bit is used only in Completer mode
     * |        |          |In host mode and with Shared FIFO with device mode, this bit indicates when the Non-Periodic TxFIFO Empty Interrupt bit in the Core Interrupt register (GINTSTS.NPTxFEmp) is triggered.
     * |        |          |With dedicated FIFO in device mode, this bit indicates when IN endpoint Transmit FIFO empty interrupt (DIEPINTn.TxFEmp) is triggered.
     * |        |          |0 =DIEPINTn.TxFEmp interrupt indicates that the Non-Periodic TxFIFO is half empty or that the IN Endpoint TxFIFO is half empty.
     * |        |          |1 = GINTSTS.NPTxFEmp interrupt indicates that the Non-Periodic TxFIFO is completely empty or that the IN Endpoint TxFIFO is completely empty.
     * |[8]     |PTxFEmpLvl|Periodic TxFIFO Empty Level
     * |        |          |Indicates when the Periodic TxFIFO Empty Interrupt bit in the Core Interrupt register (GINTSTS.PTxFEmp) is triggered
     * |        |          |This bit is used only in Completer mode.
     * |        |          |0 = GINTSTS.PTxFEmp interrupt indicates that the Periodic TxFIFO is half empty.
     * |        |          |1 = GINTSTS.PTxFEmp interrupt indicates that the Periodic TxFIFO is completely empty.
     * |[21]    |RemMemSupp|Remote Memory Support
     * |        |          |This bit is programmed to enable the functionality to wait for the system DMA Done Signal for the DMA Write Transfers.
     * |        |          |0 = Remote Memory Support Feature disabled
     * |        |          |The int_dma_req output signal is asserted when the DMA starts write transfer to the external memory
     * |        |          |When the core is done with the Transfers it asserts int_dma_done signal to flag the completion of DMA writes from the controller
     * |        |          |The core then waits for sys_dma_done signal from the system to proceed further and complete the Data Transfer corresponding to a particular Channel/Endpoint.
     * |        |          |1 = Remote Memory Support Feature enabled
     * |        |          |The int_dma_req and int_dma_done signals are not asserted and the core proceeds with the assertion of the XferComp interrupt as soon as the DMA write transfer is done at the Core Boundary and it does not wait for the sys_dma_done signal to complete the DATA transfers.
     * |[22]    |NotiAllDmaWrit|Notify All DMA Write Transactions
     * |        |          |This bit is programmed to enable the System DMA Done functionality for all the DMA write Transactions corresponding to the Channel/Endpoint
     * |        |          |This bit is valid only when GAHBCFG.RemMemSupp is set to 1.
     * |        |          |1 = The core asserts int_dma_req for all the DMA write transactions on the AHB interface along with int_dma_done, chep_last_transact and chep_number signal informations
     * |        |          |The core waits for sys_dma_done signal for all the DMA write transactions in order to complete the transfer of a particular Channel/Endpoint
     * |        |          |0 =The core asserts int_dma_req signal only for the last transaction of DMA write transfer corresponding to a particular Channel/Endpoint
     * |        |          |Similarly, the core waits for sys_dma_done signal only for that transaction of DMA write to complete the transfer of a particular Channel/Endpoint.
     * |[23]    |AHBSingle |AHB Single Support
     * |        |          |This bit when programmed supports Single transfers for the remaining data in a transfer when the core is operating in DMA mode.
     * |        |          |0 = The remaining data in the transfer is sent using INCR burst size
     * |        |          |1 = The remaining data in the transfer is sent using Single burst size
     * |        |          |Note:If this feature is enabled, the AHB RETRY and SPLIT transfers still have INCR burst type
     * |        |          |Enable this feature when the AHB Completer connected to the core does not support INCR burst (and when Split, and Retry transactions are not being used in the bus).
     * |[26:25] |LOA_EOP_CHECK_CLKS_BYTE|Number of clock cycles to check for EOP SE0 for LOA logic
     * |        |          |This field only affects USB2.0 FS operation in UTMI 8-bit mode
     * |        |          |The mac_prt logic checks for the programmed number of clocks of SE0 to validate an EOP for a packet
     * |        |          |The actual number of clocks checked will be the value programmed plus 1
     * |        |          |So a value 1 results in checking for 2 clocks of SE0
     * |        |          |Value of 3 checks 4 clocks of SE0 and so on
     * |        |          |The default value is 1, which results in 2 clocks of SE0 check.
     * |        |          |1 = Check for 2 clocks of EOP SE0
     * |        |          |2 = Check for 3 clocks of EOP SE0
     * |[28:27] |LOA_EOP_CHECK_CLKS_WORD|Number of clock cycles to check for EOP SE0 for LOA logic
     * |        |          |This field only affects USB2.0 FS operation in UTMI 16-bit mode
     * |        |          |The mac_prt logic checks for the programmed number of clocks of SE0 to validate an EOP for a packet
     * |        |          |The actual number of clocks checked will be the value programmed plus 1
     * |        |          |So a value 1 results in checking for 2 clocks of SE0
     * |        |          |Value of 3 checks 4 clocks of SE0 and so on
     * |        |          |The default value is 1, which results in 2 clocks of SE0 check.
     * |        |          |1 = Check for 2 clocks of EOP SE0
     * |        |          |2 = Check for 3 clocks of EOP SE0
     * @var HSUSBH_T::GUSBCFG
     * Offset: 0x0C  USB Configuration Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[2:0]   |TOutCal   |HS/FS Timeout Calibration
     * |        |          |The number of PHY clocks that the application programs in this field is added to the high-speed/full-speed interpacket timeout duration in the core to account for any additional delays introduced by the PHY
     * |        |          |This can be required, because the delay introduced by the PHY in generating the linestate condition can vary from one PHY to another.
     * |        |          |The USB standard timeout value for high-speed operation is 736 to 816 (inclusive) bit times
     * |        |          |The USB standard timeout value for full-speed operation is 16 to 18 (inclusive) bit times
     * |        |          |The application must program this field based on the speed of enumeration
     * |        |          |The number of bit times added per PHY clock are as follows:
     * |        |          |High-speed operation:
     * |        |          |One 30- MHz PHY clock = 16 bit times.
     * |        |          |One 60- MHz PHY clock = 8 bit times.
     * |        |          |Full-speed operation:
     * |        |          |One 30- MHz PHY clock = 0.4 bit times.
     * |        |          |One 60- MHz PHY clock = 0.2 bit times.
     * |        |          |One 48- MHz PHY clock = 0.25 bit times.
     * |        |          |0x0 = Add 0 PHY clocks
     * |        |          |0x1 = Add 1 PHY clocks
     * |        |          |0x2 = Add 2 PHY clocks
     * |        |          |0x3 = Add 3 PHY clocks
     * |        |          |0x4 = Add 4 PHY clocks
     * |        |          |0x5 = Add 5 PHY clocks
     * |        |          |0x6 = Add 6 PHY clocks
     * |        |          |0x7 = Add 7 PHY clocks
     * |[3]     |PHYIf     |PHY Interface
     * |        |          |The application uses this bit to configure the core to support a UTMI+ PHY with an 8- or 16-bit interface
     * |        |          |When a ULPI PHY is chosen, this must be Set to 8-bit mode.
     * |        |          |0 = PHY 8-bit Mode
     * |        |          |1 = PHY 16-bit Mode
     * |[4]     |ULPI_UTMI_Sel|ULPI or UTMI+ Select (read only)
     * |        |          |The application uses this bit to select either a UTMI+ interface or ULPI Interface.
     * |        |          |0 = UTMI+ Interface
     * |        |          |1 = ULPI Interface
     * |[5]     |FSIntf    |Full-Speed Serial Interface Select (read only)
     * |        |          |The application uses this bit to select either a unidirectional or bidirectional USB 1.1 full-speed serial transceiver interface.
     * |        |          |If a USB 1.1 Full-Speed Serial Transceiver interface was not selected, this bit is always 0, with Write Only access
     * |        |          |If a USB 1.1 FS interface was selected, Then the application can Set this bit to select between the 3- and 6-pin interfaces, and access is Read and Write.
     * |        |          |0 = 6-pin unidirectional full-speed serial interface
     * |        |          |1 = 3-pin bidirectional full-speed serial interface
     * |        |          |Note:For supporting the new 4-pin bi-directional interface, you need to select 6-pin unidirectional FS serial mode, and add an external control to convert it to a 4-pin interface.
     * |[6]     |PHYSel    |USB 2.0 High-Speed PHY or USB 1.1 Full-Speed Serial Transceiver Select (read only)
     * |        |          |The application uses this bit to select either a high-speed UTMI+ or ULPI PHY, or a full-speed transceiver.
     * |        |          |If a USB 1.1 Full-Speed Serial Transceiver interface was not selected in, this bit is always 0, with Write Only access.
     * |        |          |If a high-speed PHY interface was not selected in, this bit is always 1, with Write Only access.
     * |        |          |If both interface types were selected (parameters have non-zero values), the application uses this bit to select which interface is active, and access is Read and Write.
     * |        |          |0 = USB 2.0 high-speed UTMI+ or ULPI PHY is selected
     * |        |          |1 = USB 1.1 full-speed serial transceiver is selected
     * |[15]    |PhyLPwrClkSel|PHY Low-Power Clock Select
     * |        |          |Selects either 480- MHz or 48- MHz (low-power) PHY mode
     * |        |          |In FS and LS modes, the PHY can usually operate on a 48- MHz clock to save power.
     * |        |          |In 480 MHz mode, the UTMI interface operates at either 60 or 30- MHz, depending upon whether 8- or 16-bit data width is selected
     * |        |          |In 48- MHz mode, the UTMI interface operates at 48 MHz in FS mode and at either 48 or 6 MHz in LS mode (depending on the PHY vendor)
     * |        |          |This bit drives the utmi_fsls_low_power core output signal, and is valid only for UTMI+ PHYs.
     * |        |          |0 = 480- MHz Internal PLL clock
     * |        |          |1 = 48- MHz External Clock
     * |[26]    |IC_USBCap |IC_USB-Capable (read only)
     * |        |          |The application uses this bit to control the core's IC_USB capabilities.
     * |        |          |This bit is writable only if OTG_ENABLE_IC_USB=1 and OTG_FSPHY_INTERFACE!=0.
     * |        |          |The reset value depends on the configuration parameter OTG_SELECT_IC_USB when OTG_ENABLE_IC_USB = 1
     * |        |          |In all other cases, this bit is set to 1'b0 and the bit is read only.
     * |        |          |0 = IC_USB PHY Interface is not selected
     * |        |          |1 = IC_USB PHY Interface is selected
     * |[31]    |CorruptTxPkt|Corrupt Tx packet
     * |        |          |This bit is for debug purposes only
     * |        |          |Never Set this bit to 1
     * |        |          |The application must always write 1'b0 to this bit.
     * |        |          |0 = Normal Mode
     * |        |          |1 = Debug Mode
     * @var HSUSBH_T::GRSTCTL
     * Offset: 0x10  Reset Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |CSftRst   |Core Soft Reset
     * |        |          |Resets the hclk and phy_clock domains as follows:
     * |        |          |u00B7 Clears the interrupts and all the CSR registers except the following register bits:
     * |        |          |o PCGCCTL.RstPdwnModule
     * |        |          |o PCGCCTL.GateHclk
     * |        |          |o PCGCCTL.PwrClmp
     * |        |          |o PCGCCTL.StopPPhyLPwrClkSelclk
     * |        |          |o GUSBCFG.ForceDevMode
     * |        |          |o GUSBCFG.ForceHstMode
     * |        |          |o GUSBCFG.PhyLPwrClkSel
     * |        |          |o GUSBCFG.DDRSel
     * |        |          |o GUSBCFG.PHYSel
     * |        |          |o GUSBCFG.FSIntf
     * |        |          |o GUSBCFG.ULPI_UTMI_Sel
     * |        |          |o GUSBCFG.PHYIf
     * |        |          |o GUSBCFG.TxEndDelay
     * |        |          |o GUSBCFG.TermSelDLPulse
     * |        |          |o GUSBCFG.ULPIClkSusM
     * |        |          |o GUSBCFG.ULPIAutoRes
     * |        |          |o GUSBCFG.ULPIFsLs
     * |        |          |o GGPIO
     * |        |          |o GPWRDN
     * |        |          |o GADPCTL
     * |        |          |o HCFG.FSLSPclkSel
     * |        |          |o DCFG.DevSpd
     * |        |          |o DCTL.SftDiscon
     * |        |          |u00B7 All module state machines
     * |        |          |u00B7 All module state machines (except the AHB Completer Unit) are reset to the IDLE state, and all the transmit FIFOs and the receive FIFO are flushed.
     * |        |          |u00B7 Any transactions on the AHB Requester are terminated as soon as possible, after gracefully completing the last data phase of an AHB transfer
     * |        |          |Any transactions on the USB are terminated immediately.
     * |        |          |u00B7 When Hibernation or ADP feature is enabled, the PMU module is not reset by the Core Soft Reset.
     * |        |          |The application can write to this bit any time it wants to reset the core
     * |        |          |The application must clear this bit after checking the bit 29 of this register (Core Soft Reset Done)
     * |        |          |Software must also must check that bit 31 of this register is 1 (AHB Requester is IDLE) before starting any operation.
     * |        |          |Typically software reset is used during software development and also when you dynamically change the PHY selection bits in the USB configuration registers listed above
     * |        |          |When you change the PHY, the corresponding clock for the PHY is selected and used in the PHY domain
     * |        |          |Once a new clock is selected, the PHY domain has to be reset for proper operation.
     * |        |          |0 = No reset
     * |        |          |1 = Resets hclk and phy_clock domains
     * |[1]     |PIUFSSftRst|PIU FS Dedicated Controller Soft Reset
     * |        |          |Resets the PIU FS Dedicated Controller
     * |        |          |All module state machines in FS Dedicated Controller of PIU are reset to the IDLE state
     * |        |          |Used to reset the FS Dedicated controller in PIU in case of any PHY Errors like Loss of activity or Babble Error resulting in the PHY remaining in RX state for more than one frame boundary.
     * |        |          |This is a self clearing bit and core clears this bit after all the necessary logic is reset in the core.
     * |        |          |0 = No Reset
     * |        |          |1 = PIU FS Dedicated Controller Soft Reset
     * |[2]     |FrmCntrRst|Host Frame Counter Reset
     * |        |          |The application writes this bit to reset the (micro)Frame number counter inside the core
     * |        |          |When the (micro)Frame counter is reset, the subsequent SOF sent out by the core has a (micro)Frame number of 0.
     * |        |          |When application writes 1 to the bit, it might not be able to read back the value as it gets cleared by the core in a few clock cycles.
     * |        |          |0 = No reset
     * |        |          |1 = Host Frame Counter Reset
     * |[4]     |RxFFlsh   |RxFIFO Flush
     * |        |          |The application can flush the entire RxFIFO using this bit, but must first ensure that the core is not in the middle of a transaction.
     * |        |          |The application must only write to this bit after checking that the controller is neither reading from the RxFIFO nor writing to the RxFIFO.
     * |        |          |The application must wait until the bit is cleared before performing any other operations
     * |        |          |This bit requires eight clocks (slowest of PHY or AHB clock) to clear.
     * |        |          |0= Does not flush the entire RxFIFO
     * |        |          |1 = Flushes the entire RxFIFO
     * |[5]     |TxFFlsh   |TxFIFO Flush
     * |        |          |This bit selectively flushes a single or all transmit FIFOs, but cannot do so If the core is in the midst of a transaction.
     * |        |          |The application must write this bit only after checking that the core is neither writing to the TxFIFO nor reading from the TxFIFO.
     * |        |          |Verify using these registers:
     * |        |          |u00B7 ReadNAK Effective Interrupt ensures the core is not reading from the FIFO
     * |        |          |u00B7 WriteGRSTCTL.AHBIdle ensures the core is not writing anything to the FIFO.
     * |        |          |Flushing is normally recommended when FIFOs are reconfigured or when switching between Shared FIFO and Dedicated Transmit FIFO operation
     * |        |          |FIFO flushing is also recommended during device endpoint disable
     * |        |          |The application must wait until the core clears this bit before performing any operations
     * |        |          |This bit takes eight clocks to clear, using the slower clock of phy_clk or hclk.
     * |        |          |0 = No Flush
     * |        |          |1 = Selectively flushes a single or all transmit FIFOs
     * |[10:6]  |TxFNum    |TxFIFO Number
     * |        |          |This is the FIFO number that must be flushed using the TxFIFO Flush bit
     * |        |          |This field must not be changed until the core clears the TxFIFO Flush bit.
     * |        |          |0x0 = Non-Periodic TxFIFO flush in host mode
     * |        |          |0x1 = Periodic TxFIFO flush in host mode
     * |        |          |0x10 = Flush all the transmit FIFOs in host mode
     * |        |          |Others = Reserved
     * |[13:11] |Clock_switch_timer|This field is applicable if the controller is configured with multiple PHY interfaces
     * |        |          |It must be programmed before programming the required PHY interface in GUSBCFG register.
     * |        |          |Host Mode:
     * |        |          |Set this field to 3'b111 if:
     * |        |          |The clock from the previous PHY is OFF before switching to the new PHY.
     * |        |          |This field need not be programmed in other cases
     * |        |          |This field is not required to be programmed if Shared PHY interface is not configured.
     * |        |          |0 = timer value set to 19
     * |        |          |1 = timer value set to 15
     * |        |          |2 = timer value set to 147
     * |        |          |3 = timer value set to 50
     * |        |          |4 = timer value set to 100
     * |        |          |5 = timer value set to 125
     * |        |          |6 = timer value set to 200
     * |        |          |7 = timer is disabled
     * |[29]    |CSftRstDone|Core Soft Reset Done
     * |        |          |The core sets this bit when all the necessary logic is reset in the core.This bit is cleared by the application along with GRSTCTL.CSftRst (bit 0)
     * |        |          |0 = No reset
     * |        |          |1 = Core Soft Reset is done
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[30]    |DMAReq    |DMA Request Signal (read only)
     * |        |          |Indicates that the DMA request is in progress. Used for debug.
     * |        |          |0 = No DMA request
     * |        |          |1 = DMA request is in progress
     * |[31]    |AHBIdle   |AHB Requester Idle (read only)
     * |        |          |Indicates that the AHB Requester State Machine is in the IDLE condition.
     * |        |          |0 = Not Idle
     * |        |          |1 = AHB Requester Idle
     * @var HSUSBH_T::GINTSTS
     * Offset: 0x14  Interrupt STATUS Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |CurMod    |Current Mode of Operation (read only)
     * |        |          |Indicates the current mode.
     * |        |          |The reset value of this register field can be read only after the PHY clock is stable, or if IDDIG_FILTER is enabled, wait for the filter timer to expire to read the correct reset value which ever event is later.
     * |        |          |0 =Device mode
     * |        |          |1 = Host mode
     * |[1]     |ModeMis   |Mode Mismatch Interrupt
     * |        |          |The core sets this bit when the application is trying to access:
     * |        |          |A Host mode register, when the controller is operating in Device mode
     * |        |          |The register access is completed on the AHB with an OKAY response, but is ignored by the controller internally and does not affect the operation of the controller.
     * |        |          |This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = No Mode Mismatch Interrupt
     * |        |          |1 = Mode Mismatch Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[2]     |OTGInt    |OTG Interrupt
     * |        |          |The controller sets this bit to indicate an OTG protocol event
     * |        |          |The application must read the OTG Interrupt Status (GOTGINT) register to determine the exact event that caused this interrupt
     * |        |          |The application must clear the appropriate status bit in the GOTGINT register to clear this bit.
     * |        |          |0 = No Interrupt
     * |        |          |1 = OTG Interrupt
     * |[3]     |Sof       |Start of Frame
     * |        |          |In Host mode, the core sets this bit to indicate that an SOF (FS), micro-SOF (HS), or Keep-Alive (LS) is transmitted on the USB
     * |        |          |The application must write a 1 to this bit to clear the interrupt.
     * |        |          |This register may return 1'b1 if read immediately after power-on reset
     * |        |          |If the register bit reads 1'b1 immediately after power-on reset, it does not indicate that an SOF has been sent (in case of host mode)
     * |        |          |The read value of this interrupt is valid only after a valid connection between host and device is established
     * |        |          |If the bit is set after power on reset the application can clear the bit.
     * |        |          |0 = No Start of Frame
     * |        |          |1 = Start of Frame
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[4]     |RxFLvl    |RxFIFO Non-Empty (read only)
     * |        |          |Indicates that there is at least one packet pending to be read from the RxFIFO.
     * |        |          |0 = Rx Fifo is empty
     * |        |          |1 = Rx Fifo is not empty
     * |[5]     |NPTxFEmp  |Non-periodic TxFIFO Empty (read only)
     * |        |          |This interrupt is asserted when the Non-periodic TxFIFO is either half or completely empty, and there is space for at least one Entry to be written to the Non-periodic Transmit Request Queue
     * |        |          |The half or completely empty status is determined by the Non-periodic TxFIFO Empty Level bit in the Core AHB Configuration register (GAHBCFG.NPTxFEmpLvl).
     * |        |          |0 = Non-periodic TxFIFO is not empty
     * |        |          |1 = Non-periodic TxFIFO is empty
     * |[21]    |incomplP  |Incomplete Periodic Transfer
     * |        |          |In Host mode, the core sets this interrupt bit when there are incomplete periodic transactions still pending which are scheduled for the current microframe.
     * |        |          |Incomplete Isochronous OUT Transfer (incompISOOUT)
     * |        |          |0 = Not active
     * |        |          |1 = Incomplete Periodic Transfer
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[24]    |PrtInt    |Host Port Interrupt (read only)
     * |        |          |The core sets this bit to indicate a change in port status of one of the controller ports in Host mode
     * |        |          |The application must read the Host Port Control and Status (HPRT) register to determine the exact event that caused this interrupt
     * |        |          |The application must clear the appropriate status bit in the Host Port Control and Status register to clear this bit.
     * |        |          |0 = Not active
     * |        |          |1 = Host Port Interrupt
     * |[25]    |HChInt    |Host Channels Interrupt (read only)
     * |        |          |The core sets this bit to indicate that an interrupt is pending on one of the channels of the core (in Host mode)
     * |        |          |The application must read the Host All Channels Interrupt (HAINT) register to determine the exact number of the channel on which the interrupt occurred, and Then read the corresponding Host Channel-n Interrupt (HCINTn) register to determine the exact cause of the interrupt
     * |        |          |The application must clear the appropriate status bit in the HCINTn register to clear this bit.
     * |        |          |0 = Not active
     * |        |          |1 = Host Channels Interrupt
     * |[26]    |PTxFEmp   |Periodic TxFIFO Empty (read only)
     * |        |          |This interrupt is asserted when the Periodic Transmit FIFO is either half or completely empty and there is space for at least one entry to be written in the Periodic Request Queue
     * |        |          |The half or completely empty status is determined by the Periodic TxFIFO Empty Level bit in the Core AHB Configuration register (GAHBCFG.PTxFEmpLvl).
     * |        |          |0 = Not active
     * |        |          |1 = Periodic TxFIFO Empty
     * |[28]    |ConIDStsChng|Connector ID Status Change
     * |        |          |The core sets this bit when there is a change in connector ID status.
     * |        |          |0 = Not Active
     * |        |          |1 = Connector ID Status Change
     * |[29]    |DisconnInt|Disconnect Detected Interrupt
     * |        |          |Asserted when a device disconnect is detected.
     * |        |          |0 = Not active
     * |        |          |1 = Disconnect Detected Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[30]    |SessReqInt|Session Request/New Session Detected Interrupt
     * |        |          |In Host mode, this interrupt is asserted when a session request is detected from the device
     * |        |          |In Host mode, this interrupt is asserted when a session request is detected from the device.
     * |        |          |In Device mode, this interrupt is asserted when the utmisrp_bvalid signal goes high.
     * |        |          |For more information on how to use this interrupt, see 'Partial Power-Down and Clock Gating Programming Model' in the Programming Guide.
     * |        |          |0 = Not active
     * |        |          |1= Session Request New Session Detected Interrupt
     * |[31]    |WkUpInt   |Resume/Remote Wakeup Detected Interrupt
     * |        |          |Wakeup Interrupt during Suspend state.
     * |        |          |u00B7 During Suspend:
     * |        |          |Host Mode: This interrupt is asserted only when Device Initiated Remote Wakeup is detected on USB.
     * |        |          |0 = Not active
     * |        |          |1 = Resume or Remote Wakeup Detected Interrupt
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * @var HSUSBH_T::GINTMSK
     * Offset: 0x18  Interrupt Mask Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[1]     |ModeMisMsk|Mode Mismatch Interrupt Mask
     * |        |          |0 = Mode Mismatch Interrupt Mask
     * |        |          |1 = No Mode Mismatch Interrupt Mask
     * |[2]     |OTGIntMsk |OTG Interrupt Mask
     * |        |          |0 = OTG Interrupt Mask
     * |        |          |1 = No OTG Interrupt Mask
     * |[3]     |SofMsk    |Start of Frame Mask
     * |        |          |0 = Start of Frame Mask
     * |        |          |1 = No Start of Frame Mask
     * |[4]     |RxFLvlMsk |Receive FIFO Non-Empty Mask
     * |        |          |0 = Receive FIFO Non-Empty Mask
     * |        |          |1 = No Receive FIFO Non-Empty Mask
     * |[5]     |NPTxFEmpMsk|Non-periodic TxFIFO Empty Mask
     * |        |          |0 = Non-periodic TxFIFO Empty Mask
     * |        |          |1 = No Non-periodic TxFIFO Empty Mask
     * |[21]    |incomplPMsk|Incomplete Periodic Transfer Interrupt Mask
     * |        |          |0 = Incomplete Periodic Transfer Mask
     * |        |          |1 = No Incomplete Periodic Transfer Mask
     * |[24]    |PrtIntMsk |Host Port Interrupt Mask
     * |        |          |0 = Host Port Interrupt Mask
     * |        |          |1 = No Host Port Interrupt Mask
     * |[25]    |HChIntMsk |Host Channels Interrupt Mask
     * |        |          |0 = Host Channels Interrupt Mask
     * |        |          |1 = No Host Channels Interrupt Mask
     * |[26]    |PTxFEmpMsk|Periodic TxFIFO Empty Mask
     * |        |          |0 = Periodic TxFIFO Empty Mask
     * |        |          |1 = No Periodic TxFIFO Empty Mask
     * |[28]    |ConIDStsChngMsk|Connector ID Status Change Mask
     * |        |          |0 = Connector ID Status Change Mask
     * |        |          |1 = No Connector ID Status Change Mask
     * |[29]    |DisconnIntMsk|Disconnect Detected Interrupt Mask
     * |        |          |0 = Disconnect Detected Interrupt Mask
     * |        |          |1 = No Disconnect Detected Interrupt Mask
     * |[30]    |SessReqIntMsk|Session Request/New Session Detected Interrupt Mask
     * |        |          |0 = Session Request or New Session Detected Interrupt Mask
     * |        |          |1 = No Session Request or New Session Detected Interrupt Mask
     * |[31]    |WkUpIntMsk|Resume/Remote Wakeup Detected Interrupt Mask
     * |        |          |The WakeUp bit is used for LPM state wake up in a way similar to that of wake up in suspend state.
     * |        |          |0 = Resume or Remote Wakeup Detected Interrupt Mask
     * |        |          |1 = Unmask Resume Remote Wakeup Detected Interrupt
     * @var HSUSBH_T::GRXSTSR
     * Offset: 0x1C  Receive Status Debug Read Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |ChNum     |Channel Number (read only)
     * |        |          |Indicates the channel number to which the current received packet belongs.
     * |        |          |Endpoint Number (EPNum)
     * |        |          |0x0 = Channel or EndPoint 0
     * |        |          |0x1 = Channel or EndPoint 1
     * |        |          |0x2 = Channel or EndPoint 2
     * |        |          |0x3 = Channel or EndPoint 3
     * |        |          |0x4 = Channel or EndPoint 4
     * |        |          |0x5 = Channel or EndPoint 5
     * |        |          |0x6 = Channel or EndPoint 6
     * |        |          |0x7 = Channel or EndPoint 7
     * |        |          |0x8 = Channel or EndPoint 8
     * |        |          |0x9 = Channel or EndPoint 9
     * |        |          |0xa = Channel or EndPoint 10
     * |        |          |0xb = Channel or EndPoint 11
     * |        |          |0xc = Channel or EndPoint 12
     * |        |          |0xd = Channel or EndPoint 13
     * |        |          |0xe = Channel or EndPoint 14
     * |        |          |0xf = Channel or EndPoint 15
     * |[14:4]  |BCnt      |Byte Count (read only)
     * |        |          |In host mode, indicates the byte count of the received IN data packet.
     * |[16:15] |DPID      |Data PID (read only)
     * |        |          |In host mode, indicates the Data PID of the received packet.
     * |        |          |2'b00 = DATA0
     * |        |          |2'b10 = DATA1
     * |        |          |2'b01 = DATA2
     * |        |          |2'b11 = MDATA
     * |[20:17] |PktSts    |Packet Status indicates the status of the received packet In host mode (read only)
     * |        |          |4'b0010 = IN data packet received
     * |        |          |4'b0011 = IN transfer completed (triggers an interrupt)
     * |        |          |4'b0101 = Data toggle error (triggers an interrupt)
     * |        |          |4'b0111 = Channel halted (triggers an interrupt)
     * |        |          |Others: Reserved
     * @var HSUSBH_T::GRXSTSP
     * Offset: 0x20  Receive Status Read/Pop Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |ChNum     |Channel Number (read only)
     * |        |          |Mode: Host only
     * |        |          |Indicates the channel number to which the current received packet belongs.
     * |        |          |0x0 (CHEP0) = Channel 0
     * |        |          |0x1 (CHEP1) = Channel 1
     * |        |          |0x2 (CHEP2) = Channel 2
     * |        |          |0x3 (CHEP3) = Channel 3
     * |        |          |0x4 (CHEP4) = Channel 4
     * |        |          |0x5 (CHEP5) = Channel 5
     * |        |          |0x6 (CHEP6) = Channel 6
     * |        |          |0x7 (CHEP7) = Channel 7
     * |        |          |0x8 (CHEP8) = Channel 8
     * |        |          |0x9 (CHEP9) = Channel 9
     * |        |          |0xa (CHEP10) = Channel 10
     * |        |          |0xb (CHEP11) = Channel 11
     * |        |          |0xc (CHEP12) = Channel 12
     * |        |          |0xd (CHEP13) = Channel 13
     * |        |          |0xe (CHEP14) = Channel 14
     * |        |          |0xf (CHEP15) = Channel 15
     * |[14:4]  |BCnt      |Byte Count (read only)
     * |        |          |In host mode, indicates the byte count of the received IN data packet.
     * |[16:15] |DPID      |Data PID (read only)
     * |        |          |In host mode, indicates the Data PID of the received packet.
     * |        |          |2'b00 = DATA0
     * |        |          |2'b10 = DATA1
     * |        |          |2'b01 = DATA2
     * |        |          |2'b11 = MDATA
     * |[20:17] |PktSts    |Packet Status indicates the status of the received packet (read only)
     * |        |          |In host mode,
     * |        |          |4'b0010 = IN data packet received
     * |        |          |4'b0011 = IN transfer completed (triggers an interrupt)
     * |        |          |4'b0101 = Data toggle error (triggers an interrupt)
     * |        |          |4'b0111 = Channel halted (triggers an interrupt)
     * |        |          |Others: Reserved
     * @var HSUSBH_T::GRXFSIZ
     * Offset: 0x24  Receive FIFO Size Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[11:0]  |RxFDep    |RxFIFO Depth
     * |        |          |This value is in terms of 32-bit words.
     * |        |          |The power-on reset value of this register is specified as the Largest Rx Data FIFO Depth during configuration
     * |        |          |Software can write a new value in this field
     * |        |          |Programmed values must not exceed the power-on value.
     * @var HSUSBH_T::GNPTXFSIZ
     * Offset: 0x28  Non-periodic Transmit FIFO Size Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[11:0]  |NPTxFStAddr|Non-periodic Transmit RAM Start Address
     * |        |          |This field contains the memory start address for Non-periodic Transmit FIFO RAM.
     * |        |          |The application can write a new value in this field
     * |        |          |Programmed values must not exceed the power-on value.
     * |[27:16] |NPTxFDep  |Non-periodic TxFIFO Depth
     * |        |          |This value is in terms of 32-bit words.
     * |        |          |The application can write a new value in this field
     * |        |          |Programmed values must not exceed the power-on value.
     * @var HSUSBH_T::GNPTXSTS
     * Offset: 0x2C  Non-periodic Transmit FIFO/Queue Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |NPTxFSpcAvail|Non-periodic TxFIFO Space Avail (read only)
     * |        |          |Indicates the amount of free space available in the Non-periodic TxFIFO.
     * |        |          |Values are in terms of 32-bit words.
     * |        |          |16'h0 = Non-periodic TxFIFO is full
     * |        |          |16'h1 = 1 word available
     * |        |          |16'h2 = 2 words available
     * |        |          |16'hn = n words available (where 0 <= n <= 32,768).
     * |        |          |16'h8000 = 32,768 words available
     * |        |          |Others: Reserved
     * |[23:16] |NPTxQSpcAvail|Non-periodic Transmit Request Queue Space Available (read only)
     * |        |          |Indicates the amount of free space available in the Non-periodic Transmit Request Queue
     * |        |          |This queue holds both IN and OUT requests in Host mode
     * |        |          |Device mode has only IN requests.
     * |        |          |0x0 (FULL) = Non-periodic Transmit Request Queue is full
     * |        |          |0x1 (QUE1) = 1 location available
     * |        |          |0x2 (QUE2) = 2 locations available
     * |        |          |0x3 (QUE3) = 3 locations available
     * |        |          |0x4 (QUE4) = 4 locations available
     * |        |          |0x5 (QUE5) = 5 locations available
     * |        |          |0x6 (QUE6) = 6 locations available
     * |        |          |0x7 (QUE7) = 7 locations available
     * |        |          |0x8 (QUE8) = 8 locations available
     * |[30:24] |NPTxQTop  |Top of the Non-periodic Transmit Request Queue (read only)
     * |        |          |Entry in the Non-periodic Tx Request Queue that is currently being processed by the MAC.
     * |        |          |Bits [30:27]: Channel/endpoint number
     * |        |          |Bits [26:25]:
     * |        |          |2'b00 = IN/OUT token
     * |        |          |2'b01 = Zero-length transmit packet (device IN/host OUT)
     * |        |          |2'b10 = PING/CSPLIT token
     * |        |          |2'b11 = Channel halt command
     * |        |          |Bit [24]: Terminate (last Entry for selected channel/endpoint)
     * @var HSUSBH_T::GGPIO
     * Offset: 0x38  General Purpose Input/Output Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |GPI       |General Purpose Input (read only)
     * |        |          |This field's read value reflects the gp_i[15:0] core input value.
     * |[31:16] |GPO       |General Purpose Output
     * |        |          |This field is driven as an output from the core, gp_o[15:0]
     * |        |          |The application can program this field to determine the corresponding value on the gp_o[15:0] output.
     * @var HSUSBH_T::GUID
     * Offset: 0x3C  User ID Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[31:0]  |GUID      |User ID Application-programmable ID field
     * |        |          |Reset value is configurable.
     * @var HSUSBH_T::GSNPSID
     * Offset: 0x40  Synopsys ID Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[31:0]  |SynopsysID|Release number of the controller being used currently (read only)
     * |        |          |Bits [31:16]:
     * |        |          |0x4f54: ASCII Value for OT
     * |        |          |Bits [15:0]: Current Release Number. For example, 0x400a corresponds to v4.00a Release number.
     * @var HSUSBH_T::GHWCFG1
     * Offset: 0x44  User Hardware Configuration 1 Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[31:0]  |EpDir     |This 32-bit field uses two bits per endpoint to determine the endpoint direction (read only)
     * |        |          |Endpoint
     * |        |          |Bits [31:30]: Endpoint 15 direction
     * |        |          |Bits [29:28]: Endpoint 14 direction
     * |        |          |...
     * |        |          |Bits [3:2]: Endpoint 1 direction
     * |        |          |Bits[1:0]: Endpoint 0 direction (always BIDIR)
     * |        |          |Direction
     * |        |          |2'b00 = BIDIR (IN and OUT) endpoint
     * |        |          |2'b01 = IN endpoint
     * |        |          |2'b10 = OUT endpoint
     * |        |          |2'b11 = Reserved
     * |        |          |Note:This field is configured using the OTG_EP_DIR_1(n) parameter.
     * @var HSUSBH_T::GHWCFG2
     * Offset: 0x48  User Hardware Configuration 2 Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[2:0]   |OtgMode   |Mode of Operation (read only)
     * |        |          |3'b000 = HNP- and SRP-Capable OTG (Host & Device)
     * |        |          |3'b001 = SRP-Capable OTG (Host & Device)
     * |        |          |3'b010 = Non-HNP and Non-SRP Capable OTG (Host and Device)
     * |        |          |3'b011 = SRP-Capable Device
     * |        |          |3'b100 = Non-OTG Device
     * |        |          |3'b101 = SRP-Capable Host
     * |        |          |3'b110 = Non-OTG Host
     * |        |          |Others: Reserved
     * |        |          |Note:This field is configured using the OTG_MODE parameter.
     * |[4:3]   |OtgArch   |Architecture (read only)
     * |        |          |2'b00 = Completer-Only
     * |        |          |2'b01 = External DMA
     * |        |          |2'b10 =Internal DMA
     * |        |          |Others: Reserved
     * |        |          |Note:This field is configured using the OTG_ARCHITECTURE parameter.
     * |[5]     |SingPnt   |Point-to-Point (read only)
     * |        |          |0 = Multi-point application (hub and split support)
     * |        |          |1 = Single-point application (no hub and split support)
     * |        |          |Note:This field is configured using the OTG_SINGLE_POINT parameter.
     * |[7:6]   |HSPhyType |High-Speed PHY Interface Type (read only)
     * |        |          |2'b00 = High-Speed interface not supported
     * |        |          |2'b01 = UTMI+
     * |        |          |2'b10 = ULPI
     * |        |          |2'b11 = UTMI+ and ULPI
     * |        |          |Note:This field is configured using the OTG_HSPHY_INTERFACE parameter.
     * |[9:8]   |FSPhyType |Full-Speed PHY Interface Type (read only)
     * |        |          |2'b00 =Full-speed interface not supported
     * |        |          |2'b01 = Dedicated full-speed interface
     * |        |          |2'b10 = FS pins shared with UTMI+ pins
     * |        |          |2'b11 = FS pins shared with ULPI pins
     * |        |          |Note:This field is configured using the OTG_FSPHY_INTERFACE parameter.
     * |[13:10] |NumDevEps |Number of Device Endpoints (read only)
     * |        |          |Indicates the number of device endpoints supported by the core in Device mode.
     * |        |          |The range of this field is 0-15.
     * |        |          |0x0 = End point 0
     * |        |          |0x1 = End point 1
     * |        |          |0x2 = End point 2
     * |        |          |0x3 = End point 3
     * |        |          |0x4 = End point 4
     * |        |          |0x5 = End point 5
     * |        |          |0x6 = End point 6
     * |        |          |0x7= End point 7
     * |        |          |0x8 = End point 8
     * |        |          |0x9 = End point 9
     * |        |          |0xa = End point 10
     * |        |          |0xb = End point 11
     * |        |          |0xc = End point 12
     * |        |          |0xd = End point 13
     * |        |          |0xe = End point 14
     * |        |          |0xf = End point 15
     * |        |          |Note:This field is configured using the OTG_NUM_EPS parameter.
     * |[17:14] |NumHstChnl|Number of Host Channels (read only)
     * |        |          |Indicates the number of host channels supported by the core in Host mode
     * |        |          |The range of this field is 0-15: 0 specifies 1 channel, 15 specifies 16 channels.
     * |        |          |0x0 = Host Channel 1
     * |        |          |0x1 = Host Channel 2
     * |        |          |0x2 = Host Channel 3
     * |        |          |0x3 = Host Channel 4
     * |        |          |0x4 = Host Channel 5
     * |        |          |0x5 = Host Channel 6
     * |        |          |0x6 = Host Channel 7
     * |        |          |0x7 = Host Channel 8
     * |        |          |0x8 = Host Channel 9
     * |        |          |0x9 = Host Channel 10
     * |        |          |0xa = Host Channel 11
     * |        |          |0xb = Host Channel 12
     * |        |          |0xc = Host Channel 13
     * |        |          |0xd = Host Channel 14
     * |        |          |0xe = Host Channel 15
     * |        |          |0xf = Host Channel 16
     * |        |          |Note:This field is configured using the OTG_NUM_HOST_CHAN parameter.
     * |[18]    |PerioSupport|Periodic OUT Channels Supported in Host Mode (read only)
     * |        |          |0 = Periodic OUT Channels is not supported in Host Mode
     * |        |          |0 = Periodic OUT Channels Supported in Host Mode Supported
     * |        |          |Note:This field is configured using the OTG_EN_PERIO_HOST parameter.
     * |[19]    |DynFifoSizing|Dynamic FIFO Sizing Enabled (read only)
     * |        |          |0 = Dynamic FIFO Sizing Disabled
     * |        |          |1 = Dynamic FIFO Sizing Enabled
     * |        |          |Note:This field is configured using the OTG_DFIFO_DYNAMIC parameter.
     * |[20]    |MultiProcIntrpt|Multi Processor Interrupt Enabled (read only)
     * |        |          |0 = No Multi Processor Interrupt Enabled
     * |        |          |1 = Multi Processor Interrupt Enabled
     * |        |          |Note:This field is configured using the OTG_MULTI_PROC_INTRPT parameter.
     * |[23:22] |NPTxQDepth|Non-periodic Request Queue Depth (read only)
     * |        |          |0 = Queue size 2
     * |        |          |1 = Queue size 4
     * |        |          |2 = Queue size 8
     * |        |          |Others: Reserved
     * |        |          |Note:This field is configured using the OTG_NPERIO_TX_QUEUE_DEPTH parameter.
     * |[25:24] |PTxQDepth |Host Mode Periodic Request Queue Depth (read only)
     * |        |          |0 = Queue Depth 2
     * |        |          |1 = Queue Depth 4
     * |        |          |2 = Queue Depth 8
     * |        |          |3 = Queue Depth 16
     * |        |          |Note:This field is configured using the OTG_PERIO_TX_QUEUE_DEPTH parameter.
     * |[30:26] |TknQDepth |Device Mode IN Token Sequence Learning Queue Depth (read only)
     * |        |          |Range = 0-30
     * |        |          |Note:This field is configured using the OTG_TOKEN_QUEUE_DEPTH parameter.
     * @var HSUSBH_T::GHWCFG3
     * Offset: 0x4C  User Hardware Configuration 3 Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |XferSizeWidth|Width of Transfer Size Counters (read only)
     * |        |          |0 = Width of Transfer Size Counter 11 bits
     * |        |          |1 = Width of Transfer Size Counter 12 bits
     * |        |          |2 = Width of Transfer Size Counter 13 bits
     * |        |          |3 = Width of Transfer Size Counter 14 bits
     * |        |          |4 = Width of Transfer Size Counter 15 bits
     * |        |          |5 = Width of Transfer Size Counter 16 bits
     * |        |          |6 = Width of Transfer Size Counter 17 bits
     * |        |          |7 = Width of Transfer Size Counter 18 bits
     * |        |          |8 = Width of Transfer Size Counter 19 bits
     * |        |          |Others: Reserved
     * |        |          |Note:This field is configured using the OTG_PACKET_COUNT_WIDTH parameter.
     * |[6:4]   |PktSizeWidth|Width of Packet Size Counters (read only)
     * |        |          |3'b000 = Width of Packet Size Counter 4
     * |        |          |3'b001 = Width of Packet Size Counter 5
     * |        |          |3'b010 = Width of Packet Size Counter 6
     * |        |          |3'b011 = Width of Packet Size Counter 7
     * |        |          |3'b100 = Width of Packet Size Counter 8
     * |        |          |3'b101 = Width of Packet Size Counter 9
     * |        |          |3'b110 = Width of Packet Size Counter 10
     * |        |          |Others: Reserved
     * |        |          |Note:This field is configured using the OTG_PACKET_COUNT_WIDTH parameter.
     * |[7]     |OtgEn     |OTG Function Enabled (read only)
     * |        |          |The application uses this bit to indicate the OTG capabilities of the controller .
     * |        |          |0 = Not OTG Capable
     * |        |          |1 = OTG Capable
     * |        |          |Note:This field is configured using the OTG_MODE parameter.
     * |[8]     |I2CIntSel |I2C Selection (read only)
     * |        |          |0 = I2C Interface is not available
     * |        |          |1 = I2C Interface is available
     * |        |          |Note:This field is configured using the OTG_I2C_INTERFACE parameter.
     * |[9]     |VndctlSupt|Vendor Control Interface Support (read only)
     * |        |          |0 = Vendor Control Interface is not available.
     * |        |          |1 = Vendor Control Interface is available.
     * |        |          |Note:This field is configured using the OTG_VENDOR_CTL_INTERFACE parameter.
     * |[10]    |OptFeature|Optional Features Removed (read only)
     * |        |          |Indicates whether the User ID register, GPIO interface ports, and SOF toggle and counter ports were removed for gate count optimization by enabling Remove Optional Features.
     * |        |          |0 = Optional features were not Removed
     * |        |          |1 = Optional Features have been Removed
     * |        |          |Note:This field is configured using the OTG_RM_OPT_FEATURES parameter.
     * |[11]    |RstType   |Reset Style for Clocked always Blocks in RTL (read only)
     * |        |          |0= Asynchronous reset is used in the core
     * |        |          |1 = Synchronous reset is used in the core
     * |        |          |Note:This field is configured using the OTG_SYNC_RESET_TYPE parameter.
     * |[12]    |ADPSupport|This bit indicates whether ADP logic is present within or external to the controller (read only)
     * |        |          |0 = ADP logic is not present along with the controller
     * |        |          |1 = ADP logic is present along with the controller
     * |[13]    |HSICMode  |HSIC mode specified for Mode of Operation (read only)
     * |        |          |Value Range: 0 - 1
     * |        |          |0 = No HSIC capability
     * |        |          |1 = HSIC-capable with shared UTMI PHY interface
     * |[14]    |BCSupport |This bit indicates the controller support for Battery Charger (read only)
     * |        |          |0 = No Battery Charger Support
     * |        |          |1 = Battery Charger support present
     * |[15]    |LPMMode   |LPM mode specified for Mode of Operation (read only)
     * |        |          |Values:
     * |        |          |0 = LPM disabled
     * |        |          |1 = LPM enabled
     * |[31:16] |DfifoDepth|DFIFO Depth (read only)
     * |        |          |This value is in terms of 32-bit words.
     * |        |          |Minimum value is 32
     * |        |          |Maximum value is 32,768
     * |        |          |Note:This field is configured using the OTG_DFIFO_DEPTH parameter
     * |        |          |For more information on EP_LOC_CNT, see the "Endpoint Information Controller (EPINFO_CTL)" section.
     * @var HSUSBH_T::GHWCFG4
     * Offset: 0x50  User Hardware Configuration 4 Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[3:0]   |NumDevPerioEps|Number of Device Mode Periodic IN Endpoints (read only)
     * |        |          |Range: 0-15
     * |        |          |0x0 =Number of Periodic IN EPs is 0
     * |        |          |0x1 =Number of Periodic IN EPs is 1
     * |        |          |0x2 = Number of Periodic IN EPs is 2
     * |        |          |0x3 = Number of Periodic IN EPs is 3
     * |        |          |0x4 = Number of Periodic IN EPs is 4
     * |        |          |0x5 = Number of Periodic IN EPs is 5
     * |        |          |0x6 = Number of Periodic IN EPs is 6
     * |        |          |0x7 = Number of Periodic IN EPs is 7
     * |        |          |0x8 = Number of Periodic IN EPs is 8
     * |        |          |0x9 = Number of Periodic IN EPs is 9
     * |        |          |0xa = Number of Periodic IN EPs is 10
     * |        |          |0xb = Number of Periodic IN EPs is 11
     * |        |          |0xc = Number of Periodic IN EPs is 12
     * |        |          |0xd = Number of Periodic IN EPs is 13
     * |        |          |0xe = Number of Periodic IN EPs is 14
     * |        |          |0xf = Number of Periodic IN EPs is 15
     * |[4]     |PartialPwrDn|Enable Partial Power Down (read only)
     * |        |          |0 = Partial Power Down disabled
     * |        |          |1 = Partial Power Down enabled
     * |[5]     |AhbFreq   |Minimum AHB Frequency Less Than 60 MHz (read only)
     * |        |          |0 = Minimum AHB Frequency More Than 60 MHz
     * |        |          |1 = Minimum AHB Frequency Less Than 60 MHz
     * |[6]     |Hibernation|Enable Hibernation (read only)
     * |        |          |0 = Hibernation feature disabled
     * |        |          |1 = Hibernation feature enabled
     * |[7]     |ExtendedHibernation|Enable Hibernation (read only)
     * |        |          |0 =Extended Hibernation feature not enabled
     * |        |          |1 = Extended Hibernation feature enabled
     * |[9]     |EnhancedLPMSupt1|Enhanced LPM Support1 (read only)
     * |        |          |This bit indicates that the controller supports L1 entry based on FIFO status.
     * |        |          |Accept L1 Request even if Bulk/Interrupt TxFIFO is not empty.
     * |        |          |0 = Reject L1 Request even if Non-Periodic (Bulk/Interrupt) TxFIFO is not empty.
     * |        |          |1 = Accept L1 Request even if Non-Periodic (Bulk/Interrupt) TxFIFO is not empty
     * |[10]    |ServIntFlow|Service Interval Flow (read only)
     * |        |          |This bit indicates that the controller supports Service-Interval based scheduling flow for ISOC IN EPs.
     * |        |          |Values:
     * |        |          |0 = Service Interval Flow not supported
     * |        |          |1 = Service Interval Flow supported
     * |[11]    |ipgisocSupt|Interpacket Gap ISOC OUT Worst-case Support (read only)
     * |        |          |This bit indicates that the controller supports the worst-case scenario of Rx followed by Rx Inter Packet Gap (IPG) (32-bit times) as per the UTMI Specification for any token following an ISOC OUT token
     * |        |          |Without this support, when any token follows an ISOC OUT token with the worst-case IPG, the controller does not detect the followed token
     * |        |          |The worst-case IPG of the controller without this support depends on the AHB and PHY clock frequency.By default IPG Support is enabled.
     * |        |          |0 = Interpacket Gap ISOC OUT Worst-case Support is Disabled
     * |        |          |1 = Interpacket Gap ISOC OUT Worst-case Support is Enabled (Default)
     * |[12]    |ACGSupt   |Active Clock Gating Support (read only)
     * |        |          |This bit indicates that the controller supports the Dynamic (Switching) Power Reduction during periods when there is no USB and AHB Traffic.
     * |        |          |0 = Active Clock Gating is not enabled.
     * |        |          |1 =: Active Clock Gating Enabled.
     * |[13]    |EnhancedLPMSupt|Enhanced LPM Support (read only)
     * |        |          |This bit indicates that the controller supports the following behavior: L1 Entry Behavior based on FIFO Status
     * |        |          |u00B7 TX FIFO
     * |        |          |u00B7 Accept L1 Request even if ISOC IN TX FIFO is not empty.
     * |        |          |u00B7 Reject L1 Request if Non-Periodic TX FIFO is not empty.
     * |        |          |u00B7 Ensure application can flush the TX FIFO while the Controller is in L1.
     * |        |          |u00B7 RX FIFO
     * |        |          |u00B7 Accept L1 Request even if RX FIFO (common to Periodic and Non-Periodic) is not empty.
     * |        |          |u00B7 Accept L1 Request but delay SLEEPM assertion until RX SINK Buffer is empty.
     * |        |          |Prevent L1 Entry if a Control Transfer is in progress on any Control Endpoint
     * |        |          |Ability to Flush TxFIFO even if PHY Clock is gated.
     * |        |          |0 = Enhanced LPM Support is disabled
     * |        |          |1 = Enhanced LPM Support is enabled
     * |[15:14] |PhyDataWidth|UTMI+ PHY/ULPI-to-Internal UTMI+ Wrapper Data Width (read only)
     * |        |          |2'b00 = 8 bits
     * |        |          |2'b01 = 16 bits
     * |        |          |2'b10 = 8/16 bits, software selectable
     * |[19:16] |NumCtlEps |Number of Device Mode Control Endpoints in Addition to Endpoint 0 (read only)
     * |        |          |Range: 0-15
     * |        |          |0x0 = End point 0
     * |        |          |0x1 = End point 1
     * |        |          |0x2 = End point 2
     * |        |          |0x3 = End point 3
     * |        |          |0x4 = End point 4
     * |        |          |0x5 = End point 5
     * |        |          |0x6 = End point 6
     * |        |          |0x7 = End point 7
     * |        |          |0x8 =End point 8
     * |        |          |0x9 = End point 9
     * |        |          |0xa = End point 10
     * |        |          |0xb = End point 11
     * |        |          |0xc = End point 12
     * |        |          |0xd =End point 13
     * |        |          |0xe = End point 14
     * |        |          |0xf = End point 15
     * |[20]    |IddgFltr  |IDDIG Filter Enable (read only)
     * |        |          |0 = Iddig Filter Disabled
     * |        |          |1 = Iddig Filter Enabled
     * |[21]    |VBusValidFltr|VBUS Valid Filter Enabled (read only)
     * |        |          |0 = Vbus Valid Filter Disabled
     * |        |          |1 = Vbus Valid Filter Enabled
     * |[22]    |AValidFltr|a_valid Filter Enabled (read only)
     * |        |          |0 = No filter
     * |        |          |1 = Filter
     * |[23]    |BValidFltr|b_valid Filter Enabled (read only)
     * |        |          |0 = No filter
     * |        |          |1 = Filter
     * |[24]    |SessEndFltr|session_end Filter Enabled (read only)
     * |        |          |0 = No filter
     * |        |          |1 = Filter
     * |[25]    |DedFifoMode|Enable Dedicated Transmit FIFO for device IN Endpoints (read only)
     * |        |          |0 = Dedicated Transmit FIFO Operation not enabled
     * |        |          |1 = Dedicated Transmit FIFO Operation enabled
     * |[29:26] |INEps     |Number of Device Mode IN Endpoints Including Control Endpoints (read only)
     * |        |          |0x0 = 1 IN Endpoint
     * |        |          |0x1 = 2 IN Endpoints
     * |        |          |0x2 = 3 IN Endpoints
     * |        |          |0x3 =4 IN Endpoints
     * |        |          |0x4 = 5 IN Endpoints
     * |        |          |0x5=6 IN Endpoints
     * |        |          |0x6 = 7 IN Endpoints
     * |        |          |0x7 = 8 IN Endpoints
     * |        |          |0x8 = 9 IN Endpoints
     * |        |          |0x9 =10 IN Endpoints
     * |        |          |0xa = 11 IN Endpoints
     * |        |          |0xb = 12 IN Endpoints
     * |        |          |0xc = 13 IN Endpoints
     * |        |          |0xd = 14 IN Endpoints
     * |        |          |0xe = 15 IN Endpoints
     * |        |          |0xf = 16 IN Endpoints
     * |[30]    |DescDMAEnabled|Scatter/Gather DMA configuration (read only)
     * |        |          |0 = Non-Scatter/Gather DMA configuration
     * |        |          |1 = Scatter/Gather DMA configuration
     * |[31]    |DescDMA   |Scatter/Gather DMA configuration (read only)
     * |        |          |0 = Non Dynamic configuration
     * |        |          |1 = Dynamic configuration
     * |        |          |Note:This field is configured using the OTG_EN_DESC_DMA parameter.
     * @var HSUSBH_T::HPTXFSIZ
     * Offset: 0x100  Host Periodic Transmit FIFO Size Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[12:0]  |PTxFStAddr|Host Periodic TxFIFO Start Address
     * |        |          |The power-on reset value of this register is the sum of the Largest Rx Data FIFO Depth and Largest Non-periodic Tx Data FIFO Depth.
     * |        |          |The application can write a new value in this field
     * |        |          |Programmed values must not exceed the power-on value.
     * |[27:16] |PTxFSize  |Host Periodic TxFIFO Depth
     * |        |          |This value is in terms of 32-bit words.
     * |        |          |The application can write a new value in this field
     * |        |          |Programmed values must not exceed the power-on value.
     * @var HSUSBH_T::HCFG
     * Offset: 0x400  Host Configuration Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[1:0]   |FSLSPclkSel|FS/LS PHY Clock Select
     * |        |          |When the core is in FS Host mode
     * |        |          |2'b00 = PHY clock is running at 30/60 MHz
     * |        |          |2'b01 = PHY clock is running at 48 MHz
     * |        |          |Others: Reserved
     * |        |          |When the core is in LS Host mode
     * |        |          |2'b00 = PHY clock is running at 30/60 MHz
     * |        |          |When the UTMI+/ULPI PHY Low Power mode is not selected, use 30/60 MHz.
     * |        |          |2'b01 = PHY clock is running at 48 MHz
     * |        |          |When the UTMI+ PHY Low Power mode is selected, use 48 MHz If the PHY supplies a 48 MHz clock during LS mode.
     * |        |          |2'b10 = PHY clock is running at 6 MHz
     * |        |          |In USB 1.1 FS mode, use 6 MHz when the UTMI+ PHY Low Power mode is selected and the PHY supplies a 6 MHz clock during LS mode
     * |        |          |If you select a 6 MHz clock during LS mode, you must do a soft reset.
     * |        |          |2'b11 = Reserved
     * |        |          |Note:
     * |        |          |When Core in FS mode, the internal and external clocks have the same frequency.
     * |        |          |When Core in LS mode,
     * |        |          |If FSLSPclkSel = 2'b00: Internal and external clocks have the same frequency.
     * |        |          |If FSLSPclkSel = 2'b10: Internal clock is the divided by eight version of external 48 MHz clock.
     * |[2]     |FSLSSupp  |FS- and LS-Only Support
     * |        |          |The application uses this bit to control the core's enumeration speed
     * |        |          |Using this bit, the application can make the core enumerate as a FS host, even If the connected device supports HS traffic
     * |        |          |Do not make changes to this field after initial programming.
     * |        |          |0 = HS/FS/LS, based on the maximum speed supported by the connected device
     * |        |          |1 = FS/LS-only, even If the connected device can support HS
     * |[7]     |Ena32kHzS |Enable 32 kHz Suspend mode
     * |        |          |This bit can be set only in FS PHY interface is selected
     * |        |          |Else, this bit needs to be set to zero
     * |        |          |When FS PHY interface is chosen and this bit is set, the core expects that the PHY clock during Suspend is switched from 48 MHz to 32 kHz.
     * |        |          |0 = 32 kHz Suspend mode disabled
     * |        |          |1 = 32 kHz Suspend mode enabled
     * |[15:8]  |ResValid  |Resume Validation Period
     * |        |          |This field is effective only when HCFG.Ena32 kHzS is set
     * |        |          |It controls the resume period when the core resumes from suspend
     * |        |          |The core counts for 'ResValid' number of clock cycles to detect a valid resume when this is set.
     * |[31]    |ModeChTimEn|Mode Change Ready Timer Enable
     * |        |          |This bit is used to enable/disable the Host core to wait 200 PHY clock cycles at the end of Resume to change the opmode signal to the PHY to 00 after Suspend or LPM.
     * |        |          |0 = The Host core waits for either 200 PHY clock cycles or a linestate of SE0 at the end of resume to the change the opmode from 2'b10 to 2'b00
     * |        |          |1 = The Host core waits only for a linestate of SE0 at the end of resume to change the opmode from 2'b10 to 2'b00.
     * @var HSUSBH_T::HFIR
     * Offset: 0x404  Host Frame Interval Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |FrInt     |Frame Interval
     * |        |          |The value that the application programs to this field specifies the interval between two consecutive SOFs (FS) or micro- SOFs (HS) or Keep-Alive tokens (HS)
     * |        |          |This field contains the number of PHY clocks that constitute the required frame interval
     * |        |          |The Default value set in this field is for FS operation when the PHY clock frequency is 60 MHz
     * |        |          |The application can write a value to this register only after the Port Enable bit of the Host Port Control and Status register (HPRT.PrtEnaPort) has been Set
     * |        |          |If no value is programmed, the core calculates the value based on the PHY clock specified in the FS/LS PHY Clock Select field of the Host Configuration register (HCFG.FSLSPclkSel)
     * |        |          |Do not change the value of this field after the initial configuration.
     * |        |          |125 us * (PHY clock frequency for HS)
     * |        |          |1 ms * (PHY clock frequency for FS/LS)
     * |[16]    |HFIRRldCtrl|Reload Control
     * |        |          |This bit allows dynamic reloading of the HFIR register during run time.
     * |        |          |0 = The HFIR cannot be reloaded dynamically
     * |        |          |1 = the HFIR can be dynamically reloaded during runtime.
     * |        |          |This bit needs to be programmed during initial configuration and its value must not be changed during runtime.
     * @var HSUSBH_T::HFNUM
     * Offset: 0x408  Host Frame Number/Frame Time Remaining Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |FrNum     |Frame Number (read only)
     * |        |          |This field increments when a new SOF is transmitted on the USB, and is reset to 0 when it reaches 16'h3FFF.
     * |        |          |0 = No SOF is transmitted
     * |        |          |1 = SOF is transmitted
     * |[31:16] |FrRem     |Frame Time Remaining (read only)
     * |        |          |Indicates the amount of time remaining in the current microframe (HS) or Frame (FS/LS), in terms of PHY clocks
     * |        |          |This field decrements on each PHY clock
     * |        |          |When it reaches zero, this field is reloaded with the value in the Frame Interval register and a new SOF is transmitted on the USB.
     * @var HSUSBH_T::HPTXSTS
     * Offset: 0x410  Host Periodic Transmit FIFO/Queue Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |PTxFSpcAvail|Periodic Transmit Data FIFO Space Available (read only)
     * |        |          |Indicates the number of free locations available to be written to in the Periodic TxFIFO.
     * |        |          |Values are in terms of 32-bit words
     * |        |          |16'h0 = Periodic TxFIFO is full
     * |        |          |16'h1 = 1 word available
     * |        |          |16'h2 = 2 words available
     * |        |          |16'hn = n words available (where 0 n 32,768)
     * |        |          |16'h8000 = 32,768 words
     * |        |          |Others : Reserved
     * |[22:16] |PTxQSpcAvail|Periodic Transmit Request Queue Space Available (read only)
     * |        |          |Indicates the number of free locations available to be written in the Periodic Transmit Request Queue
     * |        |          |This queue holds both IN and OUT requests.
     * |        |          |0x0 = Periodic Transmit Request Queue is full
     * |        |          |0x1 = 1 location available
     * |        |          |0x2 = 2 locations available
     * |        |          |0x3 = 3 locations available
     * |        |          |0x4 = 4 locations available
     * |        |          |0x5 = 5 locations available
     * |        |          |0x6 =6 locations available
     * |        |          |0x7 = 7 locations available
     * |        |          |0x8 =8 locations available
     * |        |          |0x9 = 9 locations available
     * |        |          |0xa = 10 locations available
     * |        |          |0xb = 11 locations available
     * |        |          |0xc = 12 locations available
     * |        |          |0xd =13 locations available
     * |        |          |0xe = 14 locations available
     * |        |          |0xf = 15 locations available
     * |[31:23] |PTxQTop   |Top of the Periodic Transmit Request Queue (read only)
     * |        |          |This indicates the Entry in the Periodic Tx Request Queue that is currently being processed by the MAC.
     * |        |          |This register is used for debugging.
     * |        |          |Bit [31]: Odd/Even (micro)Frame
     * |        |          |1'b0 = send in even (micro)Frame
     * |        |          |1'b1 = send in odd (micro)Frame
     * |        |          |Bits [30:27]: Channel/endpoint number
     * |        |          |Bits [26:25]: Type
     * |        |          |2'b00 = IN/OUT
     * |        |          |2'b01 = Zero-length packet
     * |        |          |2'b10 = CSPLIT
     * |        |          |2'b11 = Disable channel command
     * |        |          |Bit [24]: Last Periodic Entry for the selected periodic channel/endpoint
     * |        |          |Bit [23]: Terminate (last Entry for the selected channel/endpoint)
     * @var HSUSBH_T::HAINT
     * Offset: 0x414  Host All Channels Interrupt Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |HAINT     |Channel Interrupt for channel number (read only)
     * |        |          |0 = Not active
     * |        |          |1 = Host Channel Interrupt
     * @var HSUSBH_T::HAINTMSK
     * Offset: 0x418  Host All Channels Interrupt Mask Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[15:0]  |HAINTMsk  |Channel Interrupt Mask One bit per channel: Bit 0 for channel 0, bit 15 for channel 15
     * |        |          |0 = Mask Channel interrupt
     * |        |          |1 = UnMask Channel interrupt
     * @var HSUSBH_T::HPRT
     * Offset: 0x440  Host Port Control and Status Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |PrtConnSts|Port Connect Status (read only)
     * |        |          |0: No device is attached to the port.
     * |        |          |1: A device is attached to the port.
     * |[1]     |PrtConnDet|Port Connect Detected
     * |        |          |The core sets this bit when a device connection is detected to trigger an interrupt to the application using the Host Port Interrupt bit of the Core Interrupt register (GINTSTS.PrtInt).This bit can be set only by the core and the application must write 1 to clear it.The application must write a 1 to this bit to clear the interrupt.
     * |        |          |0 = Device connection detected
     * |        |          |1 = No device connection detected
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[2]     |PrtEna    |Port Enable
     * |        |          |A port is enabled only by the core after a reset sequence, and is disabled by an overcurrent condition, a disconnect condition, or by the application clearing this bit
     * |        |          |The application cannot Set this bit by a register write
     * |        |          |It can only clear it to disable the port by writing 1
     * |        |          |This bit does not trigger any interrupt to the application.
     * |        |          |0 = Port disabled
     * |        |          |1 = Port enabled
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[3]     |PrtEnChng |Port Enable/Disable Change
     * |        |          |The core sets this bit when the status of the Port Enable bit [2] of this register changes.This bit can be set only by the core and the application must write 1 to clear it.
     * |        |          |0 = Port Enable bit 2 has not changed
     * |        |          |1 = Port Enable bit 2 changed
     * |        |          |Note: This bit is cleared by writing 1 to it.
     * |[4]     |PrtOvrCurrAct|Port Overcurrent Active
     * |        |          |Indicates the overcurrent condition of the port.
     * |        |          |0 = No overcurrent condition
     * |        |          |1 = Overcurrent condition
     * |[5]     |PrtOvrCurrChng|Port Overcurrent Change
     * |        |          |The core sets this bit when the status of the Port Overcurrent Active bit (bit 4) in this register changes.This bit can be set only by the core and the application must write 1 to clear it
     * |        |          |0 = Status of port overcurrent status is not changed
     * |        |          |1 = Status of port overcurrent changed
     * |[6]     |PrtRes    |Port Resume
     * |        |          |The application sets this bit to drive resume signaling on the port
     * |        |          |The core continues to drive the resume signal until the application clears this bit.
     * |        |          |If the core detects a USB remote wakeup sequence, as indicated by the Port Resume/Remote Wakeup Detected Interrupt bit of the Core Interrupt register (GINTSTS.WkUpInt), the core starts driving resume signaling without application intervention and clears this bit when it detects a disconnect condition
     * |        |          |The read value of this bit indicates whether the core is currently driving resume signaling.
     * |        |          |0 = No resume driven
     * |        |          |1 = Resume driven
     * |        |          |When LPM is enabled, In L1 state the behavior of this bit is as follows: The application sets this bit to drive resume signaling on the port
     * |        |          |The core continues to drive the resume signal until a pre-determined time specified in GLPMCFG.HIRD_Thres[3:0] field
     * |        |          |If the core detects a USB remote wakeup sequence, as indicated by the Port L1Resume/Remote L1Wakeup Detected Interrupt bit of the Core Interrupt register (GINTSTS.L1WkUpInt), the core starts driving resume signaling without application intervention and clears this bit at the end of resume.This bit can be set by both core or application and also cleared by core or application
     * |        |          |This bit is cleared by the core even if there is no device connected to the Host.
     * |[7]     |PrtSusp   |Port Suspend
     * |        |          |The application sets this bit to put this port in Suspend mode
     * |        |          |The core only stops sending SOFs when this is Set
     * |        |          |To stop the PHY clock, the application must Set the Port Clock Stop bit, which asserts the suspend input pin of the PHY.
     * |        |          |The read value of this bit reflects the current suspend status of the port
     * |        |          |This bit is cleared by the core after a remote wakeup signal is detected or the application sets the Port Reset bit or Port Resume bit in this register or the Resume/Remote Wakeup Detected Interrupt bit or Disconnect Detected Interrupt bit in the Core Interrupt register (GINTSTS.WkUpInt or GINTSTS.DisconnInt, respectively).This bit is cleared by the core even if there is no device connected to the Host.
     * |        |          |0 = Port not in Suspend mode
     * |        |          |1 = Port in Suspend mode
     * |[8]     |PrtRst    |Port Reset
     * |        |          |When the application sets this bit, a reset sequence is started on this port
     * |        |          |The application must time the reset period and clear this bit after the reset sequence is complete.
     * |        |          |0 = Port not in reset
     * |        |          |1 = Port in reset
     * |        |          |The application must leave this bit set for at least a minimum duration mentioned below to start a reset on the port
     * |        |          |The application can leave it set for another 10 ms in addition to the required minimum duration, before clearing the bit, even though there is no maximum limit Set by the USB standard.This bit is cleared by the core even if there is no device connected to the Host.
     * |        |          |High speed: 50 ms
     * |        |          |Full speed/Low speed: 10 ms
     * |[11:10] |PrtLnSts  |Port Line Status (read only)
     * |        |          |Indicates the current logic level USB data lines
     * |        |          |Bit [10]: Logic level of D+
     * |        |          |Bit [11]: Logic level of D-
     * |        |          |1 = Logic level of D+
     * |        |          |2 = Logic level of D-
     * |[12]    |PrtPwr    |Port Power
     * |        |          |The application uses this field to control power to this port (write 1'b1 to set to 1'b1 and write 1'b0 to set to 1'b0), and the core can clear this bit on an overcurrent condition.
     * |        |          |0 = Power off
     * |        |          |1 = Power on
     * |        |          |Note:This bit is interface independent
     * |        |          |The application needs to program this bit for all interfaces as described in the host programming flow in the Programming Guide.
     * |[16:13] |PrtTstCtl |Port Test Control
     * |        |          |The application writes a nonzero value to this field to put the port into a Test mode, and the corresponding pattern is signaled on the port.
     * |        |          |4'b0000 = Test mode disabled
     * |        |          |4'b0001 = Test_J mode
     * |        |          |4'b0010 = Test_K mode
     * |        |          |4'b0011 = Test_SE0_NAK mode
     * |        |          |4'b0100 = Test_Packet mode
     * |        |          |4'b0101 = Test_Force_Enable
     * |        |          |Others: Reserved
     * |        |          |To move the DWC_otg controller to test mode, you must set this field
     * |        |          |Complete the following steps to move the DWC_otg core to test mode:
     * |        |          |1. Power on the core.
     * |        |          |2. Load the DWC_otg driver.
     * |        |          |3. Connect an HS device and enumerate to HS mode.
     * |        |          |4. Access the HPRT register to send test packets.
     * |        |          |5
     * |        |          |Remove the device and connect to fixture (OPT) port
     * |        |          |The DWC_otg host core continues sending out test packets.
     * |        |          |6. Test the eye diagram.
     * |[18:17] |PrtSpd    |Port Speed (read only)
     * |        |          |Indicates the speed of the device attached to this port.
     * |        |          |2'b00 = High speed
     * |        |          |2'b01 = Full speed
     * |        |          |2'b10 = Low speed
     * |        |          |2'b11 = Reserved
     * @var HSUSBH_T::PCGCCTL
     * Offset: 0xE00  Power and Clock Gating Control Register
     * ---------------------------------------------------------------------------------------------------
     * |Bits    |Field     |Descriptions
     * | :----: | :----:   | :---- |
     * |[0]     |StopPclk  |Stop Pclk
     * |        |          |The application sets this bit to stop the PHY clock (phy_clk) when the USB is suspended, the session is not valid, or the device is disconnected.
     * |        |          |The application clears this bit when the USB is resumed or a new session starts.
     * |        |          |0 = Disable Stop Pclk
     * |        |          |1 = Enable Stop Pclk
     * |[3]     |RstPdwnModule|Reset Power-Down Modules
     * |        |          |This bit is valid only in Partial Power-Down mode.
     * |        |          |The application sets this bit when the power is turned off.
     * |        |          |The application clears this bit after the power is turned on and the PHY clock is up.
     * |        |          |0 = Power is turned on
     * |        |          |1 = Power is turned off
     * |        |          |Note: The R/W of all core registers are possible only when this bit is set to 1b0.
     * |[6]     |PhySleep  |PHY In Sleep (read only)
     * |        |          |Indicates that the PHY is in Sleep State.
     * |        |          |0 = Phy not in Sleep state
     * |        |          |1 = Phy in Sleep state
     * |[7]     |L1Suspended|L1 Deep Sleep (read only)
     * |        |          |Indicates that the PHY is in deep sleep when in L1 state.
     * |        |          |0 = Non Deep Sleep
     * |        |          |1 = Deep Sleep
     */
    __IO uint32_t GOTGCTL;               /*!< [0x0000] Control and Status Register                                      */
    __IO uint32_t GOTGINT;               /*!< [0x0004] Interrupt Register                                               */
    __IO uint32_t GAHBCFG;               /*!< [0x0008] AHB Configuration Register                                       */
    __IO uint32_t GUSBCFG;               /*!< [0x000c] USB Configuration Register                                       */
    __IO uint32_t GRSTCTL;               /*!< [0x0010] Reset Register                                                   */
    __IO uint32_t GINTSTS;               /*!< [0x0014] Interrupt STATUS Register                                        */
    __IO uint32_t GINTMSK;               /*!< [0x0018] Interrupt Mask Register                                          */
    __I  uint32_t GRXSTSR;               /*!< [0x001c] Receive Status Debug Read Register                               */
    __I  uint32_t GRXSTSP;               /*!< [0x0020] Receive Status Read/Pop Register                                 */
    __IO uint32_t GRXFSIZ;               /*!< [0x0024] Receive FIFO Size Register                                       */
    __IO uint32_t GNPTXFSIZ;             /*!< [0x0028] Non-periodic Transmit FIFO Size Register                         */
    __I  uint32_t GNPTXSTS;              /*!< [0x002c] Non-periodic Transmit FIFO/Queue Status Register                 */
    __I  uint32_t RESERVE0[2];
    __IO uint32_t GGPIO;                 /*!< [0x0038] General Purpose Input/Output Register                            */
    __IO uint32_t GUID;                  /*!< [0x003c] User ID Register                                                 */
    __I  uint32_t GSNPSID;               /*!< [0x0040] Synopsys ID Register                                             */
    __I  uint32_t GHWCFG1;               /*!< [0x0044] User Hardware Configuration 1 Register                           */
    __I  uint32_t GHWCFG2;               /*!< [0x0048] User Hardware Configuration 2 Register                           */
    __I  uint32_t GHWCFG3;               /*!< [0x004c] User Hardware Configuration 3 Register                           */
    __I  uint32_t GHWCFG4;               /*!< [0x0050] User Hardware Configuration 4 Register                           */
    __I  uint32_t RESERVE1[43];
    __IO uint32_t HPTXFSIZ;              /*!< [0x0100] Host Periodic Transmit FIFO Size Register                        */
    __I  uint32_t RESERVE2[191];
    __IO uint32_t HCFG;                  /*!< [0x0400] Host Configuration Register                                      */
    __IO uint32_t HFIR;                  /*!< [0x0404] Host Frame Interval Register                                     */
    __I  uint32_t HFNUM;                 /*!< [0x0408] Host Frame Number/Frame Time Remaining Register                  */
    __I  uint32_t RESERVE3[1];
    __I  uint32_t HPTXSTS;               /*!< [0x0410] Host Periodic Transmit FIFO/Queue Status Register                */
    __I  uint32_t HAINT;                 /*!< [0x0414] Host All Channels Interrupt Register                             */
    __IO uint32_t HAINTMSK;              /*!< [0x0418] Host All Channels Interrupt Mask Register                        */
    __I  uint32_t RESERVE4[9];
    __IO uint32_t HPRT;                  /*!< [0x0440] Host Port Control and Status Register                            */
    __I  uint32_t RESERVE5[47];

    HSUSBH_CH_T CH[16];

    __I  uint32_t RESERVE7[448];
    __IO uint32_t PCGCCTL;               /*!< [0x0e00] Power and Clock Gating Control Register                          */

} HSUSBH_T;

/**
    @addtogroup HSUSBH_CONST HSUSBH Bit Field Definition
    Constant Definitions for HSUSBH Controller
@{ */

#define HSUSBH_GOTGCTL_VbvalidOvEn_Pos   (2)                                               /*!< HSUSBH_T::GOTGCTL: VbvalidOvEn Position*/
#define HSUSBH_GOTGCTL_VbvalidOvEn_Msk   (0x1ul << HSUSBH_GOTGCTL_VbvalidOvEn_Pos)         /*!< HSUSBH_T::GOTGCTL: VbvalidOvEn Mask    */

#define HSUSBH_GOTGCTL_VbvalidOvVal_Pos  (3)                                               /*!< HSUSBH_T::GOTGCTL: VbvalidOvVal Position*/
#define HSUSBH_GOTGCTL_VbvalidOvVal_Msk  (0x1ul << HSUSBH_GOTGCTL_VbvalidOvVal_Pos)        /*!< HSUSBH_T::GOTGCTL: VbvalidOvVal Mask   */

#define HSUSBH_GOTGCTL_AvalidOvEn_Pos    (4)                                               /*!< HSUSBH_T::GOTGCTL: AvalidOvEn Position */
#define HSUSBH_GOTGCTL_AvalidOvEn_Msk    (0x1ul << HSUSBH_GOTGCTL_AvalidOvEn_Pos)          /*!< HSUSBH_T::GOTGCTL: AvalidOvEn Mask     */

#define HSUSBH_GOTGCTL_AvalidOvVal_Pos   (5)                                               /*!< HSUSBH_T::GOTGCTL: AvalidOvVal Position*/
#define HSUSBH_GOTGCTL_AvalidOvVal_Msk   (0x1ul << HSUSBH_GOTGCTL_AvalidOvVal_Pos)         /*!< HSUSBH_T::GOTGCTL: AvalidOvVal Mask    */

#define HSUSBH_GOTGCTL_ConIDSts_Pos      (16)                                              /*!< HSUSBH_T::GOTGCTL: ConIDSts Position   */
#define HSUSBH_GOTGCTL_ConIDSts_Msk      (0x1ul << HSUSBH_GOTGCTL_ConIDSts_Pos)            /*!< HSUSBH_T::GOTGCTL: ConIDSts Mask       */

#define HSUSBH_GOTGCTL_DbncTime_Pos      (17)                                              /*!< HSUSBH_T::GOTGCTL: DbncTime Position   */
#define HSUSBH_GOTGCTL_DbncTime_Msk      (0x1ul << HSUSBH_GOTGCTL_DbncTime_Pos)            /*!< HSUSBH_T::GOTGCTL: DbncTime Mask       */

#define HSUSBH_GOTGCTL_ASesVld_Pos       (18)                                              /*!< HSUSBH_T::GOTGCTL: ASesVld Position    */
#define HSUSBH_GOTGCTL_ASesVld_Msk       (0x1ul << HSUSBH_GOTGCTL_ASesVld_Pos)             /*!< HSUSBH_T::GOTGCTL: ASesVld Mask        */

#define HSUSBH_GOTGCTL_OTGVer_Pos        (20)                                              /*!< HSUSBH_T::GOTGCTL: OTGVer Position     */
#define HSUSBH_GOTGCTL_OTGVer_Msk        (0x1ul << HSUSBH_GOTGCTL_OTGVer_Pos)              /*!< HSUSBH_T::GOTGCTL: OTGVer Mask         */

#define HSUSBH_GOTGCTL_CurMod_Pos        (21)                                              /*!< HSUSBH_T::GOTGCTL: CurMod Position     */
#define HSUSBH_GOTGCTL_CurMod_Msk        (0x1ul << HSUSBH_GOTGCTL_CurMod_Pos)              /*!< HSUSBH_T::GOTGCTL: CurMod Mask         */

#define HSUSBH_GOTGINT_SesEndDet_Pos     (2)                                               /*!< HSUSBH_T::GOTGINT: SesEndDet Position  */
#define HSUSBH_GOTGINT_SesEndDet_Msk     (0x1ul << HSUSBH_GOTGINT_SesEndDet_Pos)           /*!< HSUSBH_T::GOTGINT: SesEndDet Mask      */

#define HSUSBH_GOTGINT_SesReqSucStsChng_Pos (8)                                            /*!< HSUSBH_T::GOTGINT: SesReqSucStsChng Position*/
#define HSUSBH_GOTGINT_SesReqSucStsChng_Msk (0x1ul << HSUSBH_GOTGINT_SesReqSucStsChng_Pos) /*!< HSUSBH_T::GOTGINT: SesReqSucStsChng Mask*/

#define HSUSBH_GOTGINT_HstNegSucStsChng_Pos (9)                                            /*!< HSUSBH_T::GOTGINT: HstNegSucStsChng Position*/
#define HSUSBH_GOTGINT_HstNegSucStsChng_Msk (0x1ul << HSUSBH_GOTGINT_HstNegSucStsChng_Pos) /*!< HSUSBH_T::GOTGINT: HstNegSucStsChng Mask*/

#define HSUSBH_GOTGINT_HstNegDet_Pos     (17)                                              /*!< HSUSBH_T::GOTGINT: HstNegDet Position  */
#define HSUSBH_GOTGINT_HstNegDet_Msk     (0x1ul << HSUSBH_GOTGINT_HstNegDet_Pos)           /*!< HSUSBH_T::GOTGINT: HstNegDet Mask      */

#define HSUSBH_GOTGINT_ADevTOUTChg_Pos   (18)                                              /*!< HSUSBH_T::GOTGINT: ADevTOUTChg Position*/
#define HSUSBH_GOTGINT_ADevTOUTChg_Msk   (0x1ul << HSUSBH_GOTGINT_ADevTOUTChg_Pos)         /*!< HSUSBH_T::GOTGINT: ADevTOUTChg Mask    */

#define HSUSBH_GOTGINT_DbnceDone_Pos     (19)                                              /*!< HSUSBH_T::GOTGINT: DbnceDone Position  */
#define HSUSBH_GOTGINT_DbnceDone_Msk     (0x1ul << HSUSBH_GOTGINT_DbnceDone_Pos)           /*!< HSUSBH_T::GOTGINT: DbnceDone Mask      */

#define HSUSBH_GAHBCFG_GlblIntrMsk_Pos   (0)                                               /*!< HSUSBH_T::GAHBCFG: GlblIntrMsk Position*/
#define HSUSBH_GAHBCFG_GlblIntrMsk_Msk   (0x1ul << HSUSBH_GAHBCFG_GlblIntrMsk_Pos)         /*!< HSUSBH_T::GAHBCFG: GlblIntrMsk Mask    */

#define HSUSBH_GAHBCFG_HBstLen_Pos       (1)                                               /*!< HSUSBH_T::GAHBCFG: HBstLen Position    */
#define HSUSBH_GAHBCFG_HBstLen_Msk       (0xful << HSUSBH_GAHBCFG_HBstLen_Pos)             /*!< HSUSBH_T::GAHBCFG: HBstLen Mask        */

#define HSUSBH_GAHBCFG_DMAEn_Pos         (5)                                               /*!< HSUSBH_T::GAHBCFG: DMAEn Position      */
#define HSUSBH_GAHBCFG_DMAEn_Msk         (0x1ul << HSUSBH_GAHBCFG_DMAEn_Pos)               /*!< HSUSBH_T::GAHBCFG: DMAEn Mask          */

#define HSUSBH_GAHBCFG_NPTxFEmpLvl_Pos   (7)                                               /*!< HSUSBH_T::GAHBCFG: NPTxFEmpLvl Position*/
#define HSUSBH_GAHBCFG_NPTxFEmpLvl_Msk   (0x1ul << HSUSBH_GAHBCFG_NPTxFEmpLvl_Pos)         /*!< HSUSBH_T::GAHBCFG: NPTxFEmpLvl Mask    */

#define HSUSBH_GAHBCFG_PTxFEmpLvl_Pos    (8)                                               /*!< HSUSBH_T::GAHBCFG: PTxFEmpLvl Position */
#define HSUSBH_GAHBCFG_PTxFEmpLvl_Msk    (0x1ul << HSUSBH_GAHBCFG_PTxFEmpLvl_Pos)          /*!< HSUSBH_T::GAHBCFG: PTxFEmpLvl Mask     */

#define HSUSBH_GAHBCFG_RemMemSupp_Pos    (21)                                              /*!< HSUSBH_T::GAHBCFG: RemMemSupp Position */
#define HSUSBH_GAHBCFG_RemMemSupp_Msk    (0x1ul << HSUSBH_GAHBCFG_RemMemSupp_Pos)          /*!< HSUSBH_T::GAHBCFG: RemMemSupp Mask     */

#define HSUSBH_GAHBCFG_NotiAllDmaWrit_Pos (22)                                             /*!< HSUSBH_T::GAHBCFG: NotiAllDmaWrit Position*/
#define HSUSBH_GAHBCFG_NotiAllDmaWrit_Msk (0x1ul << HSUSBH_GAHBCFG_NotiAllDmaWrit_Pos)     /*!< HSUSBH_T::GAHBCFG: NotiAllDmaWrit Mask */

#define HSUSBH_GAHBCFG_AHBSingle_Pos     (23)                                              /*!< HSUSBH_T::GAHBCFG: AHBSingle Position  */
#define HSUSBH_GAHBCFG_AHBSingle_Msk     (0x1ul << HSUSBH_GAHBCFG_AHBSingle_Pos)           /*!< HSUSBH_T::GAHBCFG: AHBSingle Mask      */

#define HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_BYTE_Pos (25)                                    /*!< HSUSBH_T::GAHBCFG: LOA_EOP_CHECK_CLKS_BYTE Position*/
#define HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_BYTE_Msk (0x3ul << HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_BYTE_Pos) /*!< HSUSBH_T::GAHBCFG: LOA_EOP_CHECK_CLKS_BYTE Mask*/

#define HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_WORD_Pos (27)                                    /*!< HSUSBH_T::GAHBCFG: LOA_EOP_CHECK_CLKS_WORD Position*/
#define HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_WORD_Msk (0x3ul << HSUSBH_GAHBCFG_LOA_EOP_CHECK_CLKS_WORD_Pos) /*!< HSUSBH_T::GAHBCFG: LOA_EOP_CHECK_CLKS_WORD Mask*/

#define HSUSBH_GUSBCFG_TOutCal_Pos       (0)                                               /*!< HSUSBH_T::GUSBCFG: TOutCal Position    */
#define HSUSBH_GUSBCFG_TOutCal_Msk       (0x7ul << HSUSBH_GUSBCFG_TOutCal_Pos)             /*!< HSUSBH_T::GUSBCFG: TOutCal Mask        */

#define HSUSBH_GUSBCFG_PHYIf_Pos         (3)                                               /*!< HSUSBH_T::GUSBCFG: PHYIf Position      */
#define HSUSBH_GUSBCFG_PHYIf_Msk         (0x1ul << HSUSBH_GUSBCFG_PHYIf_Pos)               /*!< HSUSBH_T::GUSBCFG: PHYIf Mask          */

#define HSUSBH_GUSBCFG_ULPI_UTMI_Sel_Pos (4)                                               /*!< HSUSBH_T::GUSBCFG: ULPI_UTMI_Sel Position*/
#define HSUSBH_GUSBCFG_ULPI_UTMI_Sel_Msk (0x1ul << HSUSBH_GUSBCFG_ULPI_UTMI_Sel_Pos)       /*!< HSUSBH_T::GUSBCFG: ULPI_UTMI_Sel Mask  */

#define HSUSBH_GUSBCFG_FSIntf_Pos        (5)                                               /*!< HSUSBH_T::GUSBCFG: FSIntf Position     */
#define HSUSBH_GUSBCFG_FSIntf_Msk        (0x1ul << HSUSBH_GUSBCFG_FSIntf_Pos)              /*!< HSUSBH_T::GUSBCFG: FSIntf Mask         */

#define HSUSBH_GUSBCFG_PHYSel_Pos        (6)                                               /*!< HSUSBH_T::GUSBCFG: PHYSel Position     */
#define HSUSBH_GUSBCFG_PHYSel_Msk        (0x1ul << HSUSBH_GUSBCFG_PHYSel_Pos)              /*!< HSUSBH_T::GUSBCFG: PHYSel Mask         */

#define HSUSBH_GUSBCFG_PhyLPwrClkSel_Pos (15)                                              /*!< HSUSBH_T::GUSBCFG: PhyLPwrClkSel Position*/
#define HSUSBH_GUSBCFG_PhyLPwrClkSel_Msk (0x1ul << HSUSBH_GUSBCFG_PhyLPwrClkSel_Pos)       /*!< HSUSBH_T::GUSBCFG: PhyLPwrClkSel Mask  */

#define HSUSBH_GUSBCFG_IC_USBCap_Pos     (26)                                              /*!< HSUSBH_T::GUSBCFG: IC_USBCap Position  */
#define HSUSBH_GUSBCFG_IC_USBCap_Msk     (0x1ul << HSUSBH_GUSBCFG_IC_USBCap_Pos)           /*!< HSUSBH_T::GUSBCFG: IC_USBCap Mask      */

#define HSUSBH_GUSBCFG_CorruptTxPkt_Pos  (31)                                              /*!< HSUSBH_T::GUSBCFG: CorruptTxPkt Position*/
#define HSUSBH_GUSBCFG_CorruptTxPkt_Msk  (0x1ul << HSUSBH_GUSBCFG_CorruptTxPkt_Pos)        /*!< HSUSBH_T::GUSBCFG: CorruptTxPkt Mask   */

#define HSUSBH_GRSTCTL_CSftRst_Pos       (0)                                               /*!< HSUSBH_T::GRSTCTL: CSftRst Position    */
#define HSUSBH_GRSTCTL_CSftRst_Msk       (0x1ul << HSUSBH_GRSTCTL_CSftRst_Pos)             /*!< HSUSBH_T::GRSTCTL: CSftRst Mask        */

#define HSUSBH_GRSTCTL_PIUFSSftRst_Pos   (1)                                               /*!< HSUSBH_T::GRSTCTL: PIUFSSftRst Position*/
#define HSUSBH_GRSTCTL_PIUFSSftRst_Msk   (0x1ul << HSUSBH_GRSTCTL_PIUFSSftRst_Pos)         /*!< HSUSBH_T::GRSTCTL: PIUFSSftRst Mask    */

#define HSUSBH_GRSTCTL_FrmCntrRst_Pos    (2)                                               /*!< HSUSBH_T::GRSTCTL: FrmCntrRst Position */
#define HSUSBH_GRSTCTL_FrmCntrRst_Msk    (0x1ul << HSUSBH_GRSTCTL_FrmCntrRst_Pos)          /*!< HSUSBH_T::GRSTCTL: FrmCntrRst Mask     */

#define HSUSBH_GRSTCTL_RxFFlsh_Pos       (4)                                               /*!< HSUSBH_T::GRSTCTL: RxFFlsh Position    */
#define HSUSBH_GRSTCTL_RxFFlsh_Msk       (0x1ul << HSUSBH_GRSTCTL_RxFFlsh_Pos)             /*!< HSUSBH_T::GRSTCTL: RxFFlsh Mask        */

#define HSUSBH_GRSTCTL_TxFFlsh_Pos       (5)                                               /*!< HSUSBH_T::GRSTCTL: TxFFlsh Position    */
#define HSUSBH_GRSTCTL_TxFFlsh_Msk       (0x1ul << HSUSBH_GRSTCTL_TxFFlsh_Pos)             /*!< HSUSBH_T::GRSTCTL: TxFFlsh Mask        */

#define HSUSBH_GRSTCTL_TxFNum_Pos        (6)                                               /*!< HSUSBH_T::GRSTCTL: TxFNum Position     */
#define HSUSBH_GRSTCTL_TxFNum_Msk        (0x1ful << HSUSBH_GRSTCTL_TxFNum_Pos)             /*!< HSUSBH_T::GRSTCTL: TxFNum Mask         */

#define HSUSBH_GRSTCTL_Clock_switch_timer_Pos (11)                                         /*!< HSUSBH_T::GRSTCTL: Clock_switch_timer Position*/
#define HSUSBH_GRSTCTL_Clock_switch_timer_Msk (0x7ul << HSUSBH_GRSTCTL_Clock_switch_timer_Pos) /*!< HSUSBH_T::GRSTCTL: Clock_switch_timer Mask*/

#define HSUSBH_GRSTCTL_CSftRstDone_Pos   (29)                                              /*!< HSUSBH_T::GRSTCTL: CSftRstDone Position*/
#define HSUSBH_GRSTCTL_CSftRstDone_Msk   (0x1ul << HSUSBH_GRSTCTL_CSftRstDone_Pos)         /*!< HSUSBH_T::GRSTCTL: CSftRstDone Mask    */

#define HSUSBH_GRSTCTL_DMAReq_Pos        (30)                                              /*!< HSUSBH_T::GRSTCTL: DMAReq Position     */
#define HSUSBH_GRSTCTL_DMAReq_Msk        (0x1ul << HSUSBH_GRSTCTL_DMAReq_Pos)              /*!< HSUSBH_T::GRSTCTL: DMAReq Mask         */

#define HSUSBH_GRSTCTL_AHBIdle_Pos       (31)                                              /*!< HSUSBH_T::GRSTCTL: AHBIdle Position    */
#define HSUSBH_GRSTCTL_AHBIdle_Msk       (0x1ul << HSUSBH_GRSTCTL_AHBIdle_Pos)             /*!< HSUSBH_T::GRSTCTL: AHBIdle Mask        */

#define HSUSBH_GINTSTS_CurMod_Pos        (0)                                               /*!< HSUSBH_T::GINTSTS: CurMod Position     */
#define HSUSBH_GINTSTS_CurMod_Msk        (0x1ul << HSUSBH_GINTSTS_CurMod_Pos)              /*!< HSUSBH_T::GINTSTS: CurMod Mask         */

#define HSUSBH_GINTSTS_ModeMis_Pos       (1)                                               /*!< HSUSBH_T::GINTSTS: ModeMis Position    */
#define HSUSBH_GINTSTS_ModeMis_Msk       (0x1ul << HSUSBH_GINTSTS_ModeMis_Pos)             /*!< HSUSBH_T::GINTSTS: ModeMis Mask        */

#define HSUSBH_GINTSTS_OTGInt_Pos        (2)                                               /*!< HSUSBH_T::GINTSTS: OTGInt Position     */
#define HSUSBH_GINTSTS_OTGInt_Msk        (0x1ul << HSUSBH_GINTSTS_OTGInt_Pos)              /*!< HSUSBH_T::GINTSTS: OTGInt Mask         */

#define HSUSBH_GINTSTS_Sof_Pos           (3)                                               /*!< HSUSBH_T::GINTSTS: Sof Position        */
#define HSUSBH_GINTSTS_Sof_Msk           (0x1ul << HSUSBH_GINTSTS_Sof_Pos)                 /*!< HSUSBH_T::GINTSTS: Sof Mask            */

#define HSUSBH_GINTSTS_RxFLvl_Pos        (4)                                               /*!< HSUSBH_T::GINTSTS: RxFLvl Position     */
#define HSUSBH_GINTSTS_RxFLvl_Msk        (0x1ul << HSUSBH_GINTSTS_RxFLvl_Pos)              /*!< HSUSBH_T::GINTSTS: RxFLvl Mask         */

#define HSUSBH_GINTSTS_NPTxFEmp_Pos      (5)                                               /*!< HSUSBH_T::GINTSTS: NPTxFEmp Position   */
#define HSUSBH_GINTSTS_NPTxFEmp_Msk      (0x1ul << HSUSBH_GINTSTS_NPTxFEmp_Pos)            /*!< HSUSBH_T::GINTSTS: NPTxFEmp Mask       */

#define HSUSBH_GINTSTS_incomplP_Pos      (21)                                              /*!< HSUSBH_T::GINTSTS: incomplP Position   */
#define HSUSBH_GINTSTS_incomplP_Msk      (0x1ul << HSUSBH_GINTSTS_incomplP_Pos)            /*!< HSUSBH_T::GINTSTS: incomplP Mask       */

#define HSUSBH_GINTSTS_PrtInt_Pos        (24)                                              /*!< HSUSBH_T::GINTSTS: PrtInt Position     */
#define HSUSBH_GINTSTS_PrtInt_Msk        (0x1ul << HSUSBH_GINTSTS_PrtInt_Pos)              /*!< HSUSBH_T::GINTSTS: PrtInt Mask         */

#define HSUSBH_GINTSTS_HChInt_Pos        (25)                                              /*!< HSUSBH_T::GINTSTS: HChInt Position     */
#define HSUSBH_GINTSTS_HChInt_Msk        (0x1ul << HSUSBH_GINTSTS_HChInt_Pos)              /*!< HSUSBH_T::GINTSTS: HChInt Mask         */

#define HSUSBH_GINTSTS_PTxFEmp_Pos       (26)                                              /*!< HSUSBH_T::GINTSTS: PTxFEmp Position    */
#define HSUSBH_GINTSTS_PTxFEmp_Msk       (0x1ul << HSUSBH_GINTSTS_PTxFEmp_Pos)             /*!< HSUSBH_T::GINTSTS: PTxFEmp Mask        */

#define HSUSBH_GINTSTS_ConIDStsChng_Pos  (28)                                              /*!< HSUSBH_T::GINTSTS: ConIDStsChng Position*/
#define HSUSBH_GINTSTS_ConIDStsChng_Msk  (0x1ul << HSUSBH_GINTSTS_ConIDStsChng_Pos)        /*!< HSUSBH_T::GINTSTS: ConIDStsChng Mask   */

#define HSUSBH_GINTSTS_DisconnInt_Pos    (29)                                              /*!< HSUSBH_T::GINTSTS: DisconnInt Position */
#define HSUSBH_GINTSTS_DisconnInt_Msk    (0x1ul << HSUSBH_GINTSTS_DisconnInt_Pos)          /*!< HSUSBH_T::GINTSTS: DisconnInt Mask     */

#define HSUSBH_GINTSTS_SessReqInt_Pos    (30)                                              /*!< HSUSBH_T::GINTSTS: SessReqInt Position */
#define HSUSBH_GINTSTS_SessReqInt_Msk    (0x1ul << HSUSBH_GINTSTS_SessReqInt_Pos)          /*!< HSUSBH_T::GINTSTS: SessReqInt Mask     */

#define HSUSBH_GINTSTS_WkUpInt_Pos       (31)                                              /*!< HSUSBH_T::GINTSTS: WkUpInt Position    */
#define HSUSBH_GINTSTS_WkUpInt_Msk       (0x1ul << HSUSBH_GINTSTS_WkUpInt_Pos)             /*!< HSUSBH_T::GINTSTS: WkUpInt Mask        */

#define HSUSBH_GINTMSK_ModeMisMsk_Pos    (1)                                               /*!< HSUSBH_T::GINTMSK: ModeMisMsk Position */
#define HSUSBH_GINTMSK_ModeMisMsk_Msk    (0x1ul << HSUSBH_GINTMSK_ModeMisMsk_Pos)          /*!< HSUSBH_T::GINTMSK: ModeMisMsk Mask     */

#define HSUSBH_GINTMSK_OTGIntMsk_Pos     (2)                                               /*!< HSUSBH_T::GINTMSK: OTGIntMsk Position  */
#define HSUSBH_GINTMSK_OTGIntMsk_Msk     (0x1ul << HSUSBH_GINTMSK_OTGIntMsk_Pos)           /*!< HSUSBH_T::GINTMSK: OTGIntMsk Mask      */

#define HSUSBH_GINTMSK_SofMsk_Pos        (3)                                               /*!< HSUSBH_T::GINTMSK: SofMsk Position     */
#define HSUSBH_GINTMSK_SofMsk_Msk        (0x1ul << HSUSBH_GINTMSK_SofMsk_Pos)              /*!< HSUSBH_T::GINTMSK: SofMsk Mask         */

#define HSUSBH_GINTMSK_RxFLvlMsk_Pos     (4)                                               /*!< HSUSBH_T::GINTMSK: RxFLvlMsk Position  */
#define HSUSBH_GINTMSK_RxFLvlMsk_Msk     (0x1ul << HSUSBH_GINTMSK_RxFLvlMsk_Pos)           /*!< HSUSBH_T::GINTMSK: RxFLvlMsk Mask      */

#define HSUSBH_GINTMSK_NPTxFEmpMsk_Pos   (5)                                               /*!< HSUSBH_T::GINTMSK: NPTxFEmpMsk Position*/
#define HSUSBH_GINTMSK_NPTxFEmpMsk_Msk   (0x1ul << HSUSBH_GINTMSK_NPTxFEmpMsk_Pos)         /*!< HSUSBH_T::GINTMSK: NPTxFEmpMsk Mask    */

#define HSUSBH_GINTMSK_incomplPMsk_Pos   (21)                                              /*!< HSUSBH_T::GINTMSK: incomplPMsk Position*/
#define HSUSBH_GINTMSK_incomplPMsk_Msk   (0x1ul << HSUSBH_GINTMSK_incomplPMsk_Pos)         /*!< HSUSBH_T::GINTMSK: incomplPMsk Mask    */

#define HSUSBH_GINTMSK_PrtIntMsk_Pos     (24)                                              /*!< HSUSBH_T::GINTMSK: PrtIntMsk Position  */
#define HSUSBH_GINTMSK_PrtIntMsk_Msk     (0x1ul << HSUSBH_GINTMSK_PrtIntMsk_Pos)           /*!< HSUSBH_T::GINTMSK: PrtIntMsk Mask      */

#define HSUSBH_GINTMSK_HChIntMsk_Pos     (25)                                              /*!< HSUSBH_T::GINTMSK: HChIntMsk Position  */
#define HSUSBH_GINTMSK_HChIntMsk_Msk     (0x1ul << HSUSBH_GINTMSK_HChIntMsk_Pos)           /*!< HSUSBH_T::GINTMSK: HChIntMsk Mask      */

#define HSUSBH_GINTMSK_PTxFEmpMsk_Pos    (26)                                              /*!< HSUSBH_T::GINTMSK: PTxFEmpMsk Position */
#define HSUSBH_GINTMSK_PTxFEmpMsk_Msk    (0x1ul << HSUSBH_GINTMSK_PTxFEmpMsk_Pos)          /*!< HSUSBH_T::GINTMSK: PTxFEmpMsk Mask     */

#define HSUSBH_GINTMSK_ConIDStsChngMsk_Pos (28)                                            /*!< HSUSBH_T::GINTMSK: ConIDStsChngMsk Position*/
#define HSUSBH_GINTMSK_ConIDStsChngMsk_Msk (0x1ul << HSUSBH_GINTMSK_ConIDStsChngMsk_Pos)   /*!< HSUSBH_T::GINTMSK: ConIDStsChngMsk Mask*/

#define HSUSBH_GINTMSK_DisconnIntMsk_Pos (29)                                              /*!< HSUSBH_T::GINTMSK: DisconnIntMsk Position*/
#define HSUSBH_GINTMSK_DisconnIntMsk_Msk (0x1ul << HSUSBH_GINTMSK_DisconnIntMsk_Pos)       /*!< HSUSBH_T::GINTMSK: DisconnIntMsk Mask  */

#define HSUSBH_GINTMSK_SessReqIntMsk_Pos (30)                                              /*!< HSUSBH_T::GINTMSK: SessReqIntMsk Position*/
#define HSUSBH_GINTMSK_SessReqIntMsk_Msk (0x1ul << HSUSBH_GINTMSK_SessReqIntMsk_Pos)       /*!< HSUSBH_T::GINTMSK: SessReqIntMsk Mask  */

#define HSUSBH_GINTMSK_WkUpIntMsk_Pos    (31)                                              /*!< HSUSBH_T::GINTMSK: WkUpIntMsk Position */
#define HSUSBH_GINTMSK_WkUpIntMsk_Msk    (0x1ul << HSUSBH_GINTMSK_WkUpIntMsk_Pos)          /*!< HSUSBH_T::GINTMSK: WkUpIntMsk Mask     */

#define HSUSBH_GRXSTSR_ChNum_Pos         (0)                                               /*!< HSUSBH_T::GRXSTSR: ChNum Position      */
#define HSUSBH_GRXSTSR_ChNum_Msk         (0xful << HSUSBH_GRXSTSR_ChNum_Pos)               /*!< HSUSBH_T::GRXSTSR: ChNum Mask          */

#define HSUSBH_GRXSTSR_BCnt_Pos          (4)                                               /*!< HSUSBH_T::GRXSTSR: BCnt Position       */
#define HSUSBH_GRXSTSR_BCnt_Msk          (0x7fful << HSUSBH_GRXSTSR_BCnt_Pos)              /*!< HSUSBH_T::GRXSTSR: BCnt Mask           */

#define HSUSBH_GRXSTSR_DPID_Pos          (15)                                              /*!< HSUSBH_T::GRXSTSR: DPID Position       */
#define HSUSBH_GRXSTSR_DPID_Msk          (0x3ul << HSUSBH_GRXSTSR_DPID_Pos)                /*!< HSUSBH_T::GRXSTSR: DPID Mask           */

#define HSUSBH_GRXSTSR_PktSts_Pos        (17)                                              /*!< HSUSBH_T::GRXSTSR: PktSts Position     */
#define HSUSBH_GRXSTSR_PktSts_Msk        (0xful << HSUSBH_GRXSTSR_PktSts_Pos)              /*!< HSUSBH_T::GRXSTSR: PktSts Mask         */

#define HSUSBH_GRXSTSP_ChNum_Pos         (0)                                               /*!< HSUSBH_T::GRXSTSP: ChNum Position      */
#define HSUSBH_GRXSTSP_ChNum_Msk         (0xful << HSUSBH_GRXSTSP_ChNum_Pos)               /*!< HSUSBH_T::GRXSTSP: ChNum Mask          */

#define HSUSBH_GRXSTSP_BCnt_Pos          (4)                                               /*!< HSUSBH_T::GRXSTSP: BCnt Position       */
#define HSUSBH_GRXSTSP_BCnt_Msk          (0x7fful << HSUSBH_GRXSTSP_BCnt_Pos)              /*!< HSUSBH_T::GRXSTSP: BCnt Mask           */

#define HSUSBH_GRXSTSP_DPID_Pos          (15)                                              /*!< HSUSBH_T::GRXSTSP: DPID Position       */
#define HSUSBH_GRXSTSP_DPID_Msk          (0x3ul << HSUSBH_GRXSTSP_DPID_Pos)                /*!< HSUSBH_T::GRXSTSP: DPID Mask           */

#define HSUSBH_GRXSTSP_PktSts_Pos        (17)                                              /*!< HSUSBH_T::GRXSTSP: PktSts Position     */
#define HSUSBH_GRXSTSP_PktSts_Msk        (0xful << HSUSBH_GRXSTSP_PktSts_Pos)              /*!< HSUSBH_T::GRXSTSP: PktSts Mask         */

#define HSUSBH_GRXFSIZ_RxFDep_Pos        (0)                                               /*!< HSUSBH_T::GRXFSIZ: RxFDep Position     */
#define HSUSBH_GRXFSIZ_RxFDep_Msk        (0xffful << HSUSBH_GRXFSIZ_RxFDep_Pos)            /*!< HSUSBH_T::GRXFSIZ: RxFDep Mask         */

#define HSUSBH_GNPTXFSIZ_NPTxFStAddr_Pos (0)                                               /*!< HSUSBH_T::GNPTXFSIZ: NPTxFStAddr Position*/
#define HSUSBH_GNPTXFSIZ_NPTxFStAddr_Msk (0xffful << HSUSBH_GNPTXFSIZ_NPTxFStAddr_Pos)     /*!< HSUSBH_T::GNPTXFSIZ: NPTxFStAddr Mask  */

#define HSUSBH_GNPTXFSIZ_NPTxFDep_Pos    (16)                                              /*!< HSUSBH_T::GNPTXFSIZ: NPTxFDep Position */
#define HSUSBH_GNPTXFSIZ_NPTxFDep_Msk    (0xffful << HSUSBH_GNPTXFSIZ_NPTxFDep_Pos)        /*!< HSUSBH_T::GNPTXFSIZ: NPTxFDep Mask     */

#define HSUSBH_GNPTXSTS_NPTxFSpcAvail_Pos (0)                                              /*!< HSUSBH_T::GNPTXSTS: NPTxFSpcAvail Position*/
#define HSUSBH_GNPTXSTS_NPTxFSpcAvail_Msk (0xfffful << HSUSBH_GNPTXSTS_NPTxFSpcAvail_Pos)  /*!< HSUSBH_T::GNPTXSTS: NPTxFSpcAvail Mask */

#define HSUSBH_GNPTXSTS_NPTxQSpcAvail_Pos (16)                                             /*!< HSUSBH_T::GNPTXSTS: NPTxQSpcAvail Position*/
#define HSUSBH_GNPTXSTS_NPTxQSpcAvail_Msk (0xfful << HSUSBH_GNPTXSTS_NPTxQSpcAvail_Pos)    /*!< HSUSBH_T::GNPTXSTS: NPTxQSpcAvail Mask */

#define HSUSBH_GNPTXSTS_NPTxQTop_Pos     (24)                                              /*!< HSUSBH_T::GNPTXSTS: NPTxQTop Position  */
#define HSUSBH_GNPTXSTS_NPTxQTop_Msk     (0x7ful << HSUSBH_GNPTXSTS_NPTxQTop_Pos)          /*!< HSUSBH_T::GNPTXSTS: NPTxQTop Mask      */

#define HSUSBH_GGPIO_GPI_Pos             (0)                                               /*!< HSUSBH_T::GGPIO: GPI Position          */
#define HSUSBH_GGPIO_GPI_Msk             (0xfffful << HSUSBH_GGPIO_GPI_Pos)                /*!< HSUSBH_T::GGPIO: GPI Mask              */

#define HSUSBH_GGPIO_GPO_Pos             (16)                                              /*!< HSUSBH_T::GGPIO: GPO Position          */
#define HSUSBH_GGPIO_GPO_Msk             (0xfffful << HSUSBH_GGPIO_GPO_Pos)                /*!< HSUSBH_T::GGPIO: GPO Mask              */

#define HSUSBH_GUID_GUID_Pos             (0)                                               /*!< HSUSBH_T::GUID: GUID Position          */
#define HSUSBH_GUID_GUID_Msk             (0xfffffffful << HSUSBH_GUID_GUID_Pos)            /*!< HSUSBH_T::GUID: GUID Mask              */

#define HSUSBH_GSNPSID_SynopsysID_Pos    (0)                                               /*!< HSUSBH_T::GSNPSID: SynopsysID Position */
#define HSUSBH_GSNPSID_SynopsysID_Msk    (0xfffffffful << HSUSBH_GSNPSID_SynopsysID_Pos)   /*!< HSUSBH_T::GSNPSID: SynopsysID Mask     */

#define HSUSBH_GHWCFG1_EpDir_Pos         (0)                                               /*!< HSUSBH_T::GHWCFG1: EpDir Position      */
#define HSUSBH_GHWCFG1_EpDir_Msk         (0xfffffffful << HSUSBH_GHWCFG1_EpDir_Pos)        /*!< HSUSBH_T::GHWCFG1: EpDir Mask          */

#define HSUSBH_GHWCFG2_OtgMode_Pos       (0)                                               /*!< HSUSBH_T::GHWCFG2: OtgMode Position    */
#define HSUSBH_GHWCFG2_OtgMode_Msk       (0x7ul << HSUSBH_GHWCFG2_OtgMode_Pos)             /*!< HSUSBH_T::GHWCFG2: OtgMode Mask        */

#define HSUSBH_GHWCFG2_OtgArch_Pos       (3)                                               /*!< HSUSBH_T::GHWCFG2: OtgArch Position    */
#define HSUSBH_GHWCFG2_OtgArch_Msk       (0x3ul << HSUSBH_GHWCFG2_OtgArch_Pos)             /*!< HSUSBH_T::GHWCFG2: OtgArch Mask        */

#define HSUSBH_GHWCFG2_SingPnt_Pos       (5)                                               /*!< HSUSBH_T::GHWCFG2: SingPnt Position    */
#define HSUSBH_GHWCFG2_SingPnt_Msk       (0x1ul << HSUSBH_GHWCFG2_SingPnt_Pos)             /*!< HSUSBH_T::GHWCFG2: SingPnt Mask        */

#define HSUSBH_GHWCFG2_HSPhyType_Pos     (6)                                               /*!< HSUSBH_T::GHWCFG2: HSPhyType Position  */
#define HSUSBH_GHWCFG2_HSPhyType_Msk     (0x3ul << HSUSBH_GHWCFG2_HSPhyType_Pos)           /*!< HSUSBH_T::GHWCFG2: HSPhyType Mask      */

#define HSUSBH_GHWCFG2_FSPhyType_Pos     (8)                                               /*!< HSUSBH_T::GHWCFG2: FSPhyType Position  */
#define HSUSBH_GHWCFG2_FSPhyType_Msk     (0x3ul << HSUSBH_GHWCFG2_FSPhyType_Pos)           /*!< HSUSBH_T::GHWCFG2: FSPhyType Mask      */

#define HSUSBH_GHWCFG2_NumDevEps_Pos     (10)                                              /*!< HSUSBH_T::GHWCFG2: NumDevEps Position  */
#define HSUSBH_GHWCFG2_NumDevEps_Msk     (0xful << HSUSBH_GHWCFG2_NumDevEps_Pos)           /*!< HSUSBH_T::GHWCFG2: NumDevEps Mask      */

#define HSUSBH_GHWCFG2_NumHstChnl_Pos    (14)                                              /*!< HSUSBH_T::GHWCFG2: NumHstChnl Position */
#define HSUSBH_GHWCFG2_NumHstChnl_Msk    (0xful << HSUSBH_GHWCFG2_NumHstChnl_Pos)          /*!< HSUSBH_T::GHWCFG2: NumHstChnl Mask     */

#define HSUSBH_GHWCFG2_PerioSupport_Pos  (18)                                              /*!< HSUSBH_T::GHWCFG2: PerioSupport Position*/
#define HSUSBH_GHWCFG2_PerioSupport_Msk  (0x1ul << HSUSBH_GHWCFG2_PerioSupport_Pos)        /*!< HSUSBH_T::GHWCFG2: PerioSupport Mask   */

#define HSUSBH_GHWCFG2_DynFifoSizing_Pos (19)                                              /*!< HSUSBH_T::GHWCFG2: DynFifoSizing Position*/
#define HSUSBH_GHWCFG2_DynFifoSizing_Msk (0x1ul << HSUSBH_GHWCFG2_DynFifoSizing_Pos)       /*!< HSUSBH_T::GHWCFG2: DynFifoSizing Mask  */

#define HSUSBH_GHWCFG2_MultiProcIntrpt_Pos (20)                                            /*!< HSUSBH_T::GHWCFG2: MultiProcIntrpt Position*/
#define HSUSBH_GHWCFG2_MultiProcIntrpt_Msk (0x1ul << HSUSBH_GHWCFG2_MultiProcIntrpt_Pos)   /*!< HSUSBH_T::GHWCFG2: MultiProcIntrpt Mask*/

#define HSUSBH_GHWCFG2_NPTxQDepth_Pos    (22)                                              /*!< HSUSBH_T::GHWCFG2: NPTxQDepth Position */
#define HSUSBH_GHWCFG2_NPTxQDepth_Msk    (0x3ul << HSUSBH_GHWCFG2_NPTxQDepth_Pos)          /*!< HSUSBH_T::GHWCFG2: NPTxQDepth Mask     */

#define HSUSBH_GHWCFG2_PTxQDepth_Pos     (24)                                              /*!< HSUSBH_T::GHWCFG2: PTxQDepth Position  */
#define HSUSBH_GHWCFG2_PTxQDepth_Msk     (0x3ul << HSUSBH_GHWCFG2_PTxQDepth_Pos)           /*!< HSUSBH_T::GHWCFG2: PTxQDepth Mask      */

#define HSUSBH_GHWCFG2_TknQDepth_Pos     (26)                                              /*!< HSUSBH_T::GHWCFG2: TknQDepth Position  */
#define HSUSBH_GHWCFG2_TknQDepth_Msk     (0x1ful << HSUSBH_GHWCFG2_TknQDepth_Pos)          /*!< HSUSBH_T::GHWCFG2: TknQDepth Mask      */

#define HSUSBH_GHWCFG3_XferSizeWidth_Pos (0)                                               /*!< HSUSBH_T::GHWCFG3: XferSizeWidth Position*/
#define HSUSBH_GHWCFG3_XferSizeWidth_Msk (0xful << HSUSBH_GHWCFG3_XferSizeWidth_Pos)       /*!< HSUSBH_T::GHWCFG3: XferSizeWidth Mask  */

#define HSUSBH_GHWCFG3_PktSizeWidth_Pos  (4)                                               /*!< HSUSBH_T::GHWCFG3: PktSizeWidth Position*/
#define HSUSBH_GHWCFG3_PktSizeWidth_Msk  (0x7ul << HSUSBH_GHWCFG3_PktSizeWidth_Pos)        /*!< HSUSBH_T::GHWCFG3: PktSizeWidth Mask   */

#define HSUSBH_GHWCFG3_OtgEn_Pos         (7)                                               /*!< HSUSBH_T::GHWCFG3: OtgEn Position      */
#define HSUSBH_GHWCFG3_OtgEn_Msk         (0x1ul << HSUSBH_GHWCFG3_OtgEn_Pos)               /*!< HSUSBH_T::GHWCFG3: OtgEn Mask          */

#define HSUSBH_GHWCFG3_I2CIntSel_Pos     (8)                                               /*!< HSUSBH_T::GHWCFG3: I2CIntSel Position  */
#define HSUSBH_GHWCFG3_I2CIntSel_Msk     (0x1ul << HSUSBH_GHWCFG3_I2CIntSel_Pos)           /*!< HSUSBH_T::GHWCFG3: I2CIntSel Mask      */

#define HSUSBH_GHWCFG3_VndctlSupt_Pos    (9)                                               /*!< HSUSBH_T::GHWCFG3: VndctlSupt Position */
#define HSUSBH_GHWCFG3_VndctlSupt_Msk    (0x1ul << HSUSBH_GHWCFG3_VndctlSupt_Pos)          /*!< HSUSBH_T::GHWCFG3: VndctlSupt Mask     */

#define HSUSBH_GHWCFG3_OptFeature_Pos    (10)                                              /*!< HSUSBH_T::GHWCFG3: OptFeature Position */
#define HSUSBH_GHWCFG3_OptFeature_Msk    (0x1ul << HSUSBH_GHWCFG3_OptFeature_Pos)          /*!< HSUSBH_T::GHWCFG3: OptFeature Mask     */

#define HSUSBH_GHWCFG3_RstType_Pos       (11)                                              /*!< HSUSBH_T::GHWCFG3: RstType Position    */
#define HSUSBH_GHWCFG3_RstType_Msk       (0x1ul << HSUSBH_GHWCFG3_RstType_Pos)             /*!< HSUSBH_T::GHWCFG3: RstType Mask        */

#define HSUSBH_GHWCFG3_ADPSupport_Pos    (12)                                              /*!< HSUSBH_T::GHWCFG3: ADPSupport Position */
#define HSUSBH_GHWCFG3_ADPSupport_Msk    (0x1ul << HSUSBH_GHWCFG3_ADPSupport_Pos)          /*!< HSUSBH_T::GHWCFG3: ADPSupport Mask     */

#define HSUSBH_GHWCFG3_HSICMode_Pos      (13)                                              /*!< HSUSBH_T::GHWCFG3: HSICMode Position   */
#define HSUSBH_GHWCFG3_HSICMode_Msk      (0x1ul << HSUSBH_GHWCFG3_HSICMode_Pos)            /*!< HSUSBH_T::GHWCFG3: HSICMode Mask       */

#define HSUSBH_GHWCFG3_BCSupport_Pos     (14)                                              /*!< HSUSBH_T::GHWCFG3: BCSupport Position  */
#define HSUSBH_GHWCFG3_BCSupport_Msk     (0x1ul << HSUSBH_GHWCFG3_BCSupport_Pos)           /*!< HSUSBH_T::GHWCFG3: BCSupport Mask      */

#define HSUSBH_GHWCFG3_LPMMode_Pos       (15)                                              /*!< HSUSBH_T::GHWCFG3: LPMMode Position    */
#define HSUSBH_GHWCFG3_LPMMode_Msk       (0x1ul << HSUSBH_GHWCFG3_LPMMode_Pos)             /*!< HSUSBH_T::GHWCFG3: LPMMode Mask        */

#define HSUSBH_GHWCFG3_DfifoDepth_Pos    (16)                                              /*!< HSUSBH_T::GHWCFG3: DfifoDepth Position */
#define HSUSBH_GHWCFG3_DfifoDepth_Msk    (0xfffful << HSUSBH_GHWCFG3_DfifoDepth_Pos)       /*!< HSUSBH_T::GHWCFG3: DfifoDepth Mask     */

#define HSUSBH_GHWCFG4_NumDevPerioEps_Pos (0)                                              /*!< HSUSBH_T::GHWCFG4: NumDevPerioEps Position*/
#define HSUSBH_GHWCFG4_NumDevPerioEps_Msk (0xful << HSUSBH_GHWCFG4_NumDevPerioEps_Pos)     /*!< HSUSBH_T::GHWCFG4: NumDevPerioEps Mask */

#define HSUSBH_GHWCFG4_PartialPwrDn_Pos  (4)                                               /*!< HSUSBH_T::GHWCFG4: PartialPwrDn Position*/
#define HSUSBH_GHWCFG4_PartialPwrDn_Msk  (0x1ul << HSUSBH_GHWCFG4_PartialPwrDn_Pos)        /*!< HSUSBH_T::GHWCFG4: PartialPwrDn Mask   */

#define HSUSBH_GHWCFG4_AhbFreq_Pos       (5)                                               /*!< HSUSBH_T::GHWCFG4: AhbFreq Position    */
#define HSUSBH_GHWCFG4_AhbFreq_Msk       (0x1ul << HSUSBH_GHWCFG4_AhbFreq_Pos)             /*!< HSUSBH_T::GHWCFG4: AhbFreq Mask        */

#define HSUSBH_GHWCFG4_Hibernation_Pos   (6)                                               /*!< HSUSBH_T::GHWCFG4: Hibernation Position*/
#define HSUSBH_GHWCFG4_Hibernation_Msk   (0x1ul << HSUSBH_GHWCFG4_Hibernation_Pos)         /*!< HSUSBH_T::GHWCFG4: Hibernation Mask    */

#define HSUSBH_GHWCFG4_ExtendedHibernation_Pos (7)                                         /*!< HSUSBH_T::GHWCFG4: ExtendedHibernation Position*/
#define HSUSBH_GHWCFG4_ExtendedHibernation_Msk (0x1ul << HSUSBH_GHWCFG4_ExtendedHibernation_Pos) /*!< HSUSBH_T::GHWCFG4: ExtendedHibernation Mask*/

#define HSUSBH_GHWCFG4_EnhancedLPMSupt1_Pos (9)                                            /*!< HSUSBH_T::GHWCFG4: EnhancedLPMSupt1 Position*/
#define HSUSBH_GHWCFG4_EnhancedLPMSupt1_Msk (0x1ul << HSUSBH_GHWCFG4_EnhancedLPMSupt1_Pos) /*!< HSUSBH_T::GHWCFG4: EnhancedLPMSupt1 Mask*/

#define HSUSBH_GHWCFG4_ServIntFlow_Pos   (10)                                              /*!< HSUSBH_T::GHWCFG4: ServIntFlow Position*/
#define HSUSBH_GHWCFG4_ServIntFlow_Msk   (0x1ul << HSUSBH_GHWCFG4_ServIntFlow_Pos)         /*!< HSUSBH_T::GHWCFG4: ServIntFlow Mask    */

#define HSUSBH_GHWCFG4_ipgisocSupt_Pos   (11)                                              /*!< HSUSBH_T::GHWCFG4: ipgisocSupt Position*/
#define HSUSBH_GHWCFG4_ipgisocSupt_Msk   (0x1ul << HSUSBH_GHWCFG4_ipgisocSupt_Pos)         /*!< HSUSBH_T::GHWCFG4: ipgisocSupt Mask    */

#define HSUSBH_GHWCFG4_ACGSupt_Pos       (12)                                              /*!< HSUSBH_T::GHWCFG4: ACGSupt Position    */
#define HSUSBH_GHWCFG4_ACGSupt_Msk       (0x1ul << HSUSBH_GHWCFG4_ACGSupt_Pos)             /*!< HSUSBH_T::GHWCFG4: ACGSupt Mask        */

#define HSUSBH_GHWCFG4_EnhancedLPMSupt_Pos (13)                                            /*!< HSUSBH_T::GHWCFG4: EnhancedLPMSupt Position*/
#define HSUSBH_GHWCFG4_EnhancedLPMSupt_Msk (0x1ul << HSUSBH_GHWCFG4_EnhancedLPMSupt_Pos)   /*!< HSUSBH_T::GHWCFG4: EnhancedLPMSupt Mask*/

#define HSUSBH_GHWCFG4_PhyDataWidth_Pos  (14)                                              /*!< HSUSBH_T::GHWCFG4: PhyDataWidth Position*/
#define HSUSBH_GHWCFG4_PhyDataWidth_Msk  (0x3ul << HSUSBH_GHWCFG4_PhyDataWidth_Pos)        /*!< HSUSBH_T::GHWCFG4: PhyDataWidth Mask   */

#define HSUSBH_GHWCFG4_NumCtlEps_Pos     (16)                                              /*!< HSUSBH_T::GHWCFG4: NumCtlEps Position  */
#define HSUSBH_GHWCFG4_NumCtlEps_Msk     (0xful << HSUSBH_GHWCFG4_NumCtlEps_Pos)           /*!< HSUSBH_T::GHWCFG4: NumCtlEps Mask      */

#define HSUSBH_GHWCFG4_IddgFltr_Pos      (20)                                              /*!< HSUSBH_T::GHWCFG4: IddgFltr Position   */
#define HSUSBH_GHWCFG4_IddgFltr_Msk      (0x1ul << HSUSBH_GHWCFG4_IddgFltr_Pos)            /*!< HSUSBH_T::GHWCFG4: IddgFltr Mask       */

#define HSUSBH_GHWCFG4_VBusValidFltr_Pos (21)                                              /*!< HSUSBH_T::GHWCFG4: VBusValidFltr Position*/
#define HSUSBH_GHWCFG4_VBusValidFltr_Msk (0x1ul << HSUSBH_GHWCFG4_VBusValidFltr_Pos)       /*!< HSUSBH_T::GHWCFG4: VBusValidFltr Mask  */

#define HSUSBH_GHWCFG4_AValidFltr_Pos    (22)                                              /*!< HSUSBH_T::GHWCFG4: AValidFltr Position */
#define HSUSBH_GHWCFG4_AValidFltr_Msk    (0x1ul << HSUSBH_GHWCFG4_AValidFltr_Pos)          /*!< HSUSBH_T::GHWCFG4: AValidFltr Mask     */

#define HSUSBH_GHWCFG4_BValidFltr_Pos    (23)                                              /*!< HSUSBH_T::GHWCFG4: BValidFltr Position */
#define HSUSBH_GHWCFG4_BValidFltr_Msk    (0x1ul << HSUSBH_GHWCFG4_BValidFltr_Pos)          /*!< HSUSBH_T::GHWCFG4: BValidFltr Mask     */

#define HSUSBH_GHWCFG4_SessEndFltr_Pos   (24)                                              /*!< HSUSBH_T::GHWCFG4: SessEndFltr Position*/
#define HSUSBH_GHWCFG4_SessEndFltr_Msk   (0x1ul << HSUSBH_GHWCFG4_SessEndFltr_Pos)         /*!< HSUSBH_T::GHWCFG4: SessEndFltr Mask    */

#define HSUSBH_GHWCFG4_DedFifoMode_Pos   (25)                                              /*!< HSUSBH_T::GHWCFG4: DedFifoMode Position*/
#define HSUSBH_GHWCFG4_DedFifoMode_Msk   (0x1ul << HSUSBH_GHWCFG4_DedFifoMode_Pos)         /*!< HSUSBH_T::GHWCFG4: DedFifoMode Mask    */

#define HSUSBH_GHWCFG4_INEps_Pos         (26)                                              /*!< HSUSBH_T::GHWCFG4: INEps Position      */
#define HSUSBH_GHWCFG4_INEps_Msk         (0xful << HSUSBH_GHWCFG4_INEps_Pos)               /*!< HSUSBH_T::GHWCFG4: INEps Mask          */

#define HSUSBH_GHWCFG4_DescDMAEnabled_Pos (30)                                             /*!< HSUSBH_T::GHWCFG4: DescDMAEnabled Position*/
#define HSUSBH_GHWCFG4_DescDMAEnabled_Msk (0x1ul << HSUSBH_GHWCFG4_DescDMAEnabled_Pos)     /*!< HSUSBH_T::GHWCFG4: DescDMAEnabled Mask */

#define HSUSBH_GHWCFG4_DescDMA_Pos       (31)                                              /*!< HSUSBH_T::GHWCFG4: DescDMA Position    */
#define HSUSBH_GHWCFG4_DescDMA_Msk       (0x1ul << HSUSBH_GHWCFG4_DescDMA_Pos)             /*!< HSUSBH_T::GHWCFG4: DescDMA Mask        */

#define HSUSBH_HPTXFSIZ_PTxFStAddr_Pos   (0)                                               /*!< HSUSBH_T::HPTXFSIZ: PTxFStAddr Position*/
#define HSUSBH_HPTXFSIZ_PTxFStAddr_Msk   (0x1ffful << HSUSBH_HPTXFSIZ_PTxFStAddr_Pos)      /*!< HSUSBH_T::HPTXFSIZ: PTxFStAddr Mask    */

#define HSUSBH_HPTXFSIZ_PTxFSize_Pos     (16)                                              /*!< HSUSBH_T::HPTXFSIZ: PTxFSize Position  */
#define HSUSBH_HPTXFSIZ_PTxFSize_Msk     (0xffful << HSUSBH_HPTXFSIZ_PTxFSize_Pos)         /*!< HSUSBH_T::HPTXFSIZ: PTxFSize Mask      */

#define HSUSBH_HCFG_FSLSPclkSel_Pos      (0)                                               /*!< HSUSBH_T::HCFG: FSLSPclkSel Position   */
#define HSUSBH_HCFG_FSLSPclkSel_Msk      (0x3ul << HSUSBH_HCFG_FSLSPclkSel_Pos)            /*!< HSUSBH_T::HCFG: FSLSPclkSel Mask       */

#define HSUSBH_HCFG_FSLSSupp_Pos         (2)                                               /*!< HSUSBH_T::HCFG: FSLSSupp Position      */
#define HSUSBH_HCFG_FSLSSupp_Msk         (0x1ul << HSUSBH_HCFG_FSLSSupp_Pos)               /*!< HSUSBH_T::HCFG: FSLSSupp Mask          */

#define HSUSBH_HCFG_Ena32kHzS_Pos        (7)                                               /*!< HSUSBH_T::HCFG: Ena32kHzS Position     */
#define HSUSBH_HCFG_Ena32kHzS_Msk        (0x1ul << HSUSBH_HCFG_Ena32kHzS_Pos)              /*!< HSUSBH_T::HCFG: Ena32kHzS Mask         */

#define HSUSBH_HCFG_ResValid_Pos         (8)                                               /*!< HSUSBH_T::HCFG: ResValid Position      */
#define HSUSBH_HCFG_ResValid_Msk         (0xfful << HSUSBH_HCFG_ResValid_Pos)              /*!< HSUSBH_T::HCFG: ResValid Mask          */

#define HSUSBH_HCFG_ModeChTimEn_Pos      (31)                                              /*!< HSUSBH_T::HCFG: ModeChTimEn Position   */
#define HSUSBH_HCFG_ModeChTimEn_Msk      (0x1ul << HSUSBH_HCFG_ModeChTimEn_Pos)            /*!< HSUSBH_T::HCFG: ModeChTimEn Mask       */

#define HSUSBH_HFIR_FrInt_Pos            (0)                                               /*!< HSUSBH_T::HFIR: FrInt Position         */
#define HSUSBH_HFIR_FrInt_Msk            (0xfffful << HSUSBH_HFIR_FrInt_Pos)               /*!< HSUSBH_T::HFIR: FrInt Mask             */

#define HSUSBH_HFIR_HFIRRldCtrl_Pos      (16)                                              /*!< HSUSBH_T::HFIR: HFIRRldCtrl Position   */
#define HSUSBH_HFIR_HFIRRldCtrl_Msk      (0x1ul << HSUSBH_HFIR_HFIRRldCtrl_Pos)            /*!< HSUSBH_T::HFIR: HFIRRldCtrl Mask       */

#define HSUSBH_HFNUM_FrNum_Pos           (0)                                               /*!< HSUSBH_T::HFNUM: FrNum Position        */
#define HSUSBH_HFNUM_FrNum_Msk           (0xfffful << HSUSBH_HFNUM_FrNum_Pos)              /*!< HSUSBH_T::HFNUM: FrNum Mask            */

#define HSUSBH_HFNUM_FrRem_Pos           (16)                                              /*!< HSUSBH_T::HFNUM: FrRem Position        */
#define HSUSBH_HFNUM_FrRem_Msk           (0xfffful << HSUSBH_HFNUM_FrRem_Pos)              /*!< HSUSBH_T::HFNUM: FrRem Mask            */

#define HSUSBH_HPTXSTS_PTxFSpcAvail_Pos  (0)                                               /*!< HSUSBH_T::HPTXSTS: PTxFSpcAvail Position*/
#define HSUSBH_HPTXSTS_PTxFSpcAvail_Msk  (0xfffful << HSUSBH_HPTXSTS_PTxFSpcAvail_Pos)     /*!< HSUSBH_T::HPTXSTS: PTxFSpcAvail Mask   */

#define HSUSBH_HPTXSTS_PTxQSpcAvail_Pos  (16)                                              /*!< HSUSBH_T::HPTXSTS: PTxQSpcAvail Position*/
#define HSUSBH_HPTXSTS_PTxQSpcAvail_Msk  (0x7ful << HSUSBH_HPTXSTS_PTxQSpcAvail_Pos)       /*!< HSUSBH_T::HPTXSTS: PTxQSpcAvail Mask   */

#define HSUSBH_HPTXSTS_PTxQTop_Pos       (23)                                              /*!< HSUSBH_T::HPTXSTS: PTxQTop Position    */
#define HSUSBH_HPTXSTS_PTxQTop_Msk       (0x1fful << HSUSBH_HPTXSTS_PTxQTop_Pos)           /*!< HSUSBH_T::HPTXSTS: PTxQTop Mask        */

#define HSUSBH_HAINT_HAINT_Pos           (0)                                               /*!< HSUSBH_T::HAINT: HAINT Position        */
#define HSUSBH_HAINT_HAINT_Msk           (0xfffful << HSUSBH_HAINT_HAINT_Pos)              /*!< HSUSBH_T::HAINT: HAINT Mask            */

#define HSUSBH_HAINTMSK_HAINTMsk_Pos     (0)                                               /*!< HSUSBH_T::HAINTMSK: HAINTMsk Position  */
#define HSUSBH_HAINTMSK_HAINTMsk_Msk     (0xfffful << HSUSBH_HAINTMSK_HAINTMsk_Pos)        /*!< HSUSBH_T::HAINTMSK: HAINTMsk Mask      */

#define HSUSBH_HPRT_PrtConnSts_Pos       (0)                                               /*!< HSUSBH_T::HPRT: PrtConnSts Position    */
#define HSUSBH_HPRT_PrtConnSts_Msk       (0x1ul << HSUSBH_HPRT_PrtConnSts_Pos)             /*!< HSUSBH_T::HPRT: PrtConnSts Mask        */

#define HSUSBH_HPRT_PrtConnDet_Pos       (1)                                               /*!< HSUSBH_T::HPRT: PrtConnDet Position    */
#define HSUSBH_HPRT_PrtConnDet_Msk       (0x1ul << HSUSBH_HPRT_PrtConnDet_Pos)             /*!< HSUSBH_T::HPRT: PrtConnDet Mask        */

#define HSUSBH_HPRT_PrtEna_Pos           (2)                                               /*!< HSUSBH_T::HPRT: PrtEna Position        */
#define HSUSBH_HPRT_PrtEna_Msk           (0x1ul << HSUSBH_HPRT_PrtEna_Pos)                 /*!< HSUSBH_T::HPRT: PrtEna Mask            */

#define HSUSBH_HPRT_PrtEnChng_Pos        (3)                                               /*!< HSUSBH_T::HPRT: PrtEnChng Position     */
#define HSUSBH_HPRT_PrtEnChng_Msk        (0x1ul << HSUSBH_HPRT_PrtEnChng_Pos)              /*!< HSUSBH_T::HPRT: PrtEnChng Mask         */

#define HSUSBH_HPRT_PrtOvrCurrAct_Pos    (4)                                               /*!< HSUSBH_T::HPRT: PrtOvrCurrAct Position */
#define HSUSBH_HPRT_PrtOvrCurrAct_Msk    (0x1ul << HSUSBH_HPRT_PrtOvrCurrAct_Pos)          /*!< HSUSBH_T::HPRT: PrtOvrCurrAct Mask     */

#define HSUSBH_HPRT_PrtOvrCurrChng_Pos   (5)                                               /*!< HSUSBH_T::HPRT: PrtOvrCurrChng Position*/
#define HSUSBH_HPRT_PrtOvrCurrChng_Msk   (0x1ul << HSUSBH_HPRT_PrtOvrCurrChng_Pos)         /*!< HSUSBH_T::HPRT: PrtOvrCurrChng Mask    */

#define HSUSBH_HPRT_PrtRes_Pos           (6)                                               /*!< HSUSBH_T::HPRT: PrtRes Position        */
#define HSUSBH_HPRT_PrtRes_Msk           (0x1ul << HSUSBH_HPRT_PrtRes_Pos)                 /*!< HSUSBH_T::HPRT: PrtRes Mask            */

#define HSUSBH_HPRT_PrtSusp_Pos          (7)                                               /*!< HSUSBH_T::HPRT: PrtSusp Position       */
#define HSUSBH_HPRT_PrtSusp_Msk          (0x1ul << HSUSBH_HPRT_PrtSusp_Pos)                /*!< HSUSBH_T::HPRT: PrtSusp Mask           */

#define HSUSBH_HPRT_PrtRst_Pos           (8)                                               /*!< HSUSBH_T::HPRT: PrtRst Position        */
#define HSUSBH_HPRT_PrtRst_Msk           (0x1ul << HSUSBH_HPRT_PrtRst_Pos)                 /*!< HSUSBH_T::HPRT: PrtRst Mask            */

#define HSUSBH_HPRT_PrtLnSts_Pos         (10)                                              /*!< HSUSBH_T::HPRT: PrtLnSts Position      */
#define HSUSBH_HPRT_PrtLnSts_Msk         (0x3ul << HSUSBH_HPRT_PrtLnSts_Pos)               /*!< HSUSBH_T::HPRT: PrtLnSts Mask          */

#define HSUSBH_HPRT_PrtPwr_Pos           (12)                                              /*!< HSUSBH_T::HPRT: PrtPwr Position        */
#define HSUSBH_HPRT_PrtPwr_Msk           (0x1ul << HSUSBH_HPRT_PrtPwr_Pos)                 /*!< HSUSBH_T::HPRT: PrtPwr Mask            */

#define HSUSBH_HPRT_PrtTstCtl_Pos        (13)                                              /*!< HSUSBH_T::HPRT: PrtTstCtl Position     */
#define HSUSBH_HPRT_PrtTstCtl_Msk        (0xful << HSUSBH_HPRT_PrtTstCtl_Pos)              /*!< HSUSBH_T::HPRT: PrtTstCtl Mask         */

#define HSUSBH_HPRT_PrtSpd_Pos           (17)                                              /*!< HSUSBH_T::HPRT: PrtSpd Position        */
#define HSUSBH_HPRT_PrtSpd_Msk           (0x3ul << HSUSBH_HPRT_PrtSpd_Pos)                 /*!< HSUSBH_T::HPRT: PrtSpd Mask            */

#define HSUSBH_HCCHAR_MPS_Pos           (0)                                               /*!< HSUSBH_T::HCCHAR: MPS Position        */
#define HSUSBH_HCCHAR_MPS_Msk           (0x7fful << HSUSBH_HCCHAR_MPS_Pos)               /*!< HSUSBH_T::HCCHAR: MPS Mask            */

#define HSUSBH_HCCHAR_EPNum_Pos         (11)                                              /*!< HSUSBH_T::HCCHAR: EPNum Position      */
#define HSUSBH_HCCHAR_EPNum_Msk         (0xful << HSUSBH_HCCHAR_EPNum_Pos)               /*!< HSUSBH_T::HCCHAR: EPNum Mask          */

#define HSUSBH_HCCHAR_EPDir_Pos         (15)                                              /*!< HSUSBH_T::HCCHAR: EPDir Position      */
#define HSUSBH_HCCHAR_EPDir_Msk         (0x1ul << HSUSBH_HCCHAR_EPDir_Pos)               /*!< HSUSBH_T::HCCHAR: EPDir Mask          */

#define HSUSBH_HCCHAR_LSpdDev_Pos       (17)                                              /*!< HSUSBH_T::HCCHAR: LSpdDev Position    */
#define HSUSBH_HCCHAR_LSpdDev_Msk       (0x1ul << HSUSBH_HCCHAR_LSpdDev_Pos)             /*!< HSUSBH_T::HCCHAR: LSpdDev Mask        */

#define HSUSBH_HCCHAR_EPType_Pos        (18)                                              /*!< HSUSBH_T::HCCHAR: EPType Position     */
#define HSUSBH_HCCHAR_EPType_Msk        (0x3ul << HSUSBH_HCCHAR_EPType_Pos)              /*!< HSUSBH_T::HCCHAR: EPType Mask         */

#define HSUSBH_HCCHAR_EC_Pos            (20)                                              /*!< HSUSBH_T::HCCHAR: EC Position         */
#define HSUSBH_HCCHAR_EC_Msk            (0x3ul << HSUSBH_HCCHAR_EC_Pos)                  /*!< HSUSBH_T::HCCHAR: EC Mask             */

#define HSUSBH_HCCHAR_DevAddr_Pos       (22)                                              /*!< HSUSBH_T::HCCHAR: DevAddr Position    */
#define HSUSBH_HCCHAR_DevAddr_Msk       (0x7ful << HSUSBH_HCCHAR_DevAddr_Pos)            /*!< HSUSBH_T::HCCHAR: DevAddr Mask        */

#define HSUSBH_HCCHAR_OddFrm_Pos        (29)                                              /*!< HSUSBH_T::HCCHAR: OddFrm Position     */
#define HSUSBH_HCCHAR_OddFrm_Msk        (0x1ul << HSUSBH_HCCHAR_OddFrm_Pos)              /*!< HSUSBH_T::HCCHAR: OddFrm Mask         */

#define HSUSBH_HCCHAR_ChDis_Pos         (30)                                              /*!< HSUSBH_T::HCCHAR: ChDis Position      */
#define HSUSBH_HCCHAR_ChDis_Msk         (0x1ul << HSUSBH_HCCHAR_ChDis_Pos)               /*!< HSUSBH_T::HCCHAR: ChDis Mask          */

#define HSUSBH_HCCHAR_ChEna_Pos         (31)                                              /*!< HSUSBH_T::HCCHAR: ChEna Position      */
#define HSUSBH_HCCHAR_ChEna_Msk         (0x1ul << HSUSBH_HCCHAR_ChEna_Pos)               /*!< HSUSBH_T::HCCHAR: ChEna Mask          */

#define HSUSBH_HCSPLT_PrtAddr_Pos       (0)                                               /*!< HSUSBH_T::HCSPLT: PrtAddr Position    */
#define HSUSBH_HCSPLT_PrtAddr_Msk       (0x7ful << HSUSBH_HCSPLT_PrtAddr_Pos)            /*!< HSUSBH_T::HCSPLT: PrtAddr Mask        */

#define HSUSBH_HCSPLT_HubAddr_Pos       (7)                                               /*!< HSUSBH_T::HCSPLT: HubAddr Position    */
#define HSUSBH_HCSPLT_HubAddr_Msk       (0x7ful << HSUSBH_HCSPLT_HubAddr_Pos)            /*!< HSUSBH_T::HCSPLT: HubAddr Mask        */

#define HSUSBH_HCSPLT_XactPos_Pos       (14)                                              /*!< HSUSBH_T::HCSPLT: XactPos Position    */
#define HSUSBH_HCSPLT_XactPos_Msk       (0x3ul << HSUSBH_HCSPLT_XactPos_Pos)             /*!< HSUSBH_T::HCSPLT: XactPos Mask        */

#define HSUSBH_HCSPLT_CompSplt_Pos      (16)                                              /*!< HSUSBH_T::HCSPLT: CompSplt Position   */
#define HSUSBH_HCSPLT_CompSplt_Msk      (0x1ul << HSUSBH_HCSPLT_CompSplt_Pos)            /*!< HSUSBH_T::HCSPLT: CompSplt Mask       */

#define HSUSBH_HCSPLT_SpltEna_Pos       (31)                                              /*!< HSUSBH_T::HCSPLT: SpltEna Position    */
#define HSUSBH_HCSPLT_SpltEna_Msk       (0x1ul << HSUSBH_HCSPLT_SpltEna_Pos)             /*!< HSUSBH_T::HCSPLT: SpltEna Mask        */

#define HSUSBH_HCINT_XferCompl_Pos      (0)                                               /*!< HSUSBH_T::HCINT: XferCompl Position   */
#define HSUSBH_HCINT_XferCompl_Msk      (0x1ul << HSUSBH_HCINT_XferCompl_Pos)            /*!< HSUSBH_T::HCINT: XferCompl Mask       */

#define HSUSBH_HCINT_ChHltd_Pos         (1)                                               /*!< HSUSBH_T::HCINT: ChHltd Position      */
#define HSUSBH_HCINT_ChHltd_Msk         (0x1ul << HSUSBH_HCINT_ChHltd_Pos)               /*!< HSUSBH_T::HCINT: ChHltd Mask          */

#define HSUSBH_HCINT_AHBErr_Pos         (2)                                               /*!< HSUSBH_T::HCINT: AHBErr Position      */
#define HSUSBH_HCINT_AHBErr_Msk         (0x1ul << HSUSBH_HCINT_AHBErr_Pos)               /*!< HSUSBH_T::HCINT: AHBErr Mask          */

#define HSUSBH_HCINT_STALL_Pos          (3)                                               /*!< HSUSBH_T::HCINT: STALL Position       */
#define HSUSBH_HCINT_STALL_Msk          (0x1ul << HSUSBH_HCINT_STALL_Pos)                /*!< HSUSBH_T::HCINT: STALL Mask           */

#define HSUSBH_HCINT_NAK_Pos            (4)                                               /*!< HSUSBH_T::HCINT: NAK Position         */
#define HSUSBH_HCINT_NAK_Msk            (0x1ul << HSUSBH_HCINT_NAK_Pos)                  /*!< HSUSBH_T::HCINT: NAK Mask             */

#define HSUSBH_HCINT_ACK_Pos            (5)                                               /*!< HSUSBH_T::HCINT: ACK Position         */
#define HSUSBH_HCINT_ACK_Msk            (0x1ul << HSUSBH_HCINT_ACK_Pos)                  /*!< HSUSBH_T::HCINT: ACK Mask             */

#define HSUSBH_HCINT_NYET_Pos           (6)                                               /*!< HSUSBH_T::HCINT: NYET Position        */
#define HSUSBH_HCINT_NYET_Msk           (0x1ul << HSUSBH_HCINT_NYET_Pos)                 /*!< HSUSBH_T::HCINT: NYET Mask            */

#define HSUSBH_HCINT_XactErr_Pos        (7)                                               /*!< HSUSBH_T::HCINT: XactErr Position     */
#define HSUSBH_HCINT_XactErr_Msk        (0x1ul << HSUSBH_HCINT_XactErr_Pos)              /*!< HSUSBH_T::HCINT: XactErr Mask         */

#define HSUSBH_HCINT_BblErr_Pos         (8)                                               /*!< HSUSBH_T::HCINT: BblErr Position      */
#define HSUSBH_HCINT_BblErr_Msk         (0x1ul << HSUSBH_HCINT_BblErr_Pos)               /*!< HSUSBH_T::HCINT: BblErr Mask          */

#define HSUSBH_HCINT_FrmOvrun_Pos       (9)                                               /*!< HSUSBH_T::HCINT: FrmOvrun Position    */
#define HSUSBH_HCINT_FrmOvrun_Msk       (0x1ul << HSUSBH_HCINT_FrmOvrun_Pos)             /*!< HSUSBH_T::HCINT: FrmOvrun Mask        */

#define HSUSBH_HCINT_DataTglErr_Pos     (10)                                              /*!< HSUSBH_T::HCINT: DataTglErr Position  */
#define HSUSBH_HCINT_DataTglErr_Msk     (0x1ul << HSUSBH_HCINT_DataTglErr_Pos)           /*!< HSUSBH_T::HCINT: DataTglErr Mask      */

#define HSUSBH_HCINTMSK_XferComplMsk_Pos (0)                                              /*!< HSUSBH_T::HCINTMSK: XferComplMsk Position*/
#define HSUSBH_HCINTMSK_XferComplMsk_Msk (0x1ul << HSUSBH_HCINTMSK_XferComplMsk_Pos)     /*!< HSUSBH_T::HCINTMSK: XferComplMsk Mask */

#define HSUSBH_HCINTMSK_ChHltdMsk_Pos   (1)                                               /*!< HSUSBH_T::HCINTMSK: ChHltdMsk Position*/
#define HSUSBH_HCINTMSK_ChHltdMsk_Msk   (0x1ul << HSUSBH_HCINTMSK_ChHltdMsk_Pos)         /*!< HSUSBH_T::HCINTMSK: ChHltdMsk Mask    */

#define HSUSBH_HCINTMSK_AHBErrMsk_Pos   (2)                                               /*!< HSUSBH_T::HCINTMSK: AHBErrMsk Position*/
#define HSUSBH_HCINTMSK_AHBErrMsk_Msk   (0x1ul << HSUSBH_HCINTMSK_AHBErrMsk_Pos)         /*!< HSUSBH_T::HCINTMSK: AHBErrMsk Mask    */

#define HSUSBH_HCINTMSK_StallMsk_Pos    (3)                                               /*!< HSUSBH_T::HCINTMSK: StallMsk Position */
#define HSUSBH_HCINTMSK_StallMsk_Msk    (0x1ul << HSUSBH_HCINTMSK_StallMsk_Pos)          /*!< HSUSBH_T::HCINTMSK: StallMsk Mask     */

#define HSUSBH_HCINTMSK_NakMsk_Pos      (4)                                               /*!< HSUSBH_T::HCINTMSK: NakMsk Position   */
#define HSUSBH_HCINTMSK_NakMsk_Msk      (0x1ul << HSUSBH_HCINTMSK_NakMsk_Pos)            /*!< HSUSBH_T::HCINTMSK: NakMsk Mask       */

#define HSUSBH_HCINTMSK_AckMsk_Pos      (5)                                               /*!< HSUSBH_T::HCINTMSK: AckMsk Position   */
#define HSUSBH_HCINTMSK_AckMsk_Msk      (0x1ul << HSUSBH_HCINTMSK_AckMsk_Pos)            /*!< HSUSBH_T::HCINTMSK: AckMsk Mask       */

#define HSUSBH_HCINTMSK_NyetMsk_Pos     (6)                                               /*!< HSUSBH_T::HCINTMSK: NyetMsk Position  */
#define HSUSBH_HCINTMSK_NyetMsk_Msk     (0x1ul << HSUSBH_HCINTMSK_NyetMsk_Pos)           /*!< HSUSBH_T::HCINTMSK: NyetMsk Mask      */

#define HSUSBH_HCINTMSK_XactErrMsk_Pos  (7)                                               /*!< HSUSBH_T::HCINTMSK: XactErrMsk Position*/
#define HSUSBH_HCINTMSK_XactErrMsk_Msk  (0x1ul << HSUSBH_HCINTMSK_XactErrMsk_Pos)        /*!< HSUSBH_T::HCINTMSK: XactErrMsk Mask   */

#define HSUSBH_HCINTMSK_BblErrMsk_Pos   (8)                                               /*!< HSUSBH_T::HCINTMSK: BblErrMsk Position*/
#define HSUSBH_HCINTMSK_BblErrMsk_Msk   (0x1ul << HSUSBH_HCINTMSK_BblErrMsk_Pos)         /*!< HSUSBH_T::HCINTMSK: BblErrMsk Mask    */

#define HSUSBH_HCINTMSK_FrmOvrunMsk_Pos (9)                                               /*!< HSUSBH_T::HCINTMSK: FrmOvrunMsk Position*/
#define HSUSBH_HCINTMSK_FrmOvrunMsk_Msk (0x1ul << HSUSBH_HCINTMSK_FrmOvrunMsk_Pos)       /*!< HSUSBH_T::HCINTMSK: FrmOvrunMsk Mask  */

#define HSUSBH_HCINTMSK_DataTglErrMsk_Pos (10)                                            /*!< HSUSBH_T::HCINTMSK: DataTglErrMsk Position*/
#define HSUSBH_HCINTMSK_DataTglErrMsk_Msk (0x1ul << HSUSBH_HCINTMSK_DataTglErrMsk_Pos)   /*!< HSUSBH_T::HCINTMSK: DataTglErrMsk Mask*/

#define HSUSBH_HCTSIZ_XferSize_Pos      (0)                                               /*!< HSUSBH_T::HCTSIZ: XferSize Position   */
#define HSUSBH_HCTSIZ_XferSize_Msk      (0x7fffful << HSUSBH_HCTSIZ_XferSize_Pos)        /*!< HSUSBH_T::HCTSIZ: XferSize Mask       */

#define HSUSBH_HCTSIZ_PktCnt_Pos        (19)                                              /*!< HSUSBH_T::HCTSIZ: PktCnt Position     */
#define HSUSBH_HCTSIZ_PktCnt_Msk        (0x3fful << HSUSBH_HCTSIZ_PktCnt_Pos)            /*!< HSUSBH_T::HCTSIZ: PktCnt Mask         */

#define HSUSBH_HCTSIZ_Pid_Pos           (29)                                              /*!< HSUSBH_T::HCTSIZ: Pid Position        */
#define HSUSBH_HCTSIZ_Pid_Msk           (0x3ul << HSUSBH_HCTSIZ_Pid_Pos)                 /*!< HSUSBH_T::HCTSIZ: Pid Mask            */

#define HSUSBH_HCTSIZ_DoPng_Pos         (31)                                              /*!< HSUSBH_T::HCTSIZ: DoPng Position      */
#define HSUSBH_HCTSIZ_DoPng_Msk         (0x1ul << HSUSBH_HCTSIZ_DoPng_Pos)               /*!< HSUSBH_T::HCTSIZ: DoPng Mask          */

#define HSUSBH_HCDMA_DMAAddr_Pos        (0)                                               /*!< HSUSBH_T::HCDMA: DMAAddr Position     */
#define HSUSBH_HCDMA_DMAAddr_Msk        (0xfffffffful << HSUSBH_HCDMA_DMAAddr_Pos)       /*!< HSUSBH_T::HCDMA: DMAAddr Mask         */

#define HSUSBH_PCGCCTL_StopPclk_Pos      (0)                                               /*!< HSUSBH_T::PCGCCTL: StopPclk Position   */
#define HSUSBH_PCGCCTL_StopPclk_Msk      (0x1ul << HSUSBH_PCGCCTL_StopPclk_Pos)            /*!< HSUSBH_T::PCGCCTL: StopPclk Mask       */

#define HSUSBH_PCGCCTL_RstPdwnModule_Pos (3)                                               /*!< HSUSBH_T::PCGCCTL: RstPdwnModule Position*/
#define HSUSBH_PCGCCTL_RstPdwnModule_Msk (0x1ul << HSUSBH_PCGCCTL_RstPdwnModule_Pos)       /*!< HSUSBH_T::PCGCCTL: RstPdwnModule Mask  */

#define HSUSBH_PCGCCTL_PhySleep_Pos      (6)                                               /*!< HSUSBH_T::PCGCCTL: PhySleep Position   */
#define HSUSBH_PCGCCTL_PhySleep_Msk      (0x1ul << HSUSBH_PCGCCTL_PhySleep_Pos)            /*!< HSUSBH_T::PCGCCTL: PhySleep Mask       */

#define HSUSBH_PCGCCTL_L1Suspended_Pos   (7)                                               /*!< HSUSBH_T::PCGCCTL: L1Suspended Position*/
#define HSUSBH_PCGCCTL_L1Suspended_Msk   (0x1ul << HSUSBH_PCGCCTL_L1Suspended_Pos)         /*!< HSUSBH_T::PCGCCTL: L1Suspended Mask    */

/** @} HSUSBH_CONST */
/** @} end of HSUSBH register group */
/** @} end of REGISTER group */

#if defined ( __CC_ARM   )
    #pragma no_anon_unions
#endif

#endif /* __HSUSBH_REG_H__ */
