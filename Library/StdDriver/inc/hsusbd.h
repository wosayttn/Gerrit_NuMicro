/**************************************************************************//**
 * @file     hsusbd.h
 * @version  V1.00
 * @brief    HSUSBD driver header file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
 ****************************************************************************/

#ifndef __HSUSBD_H__
#define __HSUSBD_H__
#include "NuMicro.h"
#ifdef __cplusplus
extern "C"
{
#endif
/** @addtogroup Standard_Driver Standard Driver
  @{
*/

/** @addtogroup HSUSBD_Driver HSUSBD Driver
  @{
*/

/** @addtogroup HSUSBD_EXPORTED_CONSTANTS HSUSBD Exported Constants
  @{
*/

/** @cond HIDDEN_SYMBOLS */
#define HSUSBD_MAX_EP     12ul

#define Maximum(a,b)    (a)>(b) ? (a) : (b)
#define Minimum(a,b)    (((a)<(b)) ? (a) : (b))

#define CEP     0xfful    /*!< Control Endpoint  \hideinitializer */
#define EPA     0ul       /*!< Endpoint A  \hideinitializer */
#define EPB     1ul       /*!< Endpoint B  \hideinitializer */
#define EPC     2ul       /*!< Endpoint C  \hideinitializer */
#define EPD     3ul       /*!< Endpoint D  \hideinitializer */
#define EPE     4ul       /*!< Endpoint E  \hideinitializer */
#define EPF     5ul       /*!< Endpoint F  \hideinitializer */
#define EPG     6ul       /*!< Endpoint G  \hideinitializer */
#define EPH     7ul       /*!< Endpoint H  \hideinitializer */
#define EPI     8ul       /*!< Endpoint I  \hideinitializer */
#define EPJ     9ul       /*!< Endpoint J  \hideinitializer */
#define EPK     10ul      /*!< Endpoint K  \hideinitializer */
#define EPL     11ul      /*!< Endpoint L  \hideinitializer */

/** @endcond HIDDEN_SYMBOLS */
/********************* Bit definition of CEPCTL register **********************/
#define HSUSBD_CEPCTL_NAKCLR                    ((uint32_t)0x00000000ul)      /*!<NAK clear  \hideinitializer */
#define HSUSBD_CEPCTL_STALL                     ((uint32_t)0x00000002ul)      /*!<Stall  \hideinitializer */
#define HSUSBD_CEPCTL_ZEROLEN                   ((uint32_t)0x00000004ul)      /*!<Zero length packet  \hideinitializer */
#define HSUSBD_CEPCTL_FLUSH                     ((uint32_t)0x00000008ul)      /*!<CEP flush  \hideinitializer */

/********************* Bit definition of EPxRSPCTL register **********************/
#define HSUSBD_EP_RSPCTL_FLUSH                  ((uint32_t)0x00000001ul)      /*!<Buffer Flush  \hideinitializer */
#define HSUSBD_EP_RSPCTL_MODE_AUTO              ((uint32_t)0x00000000ul)      /*!<Auto-Validate Mode  \hideinitializer */
#define HSUSBD_EP_RSPCTL_MODE_MANUAL            ((uint32_t)0x00000002ul)      /*!<Manual-Validate Mode  \hideinitializer */
#define HSUSBD_EP_RSPCTL_MODE_FLY               ((uint32_t)0x00000004ul)      /*!<Fly Mode  \hideinitializer */
#define HSUSBD_EP_RSPCTL_MODE_MASK              ((uint32_t)0x00000006ul)      /*!<Mode Mask  \hideinitializer */
#define HSUSBD_EP_RSPCTL_TOGGLE                 ((uint32_t)0x00000008ul)      /*!<Clear Toggle bit  \hideinitializer */
#define HSUSBD_EP_RSPCTL_HALT                   ((uint32_t)0x00000010ul)      /*!<Endpoint halt  \hideinitializer */
#define HSUSBD_EP_RSPCTL_ZEROLEN                ((uint32_t)0x00000020ul)      /*!<Zero length packet IN  \hideinitializer */
#define HSUSBD_EP_RSPCTL_SHORTTXEN              ((uint32_t)0x00000040ul)      /*!<Packet end  \hideinitializer */
#define HSUSBD_EP_RSPCTL_DISBUF                 ((uint32_t)0x00000080ul)      /*!<Disable buffer  \hideinitializer */

/********************* Bit definition of EPxCFG register **********************/
#define HSUSBD_EP_CFG_VALID                     ((uint32_t)0x00000001ul)      /*!<Endpoint Valid  \hideinitializer */
#define HSUSBD_EP_CFG_TYPE_BULK                 ((uint32_t)0x00000002ul)      /*!<Endpoint type - bulk  \hideinitializer */
#define HSUSBD_EP_CFG_TYPE_INT                  ((uint32_t)0x00000004ul)      /*!<Endpoint type - interrupt  \hideinitializer */
#define HSUSBD_EP_CFG_TYPE_ISO                  ((uint32_t)0x00000006ul)      /*!<Endpoint type - isochronous  \hideinitializer */
#define HSUSBD_EP_CFG_TYPE_MASK                 ((uint32_t)0x00000006ul)      /*!<Endpoint type mask  \hideinitializer */
#define HSUSBD_EP_CFG_DIR_OUT                   ((uint32_t)0x00000000ul)      /*!<OUT endpoint  \hideinitializer */
#define HSUSBD_EP_CFG_DIR_IN                    ((uint32_t)0x00000008ul)      /*!<IN endpoint  \hideinitializer */

/********************* Bit definition of BCDC register **********************/
#define HSUSBD_BCDC_DETMOD_IDLE                 ((uint32_t)0x00000000ul)      /*!<Idle  \hideinitializer */
#define HSUSBD_BCDC_DETMOD_VBUS                 ((uint32_t)0x00000002ul)      /*!<Vbus detect  \hideinitializer */
#define HSUSBD_BCDC_DETMOD_DCD                  ((uint32_t)0x00000004ul)      /*!<Data contact detect  \hideinitializer */
#define HSUSBD_BCDC_DETMOD_PD                   ((uint32_t)0x00000006ul)      /*!<Primary detect  \hideinitializer */
#define HSUSBD_BCDC_DETMOD_SD                   ((uint32_t)0x00000008ul)      /*!<Secondary detect  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_VBUS_UNREACH         ((uint32_t)0x00000000ul)      /*!<Vbus unreach  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_VBUS_REACH           ((uint32_t)0x00000010ul)      /*!<Vbus reach  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_DCD_DATA_UNCONTACT   ((uint32_t)0x00000000ul)      /*!<Data pin uncontact  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_DCD_DATA_CONTACT     ((uint32_t)0x00000010ul)      /*!<Data pin contact  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_PD_SDP_NUSP          ((uint32_t)0x00000000ul)      /*!<SDP or NUSP  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_PD_DCP_CDP           ((uint32_t)0x00000010ul)      /*!<DCP or CDP  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_SD_CDP               ((uint32_t)0x00000000ul)      /*!<CDP  \hideinitializer */
#define HSUSBD_BCDC_DETSTS_SD_DCP               ((uint32_t)0x00000010ul)      /*!<DCP  \hideinitializer */

/*---------------------------------------------------------------------------------------------------------*/
/* HSUSBD Define Error Code                                                                                */
/*---------------------------------------------------------------------------------------------------------*/
#define HSUSBD_TIMEOUT                          (SystemCoreClock/(uint32_t)1000UL)  /*!< HSUSBD time-out counter (1 second time-out) \hideinitializer */
#define HSUSBD_OK                               ( 0L)                         /*!< HSUSBD operation OK \hideinitializer */
#define HSUSBD_ERR_FAIL                         (-1L)                         /*!< HSUSBD operation failed \hideinitializer */
#define HSUSBD_ERR_TIMEOUT                      (-2L)                         /*!< HSUSBD operation abort due to timeout error \hideinitializer */

/** @} end of group HSUSBD_EXPORTED_CONSTANTS */

/** @addtogroup HSUSBD_EXPORTED_STRUCT HSUSBD Exported Struct
  @{
*/


typedef struct HSUSBD_CMD_STRUCT
{
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;

} S_HSUSBD_CMD_T; /*!<USB Setup Packet Structure */


typedef struct s_hsusbd_info
{
    uint8_t *gu8DevDesc;            /*!< Device descriptor */
    uint8_t *gu8ConfigDesc;         /*!< Config descriptor */
    uint8_t **gu8StringDesc;        /*!< Pointer for USB String Descriptor pointers */
    uint8_t *gu8QualDesc;           /*!< Qualifier descriptor */
    uint8_t *gu8FullConfigDesc;     /*!< Full Speed Config descriptor */
    uint8_t *gu8HSOtherConfigDesc;  /*!< Other Speed Config descriptor */
    uint8_t *gu8FSOtherConfigDesc;  /*!< Other Speed Config descriptor */
    uint8_t *gu8BosDesc;            /*!< Pointer for USB BOS Descriptor */
    uint8_t **gu8HidReportDesc;     /*!< Pointer for HID Report descriptor */
    uint32_t *gu32HidReportSize;    /*!< Pointer for HID Report descriptor Size */
    uint32_t *gu32ConfigHidDescIdx; /*!< Pointer for HID Descriptor start index */
    uint32_t u32NumStringDesc;      /*!< Number of elements in gu8StringDesc */
    uint32_t u32NumHidReports;      /*!< Number of elements in gu8HidReportDesc/gu32HidReportSize */
    uint32_t u32NumHidInterfaces;   /*!< Number of elements in gu32ConfigHidDescIdx */

} S_HSUSBD_INFO_T; /*!<USB Information Structure */


/** @} end of group HSUSBD_EXPORTED_STRUCT */

/** @cond HIDDEN_SYMBOLS */
/* USB Request Type */
#define REQ_STANDARD        0x00ul
#define REQ_CLASS           0x20ul
#define REQ_VENDOR          0x40ul

/* USB Standard Request */
#define GET_STATUS          0x00ul
#define CLEAR_FEATURE       0x01ul
#define SET_FEATURE         0x03ul
#define SET_ADDRESS         0x05ul
#define GET_DESCRIPTOR      0x06ul
#define SET_DESCRIPTOR      0x07ul
#define GET_CONFIGURATION   0x08ul
#define SET_CONFIGURATION   0x09ul
#define GET_INTERFACE       0x0Aul
#define SET_INTERFACE       0x0Bul
#define SYNC_FRAME          0x0Cul

/* USB Descriptor Type */
#define DESC_DEVICE         0x01ul
#define DESC_CONFIG         0x02ul
#define DESC_STRING         0x03ul
#define DESC_INTERFACE      0x04ul
#define DESC_ENDPOINT       0x05ul
#define DESC_QUALIFIER      0x06ul
#define DESC_OTHERSPEED     0x07ul
#define DESC_IFPOWER        0x08ul
#define DESC_OTG            0x09ul
#define DESC_BOS            0x0Ful
#define DESC_CAPABILITY     0x10ul

/* USB Device Capability Type */
#define CAP_WIRELESS        0x01ul
#define CAP_USB20_EXT       0x02ul

/* USB HID Descriptor Type */
#define DESC_HID            0x21ul
#define DESC_HID_RPT        0x22ul

/* USB Descriptor Length */
#define LEN_DEVICE          18ul
#define LEN_QUALIFIER       10ul
#define LEN_CONFIG          9ul
#define LEN_INTERFACE       9ul
#define LEN_ENDPOINT        7ul
#define LEN_OTG             5ul
#define LEN_BOS             5ul
#define LEN_HID             9ul
#define LEN_CCID            0x36ul
#define LEN_BOSCAP          7ul

/* USB Endpoint Type */
#define EP_ISO              0x01
#define EP_BULK             0x02
#define EP_INT              0x03

#define EP_INPUT            0x80
#define EP_OUTPUT           0x00

/* USB Feature Selector */
#define FEATURE_DEVICE_REMOTE_WAKEUP    0x01ul
#define FEATURE_ENDPOINT_HALT           0x00ul
/** @endcond HIDDEN_SYMBOLS */

/** @cond HIDDEN_SYMBOLS */
typedef void (*HSUSBD_VENDOR_REQ)(void); /*!<USB Vendor request callback function */
typedef void (*HSUSBD_CLASS_REQ)(void); /*!<USB Class request callback function */
typedef void (*HSUSBD_SET_INTERFACE_REQ)(uint32_t u32AltInterface); /*!<USB Standard request "Set Interface" callback function */
extern HSUSBD_VENDOR_REQ g_hsusbd_pfnVendorRequest;
extern HSUSBD_CLASS_REQ g_hsusbd_pfnClassRequest;
extern HSUSBD_SET_INTERFACE_REQ g_hsusbd_pfnSetInterface;
extern uint32_t g_u32HsEpStallLock;
extern uint8_t volatile g_hsusbd_Configured;
extern uint8_t g_hsusbd_ShortPacket;
extern uint8_t g_hsusbd_CtrlZero;
extern uint8_t g_hsusbd_UsbAddr;
extern uint32_t volatile g_hsusbd_DmaDone;
extern uint32_t g_hsusbd_CtrlInSize;
extern S_HSUSBD_INFO_T gsHSInfo;
extern S_HSUSBD_INFO_T *g_hsusbd_sInfo;
extern S_HSUSBD_CMD_T gUsbCmd;
extern volatile uint8_t g_hsusbd_RemoteWakeupEn;
/** @endcond HIDDEN_SYMBOLS */


/** @addtogroup HSUSBD_EXPORTED_FUNCTIONS HSUSBD Exported Functions
  @{
*/

#define HSUSBD_ENABLE_USB()               ((uint32_t)(HSUSBD->PHYCTL |= (HSUSBD_PHYCTL_PHYEN_Msk|HSUSBD_PHYCTL_DPPUEN_Msk))) /*!<Enable USB  \hideinitializer */
#define HSUSBD_DISABLE_USB()              ((uint32_t)(HSUSBD->PHYCTL &= ~HSUSBD_PHYCTL_DPPUEN_Msk)) /*!<Disable USB  \hideinitializer */
#define HSUSBD_ENABLE_PHY()               ((uint32_t)(HSUSBD->PHYCTL |= HSUSBD_PHYCTL_PHYEN_Msk)) /*!<Enable PHY  \hideinitializer */
#define HSUSBD_DISABLE_PHY()              ((uint32_t)(HSUSBD->PHYCTL &= ~HSUSBD_PHYCTL_PHYEN_Msk)) /*!<Disable PHY  \hideinitializer */
#define HSUSBD_SET_SE0()                  ((uint32_t)(HSUSBD->PHYCTL &= ~HSUSBD_PHYCTL_DPPUEN_Msk)) /*!<Enable SE0, Force USB PHY Transceiver to Drive SE0  \hideinitializer */
#define HSUSBD_CLR_SE0()                  ((uint32_t)(HSUSBD->PHYCTL |= HSUSBD_PHYCTL_DPPUEN_Msk)) /*!<Disable SE0  \hideinitializer */
#define HSUSBD_SET_ADDR(addr)             (HSUSBD->FADDR = (addr)) /*!<Set USB address  \hideinitializer */
#define HSUSBD_GET_ADDR()                 ((uint32_t)(HSUSBD->FADDR)) /*!<Get USB address  \hideinitializer */
#define HSUSBD_ENABLE_USB_INT(intr)       (HSUSBD->GINTEN = (intr)) /*!<Enable USB Interrupt  \hideinitializer */
#define HSUSBD_ENABLE_BUS_INT(intr)       (HSUSBD->BUSINTEN = (intr)) /*!<Enable BUS Interrupt  \hideinitializer */
#define HSUSBD_GET_BUS_INT_FLAG()         (HSUSBD->BUSINTSTS)        /*!<Get Bus interrupt flag  \hideinitializer */
#define HSUSBD_CLR_BUS_INT_FLAG(flag)     (HSUSBD->BUSINTSTS = (flag)) /*!<Clear Bus interrupt flag  \hideinitializer */
#define HSUSBD_ENABLE_CEP_INT(intr)       (HSUSBD->CEPINTEN = (intr)) /*!<Enable CEP Interrupt  \hideinitializer */
#define HSUSBD_CLR_CEP_INT_FLAG(flag)     (HSUSBD->CEPINTSTS = (flag)) /*!<Clear CEP interrupt flag  \hideinitializer */
#define HSUSBD_SET_CEP_STATE(flag)        (HSUSBD->CEPCTL = (flag)) /*!<Set CEP state  \hideinitializer */
#define HSUSBD_START_CEP_IN(size)         (HSUSBD->CEPTXCNT = (size)) /*!<Start CEP IN Transfer  \hideinitializer */
#define HSUSBD_SET_MAX_PAYLOAD(ep, size)  (HSUSBD->EP[(ep)].EPMPS = (size)) /*!<Set EPx Maximum Packet Size  \hideinitializer */
#define HSUSBD_ENABLE_EP_INT(ep, intr)    (HSUSBD->EP[(ep)].EPINTEN = (intr)) /*!<Enable EPx Interrupt  \hideinitializer */
#define HSUSBD_GET_EP_INT_FLAG(ep)        (HSUSBD->EP[(ep)].EPINTSTS) /*!<Get EPx interrupt flag  \hideinitializer */
#define HSUSBD_CLR_EP_INT_FLAG(ep, flag)  (HSUSBD->EP[(ep)].EPINTSTS = (flag)) /*!<Clear EPx interrupt flag  \hideinitializer */
#define HSUSBD_SET_DMA_LEN(len)           (HSUSBD->DMACNT = (len)) /*!<Set DMA transfer length  \hideinitializer */
#define HSUSBD_SET_DMA_ADDR(addr)         (HSUSBD->DMAADDR = (addr)) /*!<Set DMA transfer address  \hideinitializer */
#define HSUSBD_SET_DMA_READ(epnum)        (HSUSBD->DMACTL = (HSUSBD->DMACTL & ~HSUSBD_DMACTL_EPNUM_Msk) | HSUSBD_DMACTL_DMARD_Msk | (epnum) | HSUSBD_DMACTL_SVINEP_Msk) /*!<Set DMA transfer type to read \hideinitializer */
#define HSUSBD_SET_DMA_WRITE(epnum)       (HSUSBD->DMACTL = (HSUSBD->DMACTL & ~(HSUSBD_DMACTL_EPNUM_Msk | HSUSBD_DMACTL_DMARD_Msk | HSUSBD_DMACTL_SVINEP_Msk)) | (epnum)) /*!<Set DMA transfer type to write \hideinitializer */
#define HSUSBD_ENABLE_DMA()               (HSUSBD->DMACTL |= HSUSBD_DMACTL_DMAEN_Msk) /*!<Enable DMA transfer  \hideinitializer */
#define HSUSBD_IS_ATTACHED()              ((uint32_t)(HSUSBD->PHYCTL & HSUSBD_PHYCTL_VBUSDET_Msk)) /*!<Check cable connect state  \hideinitializer */
#define HSUSBD_ENABLE_BCD()               ((uint32_t)(HSUSBD->BCDC |= HSUSBD_BCDC_BCDEN_Msk)) /*!<Enable BCD  \hideinitializer */
#define HSUSBD_DISABLE_BCD()              ((uint32_t)(HSUSBD->BCDC &= ~HSUSBD_BCDC_BCDEN_Msk)) /*!<Disable BCD  \hideinitializer */
#define HSUSBD_ENABLE_LPM()               ((uint32_t)(HSUSBD->LPMCSR |= HSUSBD_LPMCSR_LPMEN_Msk)) /*!<Enable LPM  \hideinitializer */
#define HSUSBD_DISABLE_LPM()              ((uint32_t)(HSUSBD->LPMCSR &= ~HSUSBD_LPMCSR_LPMEN_Msk)) /*!<Disable LPM  \hideinitializer */
#define HSUSBD_ENABLE_LPMSLEEP()          ((uint32_t)(HSUSBD->LPMCSR |= HSUSBD_LPMCSR_LPMSLEEPEN_Pos)) /*!<Enable LPMSLEEP  \hideinitializer */
#define HSUSBD_DISABLE_LPMSLEEP()         ((uint32_t)(HSUSBD->LPMCSR &= ~HSUSBD_LPMCSR_LPMSLEEPEN_Pos)) /*!<Disable LPMSLEEP  \hideinitializer */
#define HSUSBD_ENABLE_HS_HANDSHAKE()      ((uint32_t)(HSUSBD->OPER |= HSUSBD_OPER_HISHSEN_Msk)) /*!<Enable HISHSEN  \hideinitializer */
#define HSUSBD_DISABLE_HS_HANDSHAKE()     ((uint32_t)(HSUSBD->OPER &= ~HSUSBD_OPER_HISHSEN_Msk)) /*!<Disable HISHSEN  \hideinitializer */
#define SET_HSUSBDROLE()                  ((uint32_t)(SYS->HSUSBPHYCTL &= ~SYS_HSUSBPHYCTL_HSUSBROLE_Msk)) /*!<Set HSUSB role to HSUSBD  \hideinitializer */

/**
  * @brief  HSUSBD_memcpy, Copy bytes hardware limitation
  * @param[in]  u8Dst   Destination pointer.
  * @param[in]  u8Src   Source pointer.
  * @param[in]  u32Size Copy size.
  * @retval None.
  */
__STATIC_INLINE void HSUSBD_MemCopy(uint8_t u8Dst[], const uint8_t u8Src[], uint32_t u32Size)
{
    uint32_t i = 0UL;

    while (i < u32Size)
    {
        u8Dst[i] = u8Src[i];
        i++;
    }
}

/**
 * @brief       Enable HSUSB PHY
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to enable the HSUSB (High-Speed USB) PHY (Physical Layer)
 *              The register write-protection function should be disabled before using this function.
 */
__STATIC_INLINE void SYS_Enable_HSUSB_PHY(void)
{
    uint32_t i;

    /* Set HSOTG PHY to the reset status */
    SYS->HSUSBPHYCTL = (SYS->HSUSBPHYCTL & ~SYS_HSUSBPHYCTL_HSUSBACT_Msk) | SYS_HSUSBPHYCTL_HSUSBEN_Msk;

    /* HSOTG PHY at reset mode at least 10us before changing to active mode */
    for (i = 0; i < 0x1000UL; i++)
    {
        volatile uint32_t dummy = 0UL;
        (void)dummy;
    }

    /* Set HSOTG PHY to active status */
    SYS->HSUSBPHYCTL |= SYS_HSUSBPHYCTL_HSUSBACT_Msk;
}

/**
 * @brief       Enable HSUSBD PHY
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to enable the HSUSBD (High-Speed USB device) PHY (Physical Layer)
 */
__STATIC_INLINE int32_t HSUSBD_Enable_PHY(void)
{
    uint32_t u32TimeOutCnt;

    /* Initial USB engine */
    HSUSBD_ENABLE_PHY();

    /* wait PHY clock ready */
    u32TimeOutCnt = HSUSBD_TIMEOUT;

    while ((HSUSBD->PHYCTL & HSUSBD_PHYCTL_PHYCLKSTB_Msk) == 0U)
    {
        if (--u32TimeOutCnt == 0UL)
        {
            return HSUSBD_ERR_TIMEOUT;
        }
    }

    return HSUSBD_OK;
}

/*-------------------------------------------------------------------------------------------*/
int32_t HSUSBD_Open(S_HSUSBD_INFO_T *param, HSUSBD_CLASS_REQ pfnClassReq, HSUSBD_SET_INTERFACE_REQ pfnSetInterface);
void HSUSBD_Start(void);
void HSUSBD_ProcessSetupPacket(void);
void HSUSBD_StandardRequest(void);
void HSUSBD_UpdateDeviceState(void);
void HSUSBD_PrepareCtrlIn(uint8_t pu8Buf[], uint32_t u32Size);
void HSUSBD_CtrlIn(void);
int32_t HSUSBD_CtrlOut(uint8_t pu8Buf[], uint32_t u32Size);
void HSUSBD_SwReset(void);
void HSUSBD_SetVendorRequest(HSUSBD_VENDOR_REQ pfnVendorReq);
void HSUSBD_ResetDMA(void);
void HSUSBD_SetEpBufAddr(uint32_t u32Ep, uint32_t u32Base, uint32_t u32Len);
void HSUSBD_ConfigEp(uint32_t u32Ep, uint32_t u32EpNum, uint32_t u32EpType, uint32_t u32EpDir);
void HSUSBD_SetEpStall(uint32_t u32Ep);
void HSUSBD_SetStall(uint32_t u32EpNum);
void HSUSBD_ClearEpStall(uint32_t u32Ep);
void HSUSBD_ClearStall(uint32_t u32EpNum);
uint32_t HSUSBD_GetEpStall(uint32_t u32Ep);
uint32_t HSUSBD_GetStall(uint32_t u32EpNum);

/** @} end of group HSUSBD_EXPORTED_FUNCTIONS */

/** @} end of group HSUSBD_Driver */

/** @} end of group Standard_Driver */

#ifdef __cplusplus
}

#endif

#endif /*__HSUSBD_H__ */
