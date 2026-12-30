/**************************************************************************//**
 * @file     hsusbd.c
 * @version  V1.00
 * @brief    HSUSBD driver source file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/
#include <string.h>
#include "NuMicro.h"

/** @addtogroup Standard_Driver Standard Driver
  @{
*/

/** @addtogroup HSUSBD_Driver HSUSBD Driver
  @{
*/

/** @addtogroup HSUSBD_EXPORTED_FUNCTIONS HSUSBD Exported Functions
  @{
*/

/*--------------------------------------------------------------------------*/
/** @cond HIDDEN_SYMBOLS */
/* Global variables for Control Pipe */
S_HSUSBD_CMD_T gUsbCmd;
S_HSUSBD_INFO_T *g_hsusbd_sInfo;

HSUSBD_VENDOR_REQ g_hsusbd_pfnVendorRequest = ((void *)0);
HSUSBD_CLASS_REQ g_hsusbd_pfnClassRequest = ((void *)0);
HSUSBD_SET_INTERFACE_REQ g_hsusbd_pfnSetInterface = ((void *)0);
uint32_t g_u32HsEpStallLock = 0UL;       /* Bit map flag to lock specified EP when SET_FEATURE */

static uint8_t *g_hsusbd_CtrlInPointer = ((void *)0);
static uint32_t g_hsusbd_CtrlMaxPktSize = 64UL;
static uint8_t g_hsusbd_UsbConfig = 0U;
static uint8_t g_hsusbd_EnableTestMode = 0U;
static uint8_t g_hsusbd_TestSelector = 0U;

volatile uint8_t g_hsusbd_RemoteWakeupEn = 0U;

uint8_t volatile g_hsusbd_Configured = 0U;
uint8_t g_hsusbd_CtrlZero = 0U;
uint8_t g_hsusbd_UsbAddr = 0U;
uint8_t g_hsusbd_ShortPacket = 0U;
uint32_t volatile g_hsusbd_DmaDone = 0UL;
uint32_t g_hsusbd_CtrlInSize = 0UL;
/** @endcond HIDDEN_SYMBOLS */

/**
 * @brief       HSUSBD Initial
 *
 * @param[in]   param               Descriptor
 * @param[in]   pfnClassReq         Class Request Callback Function
 * @param[in]   pfnSetInterface     SetInterface Request Callback Function
 *
 * @retval      HSUSBD_OK           HSUSBD operation OK.
 * @retval      HSUSBD_ERR_TIMEOUT  HSUSBD operation abort due to timeout error.
 *
 * @details     This function is used to initial HSUSBD.
 */
int32_t HSUSBD_Open(S_HSUSBD_INFO_T *param, HSUSBD_CLASS_REQ pfnClassReq, HSUSBD_SET_INTERFACE_REQ pfnSetInterface)
{
    uint32_t u32TimeOutCnt;

    g_hsusbd_sInfo = param;
    g_hsusbd_pfnClassRequest = pfnClassReq;
    g_hsusbd_pfnSetInterface = pfnSetInterface;

    /* get EP0 maximum packet size */
    g_hsusbd_CtrlMaxPktSize = g_hsusbd_sInfo->gu8DevDesc[7];

    /* Initial USB engine */
    HSUSBD_ENABLE_PHY();

    /* wait PHY clock ready */
    u32TimeOutCnt = HSUSBD_TIMEOUT;

    while ((HSUSBD->PHYCTL & HSUSBD_PHYCTL_PHYCLKSTB_Msk) == 0U)
    {
        if (--u32TimeOutCnt == 0U)
        {
            return HSUSBD_ERR_TIMEOUT;
        }
    }

    HSUSBD->OPER &= ~HSUSBD_OPER_HISPDEN_Msk;   /* full-speed */

    return HSUSBD_OK;
}

/**
 * @brief       HSUSBD Start
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to start transfer
 */
void HSUSBD_Start(void)
{
    HSUSBD->OPER = HSUSBD_OPER_HISPDEN_Msk;   /* High-speed */
    HSUSBD_CLR_SE0();
    HSUSBD->OPER |= HSUSBD_OPER_HISHSEN_Msk;  /* Start high speed handshake*/
}

/**
 * @brief       Process Setup Packet
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to process Setup packet.
 */
void HSUSBD_ProcessSetupPacket(void)
{
    /* Setup packet process */
    gUsbCmd.bmRequestType = (uint8_t)(HSUSBD->SETUP1_0 & 0xffUL);
    gUsbCmd.bRequest = (uint8_t)((HSUSBD->SETUP1_0 >> 8) & 0xffUL);
    gUsbCmd.wValue = (uint16_t)HSUSBD->SETUP3_2;
    gUsbCmd.wIndex = (uint16_t)HSUSBD->SETUP5_4;
    gUsbCmd.wLength = (uint16_t)HSUSBD->SETUP7_6;

    /* USB device request in setup packet: offset 0, D[6..5]: 0=Standard, 1=Class, 2=Vendor, 3=Reserved */
    switch (gUsbCmd.bmRequestType & 0x60UL)
    {
        case REQ_STANDARD:
        {
            HSUSBD_StandardRequest();
            break;
        }

        case REQ_CLASS:
        {
            if (g_hsusbd_pfnClassRequest != ((void *)0))
            {
                g_hsusbd_pfnClassRequest();
            }

            break;
        }

        case REQ_VENDOR:
        {
            if (g_hsusbd_pfnVendorRequest != ((void *)0))
            {
                g_hsusbd_pfnVendorRequest();
            }

            break;
        }

        default:
        {
            /* Setup error, stall the device */
            HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
            break;
        }
    }
}

/**
 * @brief       Get Descriptor request
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to process GetDescriptor request.
 */
static int HSUSBD_GetDescriptor(void)
{
    uint32_t u32Len;
    uint8_t u8Stall = 0U;

    u32Len = gUsbCmd.wLength;
    g_hsusbd_CtrlZero = (uint8_t)0UL;

    switch ((gUsbCmd.wValue & 0xff00UL) >> 8)
    {
        /* Get Device Descriptor */
        case DESC_DEVICE:
        {
            u32Len = Minimum(u32Len, LEN_DEVICE);
            HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8DevDesc, u32Len);
            break;
        }

        /* Get Configuration Descriptor */
        case DESC_CONFIG:
        {
            uint32_t u32TotalLen;

            if (HSUSBD->OPER & HSUSBD_OPER_CURSPD_Msk)
            {
                if (g_hsusbd_sInfo->gu8ConfigDesc == ((void *)0))
                {
                    u8Stall = 1U;
                    break;
                }

                u32TotalLen = g_hsusbd_sInfo->gu8ConfigDesc[3];
                u32TotalLen = g_hsusbd_sInfo->gu8ConfigDesc[2] + (u32TotalLen << 8);

                if (u32Len > u32TotalLen)
                {
                    u32Len = u32TotalLen;

                    if ((g_hsusbd_CtrlMaxPktSize != 0U) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                    {
                        g_hsusbd_CtrlZero = (uint8_t)1UL;
                    }
                }

                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8ConfigDesc, u32Len);
            }
            else
            {
                if (g_hsusbd_sInfo->gu8FullConfigDesc == ((void *)0))
                {
                    u8Stall = 1U;
                    break;
                }

                u32TotalLen = g_hsusbd_sInfo->gu8FullConfigDesc[3];
                u32TotalLen = g_hsusbd_sInfo->gu8FullConfigDesc[2] + (u32TotalLen << 8);

                if (u32Len > u32TotalLen)
                {
                    u32Len = u32TotalLen;

                    if ((g_hsusbd_CtrlMaxPktSize != 0U) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                    {
                        g_hsusbd_CtrlZero = (uint8_t)1UL;
                    }
                }

                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8FullConfigDesc, u32Len);
            }

            break;
        }

#ifdef SUPPORT_LPM

        /* Get BOS Descriptor */
        case DESC_BOS:
        {
            if (g_hsusbd_sInfo->gu8BosDesc == ((void *)0))
            {
                u8Stall = 1U;
            }
            else
            {
                u32Len = Minimum(u32Len, LEN_BOS + LEN_BOSCAP);
                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8BosDesc, u32Len);
            }

            break;
        }

#endif

        /* Get Qualifier Descriptor */
        case DESC_QUALIFIER:
        {
            if (g_hsusbd_sInfo->gu8QualDesc == ((void *)0))
            {
                u8Stall = 1U;
            }
            else
            {
                u32Len = Minimum(u32Len, LEN_QUALIFIER);
                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8QualDesc, u32Len);
            }
            break;
        }

        /* Get Other Speed Descriptor - Full speed */
        case DESC_OTHERSPEED:
        {
            uint32_t u32TotalLen;

            if (HSUSBD->OPER & HSUSBD_OPER_CURSPD_Msk)
            {
                if (g_hsusbd_sInfo->gu8HSOtherConfigDesc == ((void *)0))
                {
                    u8Stall = 1U;
                    break;
                }

                u32TotalLen = g_hsusbd_sInfo->gu8HSOtherConfigDesc[3];
                u32TotalLen = g_hsusbd_sInfo->gu8HSOtherConfigDesc[2] + (u32TotalLen << 8);

                if (u32Len > u32TotalLen)
                {
                    u32Len = u32TotalLen;

                    if ((g_hsusbd_CtrlMaxPktSize != 0U) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                    {
                        g_hsusbd_CtrlZero = (uint8_t)1UL;
                    }
                }

                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8HSOtherConfigDesc, u32Len);
            }
            else
            {
                if (g_hsusbd_sInfo->gu8FSOtherConfigDesc == ((void *)0))
                {
                    u8Stall = 1U;
                    break;
                }

                u32TotalLen = g_hsusbd_sInfo->gu8FSOtherConfigDesc[3];
                u32TotalLen = g_hsusbd_sInfo->gu8FSOtherConfigDesc[2] + (u32TotalLen << 8);

                if (u32Len > u32TotalLen)
                {
                    u32Len = u32TotalLen;

                    if ((g_hsusbd_CtrlMaxPktSize != 0UL) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                    {
                        g_hsusbd_CtrlZero = (uint8_t)1UL;
                    }
                }

                HSUSBD_PrepareCtrlIn((uint8_t *)g_hsusbd_sInfo->gu8FSOtherConfigDesc, u32Len);
            }

            break;
        }

        /* Get HID Descriptor */
        case DESC_HID:
        {
            uint32_t u32ConfigDescOffset;   /* u32ConfigDescOffset is configuration descriptor offset (HID descriptor start index) */
            uint32_t u32TotalLen;
            uint8_t *pu8ConfigDesc;
            uint32_t u32Idx;

            for (u32Idx = 0UL; (u32Idx < g_hsusbd_sInfo->u32NumHidInterfaces) && (u32Idx != gUsbCmd.wIndex); u32Idx++) { }

            if ((u32Idx >= g_hsusbd_sInfo->u32NumHidInterfaces) || (g_hsusbd_sInfo->gu32ConfigHidDescIdx == NULL))
            {
                u8Stall = 1U;
                break;
            }

            if (HSUSBD->OPER & HSUSBD_OPER_CURSPD_Msk)
            {
                pu8ConfigDesc = (uint8_t *)g_hsusbd_sInfo->gu8ConfigDesc;
            }
            else
            {
                pu8ConfigDesc = (uint8_t *)g_hsusbd_sInfo->gu8FullConfigDesc;
            }

            if (pu8ConfigDesc == NULL)
            {
                u8Stall = 1U;
                break;
            }

            u32ConfigDescOffset = g_hsusbd_sInfo->gu32ConfigHidDescIdx[u32Idx];
            u32TotalLen = pu8ConfigDesc[2] | ((uint32_t)pu8ConfigDesc[3] << 8);

            if ((u32TotalLen < LEN_HID) ||
                    (u32ConfigDescOffset > (u32TotalLen - LEN_HID)) ||
                    (pu8ConfigDesc[u32ConfigDescOffset + 1UL] != DESC_HID))
            {
                u8Stall = 1U;
                break;
            }

            u32Len = Minimum(u32Len, LEN_HID);
            HSUSBD_PrepareCtrlIn(&pu8ConfigDesc[u32ConfigDescOffset], u32Len);
            break;
        }

        /* Get Report Descriptor */
        case DESC_HID_RPT:
        {
            uint8_t *pu8Desc;
            uint32_t u32Idx;

            for (u32Idx = 0UL; (u32Idx < g_hsusbd_sInfo->u32NumHidReports) && (u32Idx != gUsbCmd.wIndex); u32Idx++) { }

            if ((u32Idx >= g_hsusbd_sInfo->u32NumHidReports) || (g_hsusbd_sInfo->gu8HidReportDesc == NULL) || (g_hsusbd_sInfo->gu32HidReportSize == NULL))
            {
                u8Stall = 1U;
                break;
            }

            pu8Desc = g_hsusbd_sInfo->gu8HidReportDesc[u32Idx];

            if (pu8Desc == NULL)
            {
                u8Stall = 1U;
                break;
            }

            if (u32Len > g_hsusbd_sInfo->gu32HidReportSize[u32Idx])
            {
                u32Len = g_hsusbd_sInfo->gu32HidReportSize[u32Idx];

                if ((g_hsusbd_CtrlMaxPktSize != 0U) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                {
                    g_hsusbd_CtrlZero = (uint8_t)1UL;
                }
            }

            HSUSBD_PrepareCtrlIn(pu8Desc, u32Len);
            break;
        }

        /* Get String Descriptor */
        case DESC_STRING:
        {
            uint8_t *pu8Desc;
            uint32_t u32Idx;

            for (u32Idx = 0UL; (u32Idx < g_hsusbd_sInfo->u32NumStringDesc) && (u32Idx != (gUsbCmd.wValue & 0xffUL)); u32Idx++) { }

            if ((u32Idx >= g_hsusbd_sInfo->u32NumStringDesc) || (g_hsusbd_sInfo->gu8StringDesc == NULL))
            {
                u8Stall = 1U;
                break;
            }

            pu8Desc = g_hsusbd_sInfo->gu8StringDesc[u32Idx];

            if (pu8Desc == NULL)
            {
                u8Stall = 1U;
                break;
            }

            if (u32Len > pu8Desc[0])
            {
                u32Len = pu8Desc[0];

                if ((g_hsusbd_CtrlMaxPktSize != 0U) && ((u32Len % g_hsusbd_CtrlMaxPktSize) == 0UL))
                {
                    g_hsusbd_CtrlZero = (uint8_t)1UL;
                }
            }

            HSUSBD_PrepareCtrlIn(pu8Desc, u32Len);
            break;
        }

        default:
            u8Stall = 1U;
            break;
    }

    if (u8Stall)
    {
        /* Setup error, stall the device */
        HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
    }

    return (int)u8Stall;
}


/**
 * @brief       Process USB standard request
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to process USB Standard Request.
 */
void HSUSBD_StandardRequest(void)
{
    static uint8_t s_hsusbd_UsbAltInterface = 0U;
    /* clear global variables for new request */
    g_hsusbd_CtrlInPointer = ((void *)0);
    g_hsusbd_CtrlInSize = 0UL;

    if ((gUsbCmd.bmRequestType & 0x80UL) == 0x80UL)   /* request data transfer direction */
    {
        /* Device to host */
        switch (gUsbCmd.bRequest)
        {
            case GET_CONFIGURATION:
            {
                /* Return current configuration setting */
                HSUSBD_PrepareCtrlIn((uint8_t *)&g_hsusbd_UsbConfig, 1UL);

                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_INTKIF_Msk);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_INTKIEN_Msk);
                break;
            }

            case GET_DESCRIPTOR:
            {
                if (HSUSBD_GetDescriptor() == 0)
                {
                    HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_INTKIF_Msk);
                    HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_INTKIEN_Msk);
                }

                break;
            }

            case GET_INTERFACE:
            {
                /* Return current interface setting */
                HSUSBD_PrepareCtrlIn((uint8_t *)&s_hsusbd_UsbAltInterface, 1UL);

                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_INTKIF_Msk);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_INTKIEN_Msk);
                break;
            }

            case GET_STATUS:
            {
                static uint8_t buf[2];

                /* Device */
                if (gUsbCmd.bmRequestType == 0x80UL)
                {
                    uint8_t u8Tmp;
                    uint8_t u8Attr;

                    u8Tmp = (uint8_t)0UL;

                    if (HSUSBD->OPER & HSUSBD_OPER_CURSPD_Msk)
                    {
                        if (g_hsusbd_sInfo->gu8ConfigDesc == ((void *)0))
                        {
                            HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
                            break;
                        }
                        u8Attr = g_hsusbd_sInfo->gu8ConfigDesc[7];
                    }
                    else
                    {
                        if (g_hsusbd_sInfo->gu8FullConfigDesc == ((void *)0))
                        {
                            HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
                            break;
                        }
                        u8Attr = g_hsusbd_sInfo->gu8FullConfigDesc[7];
                    }

                    if ((u8Attr & 0x40UL) == 0x40UL)
                    {
                        u8Tmp |= (uint8_t)1UL; /* Self-Powered/Bus-Powered */
                    }

                    if ((u8Attr & 0x20UL) == 0x20UL)
                    {
                        u8Tmp |= (uint8_t)(g_hsusbd_RemoteWakeupEn << 1UL); /* Remote wake up */
                    }

                    buf[0] = u8Tmp;
                }
                /* Interface */
                else if (gUsbCmd.bmRequestType == 0x81UL)
                {
                    buf[0] = (uint8_t)0UL;
                }
                /* Endpoint */
                else if (gUsbCmd.bmRequestType == 0x82UL)
                {
                    uint8_t ep = (uint8_t)(gUsbCmd.wIndex & 0xfUL);
                    buf[0] = (HSUSBD_GetStall((uint32_t)ep) != 0U) ? (uint8_t)1 : (uint8_t)0;
                }
                else
                {
                    /* Not Supported */
                }

                buf[1] = (uint8_t)0UL;
                HSUSBD_PrepareCtrlIn(buf, 2UL);
                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_INTKIF_Msk);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_INTKIEN_Msk);
                break;
            }

            default:
            {
                /* Setup error, stall the device */
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
                break;
            }
        }
    }
    else
    {
        /* Host to device */
        switch (gUsbCmd.bRequest)
        {
            case CLEAR_FEATURE:
            {
                if ((gUsbCmd.wValue & 0xffUL) == FEATURE_ENDPOINT_HALT)
                {
                    /* EP number stall is not allow to be clear in MSC class "Error Recovery Test".
                       a flag: g_u32HsEpStallLock is added to support it */
                    uint32_t epNum = (uint32_t)(gUsbCmd.wIndex & 0xfUL);
                    uint32_t i;

                    for (i = 0UL; i < HSUSBD_MAX_EP; i++)
                    {
                        if ((((HSUSBD->EP[i].EPCFG & 0xf0UL) >> 4) == epNum) && ((g_u32HsEpStallLock & (1UL << i)) == 0UL))
                        {
                            HSUSBD->EP[i].EPRSPCTL = (HSUSBD->EP[i].EPRSPCTL & 0xefUL) | HSUSBD_EP_RSPCTL_TOGGLE;
                        }
                    }
                }
                else if ((gUsbCmd.wValue & 0xffUL) == FEATURE_DEVICE_REMOTE_WAKEUP)
                {
                    g_hsusbd_RemoteWakeupEn = (uint8_t)0UL;
                }
                else
                {
                    /* Not Supported */
                }

                /* Status stage */
                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_STSDONEIF_Msk);
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_NAKCLR);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_STSDONEIEN_Msk);
                break;
            }

            case SET_ADDRESS:
            {
                g_hsusbd_UsbAddr = (uint8_t)gUsbCmd.wValue;
                /* Status Stage */
                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_STSDONEIF_Msk);
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_NAKCLR);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_STSDONEIEN_Msk);
                break;
            }

            case SET_CONFIGURATION:
            {
                g_hsusbd_UsbConfig = (uint8_t)gUsbCmd.wValue;
                g_hsusbd_Configured = (uint8_t)1UL;
                /* Status stage */
                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_STSDONEIF_Msk);
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_NAKCLR);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_STSDONEIEN_Msk);
                break;
            }

            case SET_FEATURE:
            {
                if ((gUsbCmd.wValue & 0x3UL) == 2UL)    /* TEST_MODE */
                {
                    g_hsusbd_EnableTestMode = (uint8_t)1UL;
                    g_hsusbd_TestSelector = (uint8_t)(gUsbCmd.wIndex >> 8);
                }
#if 0
                if ((gUsbCmd.wValue & 0x3UL) == 3UL)    /* HNP ebable */
                {
                    HSOTG->CTL |= (HSOTG_CTL_HNPREQEN_Msk | HSOTG_CTL_BUSREQ_Msk);
                }
#endif

                if ((gUsbCmd.wValue & FEATURE_DEVICE_REMOTE_WAKEUP) == FEATURE_DEVICE_REMOTE_WAKEUP)   /* REMOTE_WAKEUP ebable */
                {
                    g_hsusbd_RemoteWakeupEn = (uint8_t)1UL;
                }

                /* Status stage */
                HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_STSDONEIF_Msk);
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_NAKCLR);
                HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_STSDONEIEN_Msk);
                break;
            }

            case SET_INTERFACE:
            {
                if (g_hsusbd_pfnSetInterface != ((void *)0))
                {
                    g_hsusbd_pfnSetInterface((uint32_t)(uint8_t)gUsbCmd.wValue);
                }

                if ((HSUSBD->CEPCTL & HSUSBD_CEPCTL_STALLEN_Msk) == 0UL)
                {
                    s_hsusbd_UsbAltInterface = (uint8_t)gUsbCmd.wValue;

                    /* Status stage */
                    HSUSBD_CLR_CEP_INT_FLAG(HSUSBD_CEPINTSTS_STSDONEIF_Msk);
                    HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_NAKCLR);
                    HSUSBD_ENABLE_CEP_INT(HSUSBD_CEPINTEN_STSDONEIEN_Msk);
                }
                break;
            }

            default:
            {
                /* Setup error, stall the device */
                HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALLEN_Msk);
                break;
            }
        }
    }
}

/**
 * @brief       Update Device State
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to update Device state when Setup packet complete
 */
/** @cond HIDDEN_SYMBOLS */
#define TEST_J                  0x01UL
#define TEST_K                  0x02UL
#define TEST_SE0_NAK            0x03UL
#define TEST_PACKET             0x04UL
#define TEST_FORCE_ENABLE       0x05UL
/** @endcond HIDDEN_SYMBOLS */

void HSUSBD_UpdateDeviceState(void)
{
    switch (gUsbCmd.bRequest)
    {
        case SET_ADDRESS:
        {
            HSUSBD_SET_ADDR(g_hsusbd_UsbAddr);
            break;
        }

        case SET_CONFIGURATION:
        {
            if (g_hsusbd_UsbConfig == 0UL)
            {
                uint32_t i;

                /* Reset PID DATA0 */
                for (i = 0UL; i < HSUSBD_MAX_EP; i++)
                {
                    if ((HSUSBD->EP[i].EPCFG & 0x1UL) == 0x1UL)
                    {
                        HSUSBD->EP[i].EPRSPCTL = HSUSBD_EP_RSPCTL_TOGGLE;
                    }
                }
            }

            break;
        }

        case SET_FEATURE:
        {
            if (gUsbCmd.wValue == FEATURE_ENDPOINT_HALT)
            {
                uint32_t idx;
                idx = (uint32_t)(gUsbCmd.wIndex & 0xfUL);
                HSUSBD_SetStall(idx);
            }
            else if (g_hsusbd_EnableTestMode != 0U)
            {
                g_hsusbd_EnableTestMode = (uint8_t)0UL;

                if (g_hsusbd_TestSelector == TEST_J)
                {
                    HSUSBD->TEST = TEST_J;
                }
                else if (g_hsusbd_TestSelector == TEST_K)
                {
                    HSUSBD->TEST = TEST_K;
                }
                else if (g_hsusbd_TestSelector == TEST_SE0_NAK)
                {
                    HSUSBD->TEST = TEST_SE0_NAK;
                }
                else if (g_hsusbd_TestSelector == TEST_PACKET)
                {
                    HSUSBD->TEST = TEST_PACKET;
                }
                else if (g_hsusbd_TestSelector == TEST_FORCE_ENABLE)
                {
                    HSUSBD->TEST = TEST_FORCE_ENABLE;
                }
                else
                {
                    /* Not Supported */
                }
            }
            else
            {
                /* Not Supported */
            }

            if ((gUsbCmd.wValue & FEATURE_DEVICE_REMOTE_WAKEUP) == FEATURE_DEVICE_REMOTE_WAKEUP)
            {
                g_hsusbd_RemoteWakeupEn = (uint8_t)1UL;
            }

            break;
        }

        case CLEAR_FEATURE:
        {
            if (gUsbCmd.wValue == FEATURE_ENDPOINT_HALT)
            {
                uint32_t idx;
                idx = (uint32_t)(gUsbCmd.wIndex & 0xfUL);
                HSUSBD_ClearStall(idx);
            }
            else if (gUsbCmd.wValue == FEATURE_DEVICE_REMOTE_WAKEUP)
            {
                g_hsusbd_RemoteWakeupEn = (uint8_t)0UL;
            }
            else
            {
                /* Not Supported */
            }

            break;
        }

        default:
            break;
    }
}


/**
 * @brief       Prepare Control IN transaction
 *
 * @param[in]   pu8Buf      Control IN data pointer
 * @param[in]   u32Size     IN transfer size
 *
 * @return      None
 *
 * @details     This function is used to prepare Control IN transfer
 */
void HSUSBD_PrepareCtrlIn(uint8_t pu8Buf[], uint32_t u32Size)
{
    g_hsusbd_CtrlInPointer = pu8Buf;
    g_hsusbd_CtrlInSize = u32Size;
}



/**
 * @brief       Start Control IN transfer
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to start Control IN
 */
void HSUSBD_CtrlIn(void)
{
    uint32_t i;
    uint32_t cnt;

    if (g_hsusbd_CtrlInSize >= g_hsusbd_CtrlMaxPktSize)
    {
        /* Data size > MXPLD */
        cnt = g_hsusbd_CtrlMaxPktSize >> 2;

        for (i = 0UL; i < cnt; i++)
        {
            uint32_t u32CtrlInData;
            (void)memcpy((uint8_t *)&u32CtrlInData, g_hsusbd_CtrlInPointer, 4UL);
            HSUSBD->CEPDAT = u32CtrlInData;
            g_hsusbd_CtrlInPointer = &g_hsusbd_CtrlInPointer[4];
        }

        HSUSBD_START_CEP_IN(g_hsusbd_CtrlMaxPktSize);
        g_hsusbd_CtrlInSize -= g_hsusbd_CtrlMaxPktSize;
    }
    else
    {
        /* Data size <= MXPLD */
        cnt = g_hsusbd_CtrlInSize;

        for (i = 0UL; i < cnt; i++)
        {
            uint8_t u8Value = g_hsusbd_CtrlInPointer[i];
            outpb(&HSUSBD->CEPDAT, u8Value);
        }

        HSUSBD_START_CEP_IN(g_hsusbd_CtrlInSize);
        g_hsusbd_CtrlInPointer = ((void *)0);
        g_hsusbd_CtrlInSize = 0UL;
    }
}

/**
 * @brief       Start Control OUT transaction
 *
 * @param[in]   pu8Buf      Control OUT data pointer
 * @param[in]   u32Size     OUT transfer size
 *
 * @retval      HSUSBD_OK           HSUSBD operation OK.
 * @retval      HSUSBD_ERR_FAIL     Received length is not u32Size; packet is flushed.
 * @retval      HSUSBD_ERR_TIMEOUT  HSUSBD operation abort due to timeout error.
 *
 * @details     This function is used to start Control OUT transfer
 */
int32_t HSUSBD_CtrlOut(uint8_t pu8Buf[], uint32_t u32Size)
{
    uint32_t i;
    uint32_t u32TimeOutCnt = HSUSBD_TIMEOUT;

    for (;;)
    {
        if ((HSUSBD->CEPINTSTS & HSUSBD_CEPINTSTS_RXPKIF_Msk) == HSUSBD_CEPINTSTS_RXPKIF_Msk)
        {
            if ((HSUSBD->CEPRXCNT & HSUSBD_CEPRXCNT_RXCNT_Msk) != u32Size)
            {
                HSUSBD->CEPCTL = HSUSBD_CEPCTL_FLUSH_Msk;
                HSUSBD->CEPINTSTS = HSUSBD_CEPINTSTS_RXPKIF_Msk;
                return HSUSBD_ERR_FAIL;
            }

            for (i = 0UL; i < u32Size; i++)
            {
                pu8Buf[i] = inpb(&HSUSBD->CEPDAT);
            }

            HSUSBD->CEPINTSTS = HSUSBD_CEPINTSTS_RXPKIF_Msk;
            break;
        }

        if (--u32TimeOutCnt == 0U)
        {
            return HSUSBD_ERR_TIMEOUT;
        }
    }

    return HSUSBD_OK;
}

/**
 * @brief       Clear all software flags
 *
 * @param[in]   None
 *
 * @return      None
 *
 * @details     This function is used to clear all software control flag
 */
void HSUSBD_SwReset(void)
{
    /* Reset all variables for protocol */
    g_hsusbd_UsbAddr = (uint8_t)0UL;
    g_hsusbd_DmaDone = 0UL;
    g_hsusbd_ShortPacket = (uint8_t)0UL;
    g_hsusbd_Configured = (uint8_t)0UL;

    /* Reset USB device address */
    HSUSBD_SET_ADDR(0UL);
}

/**
 * @brief       HSUSBD Set Vendor Request
 *
 * @param[in]   pfnVendorReq         Vendor Request Callback Function
 *
 * @return      None
 *
 * @details     This function is used to set HSUSBD vendor request callback function
 */
void HSUSBD_SetVendorRequest(HSUSBD_VENDOR_REQ pfnVendorReq)
{
    g_hsusbd_pfnVendorRequest = pfnVendorReq;
}

/**
  * @brief  HSUSBD_ResetDMA
  * @param  None
  * @retval None.
  */
void HSUSBD_ResetDMA(void)
{
    HSUSBD->DMACNT = 0UL;
    HSUSBD->DMACTL = 0x80UL;
    HSUSBD->DMACTL = 0x00UL;
}

/**
  * @brief  HSUSBD_SetEpBufAddr, Set Endpoint buffer address
  * @param[in]  u32Ep      Endpoint Number
  * @param[in]  u32Base    Buffer Start Address
  * @param[in]  u32Len     Buffer length
  * @retval None.
  */
void HSUSBD_SetEpBufAddr(uint32_t u32Ep, uint32_t u32Base, uint32_t u32Len)
{
    if (u32Ep == CEP)
    {
        HSUSBD->CEPBUFSTART = u32Base;
        HSUSBD->CEPBUFEND   = u32Base + u32Len - 1UL;
    }
    else if (u32Ep < HSUSBD_MAX_EP)
    {
        HSUSBD->EP[u32Ep].EPBUFSTART = u32Base;
        HSUSBD->EP[u32Ep].EPBUFEND = u32Base + u32Len - 1UL;
    }
    else
    {
        /* Invalid endpoint index */
    }
}

/**
  * @brief  HSUSBD_ConfigEp, Config Endpoint
  * @param[in]  u32Ep      USB endpoint
  * @param[in]  u32EpNum   Endpoint number
  * @param[in]  u32EpType  Endpoint type
  * @param[in]  u32EpDir   Endpoint direction
  * @retval None.
  */
void HSUSBD_ConfigEp(uint32_t u32Ep, uint32_t u32EpNum, uint32_t u32EpType, uint32_t u32EpDir)
{
    if (u32EpType == HSUSBD_EP_CFG_TYPE_BULK)
    {
        HSUSBD->EP[u32Ep].EPRSPCTL = (HSUSBD_EP_RSPCTL_FLUSH | HSUSBD_EP_RSPCTL_MODE_AUTO);
    }
    else if (u32EpType == HSUSBD_EP_CFG_TYPE_INT)
    {
        HSUSBD->EP[u32Ep].EPRSPCTL = (HSUSBD_EP_RSPCTL_FLUSH | HSUSBD_EP_RSPCTL_MODE_MANUAL);
    }
    else if (u32EpType == HSUSBD_EP_CFG_TYPE_ISO)
    {
        HSUSBD->EP[u32Ep].EPRSPCTL = (HSUSBD_EP_RSPCTL_FLUSH | HSUSBD_EP_RSPCTL_MODE_FLY);
    }
    else
    {
        /* Not Supported */
    }

    HSUSBD->EP[u32Ep].EPCFG = (u32EpType | u32EpDir | HSUSBD_EP_CFG_VALID | (u32EpNum << 4));
}

/**
  * @brief       Set USB endpoint stall state
  * @param[in]   u32Ep  The USB endpoint ID.
  * @return      None
  * @details     Set USB endpoint stall state for the specified endpoint ID. Endpoint will respond STALL token automatically.
  */
void HSUSBD_SetEpStall(uint32_t u32Ep)
{
    if (u32Ep == CEP)
    {
        HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALL);
    }
    else
    {
        HSUSBD->EP[u32Ep].EPRSPCTL = (HSUSBD->EP[u32Ep].EPRSPCTL & 0xf7UL) | HSUSBD_EP_RSPCTL_HALT;
    }
}

/**
 * @brief       Set USB endpoint stall state
 *
 * @param[in]   u32EpNum         USB endpoint
 * @return      None
 *
 * @details     Set USB endpoint stall state, endpoint will return STALL token.
 */
void HSUSBD_SetStall(uint32_t u32EpNum)
{
    if (u32EpNum == 0UL)
    {
        HSUSBD_SET_CEP_STATE(HSUSBD_CEPCTL_STALL);
    }
    else
    {
        uint32_t i;

        for (i = 0UL; i < HSUSBD_MAX_EP; i++)
        {
            if (((HSUSBD->EP[i].EPCFG & 0xf0UL) >> 4) == u32EpNum)
            {
                HSUSBD->EP[i].EPRSPCTL = (HSUSBD->EP[i].EPRSPCTL & 0xf7UL) | HSUSBD_EP_RSPCTL_HALT;
            }
        }
    }
}

/**
  * @brief       Clear USB endpoint stall state
  * @param[in]   u32Ep  The USB endpoint ID.
  * @return      None
  * @details     Clear USB endpoint stall state for the specified endpoint ID. Endpoint will respond ACK/NAK token.
  */
void HSUSBD_ClearEpStall(uint32_t u32Ep)
{
    HSUSBD->EP[u32Ep].EPRSPCTL = HSUSBD_EP_RSPCTL_TOGGLE;
}

/**
 * @brief       Clear USB endpoint stall state
 *
 * @param[in]   u32EpNum         USB endpoint
 * @return      None
 *
 * @details     Clear USB endpoint stall state, endpoint will return ACK/NAK token.
 */
void HSUSBD_ClearStall(uint32_t u32EpNum)
{
    uint32_t i;

    for (i = 0UL; i < HSUSBD_MAX_EP; i++)
    {
        if (((HSUSBD->EP[i].EPCFG & 0xf0UL) >> 4) == u32EpNum)
        {
            HSUSBD->EP[i].EPRSPCTL = HSUSBD_EP_RSPCTL_TOGGLE;
        }
    }
}

/**
  * @brief       Get USB endpoint stall state
  * @param[in]   u32Ep  The USB endpoint ID.
  * @retval      0      USB endpoint is not stalled.
  * @retval      Others USB endpoint is stalled.
  * @details     Get USB endpoint stall state of the specified endpoint ID.
  */
uint32_t HSUSBD_GetEpStall(uint32_t u32Ep)
{
    return (HSUSBD->EP[u32Ep].EPRSPCTL & HSUSBD_EP_RSPCTL_HALT);
}

/**
 * @brief       Get USB endpoint stall state
 *
 * @param[in]   u32EpNum         USB endpoint
 * @retval      0: USB endpoint is not stalled.
 * @retval      non-0: USB endpoint is stalled.
 *
 * @details     Get USB endpoint stall state.
 */
uint32_t HSUSBD_GetStall(uint32_t u32EpNum)
{
    uint32_t i;
    uint32_t val = 0UL;

    for (i = 0UL; i < HSUSBD_MAX_EP; i++)
    {
        if (((HSUSBD->EP[i].EPCFG & 0xf0UL) >> 4) == u32EpNum)
        {
            val = (HSUSBD->EP[i].EPRSPCTL & HSUSBD_EP_RSPCTL_HALT);
            break;
        }
    }

    return val;
}

/** @} end of group HSUSBD_EXPORTED_FUNCTIONS */

/** @} end of group HSUSBD_Driver */

/** @} end of group Standard_Driver */
