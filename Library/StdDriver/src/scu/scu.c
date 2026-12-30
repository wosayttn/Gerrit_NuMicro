#include <stdio.h>
#include "NuMicro.h"

const char *gc_astrMasterName[MASTER_ID_CNT] =
{
    "", "", "CPU", "PDMA0", "USBH", "CRC",  "CRYPTO"
};

const char *gc_astrSlaveName[]  = { 
    "FLASH", "SRAM0", "SRAM1", "SRAM2",  "APB0",   "APB1", "EBI",  "SYS",
    "GPIO",  "FMC",  "PDMA0","PDMA1", "HSUSBH", "HSUSBD", "SDH0", "EMAC0",   
    "CRC",  "CACHE", "CANFD0", "CANFD1", "PQC",  "CRYPTO", "SCU", "KS",
    "KDF"
};

const uint32_t gc_u32SlaveCnt = (sizeof(gc_astrSlaveName) / sizeof(gc_astrSlaveName[0]));

uint32_t gc_au32VSrcIdx[32] =
{
    PVSRC_FLASH, PVSRC_SRAM0, PVSRC_SRAM1,  PVSRC_SRAM2,  PVSRC_APB0,   PVSRC_APB1,   PVSRC_EBI,  PVSRC_SYS,
    PVSRC_GPIO,  PVSRC_FMC,   PVSRC_PDMA0,  PVSRC_PDMA1,  PVSRC_HSUSBH, PVSRC_HSUSBD, PVSRC_SDH0, PVSRC_EMAC0,
    PVSRC_CRC,   PVSRC_CACHE, PVSRC_CANFD0, PVSRC_CANFD1, PVSRC_PQC,    PVSRC_CRYPTO, PVSRC_SCU,  PVSRC_KS,
    PVSRC_KDF
};

uint32_t gc_au32VAddrIdx[32] =
{
    PVA_FLASH,   PVA_SRAM0,   PVA_SRAM1,    PVA_SRAM2,    PVA_APB0,     PVA_APB1,     PVA_EBI,    PVA_SYS,
    PVA_GPIO,    PVA_FMC,     PVA_PDMA0,    PVA_PDMA1,    PVA_HSUSBH,   PVA_HSUSBD,   PVA_SDH0,   PVA_EMAC0,
    PVA_CRC,     PVA_CACHE,   PVA_CANFD0,   PVA_CANFD1,   PVA_PQC,      PVA_CRYPTO,   PVA_SCU,    PVA_KS,
    PVA_KDF
};

volatile uint32_t g_u32SCU_IntCnt   = 0;
volatile uint32_t g_u32PVSRC        = 0;
volatile uint32_t g_u32PVA          = 0;
volatile uint32_t g_u32MVA          = 0;
static volatile uint32_t s_u32PrivIntStatus = 0U;
static volatile uint32_t s_u32SecIntStatus   = 0;

#ifndef CUSTOM_SCU_IRQ_HANDLER
void SCU_IRQHandler(void)
{
    uint32_t u32SecVioStatus, u32PrivVioStatus;
    uint32_t i;

    g_u32SCU_IntCnt++;

    /* Latch both classes before acknowledging their W1C flags. */
    u32SecVioStatus  = SCU->SVINTSTS;
    u32PrivVioStatus = SCU->PVINTSTS;
    s_u32SecIntStatus  |= u32SecVioStatus;
    s_u32PrivIntStatus |= u32PrivVioStatus;

    if(u32SecVioStatus | u32PrivVioStatus)
    {
        /* Get violation address and source */
        for(i = 0; i < gc_u32SlaveCnt; i++)
        {
            if((u32SecVioStatus | u32PrivVioStatus) & (1UL << i))
            {
                if (u32SecVioStatus & (1UL << i))
                {
                    g_u32PVSRC = M32(gc_au32VSrcIdx[i]);        // SCU->PVSRC[i];
                    g_u32PVA   = M32(gc_au32VSrcIdx[i] + 0x4);  // SCU->PVA[i];
                }
            }

#if defined (ENABLE_DBG_PRINT) || (CHECK_SCU_VIOLATION == 1)
                printf("[Info] %s violation: master %u, %s@0x%08X.\n",
                       (u32SecVioStatus & (1UL << i)) ?
                       ((u32PrivVioStatus & (1UL << i)) ? "Security/privilege" : "Security") : "Privilege",
                       g_u32PVSRC, gc_astrSlaveName[i], g_u32PVA);
#endif
        }
    }
    SCU->SVINTSTS = u32SecVioStatus;
    SCU->PVINTSTS = u32PrivVioStatus;
if (SCU->PVINTSTS != 0)
{
    PA0 = 1;
    printf("SCU->PVINTSTS: 0x%08X, u32PrivVioStatus: 0x%08X\n", SCU->PVINTSTS, u32PrivVioStatus);
}
    __DSB();
}
#endif

__NONSECURE_ENTRY
void GetSVINTSTS(uint32_t *pu32IntSts)
{
    uint32_t u32Primask;

    if (pu32IntSts == NULL)
    {
        return;
    }

    u32Primask = __get_PRIMASK();
    __disable_irq();
    *pu32IntSts = (uint32_t)s_u32SecIntStatus;
    s_u32SecIntStatus = 0;
    __set_PRIMASK(u32Primask);
}

__NONSECURE_ENTRY
uint32_t GetPVINTSTS(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    uint32_t u32Status;

    __disable_irq();
    u32Status = s_u32PrivIntStatus;
    s_u32PrivIntStatus = 0U;
    __set_PRIMASK(u32Primask);
    return u32Status;
}

__NONSECURE_ENTRY
void GetScuIntInfo(uint32_t *pu32IntNum)
{
    if (pu32IntNum == NULL)
    {
        return;
    }

    *pu32IntNum = GetScuIntCnt();
}

__NONSECURE_ENTRY
uint32_t GetPVA(void)
{
    uint32_t u32PVA = g_u32PVA;

    //g_u32PVA = 0U;
    return u32PVA;
}

__NONSECURE_ENTRY
uint32_t GetPVSRC(void)
{
    uint32_t u32PVSRC = g_u32PVSRC;

    //g_u32PVSRC = 0U;
    return u32PVSRC;
}

__NONSECURE_ENTRY
uint32_t GetMVA(void)
{
    return g_u32MVA;
}

__NONSECURE_ENTRY
uint32_t GetScuIntCnt(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    uint32_t u32SCU_IntCnt;

    __disable_irq();
    u32SCU_IntCnt = g_u32SCU_IntCnt;
    g_u32SCU_IntCnt = 0;
    __set_PRIMASK(u32Primask);
    return u32SCU_IntCnt;
}

__NONSECURE_ENTRY
uint32_t GetScuIntCntValue(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    uint32_t u32SCU_IntCnt;

    __disable_irq();
    u32SCU_IntCnt = g_u32SCU_IntCnt;
    __set_PRIMASK(u32Primask);
    return u32SCU_IntCnt;
}

__NONSECURE_ENTRY
uint32_t ClrScuIntCnt(void)
{
    g_u32SCU_IntCnt = 0;
    return (g_u32SCU_IntCnt);
}

__NONSECURE_ENTRY
int32_t NSC_SetPeriSecureAttr(uint32_t u32ModuleBase, uint32_t  bSecure)
{
#ifdef M55M1
    volatile uint32_t *pu32SecureAttr = &SCU->D2PNS0;
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = AHB2PERIPH_BASE;
    
    if (u32ModuleBase < AHB0PERIPH_BASE)
    {
        pu32SecureAttr = &SCU->D0PNS0;
        u32BaseOffset  = AXIPERIPH_BASE;
    }
    else if (u32ModuleBase < AHB2PERIPH_BASE)
    {
        pu32SecureAttr = &SCU->D1PNS0;
        u32BaseOffset  = AHB0PERIPH_BASE;
    }
#else
    volatile uint32_t *pu32SecureAttr = &SCU->PNSSET[0];
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = PERIPH_BASE;
#endif
    
    u32RegIdx = (u32ModuleBase - u32BaseOffset) / DEF_REG_OFFSET;
    u32BitIdx = (u32ModuleBase - u32BaseOffset - u32RegIdx * DEF_REG_OFFSET) / DEF_BIT_OFFSET;

    if(bSecure)
    {
        pu32SecureAttr[u32RegIdx] &= ~(1 << u32BitIdx);
    }
    else
    {
        pu32SecureAttr[u32RegIdx] |= (1 << u32BitIdx);
    }
    
    if(((pu32SecureAttr[u32RegIdx] & (1 << u32BitIdx)) == 0) != bSecure)
    {
        printf("[Error] Failed to config peripheral (0x%08X)[%d] secure attribute (%d) !\n", u32ModuleBase, u32BitIdx, bSecure);
        printf("[0x%08X]: 0x%X\n", (uint32_t)&pu32SecureAttr[u32RegIdx], pu32SecureAttr[u32RegIdx]);
        return -1;
    }
    
    printf("[0x%08X]: 0x%08X (u32ModuleBase: 0x%08X, bSecure: %d)\n", (uint32_t)&pu32SecureAttr[u32RegIdx], pu32SecureAttr[u32RegIdx], u32ModuleBase, bSecure);
    
    return 0;
}

__NONSECURE_ENTRY
int32_t NSC_IsPeriSecure(uint32_t u32ModuleBase)
{
#ifdef M55M1
    volatile uint32_t *pu32SecureAttr = &SCU->D2PNS0;
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = AHB2PERIPH_BASE;

    if (u32ModuleBase < AHB0PERIPH_BASE)
    {
        pu32SecureAttr = &SCU->D0PNS0;
        u32BaseOffset  = AXIPERIPH_BASE;
    }
    else if (u32ModuleBase < AHB2PERIPH_BASE)
    {
        pu32SecureAttr = &SCU->D1PNS0;
        u32BaseOffset  = AHB0PERIPH_BASE;
    }
#else
    volatile uint32_t *pu32SecureAttr = &SCU->PNSSET[0];
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = PERIPH_BASE;
#endif

    u32RegIdx = (u32ModuleBase - u32BaseOffset) / DEF_REG_OFFSET;
    u32BitIdx = (u32ModuleBase - u32BaseOffset - u32RegIdx * DEF_REG_OFFSET) / DEF_BIT_OFFSET;
    
    return ((pu32SecureAttr[u32RegIdx] & (1 << u32BitIdx)) == 0);
}

__NONSECURE_ENTRY
int32_t NSC_SetPeriPriv(uint32_t u32ModuleBase, uint32_t bPriv)
{
    volatile uint32_t *pu32PrivAttr = &SCU->PNPSET[0];
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = PERIPH_BASE;
    
    u32RegIdx = (u32ModuleBase - u32BaseOffset) / DEF_REG_OFFSET;
    u32BitIdx = (u32ModuleBase - u32BaseOffset - u32RegIdx * DEF_REG_OFFSET) / DEF_BIT_OFFSET;

    if(bPriv)
    {
        pu32PrivAttr[u32RegIdx] &= ~(1 << u32BitIdx);
    }
    else
    {
        pu32PrivAttr[u32RegIdx] |= (1 << u32BitIdx);
    }
    
    if(((pu32PrivAttr[u32RegIdx] & (1 << u32BitIdx)) == 0) != bPriv)
    {
        printf("[Error] Failed to config peripheral (0x%08X)[%d] secure attribute (%d) !\n", u32ModuleBase, u32BitIdx, bPriv);
        printf("[0x%08X]: 0x%X\n", (uint32_t)&pu32PrivAttr[u32RegIdx], pu32PrivAttr[u32RegIdx]);
        return -1;
    }
    
    printf("[0x%08X]: 0x%08X (u32ModuleBase: 0x%08X, bPriv: %d)\n", (uint32_t)&pu32PrivAttr[u32RegIdx], pu32PrivAttr[u32RegIdx], u32ModuleBase, bPriv);
    
    return 0;
}

__NONSECURE_ENTRY
int32_t NSC_IsPeriPriv(uint32_t u32ModuleBase)
{
    volatile uint32_t *pu32PrivAttr = &SCU->PNPSET[0];
    uint32_t u32RegIdx, u32BitIdx, u32BaseOffset = PERIPH_BASE;

    u32RegIdx = (u32ModuleBase - u32BaseOffset) / DEF_REG_OFFSET;
    u32BitIdx = (u32ModuleBase - u32BaseOffset - u32RegIdx * DEF_REG_OFFSET) / DEF_BIT_OFFSET;
    
    return ((pu32PrivAttr[u32RegIdx] & (1 << u32BitIdx)) == 0);
}

/*
 * SCU_SRAMNPSET0:
 *   For bit 0  to bit 15, it configures the size per section is  8 Kbytes, ranging from 0x2000_0000 to 0x2002_0000 (0x2000_0000 + 16 * 0x2000 - 1).
 *   For bit 16 to bit 31, it configures the size per section is 16 Kbytes, ranging from 0x2002_0000 to 0x2006_0000 (0x2002_0000 + 16 * 0x4000 - 1).
 * SCU_SRAMNPSET1:
 *   For bit 0  to bit  3, it configures the size per section is 32 Kbytes, ranging from 0x2006_0000 to 0x2008_0000 (0x2006_0000 +  4 * 0x8000 - 1).
 */
__NONSECURE_ENTRY
int32_t NSC_SetSramPrivAttr(uint32_t u32SramAddr, uint32_t bPriv)
{    
    uint32_t u32BitIdx, 
             u32Addr = (u32SramAddr & ~NS_OFFSET);

    if ((u32Addr >= DEF_SRAM_SEC_8KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_8KB_END_ADDR))
    {
        u32BitIdx = (u32Addr - DEF_SRAM_SEC_8KB_START_ADDR) / 0x2000;
    }
    else if ((u32Addr >= DEF_SRAM_SEC_16KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_16KB_END_ADDR))
    {
        u32BitIdx = 16 + ((u32Addr - DEF_SRAM_SEC_16KB_START_ADDR) / 0x4000);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_32KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_32KB_END_ADDR))
    {
        u32BitIdx = 32 + ((u32Addr - DEF_SRAM_SEC_32KB_START_ADDR) / 0x8000);
    }
    else
    {
        printf("[Error] Invalid SRAM base address 0x%08X !\n", u32Addr);
        return -1;
    }

    if(bPriv)
    {
        if (u32BitIdx < 32)
        {
            SCU->SRAMNPSET0 &= ~(1 << u32BitIdx);
        }
        else
        {
            SCU->SRAMNPSET1 &= ~(1 << (u32BitIdx - 32));
        }
    }
    else
    {
        if (u32BitIdx < 32)
        {
            SCU->SRAMNPSET0 |= (1 << u32BitIdx);
        }
        else
        {
            SCU->SRAMNPSET1 |= (1 << (u32BitIdx - 32));
        }
    }
    
    if(u32BitIdx < 32)
    {
        if(((SCU->SRAMNPSET0 & (1 << u32BitIdx)) == 0) != bPriv)
        {
            printf("[Error] Failed to config SRAM priv attribute !\n");
            printf("[0x%08X]: SCU->SRAMNPSET0 = 0x%X\n", u32SramAddr, SCU->SRAMNPSET0);
            return -1;
        }
    }
    else
    {
        if(((SCU->SRAMNPSET1 & (1 << (u32BitIdx - 32))) == 0) != bPriv)
        {
            printf("[Error] Failed to config SRAM priv attribute !\n");
            printf("[0x%08X]: SCU->SRAMNPSET1 = 0x%X\n", u32SramAddr, SCU->SRAMNPSET1);
            return -1;
        }
    }
    
    return 0;
}

__NONSECURE_ENTRY
uint32_t IsSRAMSectionPriv(uint32_t u32SramAddr)
{
    uint32_t u32Addr = u32SramAddr & ~NS_OFFSET;

    if ((u32Addr >= DEF_SRAM_SEC_8KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_8KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_8KB_START_ADDR;
        return ((SCU->SRAMNPSET0 & (1 << (u32Addr / 0x2000))) == 0);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_16KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_16KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_16KB_START_ADDR;
        return ((SCU->SRAMNPSET0 & (1 << ((u32Addr / 0x4000) + 16))) == 0);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_32KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_32KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_32KB_START_ADDR;
        return ((SCU->SRAMNPSET1 & (1 << (u32Addr / 0x8000))) == 0);
    }

    return FALSE;
}

/*
 * SCU_SRAMNSSET0:
 *   For bit 0  to bit 15, it configures the size per section is  8 Kbytes, ranging from 0x2000_0000 to 0x2002_0000 (0x2000_0000 + 16 * 0x2000 - 1).
 *   For bit 16 to bit 31, it configures the size per section is 16 Kbytes, ranging from 0x2002_0000 to 0x2006_0000 (0x2002_0000 + 16 * 0x4000 - 1).
 * SCU_SRAMNSSET1:
 *   For bit 0  to bit  3, it configures the size per section is 32 Kbytes, ranging from 0x2006_0000 to 0x2008_0000 (0x2006_0000 +  4 * 0x8000 - 1).
 */
__NONSECURE_ENTRY
int32_t NSC_SetSramSecureAttr(uint32_t u32SramAddr, uint32_t  bSecure)
{    
    uint32_t u32BitIdx,
             u32Addr = (u32SramAddr & ~NS_OFFSET);

    if ((u32Addr >= DEF_SRAM_SEC_8KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_8KB_END_ADDR))
    {
        u32BitIdx = (u32Addr - DEF_SRAM_SEC_8KB_START_ADDR) / 0x2000;
    }
    else if ((u32Addr >= DEF_SRAM_SEC_16KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_16KB_END_ADDR))
    {
        u32BitIdx = 16 + ((u32Addr - DEF_SRAM_SEC_16KB_START_ADDR) / 0x4000);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_32KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_32KB_END_ADDR))
    {
        u32BitIdx = 32 + ((u32Addr - DEF_SRAM_SEC_32KB_START_ADDR) / 0x8000);
    }
    else
    {
        printf("[Error] Invalid SRAM base address 0x%08X !\n", u32Addr);
        return -1;
    }

    //printf("u32RegIdx: %d, u32BitIdx: %d\n", u32RegIdx, u32BitIdx);
    //printf("[0x%08X]: 0x%X\n", (uint32_t)&pu32SecureAttr[u32RegIdx], *(uint32_t *)pu32SecureAttr[u32RegIdx]);
    
    if(bSecure)
    {
        if (u32BitIdx < 32)
        {
            SCU->SRAMNSSET0 &= ~(1 << u32BitIdx);
        }
        else
        {
            SCU->SRAMNSSET1 &= ~(1 << (u32BitIdx - 32));
        }
    }
    else
    {
        if (u32BitIdx < 32)
        {
            SCU->SRAMNSSET0 |= (1 << u32BitIdx);
        }
        else
        {
            SCU->SRAMNSSET1 |= (1 << (u32BitIdx - 32));
        }
    }
    
    if(u32BitIdx < 32)
    {
        if(((SCU->SRAMNSSET0 & (1 << u32BitIdx)) == 0) != bSecure)
        {
            printf("[Error] Failed to config SRAM secure attribute !\n");
            printf("[0x%08X]: SCU->SRAMNSSET0 = 0x%X\n", u32SramAddr, SCU->SRAMNSSET0);
            return -1;
        }
    }
    else
    {
        if(((SCU->SRAMNSSET1 & (1 << (u32BitIdx - 32))) == 0) != bSecure)
        {
            printf("[Error] Failed to config SRAM secure attribute !\n");
            printf("[0x%08X]: SCU->SRAMNSSET1 = 0x%X\n", u32SramAddr, SCU->SRAMNSSET1);
            return -1;
        }
    }
    
    return 0;
}

__NONSECURE_ENTRY
uint32_t IsSRAMSectionSecure(uint32_t u32SramAddr)
{
    uint32_t u32Addr = u32SramAddr & ~NS_OFFSET;

    if ((u32Addr >= DEF_SRAM_SEC_8KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_8KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_8KB_START_ADDR;
        return ((SCU->SRAMNSSET0 & (1 << (u32Addr / 0x2000))) == 0);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_16KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_16KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_16KB_START_ADDR;
        return ((SCU->SRAMNSSET0 & (1 << ((u32Addr / 0x4000) + 16))) == 0);
    }
    else if ((u32Addr >= DEF_SRAM_SEC_32KB_START_ADDR) && (u32Addr < DEF_SRAM_SEC_32KB_END_ADDR))
    {
        u32Addr = u32Addr - DEF_SRAM_SEC_32KB_START_ADDR;
        return ((SCU->SRAMNSSET1 & (1 << (u32Addr / 0x8000))) == 0);
    }

    return FALSE;
}

__NONSECURE_ENTRY
void SetIDAUAllNonSecure(uint32_t bEnable)
{
    SYS_UnlockReg();
    SCU->IDAUANS = BBE_IDAUANS_WVERY_CODE | ((bEnable & 0x1) << SCU_IDAUANS_IDAUANSEN_Pos);
}

__NONSECURE_ENTRY
void SetBusErrorBlock(uint32_t bEnable)
{
    SYS_UnlockReg();
    SCU->BBE = BBE_IDAUANS_WVERY_CODE | ((bEnable & 0x1) << SCU_BBE_BBEEN_Pos);
}

__NONSECURE_ENTRY
uint32_t IsBusErrorBlock(void)
{
    return SCU->BBE & SCU_BBE_BBEEN_Msk;
}

__NONSECURE_ENTRY
void EnableSCUIRQ(void)
{
    NVIC_EnableIRQ(SCU_IRQn);
}

__NONSECURE_ENTRY
void DisableSCUIRQ(void)
{
    NVIC_DisableIRQ(SCU_IRQn);
}
