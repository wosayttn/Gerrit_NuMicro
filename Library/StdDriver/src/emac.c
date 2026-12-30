/**************************************************************************//**
 * @file     emac.c
 * @brief    EMAC driver source file
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/
#include <string.h>
#include <stdlib.h>

#include "NuMicro.h"
#include "sys.h"
#include "emac.h"

EMACdevice EMACdev[EMAC_CNT];
static EnhDesc rx_desc[EMAC_CNT][RX_DESC_SIZE] __attribute__ ((aligned(32)));
static EnhDesc tx_desc[EMAC_CNT][TX_DESC_SIZE] __attribute__ ((aligned(32)));

static struct sk_buff rx_buf[EMAC_CNT][RX_DESC_SIZE] __attribute__ ((aligned(8)));
static struct sk_buff tx_buf[EMAC_CNT][TX_DESC_SIZE] __attribute__ ((aligned(8)));

u8 mac_addr0[6] = DEFAULT_MAC0_ADDRESS;
u8 mac_addr1[6] = DEFAULT_MAC1_ADDRESS;

static void init_tx_desc_ring(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    emacdev->TxDescCount = TX_DESC_SIZE;
    emacdev->TxDesc = &tx_desc[intf][0];
    emacdev->TxDescDma = emacdev->TxDesc;

    for(int i = 0; i < TX_DESC_SIZE; i++)
    {
        tx_desc[intf][i].status = 0;
        tx_desc[intf][i].buffer = (u32)((&tx_buf[intf][i])->data); // fixed buffer per descriptor, emac_transmit_frames() copies the frame here (TXBSA[1:0] ignored -> must be word aligned)
        tx_desc[intf][i].extstatus = 0;
        tx_desc[intf][i].next = (u32)&tx_desc[intf][(i + 1) % TX_DESC_SIZE];
    }

    emacdev->TxNext = 0;
    emacdev->TxBusy = 0;
    emacdev->TxNextDesc = emacdev->TxDesc;
    emacdev->TxBusyDesc = emacdev->TxDesc;

    emacdev->Base->TXDLSA = (u32)emacdev->TxDescDma;
#if defined(FOR_EMULATION)
    if(emacdev->configs.reg.bits.dtxdlsa)
        emacdev->Base->TXDLSA = RDM_INVALID_ADDR;
#endif
}

static void init_rx_desc_ring(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    emacdev->RxDescCount = RX_DESC_SIZE;
    emacdev->RxDesc = &rx_desc[intf][0];
    emacdev->RxDescDma = emacdev->RxDesc;
	
    for(int i = 0; i < RX_DESC_SIZE; i++)
    {
        rx_desc[intf][i].status = (u32)DescRxOwner;
#if defined(FOR_EMULATION)
        if(emacdev->configs.reg.bits.drxdesc)
            rx_desc[intf][i].status = 0;
#endif
        rx_desc[intf][i].buffer = (u32)((&rx_buf[intf][i])->data); // fixed buffer per descriptor, DMA writes the frame here and rxcb reads it in place via skb->pData (RXBSA[1:0] ignored -> must be word aligned)
        rx_desc[intf][i].extstatus = 0;
        rx_desc[intf][i].next = (u32)&rx_desc[intf][(i + 1) % RX_DESC_SIZE];
        if(emacdev->configs.reg.bits.ts)
        {
            rx_desc[intf][i].tsmsb = 0;
            rx_desc[intf][i].tslsb = 0;
        }
    }

    emacdev->RxBusy = 0;
    emacdev->RxBusyDesc = emacdev->RxDesc;

    emacdev->Base->RXDLSA = (u32)emacdev->RxDescDma;
#if defined(FOR_EMULATION)
    if(emacdev->configs.reg.bits.drxdlsa)
        emacdev->Base->RXDLSA = RDM_INVALID_ADDR;
#endif
}

void rx_desc_attribute_all(enum EMACINTF intf, u32 owner)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EnhDesc *desc;

    for(int i = 0; i < emacdev->RxDescCount; i++)
    {
        desc = &rx_desc[intf][i];

        if(owner)
            desc->status |= (u32)DescRxOwner;
        else
            desc->status &= ~(u32)DescRxOwner;
    }
}

static struct sk_buff *tx_buf_get(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    if(emacdev->TxNextDesc->status & (u32)DescTxOwner)
        return NULL;

    return &tx_buf[intf][emacdev->TxNext];
}

static void desc_cleanup(EnhDesc *desc)
{
    desc->status = 0;
    desc->extstatus = 0;
    desc->ptpstatus = 0;
}

static int tx_desc_prepare(enum EMACINTF intf, struct sk_buff *skb)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EnhDesc *desc = emacdev->TxNextDesc;
	
    u32 next = emacdev->TxNext;
    u32 status;

    if(desc->status & (u32)DescTxOwner)
        return ERR_DESC_NOMEM; // no free descriptor

    status = TXDESC_DEFAULT | (skb->len & DescTxTBC);
    if(emacdev->configs.desc.bits.cie)
        status |= emacdev->configs.desc.bits.cie << DescTxTTIOENpos;
    if(emacdev->configs.desc.bits.crcapp)
        status |= DescTxCRCAPP;
    if(emacdev->configs.desc.bits.paden)
        status |= DescTxPADEN;
    if(emacdev->configs.reg.bits.ts)
        status |= DescTxTTSEN;

    __DMB(); // frame data copied into the buffer is visible before TXDMA can see the owner bit
    desc->status |= (u32)DescTxOwner | status;

    emacdev->TxNextDesc = (EnhDesc *)desc->next;
    emacdev->TxNext = (next + 1) % emacdev->TxDescCount;

    return next;
}

static int tx_desc_retrieve(enum EMACINTF intf, u16 *len, u32 *status, u32 *extstatus)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EnhDesc *desc = emacdev->TxBusyDesc;
    u32 txdone = emacdev->TxBusy;
    struct sk_buff *skb = &tx_buf[intf][txdone];

    if(desc->status & (u32)DescTxOwner)
        return ERR_DESC_BUSY; // owned by DMA
    if(!(desc->status & DescTxTBC))
        return ERR_DESC_ACCES; // no data is transmitted

    *status = desc->status;
    *extstatus = desc->extstatus;
    *len = *status & DescTxTBC;

    emacdev->TxBusyDesc = (EnhDesc *)desc->next;
    emacdev->TxBusy = (txdone + 1) % emacdev->TxDescCount;

    if(*status & DescTxTTSEN)
    {
        if(*extstatus & DescTxTTSAS)
        {
            // save ts of tx packet from desc
            skb->ts = (u64)desc->tsmsb * SEC_TO_NSEC + (u64)desc->tslsb;
            emacdev->tx_ts.tv_sec = desc->tsmsb;
            emacdev->tx_ts.tv_nsec = desc->tslsb;
        }
        // else
        //     return ERR_DESC_PERM; // desc[7:4] unavailable
    }
    desc_cleanup(desc);

    return 0;
}

/* Read the frame of the current RX descriptor into skb. The descriptor stays CPU-owned (skb->pData valid)
 * until rx_desc_release() gives it back to RXDMA. */
static int rx_desc_read(enum EMACINTF intf, struct sk_buff *skb, u32 *status, u32 *ptptype)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EnhDesc *desc = emacdev->RxBusyDesc;

    if(desc->status & (u32)DescRxOwner)
        return ERR_DESC_BUSY; // owned by DMA

    *status = desc->status;
    if(emacdev->configs.reg.bits.coe)
    {
        skb->ipver = (*status & DescRxIPVMASK) >> DescRxIPVpos;
        skb->protocol = (*status & DescRxPROTMASK) >> DescRxPROTpos;
    }

    skb->pData = (void *)desc->buffer;
    skb->len = *status & DescRxRBC;

    if(emacdev->configs.reg.bits.ts)
    {
        if(*status & DescRxRTSAS)
        {
            skb->ts = (u64)desc->tsmsb * SEC_TO_NSEC + (u64)desc->tslsb;
            *ptptype = desc->ptpstatus;
            skb->ptpver = *ptptype & DescRxPTPV;
            skb->ptptype = *ptptype & DescRxPTPFT;
            skb->ptpmesg = *ptptype & DescRxPTPMGT;
            emacdev->rx_ts.tv_sec = desc->tsmsb;
            emacdev->rx_ts.tv_nsec = desc->tslsb;
        }
        // else
        //     return ERR_DESC_PERM; // desc[7:4] unavailable
    }

    return 0;
}

/* Give the current RX descriptor back to RXDMA once its buffer is no longer used, and move to the next one */
static void rx_desc_release(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EnhDesc *desc = emacdev->RxBusyDesc;

    emacdev->RxBusyDesc = (EnhDesc *)desc->next;
    emacdev->RxBusy = (emacdev->RxBusy + 1) % emacdev->RxDescCount;

    desc_cleanup(desc);
    __DMB(); // all CPU accesses to the buffer are done before RXDMA can see the owner bit

    // give ownership back to DMA
    desc->status |= (u32)DescRxOwner;
}

int emac_transmit_frames(enum EMACINTF intf, void *data, u16 len)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    struct sk_buff *skb;

    skb = tx_buf_get(intf);

    if(skb == NULL)
        return ERR_EMAC_NOMEM;

    skb->len = len;
    memcpy(skb->data, data, skb->len);

    tx_desc_prepare(intf, skb);

    // ready to tx
    emac->MCMDR |= EMAC_MCMDR_TXON_Msk;
    emac->TSDR = 0;

    return 0;
}

static inline void txdesc_handle(enum EMACINTF intf, EnhDesc *desc_cur)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u16 len;
    u32 status, extstatus;
    int ret;

    if(!desc_cur)
        return;

    do {
        ret = tx_desc_retrieve(intf, &len, &status, &extstatus);
        if(ret < 0)
            break;

        if(extstatus & (u32)DescTxCCNT)
            emacdev->tx_stat.ccnt += (extstatus & (u32)DescTxCCNT) >> DescTxCCNTpos;
        if(extstatus & DescTxPAU)
            emacdev->tx_stat.pau++;
        if(extstatus & DescTxTXHA)
            emacdev->tx_stat.txha++;
        if(extstatus & DescTxLC)
            emacdev->tx_stat.lc_rd++;
        if(extstatus & DescTxTXABT)
            emacdev->tx_stat.txabt_rd++;
        if(extstatus & DescTxNCS)
            emacdev->tx_stat.ncs_rd++;
        if(extstatus & DescTxTXCP)
            emacdev->tx_stat.txcp_rd++;
        if(extstatus & DescTxTXINTR)
            emacdev->tx_stat.txintr_rd++;

        emacdev->tx_stat.txbytes += len;
        emacdev->tx_stat.txpkts++;
    } while(desc_cur != emacdev->TxBusyDesc);
    emacdev->tx_stat.txcomplete = 1;
}

void emac_tx_handler(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    EnhDesc *desc_cur;
    u32 isr;

    isr = emac->MISTA & MISTA_TX_MASK;
    emac->MISTA = isr;
    desc_cur = (EnhDesc *)emac->CTXDSA;

    if(emacdev->configs.reg.bits.ts && (isr & EMAC_MISTA_TSALS_Msk))
        emacdev->ts_alarm_flag = 1;
    if(isr & EMAC_MISTA_TXBERR_Msk)
    {
        // need sw reset
        emacdev->tx_stat.txberr++;
    }
    if(isr & EMAC_MISTA_TDU_Msk)
        emacdev->tx_stat.tdu++;
    if(isr & EMAC_MISTA_TXEMP_Msk)
        emacdev->tx_stat.txemp++;
    if(isr & EMAC_MISTA_TXCP_Msk)
        txdesc_handle(intf, desc_cur);
}

static inline void rxdesc_handle(enum EMACINTF intf, EnhDesc *desc_cur)
{
    EMACdevice *emacdev = &EMACdev[intf];
    struct sk_buff *skb;
    u32 status, ptptype;
    int ret;

    if(!desc_cur)
        return;

    do {
        skb = &rx_buf[intf][emacdev->RxBusy];
        ret = rx_desc_read(intf, skb, &status, &ptptype);
        if(ret < 0)
            break;
        
        if(emacdev->configs.reg.bits.coe)
        {
            if(status & DescRxIPHE)
                emacdev->rx_stat.iphe++;
            if(status & DescRxIPPE)
                emacdev->rx_stat.ippe++;
        }
        if(status & DescRxRP)
            emacdev->rx_stat.rp_d++;
        if(status & DescRxALIE)
            emacdev->rx_stat.alie_rd++;
        if(status & DescRxRXGD)
            emacdev->rx_stat.rxgd_rd++;
        if(status & DescRxPTLE)
            emacdev->rx_stat.ptle_d++;
        if(status & DescRxCRCE)
            emacdev->rx_stat.crce_d++;
        if(status & DescRxRXINTR)
            emacdev->rx_stat.rxintr_rd++;
        // skb->pData stays valid until rx_desc_release() below;
        // to hand skb to a higher layer, release the descriptor after the higher layer is done instead
        if(emacdev->configs.rxcb)
            emacdev->configs.rxcb(intf, skb);

        rx_desc_release(intf);
    } while(desc_cur != emacdev->RxBusyDesc);

    // descriptors were given back: let RXDMA leave Halt state if RDU stopped it (RSDR has no effect otherwise)
    if(!emacdev->configs.reg.bits.drxdesc)
        emac_ready(intf);
}

void emac_rx_handler(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    EnhDesc *desc_cur;
    u32 isr;

    isr = emac->MISTA & MISTA_RX_MASK;
    emac->MISTA = isr;
    desc_cur = (EnhDesc *)emac->CRXDSA;

    if(emacdev->configs.reg.bits.wol && (isr & EMAC_MISTA_MGPR_Msk))
        emacdev->wol_flag = 1;
    if(isr & EMAC_MISTA_CFR_Msk)
        emacdev->rx_stat.cfr++;
    if(isr & EMAC_MISTA_RXBERR_Msk)
    {
        // need sw reset
        emacdev->rx_stat.rxberr++;
    }
    if(isr & EMAC_MISTA_RDU_Msk)
    {
        emacdev->rx_stat.rdu++;
        if(!emacdev->configs.reg.bits.drxdesc)
            emac_ready(intf);
    }
    if(isr & EMAC_MISTA_DEN_Msk)
        emacdev->rx_stat.den++;
    if(isr & EMAC_MISTA_DFO_Msk)
        emacdev->rx_stat.dfo++;
    if(isr & EMAC_MISTA_MMP_Msk)
        emacdev->rx_stat.mmp++;
    if(isr & EMAC_MISTA_RP_Msk)
        emacdev->rx_stat.rp_r++;
    if(isr & EMAC_MISTA_PTLE_Msk)
        emacdev->rx_stat.ptle_r++;
    if(isr & EMAC_MISTA_RXOV_Msk)
        emacdev->rx_stat.rxov++;
    if(isr & EMAC_MISTA_CRCE_Msk)
        emacdev->rx_stat.crce_r++;
    if(isr & EMAC_MISTA_RXGD_Msk)
        rxdesc_handle(intf, desc_cur);
}

/* Single EMAC IRQ: MISTA is W1C, TX handler clears only [31:16], RX handler only [15:0] */
static void emac_handler(enum EMACINTF intf)
{
    emac_tx_handler(intf);
    emac_rx_handler(intf);
}

void EMAC_IRQHandler(void)
{
    enum EMACINTF intf = EMAC_INTF0;

    emac_handler(intf);
}

#if (EMAC_CNT > 1)
/* name must match the EMAC1 vector in the chip's startup file */
void EMAC1_IRQHandler(void)
{
    enum EMACINTF intf = EMAC_INTF1;

    emac_handler(intf);
}
#endif

/* An MDIO frame is 64 MDC clocks (preamble not suppressed) and MDC = HCLK / (EMACDIV + 1), EMACDIV <= 255:
 * this many polls (each one HCLK or more) cover two frames at the slowest MDC */
#define EMAC_MDIO_POLL_MAX    (64UL * 256UL * 2UL)

/**
 * @brief Read a PHY register through MDIO
 * @return Register value (0~0xFFFF), or ERR_EMAC_EIO if the MDIO transfer does not finish
 */
int mdio_read(enum EMACINTF intf, u8 addr, u8 reg)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 delay = EMAC_MDIO_POLL_MAX;

    emacdev->Base->MIIDA = EMAC_MIIDA_MDCON_Msk | EMAC_MIIDA_BUSY_Msk | ((u32)addr << EMAC_MIIDA_PHYAD_Pos) | (u32)reg;
    while(emacdev->Base->MIIDA & EMAC_MIIDA_BUSY_Msk)
    {
        if(--delay == 0)
            return ERR_EMAC_EIO;
    }

    return (int)(u16)emacdev->Base->MIID;
}

/**
 * @brief Write a PHY register through MDIO
 * @return 0, or ERR_EMAC_EIO if the MDIO transfer does not finish
 */
int mdio_write(enum EMACINTF intf, u8 addr, u8 reg, u16 val)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 delay = EMAC_MDIO_POLL_MAX;

    emacdev->Base->MIID = val;
    emacdev->Base->MIIDA = EMAC_MIIDA_MDCON_Msk | EMAC_MIIDA_BUSY_Msk | EMAC_MIIDA_WRITE_Msk | ((u32)addr << EMAC_MIIDA_PHYAD_Pos) | (u32)reg;
    while(emacdev->Base->MIIDA & EMAC_MIIDA_BUSY_Msk)
    {
        if(--delay == 0)
            return ERR_EMAC_EIO;
    }

    return 0;
}

void emac_suspend(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    // suspend tx/rx
    emacdev->Base->MCMDR &= ~(EMAC_MCMDR_TXON_Msk | EMAC_MCMDR_RXON_Msk);
}

void emac_resume(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    // resume tx/rx
    emacdev->Base->MCMDR |= (EMAC_MCMDR_TXON_Msk | EMAC_MCMDR_RXON_Msk);
    emacdev->Base->TSDR = 0;
    emacdev->Base->RSDR = 0;
}

#if !defined(FOR_EMULATION)
#define EMAC_PHY_RESET_TIMEOUT_US   500000UL    /* IEEE 802.3 22.2.4.1.1: PHY reset completes within 0.5 s */
#define EMAC_PHY_ANEG_TIMEOUT_US    3000000UL   /* auto-negotiation complete and link up */

/* Number of MDIO reads lasting at least 'us': each read waits for a 64-clock MDIO frame, MDC = HCLK / (EMACDIV + 1) */
static u32 mdio_polls(u32 us)
{
    u32 mdc_div = CLK_GetModuleClockDivider(EMAC_MODULE) + 1UL;
    u32 hclk_mhz = CLK_GetHCLKFreq() / 1000000UL;

    return (u32)(((u64)us * hclk_mhz) / (64UL * mdc_div)) + 1UL;
}

/* All modes are advertised: use the best one the link partner supports */
static void phy_lpa_to_mode(u16 lpa, u32 *spd, u32 *dpx)
{
    if(lpa & (ADVERTISE_100FULL | ADVERTISE_100HALF))
    {
        *spd = SPD_100M;
        *dpx = (lpa & ADVERTISE_100FULL) ? DUPLEX_FULL : DUPLEX_HALF;
    }
    else
    {
        *spd = SPD_10M;
        *dpx = (lpa & ADVERTISE_10FULL) ? DUPLEX_FULL : DUPLEX_HALF;
    }
}

/* BMSR link status latches low: the second read returns the current state */
static int phy_read_bmsr(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    if(mdio_read(intf, emacdev->PhyBase, MII_BMSR) < 0)
        return ERR_EMAC_EIO;

    return mdio_read(intf, emacdev->PhyBase, MII_BMSR);
}
#endif

/* Set MCMDR speed/duplex and record the mode in use */
static void mac_set_mode(enum EMACINTF intf, u32 spd, u32 dpx)
{
    EMACdevice *emacdev = &EMACdev[intf];

    if(spd == SPD_100M)
        emacdev->Base->MCMDR |= EMAC_MCMDR_OPMOD_Msk;
    else
        emacdev->Base->MCMDR &= ~EMAC_MCMDR_OPMOD_Msk;

    if(dpx == DUPLEX_FULL)
        emacdev->Base->MCMDR |= EMAC_MCMDR_FDUP_Msk;
    else
        emacdev->Base->MCMDR &= ~EMAC_MCMDR_FDUP_Msk;

    emacdev->Speed = spd;
    emacdev->DuplexMode = dpx;
}

/* Set up the PHY and the MAC speed/duplex; TX/RX stay stopped if it fails */
static int reset_phy(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 spd, dpx;
#if !defined(FOR_EMULATION)
    u32 polls;
    int reg;
#endif

    emacdev->PhyBase = DEFAULT_PHY_BASE;
    spd = emacdev->configs.reg.bits.spd;
    dpx = emacdev->configs.reg.bits.dpx;

    emac_suspend(intf);

#if defined(FOR_EMULATION)
    // no PHY on emulation: the testbench drives the MAC ports directly, so speed and duplex must be fixed
    if((spd == SPD_NEGOTIATE) || (dpx == DUPLEX_NEGOTIATE))
        return ERR_EMAC_EIO;

    mac_set_mode(intf, spd, dpx);
    emacdev->LinkState = 1UL;
#else
    if(spd && dpx)
    {
        // force the PHY to the same speed and duplex, auto-negotiation off
        reg = ((spd == SPD_100M) ? BMCR_SPEED100 : 0) | ((dpx == DUPLEX_FULL) ? BMCR_FULLDPLX : 0);
        if(mdio_write(intf, emacdev->PhyBase, MII_BMCR, (u16)reg) < 0)
            return ERR_EMAC_EIO;
    }
    else // auto negotiation
    {
        // software reset the PHY, BMCR_RESET self-clears when the reset is done
        if(mdio_write(intf, emacdev->PhyBase, MII_BMCR, BMCR_RESET) < 0)
            return ERR_EMAC_EIO;

        polls = mdio_polls(EMAC_PHY_RESET_TIMEOUT_US);
        do {
            reg = mdio_read(intf, emacdev->PhyBase, MII_BMCR);
        } while((reg >= 0) && (reg & BMCR_RESET) && --polls);
        if((reg < 0) || (reg & BMCR_RESET))
            return ERR_EMAC_EIO; // MDIO error or PHY reset timeout

        if(mdio_write(intf, emacdev->PhyBase, MII_ADVERTISE, ADVERTISE_CSMA |
                      ADVERTISE_10HALF | ADVERTISE_10FULL | ADVERTISE_100HALF | ADVERTISE_100FULL) < 0)
            return ERR_EMAC_EIO;

        // enable and restart auto negotiation, don't isolate the PHY
        reg = mdio_read(intf, emacdev->PhyBase, MII_BMCR);
        if((reg < 0) ||
           (mdio_write(intf, emacdev->PhyBase, MII_BMCR, (u16)((reg & ~BMCR_ISOLATE) | BMCR_ANENABLE | BMCR_ANRESTART)) < 0))
            return ERR_EMAC_EIO;

        polls = mdio_polls(EMAC_PHY_ANEG_TIMEOUT_US);
        do {
            reg = mdio_read(intf, emacdev->PhyBase, MII_BMSR);
        } while((reg >= 0) &&
                ((reg & (BMSR_ANEGCOMPLETE | BMSR_LSTATUS)) != (BMSR_ANEGCOMPLETE | BMSR_LSTATUS)) && --polls);
        if(reg < 0)
            return ERR_EMAC_EIO;

        if((reg & (BMSR_ANEGCOMPLETE | BMSR_LSTATUS)) == (BMSR_ANEGCOMPLETE | BMSR_LSTATUS))
        {
            reg = mdio_read(intf, emacdev->PhyBase, MII_LPA);
            if(reg < 0)
                return ERR_EMAC_EIO;
            phy_lpa_to_mode((u16)reg, &spd, &dpx);
        }
        else
        {
            // no link yet (e.g. cable unplugged): run at 100M full duplex, emac_check_link() follows the link later
            spd = SPD_100M;
            dpx = DUPLEX_FULL;
        }
    }
    mac_set_mode(intf, spd, dpx);

    reg = phy_read_bmsr(intf);
    if(reg < 0)
        return ERR_EMAC_EIO;
    emacdev->LinkState = (reg & BMSR_LSTATUS) ? 1UL : 0UL;
#endif
    emac_resume(intf);

    return 0;
}

/**
 * @brief Check the PHY link and keep the MAC speed/duplex in line with auto-negotiation
 * @param[in] intf interface
 * @retval 1 Link up
 * @retval 0 Link down
 * @retval ERR_EMAC_EIO MDIO access failed
 * @note Call it periodically after emac_open(). On emulation there is no PHY and the fixed mode is reported as link up.
 */
int emac_check_link(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
#if !defined(FOR_EMULATION)
    u32 spd, dpx;
    int bmsr, lpa;

    bmsr = phy_read_bmsr(intf);
    if(bmsr < 0)
        return ERR_EMAC_EIO;

    emacdev->LinkState = (bmsr & BMSR_LSTATUS) ? 1UL : 0UL;

    // auto-negotiation: the MAC follows the link partner, the mode is changed with TX/RX stopped
    if(emacdev->LinkState && (bmsr & BMSR_ANEGCOMPLETE) &&
       !(emacdev->configs.reg.bits.spd && emacdev->configs.reg.bits.dpx))
    {
        lpa = mdio_read(intf, emacdev->PhyBase, MII_LPA);
        if(lpa < 0)
            return ERR_EMAC_EIO;

        phy_lpa_to_mode((u16)lpa, &spd, &dpx);
        if((spd != emacdev->Speed) || (dpx != emacdev->DuplexMode))
        {
            emac_suspend(intf);
            mac_set_mode(intf, spd, dpx);
            emac_resume(intf);
        }
    }
#endif
    return (int)emacdev->LinkState;
}

static void set_mac_addr(enum EMACINTF intf, u8 *addr, u8 id)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 cam;

    if(id > 14)
        return;

    /* CAMxM/CAMxL pairs are contiguous from CAM0M, 8 bytes per entry */
    cam = (u32)&emacdev->Base->CAM0M + (u32)id * 8UL;
    *(__IO u32 *)cam = (addr[0] << 24) | (addr[1] << 16) |
                       (addr[2] << 8)  | addr[3];
    *(__IO u32 *)(cam + 4UL) = (addr[4] << 24) | (addr[5] << 16);
#if !defined(FOR_EMULATION)
    // enable cmp
    if((emacdev->Base->CAMCMR & EMAC_CAMCMR_ECMP_Msk) == 0)
        emacdev->Base->CAMCMR |= EMAC_CAMCMR_ECMP_Msk;
#endif
    emacdev->Base->CAMEN |= 0x1 << id;
}

void set_control_frame(enum EMACINTF intf, u8 *da, u8 *sa, u16 opcode, u8 time)
{
    EMACdevice *emacdev = &EMACdev[intf];

    set_mac_addr(intf, da, 13);
    set_mac_addr(intf, sa, 14);

    emacdev->Base->CAM15M = ((u32)ETHERTYPE_CF << EMAC_CAM15M_LenType_Pos) | ((u32)opcode & EMAC_CAM15M_OPCode_Msk);
    emacdev->Base->CAM15L = ((u32)time << EMAC_CAM15L_Operand_Pos) & EMAC_CAM15L_Operand_Msk;
    emacdev->Base->CAMEN |= 0x1 << 15;
}

void send_pause_frame(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    emacdev->Base->MCMDR |= EMAC_MCMDR_SDPZ_Msk | EMAC_MCMDR_TXON_Msk;
    emacdev->Base->TSDR = 0;

    while(emacdev->Base->MCMDR & EMAC_MCMDR_SDPZ_Msk);
}

/* hash function */
static u32 bitrev32(u32 value) {
    u32 result = 0;
    for (int i = 0; i < 32; i++) {
        result <<= 1;
        result |= (value & 1);
        value >>= 1;
    }
    return result;
}

#define ETH_POLYNOMIAL_LE 0xEDB88320
static u32 crc32_le(u32 crc, const u8 *data, size_t len) {
    //crc = ~crc;  // Initialize with all bits set to 1 (done by caller: crc32_le(~0, ...))
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            if (crc & 1)
                crc = (crc >> 1) ^ ETH_POLYNOMIAL_LE;
            else
                crc >>= 1;
        }
    }
    //return ~crc;  // Finalize by inverting all bits (done by caller: ~crc32_le(...))
    return crc;
}

#define HASH_TABLE_BITS_LOG2 6
// HW hash group calculation
// mcbitslog2 is 6 for 64 bits
static u32 hash_group_calc(u8 *addr, u32 *mc_filter, int mcbitslog2)
{
    u32 bit_nr;

    bit_nr = bitrev32(~crc32_le(~0, addr, ETH_ALEN)) >> (32 - mcbitslog2);
	mc_filter[bit_nr >> 5] |= 1UL << (bit_nr & 31);

    return bit_nr;
}

/**
 * @brief Set hash filter for multicast or unicast address
 *
 * @param intf
 * @param addr
 * @return u32 bit in hash table
 */
u32 hash_add_filter(enum EMACINTF intf, u8 *addr)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 *mc_filter = emacdev->hash_table;

    emacdev->hash_id = hash_group_calc(addr, mc_filter, HASH_TABLE_BITS_LOG2);
    emacdev->Base->HTMR = mc_filter[1];
    emacdev->Base->HTLR = mc_filter[0];

    return emacdev->hash_id;
}

int hash_mask_filter(enum EMACINTF intf, u32 hashid)
{
    EMACdevice *emacdev = &EMACdev[intf];
    u32 *mc_filter = emacdev->hash_table;

    if(hashid > 63)
        return -1;

    mc_filter[hashid >> 5] &= ~(1UL << (hashid & 31));
    emacdev->Base->HTMR = mc_filter[1];
    emacdev->Base->HTLR = mc_filter[0];

    return 0;
}

void hash_clear_filter(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    memset(emacdev->hash_table, 0, sizeof(emacdev->hash_table));
    emacdev->Base->HTMR = 0;
    emacdev->Base->HTLR = 0;
}

/* ptp function */
static int ts_init(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    u64 addend;

    emac->TSCTL |= TSCTL_DEFAULT;

    // design tsinc to 10ns aka 100MHz, and addend is 2^32/(HCLK/100M) i.e. 2^32*100M/200M
    addend = ((u64)1 << 32) * (u64)EMAC_TS_ACCURACY_MHZ / (u64)EMAC_HCLK_MHZ;
    emacdev->ts_addend = (u32)addend;

    emac->TSINC = 1000/EMAC_TS_ACCURACY_MHZ;
    emac->TSADDEND = emacdev->ts_addend;

    return 0;
}

int ts_set_timespec64(enum EMACINTF intf, struct timespec64 *ts)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    int limit;

    if(!emacdev->configs.reg.bits.ts)
        return ERR_EMAC_PERM;

    emac->UPDSEC = (u32)ts->tv_sec;
    emac->UPDSSEC = ts->tv_nsec;

    emac->TSCTL |= EMAC_TSCTL_TSIEN_Msk;

    limit = 10;
	while (limit--) {
		if (!(emac->TSCTL & EMAC_TSCTL_TSIEN_Msk))
			break;
	}

    if (limit < 0)
		return ERR_EMAC_EIO;

    return 0;
}

int ts_set_time(enum EMACINTF intf, u64 nsec)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    int limit;

    if(!emacdev->configs.reg.bits.ts)
        return ERR_EMAC_PERM;

    emac->UPDSEC = nsec / SEC_TO_NSEC;
    emac->UPDSSEC = nsec % SEC_TO_NSEC;

    emac->TSCTL |= EMAC_TSCTL_TSIEN_Msk;

    limit = 10;
	while (limit--) {
		if (!(emac->TSCTL & EMAC_TSCTL_TSIEN_Msk))
			break;
	}

    if (limit < 0)
		return ERR_EMAC_EIO;

    return 0;
}

void ts_adjust_time_addsub(enum EMACINTF intf, s64 delta)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    int limit;
    int sub = 0;

    if (delta < 0)
        sub = EMAC_UPDSSEC_ADDSUB_Msk;

    delta = llabs(delta);

    emac->UPDSEC = delta / SEC_TO_NSEC;
    emac->UPDSSEC = sub | (delta % SEC_TO_NSEC);
    emac->TSCTL |= EMAC_TSCTL_TSUPDATE_Msk;

    limit = 10;
    while (limit--) {
		if (!(emac->TSCTL & EMAC_TSCTL_TSUPDATE_Msk))
			break;
	}
}

void ts_adjust_freq(enum EMACINTF intf, s32 ppb)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
	u32 diff, addend;
	int neg_adj = 0;
	u64 adj;

	if (ppb < 0) {
		neg_adj = 1;
		ppb = -ppb;
	}

	addend = emacdev->ts_addend;
	adj = addend;
	adj *= ppb;
	diff = adj / SEC_TO_NSEC;
	addend = neg_adj ? (addend - diff) : (addend + diff);
	
    emac->TSADDEND = addend;
}

void ts_get_timespec64(enum EMACINTF intf, struct timespec64 *ts)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;

    if(!ts || !emacdev->configs.reg.bits.ts)
        return;

    ts->tv_nsec = emac->TSSUBSEC & EMAC_TSSUBSEC_SUBSEC_Msk;
    ts->tv_sec = emac->TSSEC;
}

void ts_get_time(enum EMACINTF intf, u64 *nsec)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    u32 sec, subsec;

    if(!emacdev->configs.reg.bits.ts)
        return;

    subsec = emac->TSSUBSEC & EMAC_TSSUBSEC_SUBSEC_Msk;
    sec = emac->TSSEC;

    if(nsec)
        *nsec = (u64)sec * SEC_TO_NSEC + (u64)subsec;
}

void ts_set_alarm(enum EMACINTF intf, u64 nsec)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;

    emac->ALMSEC = nsec / SEC_TO_NSEC;
    emac->ALMSSEC = nsec % SEC_TO_NSEC;

    // enable alarm, it will alarm iff (ALMSEC == TSSEC) && (ALMSSEC == TSSUBSEC)
    emac->MIEN |= EMAC_MIEN_TSALMIEN_Msk;
    emac->TSCTL |= EMAC_TSCTL_TSALMEN_Msk;
}

void ts_delay_alarm(enum EMACINTF intf, u64 nsec)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;

    u32 sec = (u32)(nsec / SEC_TO_NSEC);
    u32 subsec = (u32)(nsec % SEC_TO_NSEC);

    subsec += emac->TSSUBSEC & EMAC_TSSUBSEC_SUBSEC_Msk;
    sec += emac->TSSEC;
    if(subsec >= (u32)SEC_TO_NSEC)
    {
        subsec -= (u32)SEC_TO_NSEC;
        sec++;
    }
    emac->ALMSEC = sec;
    emac->ALMSSEC = subsec;

    // enable alarm, it will alarm iff (ALMSEC == TSSEC) && (ALMSSEC == TSSUBSEC)
    emac->MIEN |= EMAC_MIEN_TSALMIEN_Msk;
    emac->TSCTL |= EMAC_TSCTL_TSALMEN_Msk;
}

int ts_check_alarm(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];

    if(emacdev->ts_alarm_flag)
    {
        emacdev->ts_alarm_flag = 0;
        return 0;
    }
    else
        return 1;
}

/*  Once emac and ts are ready, this can be used as timer delay */
void ts_delay_poll(enum EMACINTF intf, u64 nsdelay)
{
    ts_delay_alarm(intf, nsdelay);
    while(ts_check_alarm(intf));
}

/* This function aligns pulse to SEC */
int pps_cmd_set(enum EMACINTF intf, enum PPSCMD cmd)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;

    if(!emacdev->perout_enable && cmd > PPSCMD_NO_CMD)
        return -1;

    emac->PPSCTL = cmd & EMAC_PPSCTL_PPSCTL_Msk;

    return 0;
}

/**
 * @brief setting period output pulse
 * start/stop = 0 means immediatelly start/stop
 * period = 0 means disable period output
 *
 * @param intf interface
 * @param req structure contains start, stop, period, type
 * @return int 0 if success, else if fail
 */
int pps_perout_cmd_set(enum EMACINTF intf, struct perout_request *req)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    u32 ticks, hi, lo;
    u64 sec, nsec;
    u32 cmd;

    if (req->period == 0) {
        pps_cmd_set(intf, PPSCMD_NO_CMD);
        return 0;
    // } else if (req->period < 2 * SEC_TO_NSEC / HCLK_FREQ) {
    } else if (req->period > HCLK_FREQ / 2) {
        return -1;
    }

    switch (req->type) {
    case PEROUT_START_SINGLE_AT:
        // single pulse do not support immediate start
        if (req->start == 0)
            return -1;
    case PEROUT_START_SEQ_AT:
        // make it close to 50% duty cycle
        ticks = HCLK_FREQ / req->period;
        hi = ticks / 2;
        lo = ticks - hi;
        emac->PPSHW = hi - 1;
        emac->PPSLW = lo - 1;
        if (req->start == 0) {
            cmd = PPSCMD_START_SEQ;
        } else {
            sec = req->start / SEC_TO_NSEC;
            nsec = req->start % SEC_TO_NSEC;
            emac->PPSTSEC = sec;
            emac->PPSTSSEC = nsec;
            cmd = req->type == PEROUT_START_SINGLE_AT ?
                PPSCMD_START_SINGLE_AT_TIME : PPSCMD_START_SEQ_AT_TIME;
        }
        break;
    case PEROUT_STOP_AT:
        if (req->stop == 0) { // stop immediately
            cmd = PPSCMD_NO_CMD;
        } else {
            sec = req->stop / SEC_TO_NSEC;
            nsec = req->stop % SEC_TO_NSEC;
            emac->PPSTSEC = sec;
            emac->PPSTSSEC = nsec;
            cmd = PPSCMD_STOP_SEQ_AT_TIME;
        }
        break;
    default:
        return -1; // invalid request type
    }

    emacdev->perout_enable = 1;
    pps_cmd_set(intf, (enum PPSCMD)cmd);
    emacdev->perout_enable = 0;

    return 0;
}

/* mtu only refers to payload */
int change_mtu(enum EMACINTF intf, u16 mtu)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    
    if(mtu > MAX_MTU)
        return -1;

    emac_suspend(intf);

    if(mtu > MTU_UPPER)
    {
        emacdev->configs.reg.bits.alp = 1;
        emac->MCMDR |= EMAC_MCMDR_ALP_Msk;
    }
    else if(mtu < MTU_LOWER)
    {
        emacdev->configs.reg.bits.arp = 1;
        emac->MCMDR |= EMAC_MCMDR_ARP_Msk;
    }

    emac->DMARFC = (mtu + ETHERNET_HEADER + ETHERNET_CRC) & EMAC_DMARFC_RXMS_Msk; // maximum packet length

    emac_resume(intf);

    return 0;
}

static int emac_init(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    EMAC_T *emac = emacdev->Base;
    int delay;
    int ret;

    // Reset EMAC, SWR self-clears when the reset is done
    emac->MCMDR |= EMAC_MCMDR_SWR_Msk;

    delay = (int)(CLK_GetHCLKFreq() / 1000UL); // at least 1 ms: every poll takes one HCLK or more
    while(delay-- > 0)
    {
        if(!(emac->MCMDR & EMAC_MCMDR_SWR_Msk))
            break;
    }
    if(delay < 0)
        return ERR_EMAC_EIO;

    init_tx_desc_ring(intf);
    init_rx_desc_ring(intf);

    emac->CAMCMR = 0; // the receive filter is built from the config bits below
    emac->MCMDR = MCMDR_DEFAULT;
    emac->MIEN = MIEN_DEFAULT;

    if(intf == EMAC_INTF0)
    {
        set_mac_addr(intf, mac_addr0, 0);

        if(!emacdev->configs.reg.bits.dint)
        {
            NVIC_EnableIRQ(EMAC_IRQn);
        }
    }
    // EMAC_CNT > 1: EMAC1 -> set_mac_addr(intf, mac_addr1, 0); NVIC_EnableIRQ(EMAC1_IRQn);

    ts_init(intf);

    if(emacdev->configs.reg.bits.bcst)
        emac->CAMCMR |= EMAC_CAMCMR_ABP_Msk;
    if(emacdev->configs.reg.bits.mcst)
        emac->CAMCMR |= EMAC_CAMCMR_AMP_Msk;
    if(emacdev->configs.reg.bits.ucst) // higher priority than ecmp
        emac->CAMCMR |= EMAC_CAMCMR_AUP_Msk;
    if(emacdev->configs.reg.bits.ahmp)
    {
        emac->CAMCMR &= ~EMAC_CAMCMR_AMP_Msk;
        emac->CAMCMR |= EMAC_CAMCMR_AHMP_Msk;
    }
    if(emacdev->configs.reg.bits.ahup)
    {
        emac->CAMCMR &= ~EMAC_CAMCMR_AUP_Msk;
        emac->CAMCMR |= EMAC_CAMCMR_AHUP_Msk;
    }
    if(emacdev->configs.reg.bits.ecmp)
        emac->CAMCMR |= EMAC_CAMCMR_ECMP_Msk;
    if(emacdev->configs.reg.bits.ccam)
    {
        emac->CAMCMR &= ~(EMAC_CAMCMR_AHMP_Msk | EMAC_CAMCMR_AHUP_Msk);
        emac->CAMCMR |= EMAC_CAMCMR_CCAM_Msk;
    }
    if(emacdev->configs.reg.bits.coe)
        emac->MCMDR |= EMAC_MCMDR_RTIOEN_Msk;
    if(emacdev->configs.reg.bits.dspcrc)
        emac->MCMDR &= ~EMAC_MCMDR_SPCRC_Msk;
    if(emacdev->configs.reg.bits.aep)
        emac->MCMDR |= EMAC_MCMDR_AEP_Msk;
    if(emacdev->configs.reg.bits.arp)
    {
        emac->MCMDR |= EMAC_MCMDR_ARP_Msk;
        emac->MIEN |= EMAC_MIEN_RPIEN_Msk;
    }
    if(emacdev->configs.reg.bits.alp)
    {
        emac->MCMDR |= EMAC_MCMDR_ALP_Msk;
        emac->MIEN |= EMAC_MIEN_LPIEN_Msk;
    }
#if defined(FOR_EMULATION) || defined(FOR_SIMULATION) || defined(FOR_REAL_CHIP)
    if(emacdev->configs.reg.bits.lpb)
        emac->MCMDR |= EMAC_MCMDR_LBK_Msk;
#endif
    if(emacdev->configs.reg.bits.ts)
    {
        emac->TSCTL |= EMAC_TSCTL_TSEN_Msk | EMAC_TSCTL_TSSNPEN_Msk;
        if(!emacdev->configs.reg.bits.coe)
        {
            emacdev->configs.reg.bits.coe = 1;
            emac->MCMDR |= EMAC_MCMDR_RTIOEN_Msk;
        }
    }
    if(emacdev->configs.reg.bits.tsall)
        emac->TSCTL |= EMAC_TSCTL_TSSNAEN_Msk;
    if(emacdev->configs.reg.bits.wol)
    {
        emac->MCMDR |= EMAC_MCMDR_MGPWKEN_Msk;
        emac->MIEN |= EMAC_MIEN_WOLIEN_Msk;
        emacdev->wol_flag = 0;
    }

    ret = reset_phy(intf);
    if(ret)
        return ret;

    // ready for rx
    emac_ready(intf);

    return 0;
}

int emac_open(enum EMACINTF intf, EMACconfig config)
{
    EMACdevice *emacdev;

    // reject interfaces this chip does not have, before touching EMACdev[]
    if((u32)intf >= EMAC_CNT)
        return ERR_EMAC_NODEV;

    emacdev = &EMACdev[intf];
    memset((void *)emacdev, 0, sizeof(EMACdevice));

    if(intf == EMAC_INTF0) {
        CLK_EnableModuleClock(EMAC_MODULE);
        // MDC = HCLK / 160 = 1.25 MHz @ HCLK 200 MHz (IEEE 802.3 max 2.5 MHz)
        CLK_SetModuleClock(EMAC_MODULE,NA,CLK_CLKDIV2_EMAC(160));
        // RMII pins (pending, board-dependent): SET_EMAC0_RMII_*() in sys.h, PB group or PA/PC/PE group;
        // not needed on emulation, the testbench drives the EMAC ports directly
        if (config.reg.bits.pps)
            SET_EMAC0_PPS_PB6();
        emacdev->Base = EMAC;
    } else {
#if (EMAC_CNT > 1)
#error "EMAC_CNT > 1: set EMAC1 clock, pins and Base here; MAC address and IRQ in emac_init(); check EMAC1_IRQHandler vector name"
#endif
    }

    emacdev->configs = config;

    return emac_init(intf);
}

/* This make emac fetch rxdesc */
void emac_ready(enum EMACINTF intf)
{
    EMACdevice *emacdev = &EMACdev[intf];
    // ready for rx
    emacdev->Base->RSDR = 0;
}
