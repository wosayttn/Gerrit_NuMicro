/**************************************************************************//**
 * @file     dwc2_hcd.h
 * @brief    DWC2 HCD public interface scaffold for Nuvoton UsbHostLib.
 *
 * @note     Function bodies are intentionally not implemented in V0.4
 *           scaffold. Non-void stubs return DWC2_ERR_NOT_IMPLEMENTED.
 *****************************************************************************/

#ifndef DWC2_HCD_H
#define DWC2_HCD_H

#include <stdint.h>
#include "config.h"
#include "usb.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DWC2_OK                         (0)
#define DWC2_ERR_NOT_IMPLEMENTED        (-1000)
#define DWC2_ERR_INVALID_PARAM          (-1001)
#define DWC2_ERR_NO_RESOURCE            (-1002)
#define DWC2_ERR_HW_CONFIG              (-1003)
#define DWC2_ERR_TOPOLOGY               (-1004)
#define DWC2_ERR_DISCONNECTED           (-1005)

extern HC_DRV_T dwc2_driver;

int  dwc2_init(void);
void dwc2_shutdown(void);
void dwc2_suspend(void);
void dwc2_resume(void);

int dwc2_ctrl_xfer(UTR_T *utr);
int dwc2_bulk_xfer(UTR_T *utr);
int dwc2_int_xfer(UTR_T *utr);
int dwc2_iso_xfer(UTR_T *utr);
int dwc2_quit_xfer(UTR_T *utr, EP_INFO_T *ep);

int  dwc2_rh_port_reset(int port);
int  dwc2_rh_polling(void);
void dwc2_irq_handler(void);
void dwc2_poll(void);

#ifndef DWC2_MSC_DIAG_ENABLE
#define DWC2_MSC_DIAG_ENABLE              (0U)
#endif

#if (DWC2_MSC_DIAG_ENABLE != 0U)
#define DWC2_MSC_DIAG_BOT_CBW             (0U)
#define DWC2_MSC_DIAG_BOT_DATA            (1U)
#define DWC2_MSC_DIAG_BOT_CSW             (2U)
#define DWC2_MSC_DIAG_STATUS_PENDING      (0x7FFFFFFFL)
#define DWC2_MSC_DIAG_TIMEOUT_NONE        (0U)
#define DWC2_MSC_DIAG_TIMEOUT_HCD         (1U)
#define DWC2_MSC_DIAG_TIMEOUT_MSC         (2U)
void dwc2_msc_diag_scope_begin(void);
void dwc2_msc_diag_scope_end(int mount_result);
void dwc2_msc_diag_utr_bind(UTR_T *utr, uint8_t opcode, uint32_t tag,
							uint8_t phase);
void dwc2_msc_diag_utr_release(UTR_T *utr);
void dwc2_msc_diag_msc_submit(UTR_T *utr, int status);
void dwc2_msc_diag_msc_timeout(UTR_T *utr, uint32_t elapsed);
void dwc2_msc_diag_msc_quit_result(UTR_T *utr, int quit_result,
								   uint8_t done, int status);
void dwc2_msc_diag_msc_wait_result(UTR_T *utr, int status,
								   uint32_t xfer_len);
void dwc2_msc_diag_flush(void);
void dwc2_msc_diag_poll(void);
#else
#define dwc2_msc_diag_scope_begin() ((void)0)
#define dwc2_msc_diag_scope_end(mount_result) ((void)0)
#define dwc2_msc_diag_utr_bind(utr, opcode, tag, phase) ((void)0)
#define dwc2_msc_diag_utr_release(utr) ((void)0)
#define dwc2_msc_diag_msc_submit(utr, status) ((void)0)
#define dwc2_msc_diag_msc_timeout(utr, elapsed) ((void)0)
#define dwc2_msc_diag_msc_quit_result(utr, quit_result, done, status) ((void)0)
#define dwc2_msc_diag_msc_wait_result(utr, status, xfer_len) ((void)0)
#define dwc2_msc_diag_flush() ((void)0)
#define dwc2_msc_diag_poll() ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* DWC2_HCD_H */
