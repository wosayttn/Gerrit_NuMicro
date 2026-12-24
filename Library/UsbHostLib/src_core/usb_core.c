/**************************************************************************//**
 * @file     usb_core.c
 * @version  V1.00
 * @brief    USB Host library core driver.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 * @copyright Copyright (C) 2023-2026 Nuvoton Technology Corp. All rights reserved.
*****************************************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#include "NuMicro.h"

#include "usb.h"
#include "hub.h"

/// @cond HIDDEN_SYMBOLS

//USBH_T     *_ohci0;
//USBH1_T    *_ohci1;
#ifdef ENABLE_EHCI
    HSUSBH_T   *_ehci;
#endif

#ifdef ENABLE_DWC
    HSUSBH_T   *_dwc0;
#endif

static UDEV_DRV_T   *_drivers[MAX_UDEV_DRIVER];

static CONN_FUNC  *g_conn_func;
static CONN_FUNC  *g_disconn_func;

/* Foreground owns this workspace while the cleanup guard is held. */
typedef struct
{
    UDEV_T *psDevice;
    uint32_t u32ParentIndex;
    uint8_t u8Depth;
    uint8_t u8Selected;
} USBH_DEVICE_WALK_T;

static USBH_DEVICE_WALK_T s_asDeviceWalk[DMA_MEM_UNIT_NUM];
static volatile uint8_t s_u8DeviceCleanupBusy;

static int _ovc_active_high = 0;

/**
 * @brief Read the per-device submission gate.
 * @param[in] psDevice Live device, or NULL.
 * @return One only for an active device with an installed controller.
 * @details This pure getter deliberately ignores the Core cleanup guard so
 *          reset enumeration can submit while that guard still prevents reentry.
 */
int usbh_device_can_submit(const UDEV_T *psDevice)
{
    return ((psDevice != USBNULL) && (psDevice->hc_driver != USBNULL) &&
            (psDevice->u8HcTransition == USBH_DEVICE_ACTIVE)) ? 1 : 0;
}

/**
 * @brief Read whether a device is offline for class teardown.
 * @param[in] psDevice Live device, or NULL.
 * @return One for DRAINED or TEARDOWN, otherwise zero.
 * @details TEARDOWN forbids class I/O; only DRAINED certifies hook completion.
 */
int usbh_device_is_offline(const UDEV_T *psDevice)
{
    return ((psDevice != USBNULL) &&
            ((psDevice->u8HcTransition == USBH_DEVICE_DRAINED) ||
             (psDevice->u8HcTransition == USBH_DEVICE_TEARDOWN))) ? 1 : 0;
}

/**
 * @brief Read whether Core owns a device lifetime transition.
 * @return One while checked removal or reset is active, otherwise zero.
 * @details Hub polling must not recurse from prepare or class callbacks.
 */
int usbh_device_cleanup_active(void)
{
    return (s_u8DeviceCleanupBusy != 0U) ? 1 : 0;
}

/**
 * @brief Acquire the foreground-only lifetime guard.
 * @return Zero on success, or busy for masked, ISR, or recursive execution.
 * @details Interrupts stay enabled during validation, drain, and teardown.
 */
static int usbh_device_cleanup_enter(void)
{
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (s_u8DeviceCleanupBusy != 0U))
    {
        return USBH_ERR_BUSY;
    }

    s_u8DeviceCleanupBusy = 1U;
    __DMB();
    return USBH_OK;
}

/**
 * @brief Validate the live list and identify a complete target subtree.
 * @param[in] psTarget Requested live device identity.
 * @param[out] pu32Count Number of validated device entries.
 * @return Zero on success, otherwise an invalid identity/tree error.
 * @details Device/interface walks are pool-bounded. Parent interface membership,
 *          controller ownership, and every ancestor chain are checked before gates
 *          or callbacks change. Multiple controllers may share the global list.
 */
static int usbh_device_tree_validate(UDEV_T *psTarget, uint32_t *pu32Count)
{
    UDEV_T *psDevice;
    IFACE_T *psIface;
    IFACE_T *psParentIface;
    uint32_t u32Count = 0U;
    uint32_t u32Target = DMA_MEM_UNIT_NUM;
    uint32_t u32Index;
    uint32_t u32Other;
    uint32_t u32IfaceCount;
    uint32_t u32Ancestor;
    uint32_t u32Depth;

    if (psTarget == USBNULL)
    {
        return USBH_ERR_INVALID_PARAM;
    }

    psDevice = g_udev_list;
    for (u32Count = 0U; (psDevice != USBNULL) &&
         (u32Count < DMA_MEM_UNIT_NUM); u32Count++)
    {
        for (u32Other = 0U; u32Other < u32Count; u32Other++)
        {
            if (s_asDeviceWalk[u32Other].psDevice == psDevice)
            {
                return USBH_ERR_INVALID_PARAM;
            }
        }
        if ((psDevice->hc_driver == USBNULL) ||
            (psDevice->u8HcTransition > USBH_DEVICE_TEARDOWN))
        {
            return USBH_ERR_INVALID_PARAM;
        }
        s_asDeviceWalk[u32Count].psDevice = psDevice;
        s_asDeviceWalk[u32Count].u32ParentIndex = DMA_MEM_UNIT_NUM;
        s_asDeviceWalk[u32Count].u8Selected = 0U;
        if (psDevice == psTarget)
        {
            u32Target = u32Count;
        }
        psIface = psDevice->iface_list;
        for (u32IfaceCount = 0U; (psIface != USBNULL) &&
             (u32IfaceCount < DMA_MEM_UNIT_NUM); u32IfaceCount++)
        {
            if (psIface->udev != psDevice)
            {
                return USBH_ERR_INVALID_PARAM;
            }
            psIface = psIface->next;
        }
        if (psIface != USBNULL)
        {
            return USBH_ERR_INVALID_PARAM;
        }
        psDevice = psDevice->next;
    }
    if ((psDevice != USBNULL) || (u32Target == DMA_MEM_UNIT_NUM))
    {
        return USBH_ERR_INVALID_PARAM;
    }

    for (u32Index = 0U; u32Index < u32Count; u32Index++)
    {
        psDevice = s_asDeviceWalk[u32Index].psDevice;
        if (psDevice->parent == USBNULL)
        {
            continue;
        }
        psParentIface = psDevice->parent->iface;
        if (psParentIface == USBNULL)
        {
            return USBH_ERR_INVALID_PARAM;
        }
        /* Match the interface by identity before dereferencing its owner. */
        for (u32Other = 0U; u32Other < u32Count; u32Other++)
        {
            psIface = s_asDeviceWalk[u32Other].psDevice->iface_list;
            for (u32IfaceCount = 0U; (psIface != USBNULL) &&
                 (u32IfaceCount < DMA_MEM_UNIT_NUM); u32IfaceCount++)
            {
                if (psIface == psParentIface)
                {
                    s_asDeviceWalk[u32Index].u32ParentIndex = u32Other;
                    break;
                }
                psIface = psIface->next;
            }
            if (s_asDeviceWalk[u32Index].u32ParentIndex != DMA_MEM_UNIT_NUM)
            {
                break;
            }
        }
        if ((u32Other == u32Count) ||
            (s_asDeviceWalk[u32Other].psDevice->hc_driver != psDevice->hc_driver))
        {
            return USBH_ERR_INVALID_PARAM;
        }
    }

    for (u32Index = 0U; u32Index < u32Count; u32Index++)
    {
        u32Ancestor = u32Index;
        for (u32Depth = 0U; (u32Ancestor != DMA_MEM_UNIT_NUM) &&
             (u32Depth < (MAX_HUB_DEVICE + 1U)); u32Depth++)
        {
            if (u32Ancestor == u32Target)
            {
                s_asDeviceWalk[u32Index].u8Selected = 1U;
            }
            u32Ancestor = s_asDeviceWalk[u32Ancestor].u32ParentIndex;
        }
        if (u32Ancestor != DMA_MEM_UNIT_NUM)
        {
            return USBH_ERR_INVALID_PARAM;
        }
        s_asDeviceWalk[u32Index].u8Depth = (uint8_t)u32Depth;
    }
    *pu32Count = u32Count;
    return USBH_OK;
}

/**
 * @brief Close all subtree gates and prepare devices child-first.
 * @param[in] psTarget Root of the validated subtree.
 * @param[in] eAction Target action; descendants always use REMOVE.
 * @param[in] u32Count Validated workspace length.
 * @return Zero only when every installed preparation hook succeeds.
 * @details Failure retains every object and all closed gates. NULL legacy hooks
 *          keep legacy cancellation semantics and never publish DRAINED.
 */
static int usbh_device_tree_prepare(UDEV_T *psTarget,
                                    USBH_HC_DEVICE_ACTION_E eAction,
                                    uint32_t u32Count)
{
    UDEV_T *psDevice;
    uint32_t u32Index;
    uint32_t u32Depth;
    int i32Ret;

    for (u32Index = 0U; u32Index < u32Count; u32Index++)
    {
        if (s_asDeviceWalk[u32Index].u8Selected != 0U)
        {
            s_asDeviceWalk[u32Index].psDevice->u8HcTransition = USBH_DEVICE_QUIESCING;
        }
    }
    __DMB();

    for (u32Depth = MAX_HUB_DEVICE + 1U; u32Depth != 0U; u32Depth--)
    {
        for (u32Index = 0U; u32Index < u32Count; u32Index++)
        {
            if ((s_asDeviceWalk[u32Index].u8Selected == 0U) ||
                (s_asDeviceWalk[u32Index].u8Depth != u32Depth))
            {
                continue;
            }
            psDevice = s_asDeviceWalk[u32Index].psDevice;
            if (psDevice->hc_driver->prepare_device == USBNULL)
            {
                continue;
            }
            i32Ret = usbh_hc_prepare_device(psDevice,
                         (psDevice == psTarget) ? eAction : USBH_HC_DEVICE_REMOVE);
            if (i32Ret != USBH_OK)
            {
                return i32Ret;
            }
            psDevice->u8HcTransition = USBH_DEVICE_DRAINED;
        }
    }
    __DMB();
    return USBH_OK;
}

/**
 * @brief Tear down one prepared device without recursively visiting children.
 * @param[in] psDevice Validated live device.
 * @param[in] u8KeepDevice Nonzero retains the device, configuration, and address.
 * @return None.
 * @details The complete old interface list survives every disconnect callback.
 *          Legacy NULL-hook controllers still use their existing quit operations.
 */
static void usbh_device_release_one(UDEV_T *psDevice, uint8_t u8KeepDevice)
{
    IFACE_T *psIface;
    IFACE_T *psNext;
    uint32_t u32Count;

    /* Only an installed successful barrier grants offline-release semantics. */
    if (psDevice->u8HcTransition == USBH_DEVICE_DRAINED)
    {
        psDevice->u8HcTransition = USBH_DEVICE_TEARDOWN;
    }
    __DMB();
    if (g_disconn_func != USBNULL)
    {
        g_disconn_func(psDevice, 0);
    }
    (void)usbh_quit_xfer(psDevice, &psDevice->ep0);

    psIface = psDevice->iface_list;
    for (u32Count = 0U; (psIface != USBNULL) &&
         (u32Count < DMA_MEM_UNIT_NUM); u32Count++)
    {
        psNext = psIface->next;
        if ((psIface->driver != USBNULL) && (psIface->driver->disconnect != USBNULL))
        {
            psIface->driver->disconnect(psIface);
        }
        psIface = psNext;
    }
    psIface = psDevice->iface_list;
    for (u32Count = 0U; (psIface != USBNULL) &&
         (u32Count < DMA_MEM_UNIT_NUM); u32Count++)
    {
        psNext = psIface->next;
        psDevice->iface_list = psNext;
        (void)usbh_free_mem(psIface, sizeof(*psIface));
        psIface = psNext;
    }

    if (u8KeepDevice == 0U)
    {
        /* Retire configuration before returning the reserved address to the pool. */
        if (psDevice->cfd_buff != USBNULL)
        {
            if (psDevice->cfd_buff_size != 0U)
            {
                (void)usbh_free_mem(psDevice->cfd_buff, psDevice->cfd_buff_size);
            }
            psDevice->cfd_buff = USBNULL;
            psDevice->cfd_buff_size = 0U;
        }
        if (psDevice->dev_num != 0U)
        {
            free_dev_address(psDevice->dev_num);
        }
        free_device(psDevice);
    }
}

/**
 * @brief Release a fully prepared subtree in child-first order.
 * @param[in] psTarget Subtree root.
 * @param[in] u32Count Validated workspace length.
 * @param[in] u8KeepTarget Nonzero retains only the root for reset enumeration.
 * @return None.
 * @details No class callback or release is reached before all hooks pass.
 */
static void usbh_device_tree_release(UDEV_T *psTarget, uint32_t u32Count,
                                    uint8_t u8KeepTarget)
{
    uint32_t u32Index;
    uint32_t u32Depth;
    UDEV_T *psDevice;

    for (u32Depth = MAX_HUB_DEVICE + 1U; u32Depth != 0U; u32Depth--)
    {
        for (u32Index = 0U; u32Index < u32Count; u32Index++)
        {
            if ((s_asDeviceWalk[u32Index].u8Selected != 0U) &&
                (s_asDeviceWalk[u32Index].u8Depth == u32Depth))
            {
                psDevice = s_asDeviceWalk[u32Index].psDevice;
                usbh_device_release_one(psDevice,
                    ((psDevice == psTarget) && (u8KeepTarget != 0U)) ? 1U : 0U);
            }
        }
    }
}

/**
 * @brief Ask one controller to prepare for shared allocation reset.
 * @param[in] psDriver Controller operation table.
 * @return Hook result, or a common invalid/unsupported error.
 * @details Missing hooks never imply that hardware or callbacks are drained.
 */
int usbh_hc_prepare_reinit(const HC_DRV_T *psDriver)
{
    if (psDriver == USBNULL)
    {
        return USBH_ERR_INVALID_PARAM;
    }

    if (psDriver->prepare_reinit == USBNULL)
    {
        return USBH_ERR_NOT_SUPPORTED;
    }

    return psDriver->prepare_reinit();
}

/**
 * @brief Dispatch controller-neutral device preparation.
 * @param[in] psDevice Live device whose controller owns the operation.
 * @param[in] eAction Reset or removal preparation.
 * @return Hook result, or a common invalid/unsupported error.
 * @details This does not free objects or supply the Core transition gate.
 */
int usbh_hc_prepare_device(UDEV_T *psDevice, USBH_HC_DEVICE_ACTION_E eAction)
{
    if ((psDevice == USBNULL) || (psDevice->hc_driver == USBNULL) ||
        ((eAction != USBH_HC_DEVICE_RESET) &&
         (eAction != USBH_HC_DEVICE_REMOVE)))
    {
        return USBH_ERR_INVALID_PARAM;
    }

    if (psDevice->hc_driver->prepare_device == USBNULL)
    {
        return USBH_ERR_NOT_SUPPORTED;
    }

    return psDevice->hc_driver->prepare_device(psDevice, eAction);
}

/**
 * @brief Deliver a borrowed topology event to its controller.
 * @param[in] psDriver Controller receiving the event.
 * @param[in] psEvent Live event and device identities for this call only.
 * @return Hook result, or a common invalid/unsupported error.
 * @details Reject malformed or cross-controller events before dispatch.
 */
int usbh_hc_topology_changed(const HC_DRV_T *psDriver,
                            const USBH_TOPOLOGY_EVENT_T *psEvent)
{
    if ((psDriver == USBNULL) || (psEvent == USBNULL))
    {
        return USBH_ERR_INVALID_PARAM;
    }

    if (((psEvent->hub != USBNULL) &&
         (psEvent->hub->hc_driver != psDriver)) ||
        ((psEvent->device != USBNULL) &&
         (psEvent->device->hc_driver != psDriver)))
    {
        return USBH_ERR_INVALID_PARAM;
    }

    switch (psEvent->kind)
    {
        case USBH_TOPOLOGY_HUB_METADATA_READY:
            if ((psEvent->hub == USBNULL) ||
                (psEvent->iface == USBNULL) ||
                (psEvent->iface->udev != psEvent->hub) ||
                (psEvent->metadata_generation == 0U))
            {
                return USBH_ERR_INVALID_PARAM;
            }
            break;

        case USBH_TOPOLOGY_PORT_RESET_BEGIN:
            if ((psEvent->hub == USBNULL) || (psEvent->port == 0U) ||
                (psEvent->iface != USBNULL))
            {
                return USBH_ERR_INVALID_PARAM;
            }
            break;

        case USBH_TOPOLOGY_DEVICE_REMOVE_BEGIN:
            if ((psEvent->device == USBNULL) || (psEvent->iface != USBNULL))
            {
                return USBH_ERR_INVALID_PARAM;
            }
            break;

        default:
            return USBH_ERR_INVALID_PARAM;
    }

    if (psDriver->topology_changed == USBNULL)
    {
        return USBH_ERR_NOT_SUPPORTED;
    }

    return psDriver->topology_changed(psEvent);
}

/**
 * @brief Query whether downstream hub work may be consumed now.
 * @param[in] psDriver Controller operation table, or NULL.
 * @return Zero for an invalid driver; one for a legacy NULL hook.
 * @details Pure permission query, not preparation, drain, or resource admission.
 */
int usbh_hc_can_poll(const HC_DRV_T *psDriver)
{
    if (psDriver == USBNULL)
    {
        return 0;
    }
    return (psDriver->can_poll == USBNULL) ? 1 : psDriver->can_poll();
}

/**
 * @brief Notify one fully prepared subtree before releasing any identity.
 * @param[in] psDevice Root whose descendants are still linked and alive.
 * @return Installed hook result, or success for the explicit legacy skip.
 * @details A missing hook does not certify drain; installed errors propagate.
 */
static int usbh_device_topology_remove(UDEV_T *psDevice)
{
    USBH_TOPOLOGY_EVENT_T sEvent = {0};

    if (psDevice->hc_driver->topology_changed == USBNULL)
    {
        return USBH_OK;
    }
    sEvent.kind = USBH_TOPOLOGY_DEVICE_REMOVE_BEGIN;
    sEvent.device = psDevice;
    return usbh_hc_topology_changed(psDevice->hc_driver, &sEvent);
}

/**
 * @brief Run supported controller barriers before any shared state is reset.
 * @return Zero on success, otherwise the first installed hook's failure.
 * @details A NULL optional hook explicitly keeps legacy behavior. It does not
 *          certify a legacy controller's DMA or callback retirement.
 */
static int usbh_hc_prepare_enabled(void)
{
    int i32Ret = USBH_OK;

    /* Keep every installed barrier ahead of IRQ/base/allocator changes. */
    (void)i32Ret;
#ifdef ENABLE_OHCI0
    if (ohci0_driver.prepare_reinit != USBNULL)
    {
        i32Ret = usbh_hc_prepare_reinit(&ohci0_driver);
        if (i32Ret != USBH_OK)
        {
            return i32Ret;
        }
    }
#endif
#ifdef ENABLE_OHCI1
    if (ohci1_driver.prepare_reinit != USBNULL)
    {
        i32Ret = usbh_hc_prepare_reinit(&ohci1_driver);
        if (i32Ret != USBH_OK)
        {
            return i32Ret;
        }
    }
#endif
#ifdef ENABLE_EHCI
    if (ehci_driver.prepare_reinit != USBNULL)
    {
        i32Ret = usbh_hc_prepare_reinit(&ehci_driver);
        if (i32Ret != USBH_OK)
        {
            return i32Ret;
        }
    }
#endif
#ifdef ENABLE_DWC
    if (dwc2_driver.prepare_reinit != USBNULL)
    {
        i32Ret = usbh_hc_prepare_reinit(&dwc2_driver);
        if (i32Ret != USBH_OK)
        {
            return i32Ret;
        }
    }
#endif
    return USBH_OK;
}

/// @endcond HIDDEN_SYMBOLS
/**
  * @brief       Initialize USB Host controller and USB stack.
  *
  * @return      None.
  */
void  usbh_core_init(void)
{
    int i32Ret;

    if (usbh_device_cleanup_active() != 0)
    {
        USB_error("USB cleanup is active; stack initialization rejected.\n");
        return;
    }

    /* Preserve old controller identities until every installed barrier passes. */
    i32Ret = usbh_hc_prepare_enabled();
    if (i32Ret != USBH_OK)
    {
        USB_error("USB controller preparation failed; stack initialization aborted. [%d]\n", i32Ret);
        return;
    }
#ifdef ENABLE_EHCI
    DISABLE_EHCI_IRQ();
#endif
#ifdef ENABLE_OHCI0
    DISABLE_OHCI0_IRQ();
#endif
#ifdef ENABLE_OHCI1
    DISABLE_OHCI1_IRQ();
#endif
#ifdef ENABLE_OHCI0//hydra...
    _ohci0 = USBH0;
#endif
#ifdef ENABLE_OHCI1//Synopsys...
    _ohci1 = USBH1;
#endif
#ifdef ENABLE_EHCI//Synopsys...
    _ehci = HSUSBH;
#endif
    
#ifdef ENABLE_DWC//Synopsys...
    DISABLE_DWC0_IRQ();
    _dwc0 = HSUSBH;
#endif    

    (void)memset(_drivers, 0, sizeof(_drivers));

    g_conn_func = USBNULL;
    g_disconn_func = USBNULL;

    (void)usbh_hub_init();

    usbh_memory_init();
#ifdef ENABLE_OHCI0
    if (_ovc_active_high)
    {
        _ohci0->HcMiscControl &= ~USBH_HcMiscControl_OCAL_Msk; // Over-current active high
    }
    else
    {
        _ohci0->HcMiscControl |= USBH_HcMiscControl_OCAL_Msk; // Over-current active Low
    }

#endif

#if defined ENABLE_EHCI || defined ENABLE_OHCI1

    if (_ovc_active_high)
    {
        // Over-current active high
        HSOTG_SET_VBUS_OC_POL(HSOTG_VBUS_OC_VALID_HIGH);
        HSOTG_SET_VBUS_STS_POL(HSOTG_VBUS_ST_VALID_LOW);
    }
    else
    {
        // Over-current active Low
        HSOTG_SET_VBUS_OC_POL(HSOTG_VBUS_OC_VALID_LOW);
        HSOTG_SET_VBUS_STS_POL(HSOTG_VBUS_ST_VALID_HIGH);
    }

#endif

#ifdef ENABLE_OHCI0
    ohci0_driver.init();
    USB_debug("OHCI0 init done.\n");
    ENABLE_OHCI0_IRQ();
#endif

#ifdef ENABLE_OHCI1
    ohci1_driver.init();
    USB_debug("OHCI1 init done.\n");
    ENABLE_OHCI1_IRQ();
#endif

#ifdef ENABLE_EHCI
    ehci_driver.init();
    USB_debug("EHCI init done.\n");
    ENABLE_EHCI_IRQ();
#endif

#ifdef ENABLE_DWC
    i32Ret = dwc2_driver.init();
    USB_debug("DWC2 init done.[%d]\n", i32Ret);
    if (i32Ret == 0)
    {
        ENABLE_DWC0_IRQ();
    }
    else
    {
        USB_error("DWC2 init failed; IRQ remains disabled.[%d]\n", i32Ret);
    }
#endif


}

/**
 * @brief       Initialize USB Host controller and USB stack.
 *
 * @param[in]   ovc_alv   Over-current active level setting
 *                        0: active low
 *                        1: active high
 * @return      None.
 */
void  usbh_core_init_ex(int ovc_alv)
{
    if (usbh_device_cleanup_active() != 0)
    {
        return;
    }
    _ovc_active_high = ovc_alv;
    usbh_core_init();
}

/**
  * @brief    Install device connect and disconnect callback function.
  *
  * @param[in]  conn_func       Device connect callback function.
  * @param[in]  disconn_func    Device disconnect callback function.
  * @return     None.
  */
void usbh_install_conn_callback(CONN_FUNC *conn_func, CONN_FUNC *disconn_func)
{
    g_conn_func = conn_func;
    g_disconn_func = disconn_func;
}

static int  reset_device(UDEV_T *udev)
{
    if (udev->parent == USBNULL)
    {
        if (udev->hc_driver)
        {
            return udev->hc_driver->rthub_port_reset(udev->port_num - 1U);
        }
        else
        {
            return USBH_ERR_NOT_FOUND;
        }
    }
    else
    {
        return udev->parent->port_reset(udev->parent, udev->port_num);
    }
}

#ifdef ENABLE_EHCI
    static uint32_t ehci_UCMDR;
#endif

/**
  * @brief    Suspend USB Host Controller and devices
  * @return   None
  */
void usbh_suspend(void)
{
#ifdef ENABLE_EHCI
    int   time_out = 10;   /* ms */
#endif

#ifdef ENABLE_OHCI0
    uint32_t ohci0_HcControl_tamp = 0U;

    /* port is hydra */
    /* set port suspend if connected */
    if (_ohci0->HcRhPortStatus[0] & USBH_HcRhPortStatus_CCS_Msk)
    {
        _ohci0->HcRhPortStatus[0] = USBH_HcRhPortStatus_PSS_Msk;    /* set port suspend    */
    }

    /* enable Device Remote Wakeup */
    _ohci0->HcRhStatus |= USBH_HcRhStatus_DRWE_Msk;

    /* enable USBH RHSC interrupt for system wakeup */
    _ohci0->HcInterruptEnable =  USBH_HcInterruptEnable_RHSC_Msk | USBH_HcInterruptEnable_RD_Msk;

    /* set Host Controller enter suspend state */
    ohci0_HcControl_tamp = _ohci0->HcControl;
    _ohci0->HcControl = ((ohci0_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (3U << USBH_HcControl_HCFS_Pos));
#endif

#ifdef ENABLE_OHCI1
    uint32_t ohci1_HcControl_tamp = 0U;

    /* port is Synopsys */
    /* set port suspend if deivce has been not connected */
    if ((_ohci1->HcRhPortStatus[0] & ~USBH_HcRhPortStatus_CCS_Msk) == 0)
    {
        _ohci1->HcRhPortStatus[0] = USBH_HcRhPortStatus_PSS_Msk;    /* set port suspend    */
    }

    /* enable Device Remote Wakeup */
    _ohci1->HcRhStatus |= USBH_HcRhStatus_DRWE_Msk;

    /* enable USBH RHSC interrupt for system wakeup */
    _ohci1->HcInterruptEnable =  USBH_HcInterruptEnable_RHSC_Msk | USBH_HcInterruptEnable_RD_Msk;

    /* set Host Controller enter suspend state */
    ohci1_HcControl_tamp = _ohci1->HcControl;
    _ohci1->HcControl = ((ohci1_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (3U << USBH_HcControl_HCFS_Pos));
#endif

#ifdef ENABLE_EHCI
    ehci_UCMDR = _ehci->UCMDR;

    if (_ehci->UPSCR[0] & HSUSBH_UPSCR_PE_Msk)
    {
        _ehci->UPSCR[0] |= HSUSBH_UPSCR_SUSPEND_Msk;
        delay_us(2000);         /* wait 2 ms */
    }

    _ehci->UCMDR &= ~(HSUSBH_UCMDR_PSEN_Msk | HSUSBH_UCMDR_ASEN_Msk | HSUSBH_UCMDR_RUN_Msk);

    while (time_out > 0)
    {
        if (!(_ehci->UCMDR & HSUSBH_UCMDR_RUN_Msk) && (_ehci->USTSR & HSUSBH_USTSR_HCHalted_Msk))
        {
            break;
        }

        delay_us(1000);         /* wait 1 ms */
        time_out --;
    }

    if (time_out == 0)
    {
        USB_error("usbh_suspend - RUN/HCHalted error!\n");
    }

    delay_us(100);
#endif
#ifdef ENABLE_DWC
    /* Keep DWC port signaling and request ownership inside its HCD. */
    dwc2_driver.suspend();
#endif
}

/**
  * @brief    Resume USB Host controller and devices
  * @return   None
  */
void usbh_resume(void)
{
#ifdef ENABLE_OHCI0
    uint32_t ohci0_HcControl_tamp = 0U;
    /*hydra*/
    ohci0_HcControl_tamp = _ohci0->HcControl;
    _ohci0->HcControl = (ohci0_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (1U << USBH_HcControl_HCFS_Pos);

    if (_ohci0->HcRhPortStatus[0] & USBH_HcRhPortStatus_PSS_Msk)
    {
        _ohci0->HcRhPortStatus[0] = USBH_HcRhPortStatus_POCI_Msk;   /* clear suspend status */
    }

    delay_us(30000);                       /* wait at least 30ms for Host to resume device */

    /* enter operational state */
    ohci0_HcControl_tamp = _ohci0->HcControl;
    _ohci0->HcControl = (ohci0_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (2U << USBH_HcControl_HCFS_Pos);
#endif

#ifdef ENABLE_EHCI

    _ehci->UCMDR = ehci_UCMDR;

    if (_ehci->UPSCR[0] & HSUSBH_UPSCR_PE_Msk)
    {
        _ehci->UPSCR[0] |= HSUSBH_UPSCR_FPR_Msk;
        delay_us(25000);                         /* keep resume signal for 25 ms */
        _ehci->UPSCR[0] &= ~HSUSBH_UPSCR_FPR_Msk;
    }

    delay_us(1000);
#endif

#ifdef ENABLE_OHCI1
    uint32_t ohci1_HcControl_tamp = 0U;
    /*Synopsys*/
    ohci1_HcControl_tamp = _ohci1->HcControl;
    _ohci1->HcControl = (ohci1_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (1U << USBH_HcControl_HCFS_Pos);

    if (_ohci1->HcRhPortStatus[0] & USBH_HcRhPortStatus_PSS_Msk)
    {
        _ohci1->HcRhPortStatus[0] = USBH_HcRhPortStatus_POCI_Msk;   /* clear suspend status */
    }

    delay_us(30000);                       /* wait at least 30ms for Host to resume device */

    /* enter operational state */
    ohci1_HcControl_tamp = _ohci1->HcControl;
    _ohci1->HcControl = (ohci1_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (2U << USBH_HcControl_HCFS_Pos);
#endif

#ifdef ENABLE_DWC
    dwc2_driver.resume();
#endif
}

void usbh_core_deinit(void)
{
    int   time_out = 10;   /* ms */

#ifdef ENABLE_OHCI0
    uint32_t ohci0_HcControl_tamp = 0;
    /*hydra*/
    //disable ohci irq
    DISABLE_OHCI0_IRQ();
    //disable ohci mode.
    ohci0_HcControl_tamp = _ohci0->HcControl;
    _ohci0->HcControl = (ohci0_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (3 << USBH_HcControl_HCFS_Pos);

    while (time_out > 0)
    {
        if (((_ohci0->HcControl & (3 << USBH_HcControl_HCFS_Pos)) == (3 << USBH_HcControl_HCFS_Pos)) && !(_ohci0->HcCommandStatus & USBH1_HcCommandStatus_HCR_Msk))
        {
            printf("ohci0_deinit done\n");
            break;
        }

        delay_us(1000);         /* wait 1 ms */
        time_out --;
    }

    if (time_out == 0)
    {
        USB_error("ohci0_deinit - HCFS error!\n");
    }

    delay_us(20000);                       /* wait at least 20ms */
#endif

#ifdef ENABLE_OHCI1
    time_out = 10; /* ms */
    uint32_t ohci1_HcControl_tamp = 0;
    /*Synopsys*/
    //disable ohci irq
    DISABLE_OHCI1_IRQ();
    //disable ohci mode.
    ohci1_HcControl_tamp = _ohci1->HcControl;
    _ohci1->HcControl = ((ohci1_HcControl_tamp & ~USBH_HcControl_HCFS_Msk) | (3 << USBH_HcControl_HCFS_Pos));

    while (time_out > 0)
    {
        if (((_ohci1->HcControl & (3 << USBH_HcControl_HCFS_Pos)) == (3 << USBH_HcControl_HCFS_Pos)) && !(_ohci1->HcCommandStatus & USBH1_HcCommandStatus_HCR_Msk))
        {
            printf("ohci1_deinit done\n");
            break;
        }

        delay_us(1000);         /* wait 1 ms */
        time_out --;
    }

    if (time_out == 0)
    {
        USB_error("ohci1_deinit - HCFS error!\n");
    }

    delay_us(20000);                       /* wait at least 20ms */
#endif

#ifdef ENABLE_EHCI
    time_out = 10; /* ms */
    /*Synopsys*/
    //disable ehci irq
    DISABLE_EHCI_IRQ();
    //disable ehci mode.
    _ehci->UCMDR &= ~(HSUSBH_UCMDR_PSEN_Msk | HSUSBH_UCMDR_ASEN_Msk | HSUSBH_UCMDR_RUN_Msk);

    while (time_out > 0)
    {
        if (!(_ehci->UCMDR & HSUSBH_UCMDR_RUN_Msk) && (_ehci->USTSR & HSUSBH_USTSR_HCHalted_Msk))
        {
            printf("ehci_deinit done\n");
            break;
        }

        delay_us(1000);         /* wait 1 ms */
        time_out --;
    }

    if (time_out == 0)
    {
        USB_error("ehci_deinit - RUN/HCHalted error!\n");
    }

    delay_us(1000);
#endif
}

/// @cond HIDDEN_SYMBOLS

/**
  * @brief    Register an USB device class or vendor driver to lightweight USB stack.
  *           All USB device drivers must be registered before usbh_core_init() called.
  * @param[in]  udrv   The USB device driver to be registered.
  * @return   Driver registration success or not.
  * @retval   0  Success
  * @retval   USBH_ERR_MEMORY_OUT   Registered drivers have reached MAX_UDEV_DRIVER limitation.
  */
int  usbh_register_driver(UDEV_DRV_T *udrv)
{
    int   i;

    for (i = 0; i < MAX_UDEV_DRIVER; i++)
    {
        if (_drivers[i] == udrv)
        {
            return 0;                  /* already registered, do nothing */
        }

        if (_drivers[i] == USBNULL)
        {
            _drivers[i] = udrv;        /* register this driver */
            return 0;
        }
    }

    return USBH_ERR_MEMORY_OUT;        /* reached MAX_UDEV_DRIVER limitation, aborted */
}

/**
 * @brief Execute a synchronous USB control request until completion or abort.
 * @param[in] udev Target USB device.
 * @param[in] bmRequestType Request characteristics.
 * @param[in] bRequest Specific request.
 * @param[in] wValue Request-specific word value.
 * @param[in] wIndex Request-specific word index.
 * @param[in] wLength Number of bytes in the optional Data stage.
 * @param[in,out] buff Caller buffer; required when wLength is nonzero.
 * @param[out] xfer_len Actual successful transfer length; must not be USBNULL.
 * @param[in] timeout Transfer timeout in 10 ms timer ticks.
 * @return Zero on success, otherwise a negative USB Host error code.
 * @details All HCDs receive a pool-owned staging buffer, never the caller buffer.
 *          OUT data is copied before submission; IN data is copied only after
 *          successful retirement with an actual length no greater than wLength.
 *          Failed retirement retains the UTR and staging buffer after return.
 */
int usbh_ctrl_xfer(UDEV_T *udev, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
                   uint16_t wLength, uint8_t *buff, uint32_t *xfer_len, uint32_t timeout)
{
    UTR_T      *utr;
    uint32_t   t0;
    int        status;

    if (xfer_len == USBNULL)
    {
        return USBH_ERR_INVALID_PARAM;
    }
    *xfer_len = 0;

    if ((wLength != 0U) && (buff == USBNULL))
    {
        return USBH_ERR_INVALID_PARAM;
    }

    if (usbh_device_can_submit(udev) == 0)
    {
        return USBH_ERR_DISCONNECTED;
    }

    utr = alloc_utr(udev);

    if (utr == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;
    }

    utr->setup.bmRequestType = bmRequestType;
    utr->setup.bRequest   = bRequest;
    utr->setup.wValue     = wValue;
    utr->setup.wIndex     = wIndex;
    utr->setup.wLength    = wLength;

    utr->data_len = wLength;
    if (wLength != 0U)
    {
        /* Keep caller storage out of HCD ownership, including failed submits. */
        utr->buff = usbh_alloc_mem((int)wLength);
        if (utr->buff == USBNULL)
        {
            free_utr(utr);
            return USBH_ERR_MEMORY_OUT;
        }
        utr->core_buffer_owned = 1U;
        if ((bmRequestType & REQ_TYPE_IN) == 0U)
        {
            (void)memcpy(utr->buff, buff, (size_t)wLength);
        }
    }
    utr->bIsTransferDone = 0;
    status = udev->hc_driver->ctrl_xfer(utr);

    if (status < 0)
    {
        /* Rejection may mean EP0 still belongs to another request. Only its
         * controller can retire that mapping; this request releases itself. */
        free_utr(utr);
        return status;
    }

    t0 = get_ticks();

    while (utr->bIsTransferDone == 0U)
    {
        if ((get_ticks() - t0) > timeout)
        {
            status = usbh_quit_utr(utr);
            if ((status != 0) && (utr->bIsTransferDone != 0U) &&
                (utr->hcd_control_owned == 0U))
            {
                /* Preserve the existing completion-versus-cancel race result. */
                break;
            }
            if (status != 0)
            {
                USB_error("USB control transfer halt failed: %d\n", status);
                if ((utr->bIsTransferDone == 0U) &&
                    (utr->hcd_control_owned == 0U))
                {
                    /* Legacy HCD failure is not proof of retirement either. */
                    utr->hcd_free_pending = 1U;
                    return USBH_ERR_TIMEOUT;
                }
            }
            /* A successful cancel return alone is not retirement proof, nor
             * authority for Core to clear a controller-owned EP0 mapping. */
            free_utr(utr);
            return USBH_ERR_TIMEOUT;
        }
    }

    status = utr->status;
    if (utr->hcd_control_owned != 0U)
    {
        status = USBH_ERR_BUSY;
    }

    if (status == 0)
    {
        if (utr->xfer_len > (uint32_t)wLength)
        {
            status = USBH_ERR_BUFF_OVERRUN;
        }
        else
        {
            if (((bmRequestType & REQ_TYPE_IN) != 0U) &&
                (utr->xfer_len != 0U))
            {
                (void)memcpy(buff, utr->buff, (size_t)utr->xfer_len);
            }
            *xfer_len = utr->xfer_len;
        }
    }

    free_utr(utr);

    return status;
}

/**
  * @brief    Execute a bulk transfer request. This function will return immediately after
  *           issued the bulk transfer. USB stack will later call back utr->func() once the bulk
  *           transfer was done or aborted.
  * @param[in]  utr    The bulk transfer request.
  * @retval   0     Transfer success
  * @retval   < 0   Failed. Refer to error code definitions.
  */
int usbh_bulk_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (usbh_device_can_submit(utr->udev) == 0))
    {
        return USBH_ERR_DISCONNECTED;
    }
    return utr->udev->hc_driver->bulk_xfer(utr);
}

/**
  * @brief    Execute an interrupt transfer request. This function will return immediately after
  *           issued the interrupt transfer. USB stack will later call back utr->func() once the
  *           interrupt transfer was done or aborted.
  * @param[in]  utr    The interrupt transfer request.
  * @retval   0     Transfer success
  * @retval   < 0   Failed. Refer to error code definitions.
  */
int usbh_int_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (usbh_device_can_submit(utr->udev) == 0))
    {
        return USBH_ERR_DISCONNECTED;
    }
    return utr->udev->hc_driver->int_xfer(utr);
}

/**
  * @brief    Execute an isochronous transfer request. This function will return immediately after
  *           issued the isochronous transfer. USB stack will later call back utr->func() once the
  *           isochronous transfer was done or aborted.
  * @param[in]  utr    The isochronous transfer request.
  * @retval   0     Transfer success
  * @retval   < 0   Failed. Refer to error code definitions.
  */
int usbh_iso_xfer(UTR_T *utr)
{
    if ((utr == USBNULL) || (usbh_device_can_submit(utr->udev) == 0))
    {
        return USBH_ERR_DISCONNECTED;
    }

    if (utr->udev->hc_driver->iso_xfer == USBNULL)
    {
        USB_debug("iso_xfer is USBNULL!\n");
        return -1;
    }

    return utr->udev->hc_driver->iso_xfer(utr);
}

/**
  * @brief    Force to quit an UTR transfer.
  * @param[in]  utr    The UTR transfer to be quit.
  * @retval   0     Transfer success
  * @retval   < 0   Failed. Refer to error code definitions.
  */
int usbh_quit_utr(UTR_T *utr)
{
    if (!utr || !utr->udev)
    {
        return USBH_ERR_NOT_FOUND;
    }

    return utr->udev->hc_driver->quit_xfer(utr, USBNULL);
}

/**
  * @brief    Force to quit an endpoint transfer.
  * @param[in]  udev     The USB device.
  * @param[in]  ep       The endpoint to be quit.
  * @retval   0     Transfer success
  * @retval   < 0   Failed. Refer to error code definitions.
  */
int usbh_quit_xfer(UDEV_T *udev, EP_INFO_T *ep)
{
    return udev->hc_driver->quit_xfer(USBNULL, ep);
}
#if  defined(DUMP_DESCRIPTOR) && defined(ENABLE_DEBUG_MSG)
static void  dump_device_descriptor(DESC_DEV_T *desc)
{
    USB_debug("\n[Device Descriptor]\n");
    USB_debug("----------------------------------------------\n");
    USB_debug("  Length              = %2d\n",  desc->bLength);
    USB_debug("  DescriptorType      = 0x%02x\n", desc->bDescriptorType);
    USB_debug("  USB version         = %x.%02x\n",
              desc->bcdUSB >> 8, desc->bcdUSB & 0xffU);
    USB_debug("  Vendor:Product      = %04x:%04x\n",
              desc->idVendor, desc->idProduct);
    USB_debug("  MaxPacketSize0      = %d\n",   desc->bMaxPacketSize0);
    USB_debug("  NumConfigurations   = %d\n",   desc->bNumConfigurations);
    USB_debug("  Device version      = %x.%02x\n",
              desc->bcdDevice >> 8, desc->bcdDevice & 0xffU);
    USB_debug("  Device Class:SubClass:Protocol = %02x:%02x:%02x\n",
              desc->bDeviceClass, desc->bDeviceSubClass, desc->bDeviceProtocol);
}
#endif
void usbh_dump_interface_descriptor(DESC_IF_T *if_desc)
{
    USB_debug("\n    [Interface Descriptor]\n");
    USB_debug("    ----------------------------------------------\n");
    USB_debug("      Length              = %2d\n",  if_desc->bLength);
    USB_debug("      DescriptorType      = %02x\n", if_desc->bDescriptorType);
    USB_debug("      bInterfaceNumber    = %d\n", if_desc->bInterfaceNumber);
    USB_debug("      bAlternateSetting   = %d\n", if_desc->bAlternateSetting);
    USB_debug("      bNumEndpoints       = %d\n", if_desc->bNumEndpoints);
    USB_debug("      bInterfaceClass     = 0x%02x\n", if_desc->bInterfaceClass);
    USB_debug("      bInterfaceSubClass  = 0x%02x\n", if_desc->bInterfaceSubClass);
    USB_debug("      bInterfaceProtocol  = 0x%02x\n", if_desc->bInterfaceProtocol);
    USB_debug("      iInterface          = %d\n", if_desc->iInterface);
}

void usbh_dump_endpoint_descriptor(DESC_EP_T *ep_desc)
{
    USB_debug("\n        [Endpoint Descriptor]\n");
    USB_debug("        ----------------------------------------------\n");
    USB_debug("          Length              = %2d\n",  ep_desc->bLength);
    USB_debug("          DescriptorType      = %02x\n", ep_desc->bDescriptorType);
    USB_debug("          bEndpointAddress    = 0x%02x\n", ep_desc->bEndpointAddress);
    USB_debug("          bmAttributes        = 0x%02x\n", ep_desc->bmAttributes);
    USB_debug("          wMaxPacketSize      = %d\n", ep_desc->wMaxPacketSize);
    USB_debug("          bInterval           = %d\n", ep_desc->bInterval);
    USB_debug("          bRefresh            = %d\n", ep_desc->bRefresh);
    USB_debug("          bSynchAddress       = %d\n", ep_desc->bSynchAddress);
}
#if  defined(DUMP_DESCRIPTOR) && defined(ENABLE_DEBUG_MSG)
static void  dump_config_descriptor(DESC_CONF_T *desc)
{
    uint8_t     *bptr = (uint8_t *)desc;
    DESC_HDR_T  *hdr;
    int         tlen = desc->wTotalLength;

    while (tlen > 0)
    {
        switch (bptr[1])
        {
            case USB_DT_CONFIGURATION:
                USB_debug("\n[Configuration Descriptor]\n");
                USB_debug("----------------------------------------------\n");
                USB_debug("  Length              = %2d\n",  desc->bLength);
                USB_debug("  DescriptorType      = %02x\n", desc->bDescriptorType);
                USB_debug("  wTotalLength        = %2d\n", desc->wTotalLength);
                USB_debug("  bNumInterfaces      = %d\n", desc->bNumInterfaces);
                USB_debug("  bConfigurationValue = %d\n", desc->bConfigurationValue);
                USB_debug("  iConfiguration      = %d\n", desc->iConfiguration);
                USB_debug("  bmAttributes        = 0x%02x\n", desc->bmAttributes);
                USB_debug("  MaxPower            = %d\n", desc->MaxPower);
                break;

            case USB_DT_INTERFACE:
                (void)usbh_dump_interface_descriptor((DESC_IF_T *)bptr);
                break;

            case USB_DT_ENDPOINT:
                (void)usbh_dump_endpoint_descriptor((DESC_EP_T *)bptr);
                break;

            default:
                hdr = (DESC_HDR_T *)bptr;
                USB_debug("\n!![Unknown Descriptor]\n");
                USB_debug("----------------------------------------------\n");
                USB_debug("Length              = %2d\n",  hdr->bLength);
                USB_debug("DescriptorType      = %02x\n", hdr->bDescriptorType);
                break;
        }

        if (bptr[0] == 0U)
        {
            break;
        }

        tlen -= (int)bptr[0];
        bptr += bptr[0];
    }
}
#endif
/**
 *  @brief  Execute USB standard request SET ADDRESS.
 *  @retval   0  Success
 *  @retval   < 0   Failed. Refer to error code definitions.
 */
static int usbh_set_address(UDEV_T *udev)
{
    uint32_t  read_len;
    int       dev_num;
    int       ret;

    if (udev->dev_num != 0U)
    {
        return USBH_ERR_SET_DEV_ADDR;
    }

    dev_num = alloc_dev_address();

    /*------------------------------------------------------------------------------------*/
    /* Issue SET ADDRESS command to set device address                                    */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_SET_ADDRESS, dev_num, 0, 0,
                         USBNULL, &read_len, 100);

    /* Keep the reservation owned by this device even if SET_ADDRESS fails. */
    udev->dev_num = dev_num;
    if (ret < 0)
    {
        return ret;
    }

    udev->address_assigned = 1U;

    return 0;
}

/**
 *  @brief  Execute USB standard request SET CONFIGURATION.
 *  @retval   0  Success
 *  @retval   < 0   Failed. Refer to error code definitions.
 */
int usbh_set_configuration(UDEV_T *udev, uint8_t conf_val)
{
    uint32_t  read_len;
    int       ret;

    /* Current configuration is the same. Do nothing. */
    if (udev->cur_conf == (int)conf_val)
    {
        return 0;
    }

    /* Set another configuration is currently not supported! */
    if (udev->cur_conf != -1)
    {
        return USBH_ERR_SET_CONFIG;
    }

    /*------------------------------------------------------------------------------------*/
    /* Issue SET CONFIGURATION command to select device configuration                     */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_SET_CONFIGURATION, conf_val, 0, 0,
                         USBNULL, &read_len, 300);

    if (ret < 0)
    {
        return ret;
    }

    udev->cur_conf = (int8_t)conf_val;

    return 0;
}

/**
 *  @brief    Select an alternate setting for the specified interface.
 *  @param[in]  iface        The interface
 *  @param[in]  alt_setting  Desired alternative setting
 *  @retval   0  Success
 *  @retval   < 0   Failed. Refer to error code definitions.
 */
int usbh_set_interface(IFACE_T *iface, uint16_t alt_setting)
{
    ALT_IFACE_T  *aif = USBNULL;

    uint8_t      alt_num;
    uint32_t     xfer_len;
    int          i;
    int          ret;

    if (alt_setting > 0xFFU)
    {
        return USBH_ERR_NOT_FOUND;
    }

    alt_num = (uint8_t)alt_setting;

    for (i = 0; i < (int)iface->num_alt; i++)
    {
        const DESC_IF_T    *ifd;
        ifd = iface->alt[i].ifd;

        if ((ifd != USBNULL) && (ifd->bAlternateSetting == alt_num))
        {
            aif = &iface->alt[i];
            break;
        }
    }

    if (aif == USBNULL)
    {
        return USBH_ERR_NOT_FOUND;          /* cannot find desired alternative setting    */
    }

    ret = usbh_ctrl_xfer(iface->udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_IFACE,
                         USB_REQ_SET_INTERFACE, alt_setting, iface->if_num, 0,
                         USBNULL, &xfer_len, 100);

    if (ret == 0)
    {
        iface->aif = aif;                   /* change active alternative setting          */
    }

    return ret;
}

/**
 *  @brief  Get device descriptor from the USB device.
 *  @param[out] desc_buff  Data buffer to receive device descriptor data.
 *  @return   Success or not.
 *  @retval   0  Success
 *  @retval   Otherwise  Failed
 */
int usbh_get_device_descriptor(UDEV_T *udev, DESC_DEV_T *desc_buff)
{
    uint32_t  read_len;
    int       ret = 0;
    int       retry;
    int       timeout = 10;

    for (retry = 0; retry < 3; retry++)
    {
        ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                             USB_REQ_GET_DESCRIPTOR,
                             (uint16_t)(((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_DEVICE) << 8U), 0, sizeof(DESC_DEV_T),
                             (uint8_t *)desc_buff, &read_len, timeout);

        if ((ret == 0) && (read_len == sizeof(DESC_DEV_T)) &&
            (desc_buff->bLength == sizeof(DESC_DEV_T)) &&
            (desc_buff->bDescriptorType == USB_DT_DEVICE))
        {
            return 0;
        }
        if (ret == 0)
        {
            ret = USBH_ERR_DESCRIPTOR;
        }

        USB_debug("Get device descriptor failed - %d, retry!\n", ret);
    }

    return ret;
}

/**
 *  @brief Get configuration descriptor total length from the USB device.
 *
 *  @param[in] udev The target USB device.
 *  @param[in] conf_header Data buffer to receive configuration descriptor header.
 *  @return   Success or not.
 *  @retval   0  Success
 *  @retval   Otherwise  Failed
 */

int usbh_get_config_descripotr_total_length(UDEV_T *udev, DESC_CONF_T *conf_header)
{
    uint32_t  read_len;
    int       ret;

    /*------------------------------------------------------------------------------------*/
    /* Get Configuration Descriptor Header (9 bytes)                                      */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)(((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_CONFIGURATION) << 8U), 0,
                         sizeof(DESC_CONF_T), // read 9 bytes only.
                         (uint8_t *)conf_header, &read_len, 200);

    if ((ret < 0) || (read_len != sizeof(DESC_CONF_T)) ||
        (conf_header->bLength != sizeof(DESC_CONF_T)) ||
        (conf_header->bDescriptorType != USB_DT_CONFIGURATION) ||
        (conf_header->wTotalLength < sizeof(DESC_CONF_T)) ||
        (conf_header->wTotalLength > MAX_DESC_BUFF_SIZE))
    {
        USB_error("Get config descriptor header failed!\n");
        return (ret < 0) ? ret : USBH_ERR_DESCRIPTOR;
    }

    return 0;
}

/**
 *  @brief  Get configuration descriptor from the USB device.
 *  @param[out] desc_buff  Data buffer to receive configuration descriptor data.
 *  @param[in]  buff_len   Valid length of <desc_buff>
 *  @return   Success or not.
 *  @retval   0  Success
 *  @retval   Otherwise  Failed
 */
int usbh_get_config_descriptor(UDEV_T *udev, uint8_t *desc_buff, int buff_len)
{
    uint32_t  read_len;
    DESC_CONF_T  *conf = (DESC_CONF_T *)desc_buff;
    int       ret;

    /*------------------------------------------------------------------------------------*/
    /* Issue GET DESCRIPTOR command to get configuration descriptor                       */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)(((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_CONFIGURATION) << 8U), 0, 9,
                         desc_buff, &read_len, 200);

    if ((ret < 0) || (read_len != sizeof(DESC_CONF_T)) ||
        (conf->bLength != sizeof(DESC_CONF_T)) ||
        (conf->bDescriptorType != USB_DT_CONFIGURATION) ||
        (conf->wTotalLength != (uint16_t)buff_len))
    {
        return (ret < 0) ? ret : USBH_ERR_DESCRIPTOR;
    }

    if ((conf->wTotalLength > buff_len) ||
        (conf->wTotalLength > MAX_DESC_BUFF_SIZE))
    {
        USB_error("Device configuration %d length > %d!\n", conf->wTotalLength, buff_len);
        return USBH_ERR_DATA_OVERRUN;
    }

    read_len = conf->wTotalLength;

    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)(((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_CONFIGURATION) << 8U), 0, read_len,
                         desc_buff, &read_len, 200);

    if ((ret < 0) || (read_len != (uint32_t)buff_len) ||
        (conf->bLength != sizeof(DESC_CONF_T)) ||
        (conf->bDescriptorType != USB_DT_CONFIGURATION) ||
        (conf->wTotalLength != (uint16_t)buff_len))
    {
        return (ret < 0) ? ret : USBH_ERR_DESCRIPTOR;
    }

    return 0;
}
#if 0
/**
 *  @brief  Get string descriptor from the USB device.
  * @param[in]  udev       The target USB device.
 *  @param[in]  index      Index of string descriptor
 *  @param[out] desc_buff  Data buffer to receive the string descriptor data.
 *  @param[in]  buff_len   Valid length of <desc_buff>
 *  @return   Success or not.
 *  @retval   0  Success
 *  @retval   Otherwise  Failed
 */
static int usbh_get_string_descriptor(UDEV_T *udev, int index, uint8_t *desc_buff, int buff_len)
{
    uint32_t  read_len;
    int       ret;

    /*------------------------------------------------------------------------------------*/
    /* Issue GET DESCRIPTOR command to get configuration descriptor                       */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)((((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_STRING) << 8U) | index), 0x0409, buff_len,
                         desc_buff, &read_len, 200);
    return ret;
}
#endif
/**
 *  @brief  Issue a standard request SET_FEATURE to clear USB device endpoint halt state.
 *  @param[in] ep_addr  Endpoint to be clear halt.
 *  @return   Success or not.
 *  @retval   0  Success
 *  @retval   Otherwise  Failed
 */
int usbh_clear_halt(UDEV_T *udev, uint16_t ep_addr)
{
    uint32_t  read_len;

    USB_debug("Clear endpoint 0x%x halt.\n", ep_addr);
    return usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_EP,
                          USB_REQ_CLEAR_FEATURE, 0, ep_addr, 0,
                          USBNULL, &read_len, 100);
}

static int  usbh_parse_endpoint(ALT_IFACE_T *alt, int ep_idx, uint8_t *desc_buff, int len)
{
    DESC_HDR_T   *hdr;
    DESC_EP_T    *ep_desc = USBNULL;
    int          parsed_len = 0;
    unsigned int pksz;
    int          len_tmp = len;

    while (len_tmp >= (int)sizeof(DESC_HDR_T))
    {
        hdr = (DESC_HDR_T *)&desc_buff[parsed_len];

        if ((len_tmp < hdr->bLength) || (hdr->bLength < 2U))
        {
            USB_error("ERR DESCRIPTOR EP LEN [0x%X %d]\n",
                      hdr->bDescriptorType, hdr->bLength);
            return USBH_ERR_DESCRIPTOR;
        }

        if (hdr->bDescriptorType == USB_DT_ENDPOINT)
        {
            if (hdr->bLength < 7U)
            {
                return USBH_ERR_DESCRIPTOR;
            }
            ep_desc = (DESC_EP_T *)hdr;
            break;     /* endpoint descriptor found */
        }

        /* unrecognized descriptor */
        USB_vdebug("ignore descriptor 0x%X %d\n",
               hdr->bDescriptorType, hdr->bLength);
        parsed_len += hdr->bLength;
        len_tmp -= hdr->bLength;
    }

    if (ep_desc == USBNULL)
    {
        USB_error("ERR - no endpoint descriptor found!\n");
        return USBH_ERR_DESCRIPTOR;
    }

    USB_vdebug("Descriptor Found - Alt: %d, Endpoint 0x%x, remaining len: %d\n", alt->ifd->bAlternateSetting, ep_desc->bEndpointAddress, len_tmp);

    alt->ep[ep_idx].bEndpointAddress = ep_desc->bEndpointAddress;
    alt->ep[ep_idx].bmAttributes     = ep_desc->bmAttributes;
    alt->ep[ep_idx].bInterval        = ep_desc->bInterval;
    /* HS isochronous/interrupt endpoints use wMaxPacketSize bits 12:11 for additional transactions per microframe. */
    pksz = ep_desc->wMaxPacketSize;
    pksz = (pksz & 0x07FFU) * (1U + ((pksz >> 11U) & 3U));
    alt->ep[ep_idx].wMaxPacketSize   = pksz;
    alt->ep[ep_idx].hw_pipe          = USBNULL;

    return parsed_len + ep_desc->bLength;
}

/**
  * @brief    Parse interface descriptor.
  * @param[in]  udev    The USB device.
  * @param[in]  desc_buff   Descriptor buffer
  * @param[in]  len         Remaining length of descriptors in buffer.
  * @return   Driver registration success or not.
  * @retval   0  Success
  * @retval   USBH_ERR_MEMORY_OUT   Registered drivers have reached MAX_UDEV_DRIVER limitation.
  */
static int  usbh_parse_interface(UDEV_T *udev, uint8_t *desc_buff, int len)
{
    int         i;
    int         matched;
    int         parsed_len = 0;
    DESC_HDR_T  *hdr = USBNULL;
    DESC_IF_T   *if_desc;
    IFACE_T     *iface = USBNULL;
    int         ret = -1;
    int         len_tmp = len;
    int8_t      bDone = 0;
    int8_t      bError = 0;

    if ((udev == USBNULL) || (desc_buff == USBNULL) ||
        (len < (int)sizeof(DESC_IF_T)) ||
        (((DESC_IF_T *)desc_buff)->bLength < sizeof(DESC_IF_T)) ||
        (((DESC_IF_T *)desc_buff)->bLength > len) ||
        (((DESC_IF_T *)desc_buff)->bDescriptorType != USB_DT_INTERFACE))
    {
        return USBH_ERR_DESCRIPTOR;
    }

    iface = usbh_alloc_mem(sizeof(*iface)); /* create an interface                        */

    if (iface == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;
    }

    iface->udev = udev;
    iface->aif = &iface->alt[0];            /* Default active interface should be the
                                               first found alternative interface          */
    iface->if_num = ((DESC_IF_T *)desc_buff)->bInterfaceNumber;

    while ((len_tmp > 0) && (bDone == 0))
    {
        /*--------------------------------------------------------------------------------*/
        /* Find the first/next interface descriptor                                       */
        /*--------------------------------------------------------------------------------*/
        if (len_tmp < (int)sizeof(DESC_HDR_T))
        {
            ret = USBH_ERR_DESCRIPTOR;
            bError = 1;
            break;
        }
        hdr = (DESC_HDR_T *)&desc_buff[parsed_len];
        if ((hdr->bLength < 2U) || (hdr->bLength > len_tmp))
        {
            ret = USBH_ERR_DESCRIPTOR;
            bError = 1;
            break;
        }

        if (hdr->bDescriptorType != USB_DT_INTERFACE)
        {
            parsed_len += hdr->bLength;
            len_tmp -= hdr->bLength;
            continue;
        }
        if (hdr->bLength < sizeof(DESC_IF_T))
        {
            ret = USBH_ERR_DESCRIPTOR;
            bError = 1;
            break;
        }
        if_desc = (DESC_IF_T *)hdr;

        if (if_desc->bInterfaceNumber != iface->if_num)
        {
            bDone = 1;                      /* parse_done                                 */
            continue;
        }

        if (if_desc->bNumEndpoints > MAX_EP_PER_IFACE)
        {
            USB_error("IF EP LIMITE %d\n", if_desc->bNumEndpoints);
            ret = USBH_ERR_IF_EP_LIMIT;
            bError = 1;
            bDone = 1;
            continue;
        }

        /* Step over the interface descriptor */
        parsed_len += if_desc->bLength;
        len_tmp -= if_desc->bLength;
        USB_vdebug("Descriptor Found - Interface %d, Alt: %d, num_alt:%d, remaining len: %d\n", if_desc->bInterfaceNumber, if_desc->bAlternateSetting, iface->num_alt, len_tmp);

        /*--------------------------------------------------------------------------------*/
        /* Add to alternative interface list                                              */
        /*--------------------------------------------------------------------------------*/
        if (iface->num_alt >= (uint8_t)MAX_ALT_PER_IFACE)
        {
            ret = USBH_ERR_IF_ALT_LIMIT;
            bError = 1;
            bDone = 1;
            continue;
        }

        /*--------------------------------------------------------------------------------*/
        /* Find the next alternative interface or endpoint descriptor                     */
        /*--------------------------------------------------------------------------------*/
        while ((len_tmp > 0) && (bDone == 0))
        {
            if (len_tmp < (int)sizeof(DESC_HDR_T))
            {
                ret = USBH_ERR_DESCRIPTOR;
                bError = 1;
                bDone = 1;
                break;
            }
            hdr = (DESC_HDR_T *)&desc_buff[parsed_len];

            if ((len_tmp < hdr->bLength) || (hdr->bLength < 2))
            {
                USB_error("ERR DESCRIPTOR IF LEN [0x%X %d]\n", hdr->bDescriptorType, hdr->bLength);
                ret = USBH_ERR_DESCRIPTOR;
                bError = 1;
                bDone = 1;
            }
            else if (hdr->bDescriptorType == USB_DT_CONFIGURATION)
            {
                bDone = 1;                  /* is other configuration, parsing completed  */
            }
            else if ((hdr->bDescriptorType == USB_DT_INTERFACE) || (hdr->bDescriptorType == USB_DT_ENDPOINT))
            {
                break;                      /* the first endpoint descriptor found        */
            }
            else
            {
                /* unrecognized descriptor */
                USB_vdebug("ignore descriptor 0x%X %d\n", hdr->bDescriptorType, hdr->bLength);
                parsed_len += hdr->bLength;
                len_tmp -= hdr->bLength;
            }
        }

        if (bDone != 0)
        {
            continue;
        }

        iface->alt[iface->num_alt].ifd = if_desc;
        iface->num_alt++;

        if (len_tmp == 0)
        {
            bDone = 1;                      /* parse_done                                 */
            continue;
        }

        if (hdr->bDescriptorType == USB_DT_INTERFACE)
        {
            continue;                       /* is the next interface descriptor           */
        }

        USB_vdebug("Finding %d endpoints of interface %d, alt %d...\n", if_desc->bNumEndpoints, if_desc->bInterfaceNumber, if_desc->bAlternateSetting);

        /* parsing all endpoint descriptors */
        for (i = 0; (i < if_desc->bNumEndpoints) && (bDone == 0); i++)
        {
            ret = usbh_parse_endpoint(&iface->alt[iface->num_alt - 1U], i, &desc_buff[parsed_len], len_tmp);

            if (ret < 0)
            {
                bError = 1;
                bDone = 1;
            }
            else
            {
                parsed_len += ret;
                len_tmp -= ret;
                USB_vdebug("EP parse remaining %d\n", len_tmp);
            }
        }
    }

    /* error path */
    if (bError != 0)
    {
        (void)usbh_free_mem(iface, sizeof(*iface));
        return ret;
    }

    /*
     *  Probing all registered USB device drivers to find a matched driver.
     */
    matched = 0;

    for (i = 0; i < MAX_UDEV_DRIVER; i++)
    {
        if ((_drivers[i] != USBNULL) && (_drivers[i]->probe(iface) == 0))
        {
            matched = 1;
            break;
        }
    }

    if ((matched) && (i < MAX_UDEV_DRIVER))
    {
        iface->driver = _drivers[i];        /* have a driver now */
        iface->next = USBNULL;

        /* Added this interface to USB device interface list */
        if (udev->iface_list == USBNULL)
        {
            udev->iface_list = iface;
        }
        else
        {
            iface->next = udev->iface_list;
            udev->iface_list = iface;
        }
    }
    else
    {
        (void)usbh_free_mem(iface, sizeof(*iface));
        iface = USBNULL;
    }

    return parsed_len;
}

static int  usbh_parse_configuration(UDEV_T *udev, uint8_t *desc_buff)
{
    const DESC_CONF_T  *config = (const DESC_CONF_T *)desc_buff;
    int    i;
    int    len;
    int    parsed_len;

    len = config->wTotalLength;

    parsed_len = config->bLength;
    len -= config->bLength;

    USB_vdebug("Parsing CONFIG =>\n");

    for (i = 0; i < config->bNumInterfaces; i++)
    {
        /*
         *  find the next interface descriptor
         */
        while (len >= (int)sizeof(DESC_HDR_T))
        {
            DESC_HDR_T   *hdr;
            hdr = (DESC_HDR_T *)&desc_buff[parsed_len];

            if ((hdr->bLength > len) || (hdr->bLength < 2))
            {
                USB_error("ERR DESCRIPTOR CONFIG [%d]\n", hdr->bLength);
                return USBH_ERR_DESCRIPTOR;
            }

            if (hdr->bDescriptorType == USB_DT_INTERFACE)
            {
                break;
            }

            USB_debug("ignore descriptor 0x%X %d\n", hdr->bDescriptorType, hdr->bLength);

            parsed_len += hdr->bLength;
            len -= hdr->bLength;
        }

        if ((len < (int)sizeof(DESC_IF_T)) ||
            (((DESC_IF_T *)&desc_buff[parsed_len])->bLength <
             sizeof(DESC_IF_T)) ||
            (((DESC_IF_T *)&desc_buff[parsed_len])->bLength > len) ||
            (((DESC_IF_T *)&desc_buff[parsed_len])->bDescriptorType !=
             USB_DT_INTERFACE))
        {
            return USBH_ERR_DESCRIPTOR;
        }

        int    ret;
        ret = usbh_parse_interface(udev, &desc_buff[parsed_len], len);

        if (ret <= 0)
        {
            return (ret < 0) ? ret : USBH_ERR_DESCRIPTOR;
        }

        parsed_len += ret;
        len -= ret;
        USB_vdebug("IFACE parse remaining %d\n", len);
    }

    if (len > 0)
    {
        USB_debug("ERR DESCRIPTOR CONFIG LEN %d\n", len);
        return USBH_ERR_DESCRIPTOR;
    }

    return len;
}
#if 0
static void print_usb_string(char *lead, uint8_t *str)
{
    int  len;
    int  i = 2;

    USB_debug("%s", lead);
    len = str[0];

    while (i < len)
    {
        USB_debug("%c", str[i]);
        i += 2;
    }

    USB_debug("\n");
}
#endif
int  connect_device(UDEV_T *udev)
{
    DESC_CONF_T  *conf;
    DESC_CONF_T  conf_header; // configer Header
    uint32_t     read_len;
    int          ret;
    uint16_t     conf_total_len;

    USB_debug("Connect device =>\n");

    delay_us(100 * 1000);                   /* initially, give 100 ms delay               */

    USB_debug("get device =>\n");
    ret = usbh_ctrl_xfer(udev, REQ_TYPE_IN | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                         USB_REQ_GET_DESCRIPTOR,
                         (uint16_t)(((uint32_t)USB_DT_STANDARD | (uint32_t)USB_DT_DEVICE) << 8U),
                         0U, 8U, (uint8_t *)&udev->descriptor, &read_len, 10U);
    if (ret < 0)
    {
        return ret;
    }

    ret = reset_device(udev);
    if (ret != USBH_OK)
    {
        return ret;
    }
    USB_debug("reset device =>\n");

    delay_us(100 * 1000);                   /* initially, give 100 ms delay               */

    ret = usbh_set_address(udev);

    if (ret < 0)
    {
        USB_debug("Set address command failed!!\n");
        return ret;
    }

    delay_us(100 * 1000);                   /* initially, give 100 ms delay               */

    USB_debug("New %s device address %d assigned.\n", (udev->speed == SPEED_HIGH) ? "high-speed" : ((udev->speed == SPEED_FULL) ? "full-speed" : "low-speed"), udev->dev_num);

    /* Get device descriptor again with new device address */
    ret = usbh_get_device_descriptor(udev, &udev->descriptor);

    if (ret < 0)
    {
        return ret;
    }

#if  defined(DUMP_DESCRIPTOR) && defined(ENABLE_DEBUG_MSG)
    dump_device_descriptor(&udev->descriptor);
#endif

    if (udev->descriptor.bNumConfigurations != 1)
    {
        USB_debug("Warning! This device has multiple configurations [%d]. \n", udev->descriptor.bNumConfigurations);
    }

    /*------------------------------------------------------------------------------------*/
    /*  Step 1: Get Configuration Descriptor Header (9 bytes) first                       */
    /*------------------------------------------------------------------------------------*/
    ret = usbh_get_config_descripotr_total_length(udev, &conf_header);

    if (ret < 0)
    {
        USB_debug("Get config descriptor header failed!\n");
        return ret;
    }

    conf_total_len = conf_header.wTotalLength;
    USB_debug("Config Descriptor Total Length: %d\n", conf_total_len);

    conf = (DESC_CONF_T *)usbh_alloc_mem(conf_total_len);

    if (conf == USBNULL)
    {
        return USBH_ERR_MEMORY_OUT;
    }

    udev->cfd_buff = (uint8_t *)conf;
    udev->cfd_buff_size = conf_total_len;

    /* Get configuration descriptor again with new device address */
    ret = usbh_get_config_descriptor(udev, (uint8_t *)conf, conf_total_len);

    if (ret < 0)
    {
        return ret;
    }

#if  defined(DUMP_DESCRIPTOR) && defined(ENABLE_DEBUG_MSG)
    dump_config_descriptor(conf);
#endif

#if 0  /* printf string descriptors, for debug only */
    str_buff = (uint8_t *)usbh_alloc_mem(MAX_DESC_BUFF_SIZE);

    if (udev->descriptor.iManufacturer != 0)
    {
        (void)usbh_get_string_descriptor(udev, udev->descriptor.iManufacturer, str_buff, MAX_DESC_BUFF_SIZE);
        print_usb_string("Manufactor: ", str_buff);
    }

    if (udev->descriptor.iProduct != 0)
    {
        (void)usbh_get_string_descriptor(udev, udev->descriptor.iProduct, str_buff, MAX_DESC_BUFF_SIZE);
        print_usb_string("Product: ", str_buff);
    }

    if (udev->descriptor.iSerialNumber != 0)
    {
        (void)usbh_get_string_descriptor(udev, udev->descriptor.iSerialNumber, str_buff, MAX_DESC_BUFF_SIZE);
        print_usb_string("Serial Number: ", str_buff);
    }

    (void)usbh_free_mem(str_buff, MAX_DESC_BUFF_SIZE);
#endif

    /* Always select the first configuration */
    ret = usbh_set_configuration(udev, conf->bConfigurationValue);

    if (ret < 0)
    {
        USB_debug("Set configuration %d failed!\n", conf->bConfigurationValue);
        return ret;
    }

    /* Parse the configuration/interface/endpoint descriptors and find corresponding drivers. */
    ret = usbh_parse_configuration(udev, (uint8_t *)conf);

    if (ret < 0)
    {
        USB_debug("Parse configuration %d failed!\n", conf->bConfigurationValue);
        return ret;
    }

    if (conf->bmAttributes & (1U << 5))
    {
        /* If this configuration supports remote wakeup, enable it.                           */
        if (usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                           USB_REQ_SET_FEATURE, 0x01, 0x0000, 0x0000,
                           USBNULL, &read_len, 300) < 0)
        {
            USB_debug("Device does not accept remote wakeup enable command.\n");
        }
    }

    if (g_conn_func)
    {
        g_conn_func(udev, 0);
    }

    return ret;
}

/**
 * @brief Reset a device after preparing its complete subtree.
 * @param[in] udev Live device whose identity and address must be retained.
 * @return Zero on success, otherwise the preparation or enumeration error.
 * @details Descendants are removed first. Target teardown preserves configuration
 *          storage and the address reservation. No recursive hub polling occurs.
 */
int usbh_reset_device(UDEV_T *udev)
{
    DESC_CONF_T *psConf;
    uint32_t u32Count;
    uint32_t u32ReadLength;
    uint16_t u16ConfLength;
    uint8_t u8DevNumber;
    uint8_t u8Configuration;
    int i32Ret;

    i32Ret = usbh_device_cleanup_enter();
    if (i32Ret != USBH_OK)
    {
        return i32Ret;
    }
    i32Ret = usbh_device_tree_validate(udev, &u32Count);
    if (i32Ret != USBH_OK)
    {
        goto reset_exit;
    }
    if ((udev->cfd_buff == USBNULL) ||
        (udev->cfd_buff_size < sizeof(DESC_CONF_T)) ||
        (udev->dev_num == 0U) || (udev->dev_num >= 128U) ||
        (udev->cur_conf <= 0))
    {
        i32Ret = USBH_ERR_INVALID_PARAM;
        goto reset_exit;
    }
    psConf = (DESC_CONF_T *)udev->cfd_buff;
    u16ConfLength = psConf->wTotalLength;
    if ((u16ConfLength < sizeof(DESC_CONF_T)) ||
        (u16ConfLength > udev->cfd_buff_size))
    {
        i32Ret = USBH_ERR_DESCRIPTOR;
        goto reset_exit;
    }
    u8DevNumber = udev->dev_num;
    u8Configuration = (uint8_t)udev->cur_conf;
    i32Ret = usbh_device_tree_prepare(udev, USBH_HC_DEVICE_RESET, u32Count);
    if (i32Ret != USBH_OK)
    {
        goto reset_exit;
    }
    /* Reset frees descendants too: notify once while the whole tree is alive. */
    i32Ret = usbh_device_topology_remove(udev);
    if (i32Ret != USBH_OK)
    {
        goto reset_exit;
    }
    usbh_device_tree_release(udev, u32Count, 1U);

    /* Only the retained target reopens; the Core guard still blocks reentry. */
    udev->u8HcTransition = USBH_DEVICE_ACTIVE;
    __DMB();
    i32Ret = reset_device(udev);
    if (i32Ret != USBH_OK)
    {
        goto reset_failed;
    }
    delay_us(100 * 1000);                   /* Keep the existing reset settling time. */

    udev->dev_num = 0U;
    udev->address_assigned = 0U;
    i32Ret = usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                            USB_REQ_SET_ADDRESS, u8DevNumber, 0, 0,
                            USBNULL, &u32ReadLength, 100);
    /* Restore the reserved software identity on BOTH success and failure. */
    udev->dev_num = u8DevNumber;
    if (i32Ret < 0)
    {
        goto reset_failed;
    }
    udev->address_assigned = 1U;
    delay_us(100 * 1000);                   /* Keep the existing SET_ADDRESS delay. */

    i32Ret = usbh_get_device_descriptor(udev, &udev->descriptor);
    if (i32Ret < 0)
    {
        goto reset_failed;
    }
    i32Ret = usbh_get_config_descriptor(udev, (uint8_t *)psConf, u16ConfLength);
    if (i32Ret < 0)
    {
        goto reset_failed;
    }
    if ((psConf->bLength < sizeof(DESC_CONF_T)) ||
        (psConf->bDescriptorType != USB_DT_CONFIGURATION) ||
        (psConf->wTotalLength < psConf->bLength) ||
        (psConf->wTotalLength > u16ConfLength))
    {
        i32Ret = USBH_ERR_DESCRIPTOR;
        goto reset_failed;
    }

    /* Reset cleared hardware configuration; do not use the cached-value shortcut. */
    udev->cur_conf = -1;
    i32Ret = usbh_set_configuration(udev, u8Configuration);
    if (i32Ret < 0)
    {
        goto reset_failed;
    }
    i32Ret = usbh_parse_configuration(udev, (uint8_t *)psConf);
    if (i32Ret < 0)
    {
        goto reset_failed;
    }
    if (usbh_ctrl_xfer(udev, REQ_TYPE_OUT | REQ_TYPE_STD_DEV | REQ_TYPE_TO_DEV,
                       USB_REQ_SET_FEATURE, 0x01, 0x0000, 0x0000,
                       USBNULL, &u32ReadLength, 300) < 0)
    {
        USB_debug("Device does not accept remote wakeup enable command.\n");
    }
    if (g_conn_func != USBNULL)
    {
        g_conn_func(udev, 0);
    }
    goto reset_exit;

reset_failed:
    /* Partial enumeration remains owned and retryable; never release its address. */
    udev->u8HcTransition = USBH_DEVICE_QUIESCING;
    __DMB();
reset_exit:
    __DMB();
    s_u8DeviceCleanupBusy = 0U;
    return i32Ret;
}

/**
 * @brief Remove a device subtree only after all preparation hooks succeed.
 * @param[in] psDevice Live root of the subtree to remove.
 * @return Zero on success, or a context, identity, or preparation error.
 * @details Any preparation failure retains all allocations and closed gates for
 *          foreground retry, without application or class disconnect callbacks.
 */
int disconnect_device_checked(UDEV_T *psDevice)
{
    uint32_t u32Count;
    int i32Ret;

    i32Ret = usbh_device_cleanup_enter();
    if (i32Ret != USBH_OK)
    {
        return i32Ret;
    }
    i32Ret = usbh_device_tree_validate(psDevice, &u32Count);
    if (i32Ret == USBH_OK)
    {
        i32Ret = usbh_device_tree_prepare(psDevice, USBH_HC_DEVICE_REMOVE, u32Count);
        if (i32Ret == USBH_OK)
        {
            i32Ret = usbh_device_topology_remove(psDevice);
        }
        if (i32Ret == USBH_OK)
        {
            usbh_device_tree_release(psDevice, u32Count, 0U);
        }
    }
    __DMB();
    s_u8DeviceCleanupBusy = 0U;
    return i32Ret;
}

/**
 * @brief Preserve the legacy void removal entry point.
 * @param[in] udev Live root of the device subtree.
 * @return None.
 * @details Callers needing retry/error handling must use the checked API.
 */
void disconnect_device(UDEV_T *udev)
{
    (void)disconnect_device_checked(udev);
}

#if 0
static int  check_device(UDEV_T *udev)
{
    UDEV_T  *d;

    if (udev == USBNULL)
    {
        return USBH_ERR_INVALID_PARAM;
    }

    //if((udev->hc_driver != &ohci_driver) && (udev->hc_driver != &ehci_driver))
    //    return USBH_ERR_INVALID_PARAM;

    d = g_udev_list;

    while (d)
    {
        if (d == udev)
        {
            return USBH_OK;
        }

        d = d->next;
    }

    return USBH_ERR_INVALID_PARAM;
}
#endif

EP_INFO_T *usbh_iface_find_ep(IFACE_T *iface, uint8_t ep_addr, uint8_t dir_type)
{
    ALT_IFACE_T  *aif = iface->aif;
    int     i;

    if (ep_addr == 0U)      /* find the first EP matched with specified direction and type */
    {
        for (i = 0; i < aif->ifd->bNumEndpoints; i++)
        {
            if (((aif->ep[i].bEndpointAddress & EP_ADDR_DIR_MASK) == (dir_type & EP_ADDR_DIR_MASK)) &&
                    ((aif->ep[i].bmAttributes & EP_ATTR_TT_MASK) == (dir_type & EP_ATTR_TT_MASK)))
            {
                return &aif->ep[i];
            }
        }
    }
    else                   /* find the EP with specified endpoint address                 */
    {
        for (i = 0; i < aif->ifd->bNumEndpoints; i++)
        {
            if (aif->ep[i].bEndpointAddress == ep_addr)
            {
                return &aif->ep[i];
            }
        }
    }

    return USBNULL;
}

void  usbh_dump_buff_bytes(uint8_t *buff, int nSize)
{
    int     nIdx;
    int     i;
    int     nSizeTmp = nSize;

    nIdx = 0;

    while (nSizeTmp > 0)
    {
        USB_debug("0x%04X  ", nIdx);

        for (i = 0; i < 16; i++)
        {
            USB_debug("%02x ", buff[nIdx + i]);
        }

        USB_debug("  ");

        for (i = 0; i < 16; i++)
        {
            if ((buff[nIdx + i] >= (uint8_t)0x20) && (buff[nIdx + i] < (uint8_t)127))
            {
                USB_debug("%c", buff[nIdx + i]);
            }
            else
            {
                USB_debug(".");
            }

            nSizeTmp--;
        }

        nIdx += 16;
        USB_debug("\n");
    }

    USB_debug("\n");
}

void usbh_dump_iface(IFACE_T *iface)
{
    USB_debug("\n  [IFACE info] (0x%x)\n", (int)iface);
    USB_debug("  ----------------------------------------------\n");
    USB_debug("  udev       = 0x%x\n", (int)iface->udev);
    USB_debug("  if_num     = %d\n",   iface->if_num);
    USB_debug("  driver     = 0x%x\n", (int)iface->driver);
    USB_debug("  next       = 0x%x\n", (int)iface->next);
    (void)usbh_dump_interface_descriptor(iface->aif->ifd);
}

void usbh_dump_ep_info(EP_INFO_T *ep)
{
    USB_debug("\n  [Endpoint Info] (0x%x)\n", (int)ep);
    USB_debug("  ----------------------------------------------\n");
    USB_debug("  bEndpointAddress    = 0x%02x\n", ep->bEndpointAddress);
    USB_debug("  bmAttributes        = 0x%02x\n", ep->bmAttributes);
    USB_debug("  bInterval           = %d\n",     ep->bInterval);
    USB_debug("  wMaxPacketSize      = %d\n",     ep->wMaxPacketSize);
    USB_debug("  hw_pipe             = 0x%x\n", (int)ep->hw_pipe);
}

/**
 * @brief  Default debug output function for USB Host Library.
 *         Routes output through standard printf (retargeted to UART by application).
 *         This wrapper isolates the library from direct stdio dependency (MISRA C:2012 Rule 21.6).
 * @param[in] fmt  Format string (printf-compatible)
 * @return  Number of characters printed
 */

// cppcheck-suppress misra-c2012-21.6 ; required for debug output, isolated in single function
int usbh_printf(const char *fmt, ...)
{
    va_list args;
    int     ret;

    va_start(args, fmt);
    ret = vprintf(fmt, args);
    va_end(args);

    return ret;
}


/// @endcond HIDDEN_SYMBOLS
