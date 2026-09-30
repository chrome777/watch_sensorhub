#ifndef __SASOS_PM_LAYER_H__
#define __SASOS_PM_LAYER_H__

/**
 * @name    Power modes
 * @{
 */
#define PM_NUM_MODES          4
#define PM_MODE_WFI           3
#define PM_MODE_IDLE          2
#define PM_MODE_SLEEP         1
#define PM_MODE_SLEEP_UDR     0
/** @} */

/**
 * @brief   Block all power modes <= mode of shub
 *
 * @param[in]   mode      power mode to block
 */
void sasos_pm_block(unsigned mode);

/**
 * @brief   Unblock a power mode of shub
 *
 * @param[in]   mode      power mode to unblock
 */
void sasos_pm_unblock(unsigned mode);

/**
 * @brief   Block the ap to enter low power
 */
void sasos_pm_ap_block(void);

/**
 * @brief   Unblock the ap to enter low power
 */
void sasos_pm_ap_unblock(void);

#endif
