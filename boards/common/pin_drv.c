#include "pin_drv.h"
#include "pin_mfpr.h"
#include "sensor_board_api.h"

#define _REG32(addr) ((volatile uint32_t *)(uintptr_t)(addr))
#define writel(v, a)   (*_REG32(a) = (v))
#define readl(a)       (*_REG32(a))

unsigned int shub_pin_cfg_is_aon_pin(PinID id)
{
    if ((id >= SASOS_AON_GPIO_START) && (id < SASOS_AON_GPIO_MAX)) {
        return 1;
    }

    return 0;
}

static DriveStrength_Phy pin_get_phy_drive_strength(DriveStrength drive_strength)
{
    switch (drive_strength) {
        case DrvStr0:
            return DrvStr0_Phy;
        case DrvStr1:
            return DrvStr1_Phy;
        case DrvStr2:
            return DrvStr2_Phy;
        case DrvStr3:
            return DrvStr3_Phy;
        case DrvStr4:
            return DrvStr4_Phy;
        case DrvStr5:
            return DrvStr5_Phy;
        case DrvStr6:
            return DrvStr6_Phy;
        case DrvStr7:
            return DrvStr7_Phy;
        case DrvStrDefault:
            return DrvStrDefault_Phy;
        default:
            return -1;
    }
}

static PullMode_Phy pin_get_phy_pull(PullMode pull)
{
    switch (pull) {
        case PullNone:
            return PullNone_Phy;
        case PullDown:
            return PullDown_Phy;
        case PullUp:
            return PullUp_Phy;
        case StrongPullUp:
            return StrongPullUp_Phy;
        case PullBoth:
            return PullBoth_Phy;
        case PullFloat:
            return PullFloat_Phy;
        case PullDefault:
            return PullDefault_Phy;
        default:
            return -1;
    }
}

static EdgeMode_Phy pin_get_phy_edge(EdgeMode edge)
{
    switch (edge) {
        case EdgeNone:
            return EdgeNone_Phy;
        case EdgeRise:
            return EdgeRise_Phy;
        case EdgeFall:
            return EdgeFall_Phy;
        case EdgeBoth:
            return EdgeBoth_Phy;
        case EdgeDefault:
            return EdgeDefault_Phy;
        default:
            return -1;
    }
}

int shub_drv_pin_cfg_function(PinID id, ALTx alt)
{
    unsigned int pin_reg;

    if (id >= SASOS_AON_GPIO_MAX) {
        printf("shub_drv_pin_cfg_function id = %d, is not support\n", id);
        return -1;
    }

    if (shub_pin_cfg_is_aon_pin(id)) {
        pin_reg = MFPR_AON_BASE_ADDR + (id - SASOS_AON_GPIO_00) * 4;
    }
    else {
        pin_reg = MFPR_SHB_BASE_ADDR + MFPR_SHB_OFFSET + id * 4;
    }

    if (alt != AltDefault) {

        unsigned int pin_reg_value = readl(pin_reg);

        pin_reg_value &= ~PIN_ALT_FUNCTION_MASK;
        pin_reg_value |= ((alt << PIN_ALT_FUNCTION_BIT_OFFSET) & PIN_ALT_FUNCTION_MASK);

        writel(pin_reg_value, pin_reg);
    }

    return 0;
}

int shub_drv_pin_cfg(PinID id, ALTx alt, PullMode pull, EdgeMode edge, DriveStrength drive_strength)
{
    unsigned int pin_reg;

    if (id >= SASOS_AON_GPIO_MAX) {
        printf("shub_drv_pin_cfg id = %d, is not support\n", id);
        return -1;
    }

    PullMode_Phy phy_pull = pin_get_phy_pull(pull);
    EdgeMode_Phy phy_edge = pin_get_phy_edge(edge);
    DriveStrength_Phy phy_strength = pin_get_phy_drive_strength(drive_strength);

    if (shub_pin_cfg_is_aon_pin(id)) {
        pin_reg = MFPR_AON_BASE_ADDR + (id - SASOS_AON_GPIO_00) * 4;
    }
    else {
        pin_reg = MFPR_SHB_BASE_ADDR + MFPR_SHB_OFFSET + id * 4;
    }

    unsigned int pin_reg_value = readl(pin_reg);

    if (alt != AltDefault) {
        /* set pin function */
        pin_reg_value &= ~PIN_ALT_FUNCTION_MASK;
        pin_reg_value |= ((alt << PIN_ALT_FUNCTION_BIT_OFFSET) & PIN_ALT_FUNCTION_MASK);
    }

    if (edge != EdgeDefault) {
        pin_reg_value &= ~PIN_EDGE_MASK;
        pin_reg_value |= ((phy_edge << PIN_EDGE_BIT_OFFSET) & PIN_EDGE_MASK);
    }

    if (drive_strength != DrvStrDefault) {
        pin_reg_value &= ~PIN_DRIVE_STRENGTH_MASK;
        pin_reg_value |= ((phy_strength << PIN_DRIVE_STRENGTH_BIT_OFFSET) & PIN_DRIVE_STRENGTH_MASK);
    }

    if (pull != PullDefault) {
        pin_reg_value &= ~(PIN_PULL_MODE_MASK | PIN_SPU_MASK);

        if (phy_pull != StrongPullUp_Phy) {
            pin_reg_value |= ((phy_pull << PIN_PULL_MODE_BIT_OFFSET) & PIN_PULL_MODE_MASK);
        }
        else {
            pin_reg_value |= ((phy_pull << PIN_SPU_OFFSET) & PIN_SPU_MASK);
        }
    }

    writel(pin_reg_value, pin_reg);

    return 0;
}

int shub_drv_pin_cfg_get(PinID id)
{
    unsigned int pin_reg;

    if (id >= SASOS_AON_GPIO_MAX) {
        printf("shub_drv_pin_cfg_get id = %d, is not support\n", id);
        return -1;
    }

    if (shub_pin_cfg_is_aon_pin(id)) {
        pin_reg = MFPR_AON_BASE_ADDR + (id - SASOS_AON_GPIO_00) * 4;
    }
    else {
        pin_reg = MFPR_SHB_BASE_ADDR + MFPR_SHB_OFFSET + id * 4;
    }

    return readl(pin_reg);
}

int shub_drv_pin_cfg_set(PinID id, unsigned int pin_reg_value)
{
    unsigned int pin_reg;

    if (id >= SASOS_AON_GPIO_MAX) {
        printf("hal_drv_pin_cfg_set id = %d, is not support\n", id);
        return -1;
    }

    if (shub_pin_cfg_is_aon_pin(id)) {
        pin_reg = MFPR_AON_BASE_ADDR + (id - SASOS_AON_GPIO_00) * 4;
    }
    else {
        pin_reg = MFPR_SHB_BASE_ADDR + MFPR_SHB_OFFSET + id * 4;
    }

    writel(pin_reg_value, pin_reg);

    return 0;
}
