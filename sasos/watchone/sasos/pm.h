#ifndef __SASOS_PM_H__
#define __SASOS_PM_H__

typedef void (*pm_callback_t)(unsigned mode);

void sasos_pm_register_cb(pm_callback_t pre_cb, pm_callback_t post_cb);

#endif
