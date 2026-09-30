#ifndef __SASOS_OS_SUPPORT_H__
#define __SASOS_OS_SUPPORT_H__

/* print log */
int sasos_printf(const char *format, ...);

/* load libsensoralg rom library */
void *sasos_load_libsensoralg_rom(void);

#endif
