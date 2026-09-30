#ifndef STACKTRACE_H
#define STACKTRACE_H

#include <stdbool.h>
#include <stdint.h>

typedef bool (*text_address_callback_t)(uintptr_t addr);

/*
 * The Shub app registers a callback function to verify whether the content
 * at a given address is an instruction. A simple implementation approach is
 * to check whether the address is within the code segment.
 *
 * The Shub app needs to register this callback function; otherwise, it can
 * not perform a backtrace on the Shub app.
 */
void sasos_register_shub_text_address_callback(text_address_callback_t callback);
void sasos_register_libsensoralg_text_address_callback(text_address_callback_t callback);

#endif
