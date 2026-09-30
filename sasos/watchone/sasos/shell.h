#ifndef __SASOS_SHELL_H__
#define __SASOS_SHELL_H__

#ifdef __cplusplus
extern "C" {
#endif

typedef int (*shell_command_handler_t)(int argc, char **argv);

typedef struct shell_command {
    const char *name;                   /**< Name of the function */
    const char *desc;                   /**< Description to print in the "help" command. */
    shell_command_handler_t handler;    /**< The callback function. */
} shell_command_t;

int sasos_shell_register_cmd(const shell_command_t *cmd);

#ifdef __cplusplus
}
#endif

#endif
