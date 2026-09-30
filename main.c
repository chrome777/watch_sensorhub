#include "sensorhub_rpc_client.h"
#include "sensorhub_rpc_server.h"
#include "sensorhub_private.h"
#if TEST_ALGO_SIMULATOR
#include "algo_simulator.h"
#endif
#include "sensorhub.h"
#include "shell_cmd.h"
#include "version.h"
#include "sasos/stacktrace.h"

extern uint32_t __text_start, __text_end;
/* __stack_chk_xxx are used by -fstack-protector. There will be no
 * additional cost if stack protector is not enabled. */
uint32_t __stack_chk_guard = 0xd00a0dff;

static bool check_in_shub_text_address(uintptr_t addr)
{
    return (addr >= (uintptr_t)&__text_start && addr < (uintptr_t)&__text_end);
}

void __stack_chk_fail(void)
{
    /**
     * Output the address of the next instruction that failed the stack
     * check, located within the stack overflow funciton, or after the
     * stack overflow function when the stack check is the last instruction
     * of the function.
     */
    printf("stack-protector: Kernel stack is corrupted in: %p\n",
           __builtin_return_address(0));
    assert(0);
}

int main(void)
{
    printf("Starting SensorHub App...\n");
    printf("Version: %s, Board: %s\n", sensorhub_get_version(), sensorhub_get_board());
    sasos_register_shub_text_address_callback(check_in_shub_text_address);
    sasos_register_libsensoralg_text_address_callback(libsensoralg_rom_address_in_code);

    printf("Load and initialize libsensoralg rom library\n");
    void *base = sasos_load_libsensoralg_rom();
    int rc = libsensoralg_rom_init(base);
    if (rc) {
        return rc;
    }
    printf("libsensoralg: %s\n", libsensoralg_rom_version_get_string());

#if TEST_ALGO_SIMULATOR
    create_algo_simulator_thread();
#endif
    sensor_run_loop_init();
    sensorhal_init_task();
    sensorhub_rpc_server_init();
    sensorhub_rpc_client_init();
    //temp close 1min timer for power test
    //sensorhub_start_monitor_timer();

    sensorhub_shell_init();

    return 0;
}
