#include "shell_cmd.h"
#include "sasos/shell.h"
#include "sensorhub.h"
#include "sleep.h"
#include "hr_sensor_list.h"
#ifdef SENSOR_I2C_ERR_STAT_ENABLE
#include "i2c_monitor.h"
#endif
#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
#include "sensor_als_api.h"
#endif
#include "sensor_board_api.h"

static int sleep_cmd_usage(void)
{
    printf("usage: sleepshub <command>\n");
    printf("commands:\n");
    printf("\tentry   Entry Sleep status.\n");
    printf("\texit    Exit Sleep status.\n");
    printf("\tstatus  Check Sleep status\n");
    printf("\tfake    Generating Sleep record using fake data, Please sync time before using this command.\n");
    printf("\tshowsleep    show sleep data\n");

    return 0;
}

static void entry_sleep_status(void)
{
    sensorhub_execute_shell_cmd(SLEEP_CMD_START);
}

static void exit_sleep_status(void)
{
    sensorhub_execute_shell_cmd(SLEEP_CMD_STOP);
}

static void check_sleep_status(void)
{
    sensorhub_execute_shell_cmd(SLEEP_CMD_GET_STATUS);
}

static void generate_sleep_record(void)
{
    sensorhub_execute_shell_cmd(SLEEP_CMD_FAKE_DATA);
}

static void show_sleep_data(void)
{
    sensorhub_execute_shell_cmd(SLEEP_CMD_SHOW_SHUB_DATA);
}

#ifdef SENSOR_I2C_ERR_STAT_ENABLE
static int OsShellCmdI2cDebug(int argc, char **argv)
{
    const char *cmd = argv[0];
    if (argc>0)
        cmd = argv[1];

    if (strcmp(cmd, "err") == 0) {
        shell_cmd_dump_i2c_err();
    } else {
        printf("unknown command: %s\n\n", cmd);
        sleep_cmd_usage();
        return 1;
    }
    return 0;
}
#endif

#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
static int OsShellCmdAlsDebug(int argc, char **argv)
{
    if (argc ==3) {
        if (strcmp(argv[1], "log") == 0) {
            LightFilter_ShellCmd(argv[2]);
        }
    }

    return 0;
}
#endif

static int OsShellCmdSleep(int argc, char **argv)
{
    const char *cmd = argv[0];
    if (argc>0)
        cmd = argv[1];

    if (strcmp(cmd, "help") == 0) {
        sleep_cmd_usage();
    } else if (strcmp(cmd, "entry") == 0) {
        entry_sleep_status();
    } else if (strcmp(cmd, "exit") == 0) {
        exit_sleep_status();
    } else if (strcmp(cmd, "status") == 0) {
        check_sleep_status();
    } else if (strcmp(cmd, "fake") == 0) {
        generate_sleep_record();
    } else if (strcmp(cmd, "showsleep") == 0) {
        show_sleep_data();
    } else {
        printf("unknown command: %s\n\n", cmd);
        sleep_cmd_usage();
        return 1;
    }
    return 0;
}

static int OsShellCmdLog(int argc, char **argv)
{
    char *cmd, *value, *endptr;
    if (argc != 3) {
        printf("%s, error arg!\n", __func__);
        return -1;
    }

    cmd = argv[1];
    value = argv[2];
#ifdef CONFIG_HR
    if (strcmp(cmd, "hr_sensor") == 0) {
        if (strcmp(value, "on") == 0) {
            set_hr_sensor_log_on(1);
        }
        else if (strcmp(value, "off") == 0) {
            set_hr_sensor_log_on(0);
        }
        else {
            printf("unknown command value: %s\n\n", value);
            return 1;
        }
        /* log set_level 400 使能所有log debug log会被打印
         * log set_level 300 使能error info warn log 默认设置
        */
    } else
#endif
    if (strcmp(cmd, "set_level") == 0){
        set_sensor_log_level(strtol(argv[2], &endptr, 10));
    }else {
        printf("unknown command: %s\n\n", cmd);
        return 1;
    }
    return 0;
}

static const shell_command_t scmd = {"sleepshub", "sleep shub cmd", (shell_command_handler_t)OsShellCmdSleep};
#ifdef SENSOR_I2C_ERR_STAT_ENABLE
static const shell_command_t i2ccmd = {"i2c", "i2c shub cmd", (shell_command_handler_t)OsShellCmdI2cDebug};
#endif
static const shell_command_t logcmd = {"log", "log shub cmd", (shell_command_handler_t)OsShellCmdLog};

#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
static const shell_command_t alscmd = {"als", "als shub cmd", (shell_command_handler_t)OsShellCmdAlsDebug};
#endif

void sensorhub_shell_init(void)
{
    sasos_shell_register_cmd(&scmd);
#ifdef SENSOR_I2C_ERR_STAT_ENABLE
    sasos_shell_register_cmd(&i2ccmd);
#endif
    sasos_shell_register_cmd(&logcmd);
#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
    sasos_shell_register_cmd(&alscmd);
#endif
}
