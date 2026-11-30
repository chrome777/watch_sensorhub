#ifndef SLEEP_LOG_H
#define SLEEP_LOG_H

/* 睡眠模块日志：只依赖 printf，各层都可直接包含。 */
#include <stdio.h>

enum {
    SLEEP_LOG_LEVEL_ERROR   = 100,
    SLEEP_LOG_LEVEL_WARNING = 200,
    SLEEP_LOG_LEVEL_INFO    = 300,
    SLEEP_LOG_LEVEL_DEBUG   = 400,
    SLEEP_LOG_LEVEL_VERBOSE = 500
};

#define SLEEP_LOG_GLOBAL_LEVEL SLEEP_LOG_LEVEL_INFO

#define SLEEP_DEBUG_LOG(logLevel, fmt, ...)                 \
        do {                                                    \
            if (logLevel <= SLEEP_LOG_GLOBAL_LEVEL)                                   \
            printf("%s %s " fmt "\n", "->>[sleep]", __func__, ## __VA_ARGS__); \
        } while (0)

#define SLEEP_LOGE(fmt, ...) SLEEP_DEBUG_LOG(SLEEP_LOG_LEVEL_ERROR, fmt, ## __VA_ARGS__)
#define SLEEP_LOGW(fmt, ...) SLEEP_DEBUG_LOG(SLEEP_LOG_LEVEL_WARNING, fmt, ## __VA_ARGS__)
#define SLEEP_LOGI(fmt, ...) SLEEP_DEBUG_LOG(SLEEP_LOG_LEVEL_INFO, fmt, ## __VA_ARGS__)
#define SLEEP_LOGD(fmt, ...) SLEEP_DEBUG_LOG(SLEEP_LOG_LEVEL_DEBUG, fmt, ## __VA_ARGS__)
#define SLEEP_LOGV(fmt, ...) SLEEP_DEBUG_LOG(SLEEP_LOG_LEVEL_VERBOSE, fmt, ## __VA_ARGS__)

#endif /* SLEEP_LOG_H */
