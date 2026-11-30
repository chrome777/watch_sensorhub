/* -*- C -*- */
/*
 * Copyright (c) 2024, ASR microelectronics
 * All rights reserved.
 */

#ifndef __RPC_HEADER
#define __RPC_HEADER

#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

/* Defined in sas_mux.h */

#define SAS_MUX_MEMB_SIZE 512

typedef int32_t rpc_status_t;

#define RPC_SUCCESS                     ((rpc_status_t)0)
#define RPC_ERROR_PROGRAMMER_ERROR      ((rpc_status_t)-129)
#define RPC_ERROR_CONNECTION_REFUSED    ((rpc_status_t)-130)
#define RPC_ERROR_CONNECTION_BUSY       ((rpc_status_t)-131)
#define RPC_ERROR_GENERIC_ERROR         ((rpc_status_t)-132)
#define RPC_ERROR_NOT_PERMITTED         ((rpc_status_t)-133)
#define RPC_ERROR_NOT_SUPPORTED         ((rpc_status_t)-134)
#define RPC_ERROR_INVALID_ARGUMENT      ((rpc_status_t)-135)
#define RPC_ERROR_INVALID_HANDLE        ((rpc_status_t)-136)
#define RPC_ERROR_BAD_STATE             ((rpc_status_t)-137)
#define RPC_ERROR_BUFFER_TOO_SMALL      ((rpc_status_t)-138)
#define RPC_ERROR_ALREADY_EXISTS        ((rpc_status_t)-139)
#define RPC_ERROR_DOES_NOT_EXIST        ((rpc_status_t)-140)
#define RPC_ERROR_INSUFFICIENT_MEMORY   ((rpc_status_t)-141)
#define RPC_ERROR_INSUFFICIENT_STORAGE  ((rpc_status_t)-142)
#define RPC_ERROR_INSUFFICIENT_DATA     ((rpc_status_t)-143)
#define RPC_ERROR_SERVICE_FAILURE       ((rpc_status_t)-144)
#define RPC_ERROR_COMMUNICATION_FAILURE ((rpc_status_t)-145)
#define RPC_ERROR_STORAGE_FAILURE       ((rpc_status_t)-146)
#define RPC_ERROR_HARDWARE_FAILURE      ((rpc_status_t)-147)
#define RPC_ERROR_INVALID_SIGNATURE     ((rpc_status_t)-149)
#define RPC_ERROR_DEPENDENCY_NEEDED     ((rpc_status_t)-156)
#define RPC_ERROR_FLASH_ABUSE           ((rpc_status_t)-160)
#define RPC_ERROR_INSUFFICIENT_POWER    ((rpc_status_t)-161)

typedef int32_t rpc_thread_id_t;

/**
 * A writable output memory region provided to a RPC Service.
 */
typedef struct rpc_outvec {
    void *base;                 /*!< the start address of the memory buffer */
    size_t len;                 /*!< the size in bytes                      */
} rpc_outvec_t;

/**
 * The function ID identifying a function API.
 * It's used to dispatch the rpc requests from S/NS to the corresponding
 * API implementation in the service backend.
 *
 *      Each function ID is encoded as uint32_t.
 *        +----------------------+
 *        |       Func  ID       |
 *        +----------------------+
 *   (MSB)31                     0(LSB)
 *
 *      where Func ID is defined in each RPC type ID(libcrypto, sensorhub etc.) enum as below.
 */

typedef enum {
    LIBCRYPTO_ROM_RPC_START         = 0x0,
    LIBCRYPTO_ROM_GENERATE_RANDOM   = LIBCRYPTO_ROM_RPC_START,
    LIBCRYPTO_ROM_HASH_SETUP,
    LIBCRYPTO_ROM_HASH_UPDATE,
    LIBCRYPTO_ROM_HASH_FINISH,
    LIBCRYPTO_ROM_ASYMMETRIC_GENETATE_KEY,
    LIBCRYPTO_ROM_ASYMMETRIC_ENCRYPT,
    LIBCRYPTO_ROM_ASYMMETRIC_DECRYPT,
    LIBCRYPTO_ROM_CIPHER_GENERATE_IV,
    LIBCRYPTO_ROM_CIPHER_SET_IV,
    LIBCRYPTO_ROM_CIPHER_SETUP,
    LIBCRYPTO_ROM_CIPHER_UPDATE,
    LIBCRYPTO_ROM_CIPHER_FINISH,
    LIBCRYPTO_ROM_PRIVATE_ECP_MOD,
    LIBCRYPTO_ROM_PRIVATE_ECP_MOD_INV_MOD,
    LIBCRYPTO_ROM_PRIVATE_ECP_MULADD,
    LIBCRYPTO_ROM_PRIVATE_ECP_SCALAR_MUL,
    LIBCRYPTO_ROM_PRIVATE_ECP_VECTOR_MUL,
    LIBCRYPTO_ROM_PRIVATE_EXP_MOD,
    LIBCRYPTO_ROM_RPC_MAX
} libcrypto_function_id_t;

typedef enum {
    SENSORHUB_RPC_START = 0x0,
    SENSORHUB_RPC_00    = SENSORHUB_RPC_START,
    SENSORHUB_RPC_01,
    SENSORHUB_RPC_02,
    SENSORHUB_RPC_03,
    SENSORHUB_RPC_04,
    SENSORHUB_RPC_05,
    SENSORHUB_RPC_06,
    SENSORHUB_RPC_07,
    SENSORHUB_RPC_08,
    SENSORHUB_RPC_09,
    SENSORHUB_RPC_10,
    SENSORHUB_RPC_11,
    SENSORHUB_RPC_12,
    SENSORHUB_RPC_13,
    SENSORHUB_RPC_14,
    SENSORHUB_RPC_15,
    /* Add new function id here */
    SENSORHUB_RPC_MAX
} shub_function_id_t;

typedef enum {
    ALIPAY_RPC_START    = 0x0,
    CSI_GET_HUK         = ALIPAY_RPC_START,
    CSI_GET_FW_VERSION,
    CSI_ENTER_LPM,
    CSI_EXIT_LPM,
    CSI_USER_CMD_PROCESS_SYNC,
    /* Add new function id here */
    ALIPAY_RPC_MAX
} alipay_function_id_t;

typedef enum {
    WECHAT_RPC_START    = 0x0,
    WECHAT_RPC_00       = WECHAT_RPC_START,
    WECHAT_RPC_01,
    WECHAT_RPC_02,
    WECHAT_RPC_03,
    WECHAT_RPC_04,
    WECHAT_RPC_05,
    WECHAT_RPC_06,
    WECHAT_RPC_07,
    WECHAT_RPC_08,
    WECHAT_RPC_09,
    WECHAT_RPC_10,
    WECHAT_RPC_11,
    WECHAT_RPC_12,
    WECHAT_RPC_13,
    WECHAT_RPC_14,
    WECHAT_RPC_15,
    /* Add new function id here */
    WECHAT_RPC_MAX
} wechat_function_id_t;

typedef enum {
    SASOS_RPC_START         = 0x0,
    SASOS_RPC_SHUB_SET_TIME = SASOS_RPC_START,
    SASOS_RPC_SHUB_SLT_TEST,
    /* Add new function id here */
    SASOS_RPC_MAX
} sasos_function_id_t;

typedef enum {
    RPC_TYPE_START      = 0x0,
    RPC_TYPE_LIBCRYPTO  = RPC_TYPE_START,
    RPC_TYPE_SENSORHUB,
    RPC_TYPE_ALIPAY,
    RPC_TYPE_WECHAT,
    RPC_TYPE_SASOS,
    RPC_TYPE_EXTEND2,
    RPC_TYPE_EXTEND3,
    RPC_TYPE_EXTEND4,
    /* Add new rpc type here */
    RPC_TYPE_MAX
} rpc_type_t;

/*
 * This structure holds the parameters used in a rpc client call.
 */
typedef struct {
    rpc_thread_id_t unique_id;  /* task ID, unique ID */
    uint32_t type;              /* libcrypto, sensorhub, alipay etc. */
    uint32_t func_id;           /* function ID: a rpc type includes multiple function IDs */
    int32_t is_woken;           /* Indicate that owner task has been
                                 * or should be woken up, after the
                                 * reply is received.
                                 */
    rpc_status_t status;
    void *myself;               /* Save the struct address of request. */
    size_t out_len;
    rpc_outvec_t *out_vec;
    size_t in_bytes;
    uint8_t in_data[0];
} rpc_request_t;

/*
 * Maximum business payload(<in_bytes> of rpc_call()) that is GUARANTEED to
 * be delivered by a single RPC frame.
 */
#define SHUB_RPC_COPY_MAX_SIZE      (SAS_MUX_MEMB_SIZE - sizeof(rpc_request_t))

typedef struct {
    size_t size;
    uint8_t data[0]; /* The data is appended after size. */
} reply_data_t;

/*
 * Mailbox reply structure in non-secure memory
 * to hold the RPC client call return result from SPE
 */
typedef struct {
    rpc_request_t *request;         /* The request of reply. */
    rpc_status_t return_val;        /* rpc calling return value. */
    reply_data_t reply_data;        /* The reply data will be handled by rpc callers. */
} rpc_reply_t;

/*
 * Maximum business reply data(reply->reply_data.size of rpc_reply()) that
 * is GUARANTEED to be delivered by a single RPC frame.
 */
#define SHUB_RPC_REPLY_MAX_SIZE     (SAS_MUX_MEMB_SIZE - sizeof(rpc_reply_t))

/* size of reply_data.data in rpc_reply_t */
#define SHUB_RPC_REPLY_DATA_MAX_LEN      (SHUB_RPC_REPLY_MAX_SIZE - offsetof(rpc_reply_t, reply_data.data))

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a)                (sizeof(a) / sizeof((a)[0]))
#endif

#ifndef IOVEC_LEN
#define IOVEC_LEN(x)                 ((size_t)ARRAY_SIZE(x))
#endif

typedef rpc_status_t (*rpc_request_handler_t)(const rpc_request_t *request);
typedef rpc_status_t (*rpc_reply_handler_t)(const rpc_reply_t *reply);

void sasos_rpc_register_request_handler(rpc_type_t type, rpc_request_handler_t);
void sasos_rpc_register_reply_handler(rpc_type_t type, rpc_reply_handler_t);
int sasos_rpc_connect(void);

/**
 * param:
 * thread_id:  thread id or 0.
 * type:       rpc type.
 * func_id:    function ID: a rpc type includes multiple function IDs.
 * in:         the inputting content which will be transmitted to the other peer.
 * in_bytes:   the size of input data. GUARANTEED maximum is
 *             SHUB_RPC_COPY_MAX_SIZE bytes per call; larger input
 *             triggers an assert.
 * out_vec:    outputting array.
 * out_len:    the number of elements in the out_vec.
 */
rpc_status_t sasos_rpc_call(rpc_thread_id_t thread_id,
                            rpc_type_t type, uint32_t func_id,
                            const void *in, size_t in_bytes,
                            rpc_outvec_t *out_vec, size_t out_len);

#define API_DISPATCH(thread_id, type, func_id, in, in_bytes, out_vec) \
    sasos_rpc_call(thread_id, type, func_id, \
                   in, in_bytes, \
                   out_vec, IOVEC_LEN(out_vec))

#define API_DISPATCH_NO_OUTVEC(thread_id, type, func_id, in, in_bytes) \
    sasos_rpc_call(thread_id, type, func_id, \
                   in, in_bytes, \
                   (rpc_outvec_t *)NULL, 0)

/*
 * Send the reply of an RPC request back to the peer. The maximum business
 * reply data(reply->reply_data.size) that is GUARANTEED to be delivered
 * is SHUB_RPC_REPLY_MAX_SIZE bytes; larger data triggers an assert in
 * rpc_reply().
 */
void sasos_rpc_reply(rpc_reply_t *reply, rpc_status_t status);

/*
 * Wapper for common rpc function.
 * <in_data> is sent to the rpc counterpart, and <out_data> is the reply from
 * the rpc counterpart. Both <in_data> and <out_data> are user defined
 * structures. The caller is responsible for filling and parsing them.
 */
void sasos_rpc_call_func_with_reply(rpc_type_t type, uint32_t func_id, void *in_data,
                                    size_t in_size, void *out_data, size_t out_size);

void sasos_rpc_call_func(rpc_type_t type, uint32_t func_id, void *data, size_t size);

#endif
