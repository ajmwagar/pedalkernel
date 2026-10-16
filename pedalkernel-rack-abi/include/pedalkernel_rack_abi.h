#ifndef PEDALKERNEL_RACK_ABI_H
#define PEDALKERNEL_RACK_ABI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Experimental ABI v1. The caller owns each handle and must never use it
 * concurrently from multiple threads. Create/destroy/recompile off the audio
 * thread; process is the only audio-thread entry point. */
typedef struct PkRackHandle PkRackHandle;

typedef enum PkRackStatus {
    PK_RACK_OK = 0,
    PK_RACK_INVALID_ARGUMENT = 1,
    PK_RACK_INVALID_UTF8 = 2,
    PK_RACK_PARSE_FAILED = 3,
    PK_RACK_COMPILE_FAILED = 4,
    PK_RACK_INTERNAL_ERROR = 5
} PkRackStatus;

typedef struct PkRackCreateResult {
    PkRackHandle *handle;
    PkRackStatus status;
} PkRackCreateResult;

uint32_t pk_rack_abi_version(void);
/* `source` must be readable for `source_len` bytes. Build a replacement handle
 * on a control thread when the host sample rate changes. */
PkRackCreateResult pk_rack_create(const uint8_t *source, size_t source_len,
                                  double sample_rate_hz);
/* The handle must be valid and exclusively owned by the audio thread. A null
 * handle or non-finite input produces NaN rather than silently bypassing DSP. */
float pk_rack_process(PkRackHandle *handle, float input_volts);
/* Call only off the audio thread, before publishing the handle. `label` must
 * be readable for `label_len` bytes and UTF-8 encoded. */
PkRackStatus pk_rack_set_control(PkRackHandle *handle, const uint8_t *label,
                                 size_t label_len, float normalized_value);
void pk_rack_destroy(PkRackHandle *handle);

#ifdef __cplusplus
}
#endif

#endif
