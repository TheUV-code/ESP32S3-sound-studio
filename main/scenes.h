#pragma once
/*
 * Scenes: complete engine setups (routing, strips, chains, generators) saved
 * in NVS under a name. A scene called "boot" is loaded at power-up.
 *
 * Flash writes stall both cores (the DSP code and PSRAM delay lines sit behind
 * the cache), so saving / deleting is refused while USB audio is streaming
 * unless forced. Loading only reads a few KB and is allowed any time.
 */
#include <stdbool.h>
#include <stddef.h>
#include "audio_engine.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SCENE_NAME_MAX  15      // NVS key limit
#define SCENE_BOOT      "boot"

esp_err_t scenes_init(void);

/* ESP_ERR_INVALID_ARG: bad name. */
esp_err_t scene_save(const char *name, const ae_params_t *p);
/* ESP_ERR_NOT_FOUND: no such scene. ESP_ERR_INVALID_VERSION: saved by
 * firmware with another parameter layout. *p is sanitized on success. */
esp_err_t scene_load(const char *name, ae_params_t *p);
esp_err_t scene_delete(const char *name);

/* Calls cb for every saved scene. Returns the number found. */
int scene_list(void (*cb)(const char *name, size_t bytes, void *ctx), void *ctx);

bool scene_name_valid(const char *name);

#ifdef __cplusplus
}
#endif
