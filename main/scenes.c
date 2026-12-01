#include "scenes.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "scenes";
static const char *NS = "scenes";

#define SCENE_MAGIC  0x4E435341u     // "ASCN"

typedef struct {
    uint32_t magic;
    uint16_t version;                // AE_PARAMS_VERSION
    uint16_t reserved;
    uint32_t size;                   // sizeof(ae_params_t)
} scene_hdr_t;

typedef struct {
    scene_hdr_t hdr;
    ae_params_t params;
} scene_blob_t;

esp_err_t scenes_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition unusable (%s), erasing", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

bool scene_name_valid(const char *name)
{
    size_t n = strlen(name);
    if (n == 0 || n > SCENE_NAME_MAX) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        if (!isalnum((unsigned char)name[i]) && name[i] != '_' && name[i] != '-') {
            return false;
        }
    }
    return true;
}

esp_err_t scene_save(const char *name, const ae_params_t *p)
{
    if (!scene_name_valid(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    scene_blob_t *b = calloc(1, sizeof(*b));
    if (!b) {
        return ESP_ERR_NO_MEM;
    }
    b->hdr = (scene_hdr_t) { .magic = SCENE_MAGIC, .version = AE_PARAMS_VERSION, .size = sizeof(ae_params_t) };
    b->params = *p;
    memset(b->params.gen_trigger, 0, sizeof(b->params.gen_trigger));

    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, name, b, sizeof(*b));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    free(b);
    return err;
}

esp_err_t scene_load(const char *name, ae_params_t *p)
{
    if (!scene_name_valid(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_ERR_NOT_FOUND;            // namespace not created yet = no scenes
    }
    if (err != ESP_OK) {
        return err;
    }
    scene_blob_t *b = calloc(1, sizeof(*b));
    if (!b) {
        nvs_close(h);
        return ESP_ERR_NO_MEM;
    }
    size_t len = sizeof(*b);
    err = nvs_get_blob(h, name, b, &len);
    nvs_close(h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_ERR_NOT_FOUND;
    } else if (err == ESP_ERR_NVS_INVALID_LENGTH || (err == ESP_OK && len != sizeof(*b))) {
        err = ESP_ERR_INVALID_VERSION;
    } else if (err == ESP_OK) {
        if (b->hdr.magic != SCENE_MAGIC || b->hdr.version != AE_PARAMS_VERSION ||
            b->hdr.size != sizeof(ae_params_t)) {
            err = ESP_ERR_INVALID_VERSION;
        } else {
            *p = b->params;
            ae_sanitize_params(p);
        }
    }
    free(b);
    return err;
}

esp_err_t scene_delete(const char *name)
{
    if (!scene_name_valid(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_key(h, name);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_ERR_NOT_FOUND;
    }
    nvs_close(h);
    return err;
}

int scene_list(void (*cb)(const char *name, size_t bytes, void *ctx), void *ctx)
{
    int count = 0;
    nvs_iterator_t it = NULL;
    esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, NS, NVS_TYPE_BLOB, &it);
    while (err == ESP_OK) {
        nvs_entry_info_t info;
        nvs_entry_info(it, &info);
        size_t bytes = 0;
        nvs_handle_t h;
        if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
            nvs_get_blob(h, info.key, NULL, &bytes);
            nvs_close(h);
        }
        cb(info.key, bytes, ctx);
        count++;
        err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    return count;
}
