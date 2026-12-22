/*
 * SPDX-FileCopyrightText: 2026 esp_cam_sensor_imx contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OV64A40 single-frame snapshot for the Waveshare ESP32-P4-WIFI6.
 *
 * Captures a fixed-control sensor window or auto-exposed full-resolution frame,
 * then ships the JPEG down the console UART. tools/capture.py receives it.
 *
 * This is the IMX708 snapshot example with the autofocus removed - the v2
 * module is fixed-focus and has no VCM on the bus. Fixed imaging controls keep
 * the separate tile captures consistent; full-resolution mode uses ISP AE/AWB.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "esp_log.h"
#include "esp_check.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/isp_ll.h"
#include "linux/videodev2.h"
#include "esp_video_init.h"
#include "esp_video_device.h"
#include "esp_video_isp_ioctl.h"
#include "esp_video_isp_pipeline.h"
#include "esp_video_ioctl.h"
#include "esp_cam_sensor_types.h"

#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "driver/jpeg_encode.h"
#include "driver/usb_serial_jtag.h"

#include "imx_serial_img.h"
#include "masks.h"

/* ---- Camera pins (Waveshare ESP32-P4-WIFI6) ----------------------------- */
#define CAM_SCCB_I2C_PORT   0
#define CAM_SCCB_SCL_PIN    8
#define CAM_SCCB_SDA_PIN    7
#define CAM_SCCB_FREQ_HZ    400000
/* The Pi 15-pin CSI connector routes neither to the host; the sensor free-runs
   on its own oscillator, so there is no XCLK for us to drive either. */
#define CAM_RESET_PIN       (-1)
#define CAM_PWDN_PIN        (-1)

/* ---- microSD (4-bit SDMMC slot 0, powered by on-chip LDO channel 4) ------ */
#define SD_MOUNT_POINT      "/sdcard"
#define SD_LDO_CHANNEL      4
#define SD_CLK_PIN          43
#define SD_CMD_PIN          44
#define SD_D0_PIN           39
#define SD_D1_PIN           40
#define SD_D2_PIN           41
#define SD_D3_PIN           42

#define OUT_PATH            SD_MOUNT_POINT "/ov64a40.bmp"

/*
 * Manual mosaic settings. Exposure is in sensor lines,
 * sensor gain is the driver's menu index, and ISP white-balance gains are
 * multipliers (1.0 is neutral).
 */
#define FIXED_EXPOSURE_LINES 1365 // max=1365, min=16
#define FIXED_GAIN_INDEX     1
#define FIXED_RED_GAIN       1.091f
#define FIXED_BLUE_GAIN      1.970f

#define FOCUS_POS 462

#define AIM_MS 5*1000

/*
 * Where captured frames go.
 *
 * IMAGE_OUT_SERIAL sends them down the same USB cable that carries the log, so
 * a capture no longer means powering off and carrying the microSD to a PC. The
 * console runs at 2 Mbaud (see sdkconfig.defaults) to make that bearable: a
 * JPEG is a couple of seconds, a raw frame about twenty.
 *
 * IMAGE_OUT_SD keeps a BMP-to-card path as a fallback for when the host end is
 * unavailable. Off by default; it costs ~8 s per frame.
 */
#define IMAGE_OUT_SERIAL    1
#define IMAGE_OUT_SD        0
#define HISTOGRAMS          0

/*
 * Sensor flip for this build. 0/0 is the normal picture; set either to 1 to
 * mirror or invert the readout. The frame is named after the state, so a set of
 * builds lands as ov64a40, ov64a40_h, ov64a40_v and can be compared directly.
 */
#define FLIP_H              0
#define FLIP_V              0

#if FLIP_H && FLIP_V
#define FLIP_SUFFIX         "_h_v"
#elif FLIP_H
#define FLIP_SUFFIX         "_h"
#elif FLIP_V
#define FLIP_SUFFIX         "_v"
#else
#define FLIP_SUFFIX         ""
#endif

#define JPEG_QUALITY        90

/*
 * TEST_PATTERN: enable the sensor's Type1 pattern, which travels through the
 * MIPI -> CSI -> ISP path. It is a transport diagnostic, not a natural scene.
 */
#define WINDOW_NUM_MAX      55
#define WINDOW_INPUT_TIMEOUT_MS 5000
#define CAPTURE_MODE_INPUT_TIMEOUT_MS 5000
#define TEST_PATTERN        0

typedef enum {
    CAPTURE_MODE_WINDOW,
    CAPTURE_MODE_FULL_RESOLUTION,
} capture_mode_t;

#define CAM_DEV_PATH        ESP_VIDEO_MIPI_CSI_DEVICE_NAME
#define BUFFER_COUNT        2
#define FRAME_WAIT_MS       2000

static const char *TAG = "ov64a40_snapshot";

#if HISTOGRAMS
#define TILE_W          1156
#define TILE_H          992
#define N_TILES         56

/* blob layout: 'TMSK', n_tiles, n_masks, n_lines (16 B), then tiles, masks, lines */
typedef struct {
    uint32_t line_offset;
    uint16_t n_lines;
    uint16_t tree_id;
} mask_t;

typedef struct {
    uint16_t mask_offset;
    uint16_t n_masks;
} tile_t;

typedef struct {
    uint32_t r[256];
    uint32_t g[256];
    uint32_t b[256];
} hist_t;     

#define LINE_X(l)    ((l) & 0x7FF)
#define LINE_Y(l)    (((l) >> 11) & 0x3FF)
#define LINE_LEN(l)  ((l) >> 21)

static uint8_t*        s_blob;
static const tile_t*   s_tiles;
static const mask_t*   s_masks;
static const uint32_t* s_lines;
static uint32_t        s_n_masks;
static hist_t*         s_hist;
static uint32_t        s_n_trees;
static uint64_t        s_tiles_done;

static bool masks_load(void)
{
    s_blob = (uint8_t *)masks_bin;              /* in flash, never freed */
    const size_t size = MASKS_BIN_LEN;
    if (size < 16) {
        ESP_LOGE(TAG, "masks blob too small");
        s_blob = NULL;
        return false;
    }

    uint32_t hdr[4];
    memcpy(hdr, s_blob, sizeof(hdr));
    uint32_t n_tiles = hdr[1], n_masks = hdr[2], n_lines = hdr[3];
    if (memcmp(s_blob, "TMSK", 4) != 0 || n_tiles != N_TILES) {
        ESP_LOGE(TAG, "bad masks header");
        s_blob = NULL;
        return false;
    }
    size_t expected = 16 + 4 * (size_t)n_tiles + 8 * (size_t)n_masks + 4 * (size_t)n_lines;
    if (size < expected) {
        ESP_LOGE(TAG, "masks blob truncated");
        s_blob = NULL;
        return false;
    }

    s_tiles = (const tile_t *)(s_blob + 16);
    s_masks = (const mask_t *)(s_blob + 16 + 4 * n_tiles);
    s_lines = (const uint32_t *)(s_blob + 16 + 4 * n_tiles + 8 * n_masks);
    s_n_masks = n_masks;

    /* Validate once so the hot loop needs no bounds checks. */
    uint32_t max_id = 0;
    for (uint32_t t = 0; t < n_tiles; t++) {
        if ((uint32_t)s_tiles[t].mask_offset + s_tiles[t].n_masks > n_masks) {
            ESP_LOGE(TAG, "tile %u: mask range out of bounds", (unsigned)t);
            goto fail;
        }
    }
    for (uint32_t k = 0; k < n_masks; k++) {
        const mask_t *m = &s_masks[k];
        if (m->line_offset + m->n_lines > n_lines) {
            ESP_LOGE(TAG, "mask %u: line range out of bounds", (unsigned)k);
            goto fail;
        }
        if (m->tree_id > max_id) max_id = m->tree_id;
        for (uint32_t i = 0; i < m->n_lines; i++) {
            uint32_t l = s_lines[m->line_offset + i];
            if (LINE_Y(l) >= TILE_H || LINE_LEN(l) == 0 || LINE_X(l) + LINE_LEN(l) > TILE_W) {
                ESP_LOGE(TAG, "mask %u line %u invalid", (unsigned)k, (unsigned)i);
                goto fail;
            }
        }
    }

    s_n_trees = n_masks ? max_id + 1 : 0;
    s_hist = heap_caps_calloc(s_n_trees ? s_n_trees : 1, sizeof(hist_t),
                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_hist) {
        ESP_LOGE(TAG, "no PSRAM for %u histograms", (unsigned)s_n_trees);
        goto fail;
    }
    s_tiles_done = 0;
    ESP_LOGI(TAG, "masks loaded: %u tiles, %u masks, %u lines, %u trees",
             (unsigned)n_tiles, (unsigned)n_masks, (unsigned)n_lines, (unsigned)s_n_trees);
    return true;

fail:
    heap_caps_free(s_blob);
    s_blob = NULL;
    return false;
}

static void hist_dump_and_reset(void)
{
    printf("HIST_BEGIN trees=%u bins=r256,g256,b256\n", (unsigned)s_n_trees);
    for (uint32_t t = 0; t < s_n_trees; t++) {
        const hist_t *h = &s_hist[t];
        printf("HIST,%u", (unsigned)t);
        for (int i = 0; i < 256; i++) printf(",%u", (unsigned)h->r[i]);
        for (int i = 0; i < 256; i++) printf(",%u", (unsigned)h->g[i]);
        for (int i = 0; i < 256; i++) printf(",%u", (unsigned)h->b[i]);
        printf("\n");
    }
    printf("HIST_END\n");
    fflush(stdout);
    memset(s_hist, 0, (size_t)s_n_trees * sizeof(hist_t));
    s_tiles_done = 0;
}

/* Accumulate every mask of one tile from an RGB888 frame of exactly TILE_W x TILE_H. */
static void hist_process_frame(const uint8_t *rgb888, uint32_t w, uint32_t h, int tile_idx)
{
    if (!s_blob || !rgb888 || tile_idx < 0 || tile_idx >= N_TILES) {
        return;
    }

    if (w != TILE_W || h != TILE_H) {
        ESP_LOGE(TAG, "frame is %ux%u, masks expect %dx%d - histograms skipped",
                 (unsigned)w, (unsigned)h, TILE_W, TILE_H);
        return;
    }

    uint32_t t0 = esp_log_timestamp();
    const tile_t tile = s_tiles[tile_idx];

    for (uint32_t k = tile.mask_offset;
         k < (uint32_t)tile.mask_offset + tile.n_masks;
         k++) {

        const mask_t *masks = &s_masks[k];
        const uint32_t *lines = &s_lines[masks->line_offset];

        hist_t *hist = &s_hist[masks->tree_id];

        for (uint32_t i = 0; i < masks->n_lines; i++) {
            uint32_t line = lines[i];

            uint32_t y = LINE_Y(line);
            uint32_t x = LINE_X(line);
            uint32_t n = LINE_LEN(line);

            const uint8_t *p = rgb888 + ((y * TILE_W + x) * 3);

            // directly increment the pointer
            for (uint32_t j = 0; j < n; j++, p += 3) {
                uint8_t r = p[0];
                uint8_t g = p[1];
                uint8_t b = p[2];

                hist->r[r]++;
                hist->g[g]++;
                hist->b[b]++;
            }
        }
    }

    s_tiles_done |= 1ULL << tile_idx;

    ESP_LOGI(TAG, "tile %d: %u masks histogrammed in %u ms (%d/%d tiles)",
             tile_idx, (unsigned)tile.n_masks,
             (unsigned)(esp_log_timestamp() - t0),
             __builtin_popcountll(s_tiles_done), N_TILES);

    if (s_tiles_done == (1ULL << N_TILES) - 1) {
        hist_dump_and_reset();
    }
}
#endif

static bool read_console_line(const char *prompt, char *line, size_t line_size,
                              uint32_t timeout_ms, bool timeout_is_empty,
                              int *source_used)
{
    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (!usb_serial_jtag_is_driver_installed()) {
        esp_err_t ret = usb_serial_jtag_driver_install(&usb_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "USB serial/JTAG driver install failed: %s", esp_err_to_name(ret));
            return false;
        }
    }

    size_t len = 0;
    bool line_received = false;
    int input_source = 0;
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    printf("%s", prompt);
    fflush(stdout);
    /* USB Serial/JTAG is the output mirror; also accept input on the primary UART. */
    while ((TickType_t)(xTaskGetTickCount() - start) < timeout) {
        uint8_t ch;
        int n = 0;
        int read_source = 0;
        if (input_source != 2) {
            n = usb_serial_jtag_read_bytes(&ch, 1, 0);
            if (n == 1) {
                read_source = 1;
            }
        }
        if (n != 1 && input_source != 1) {
            n = read(STDIN_FILENO, &ch, 1);
            if (n == 1) {
                read_source = 2;
            }
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                ESP_LOGE(TAG, "reading console input failed: errno=%d", errno);
                return false;
            }
        }
        if (n != 1) {
            vTaskDelay(1);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (len == 0) {
                continue;
            }
            line_received = true;
            break;
        }
        if (input_source == 0) {
            input_source = read_source;
        }
        if (len + 1 >= line_size) {
            ESP_LOGE(TAG, "console input is too long");
            return false;
        }
        line[len++] = (char)ch;
    }
    if (!line_received) {
        if (timeout_is_empty) {
            line[0] = '\0';
            if (source_used != NULL) {
                *source_used = 0;
            }
            return true;
        }
        ESP_LOGE(TAG, "timed out waiting for console input");
        return false;
    }
    line[len] = '\0';
    if (source_used != NULL) {
        *source_used = input_source;
    }
    return true;
}

static bool read_capture_mode(capture_mode_t *mode)
{
    char line[16];
    if (!read_console_line("CAPTURE_MODE> ", line, sizeof(line),
                           CAPTURE_MODE_INPUT_TIMEOUT_MS, true, NULL)) {
        return false;
    }

    if (line[0] == '\0') {
        *mode = CAPTURE_MODE_WINDOW;
        ESP_LOGI(TAG, "capture mode: sensor windows (mosaic)");
        return true;
    }

    int selected_mode = -1;
    bool conflicting_modes = false;
    for (const unsigned char *p = (const unsigned char *)line; *p != '\0'; p++) {
        int value = *p == '0' ? 0 : (*p == '1' ? 1 : -1);
        if (value >= 0) {
            if (selected_mode >= 0 && selected_mode != value) {
                conflicting_modes = true;
                break;
            }
            selected_mode = value;
        }
    }
    if (selected_mode < 0 || conflicting_modes) {
        ESP_LOGE(TAG, "invalid capture mode input; expected 0 (windows) or 1 (1920x1080)");
        return false;
    }

    *mode = selected_mode == 0 ? CAPTURE_MODE_WINDOW : CAPTURE_MODE_FULL_RESOLUTION;
    ESP_LOGI(TAG, "capture mode: %s", selected_mode == 0
             ? "sensor windows (mosaic)" : "full-resolution 1920x1080");
    return true;
}

static bool read_window_num(int *window_num)
{
    char line[16];
    int input_source;
    if (!read_console_line("WINDOW_NUM> ", line, sizeof(line),
                           WINDOW_INPUT_TIMEOUT_MS, false, &input_source)) {
        return false;
    }

    errno = 0;
    char *end;
    char *marker = strchr(line, 'W');
    char *number = marker != NULL ? marker + 1 : line;
    long value = strtol(number, &end, 10);
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
        end++;
    }
    if (errno == ERANGE || end == number || *end != '\0'
            || value < 0 || value > WINDOW_NUM_MAX) {
        ESP_LOGE(TAG, "invalid window command; expected W0 through W%d",
                 WINDOW_NUM_MAX);
        return false;
    }

    *window_num = (int)value;
    ESP_LOGI(TAG, "received window command over %s",
             input_source == 1 ? "USB Serial/JTAG" : "primary UART");
    return true;
}

static bool set_sensor_resolution(int camera_fd, uint32_t width, uint32_t height)
{
    for (uint32_t index = 0; ; index++) {
        struct v4l2_sensor_format_enum sensor_format = { .index = index };
        if (ioctl(camera_fd, VIDIOC_ENUM_SENSOR_FMT, &sensor_format) != 0) {
            break;
        }
        if (sensor_format.format.width == width && sensor_format.format.height == height) {
            if (ioctl(camera_fd, VIDIOC_S_SENSOR_FMT, &sensor_format.format) != 0) {
                ESP_LOGE(TAG, "setting sensor format %s failed: errno=%d",
                         sensor_format.format.name, errno);
                return false;
            }
            ESP_LOGI(TAG, "selected sensor format: %s (%" PRIu32 "x%" PRIu32 ")",
                     sensor_format.format.name, width, height);
            return true;
        }
    }

    ESP_LOGE(TAG, "sensor format %" PRIu32 "x%" PRIu32 " is not available",
             width, height);
    return false;
}

static const esp_video_init_csi_config_t csi_config[] = {{
    .sccb_config = {
        .init_sccb = true,
        .i2c_config = { .port = CAM_SCCB_I2C_PORT, .scl_pin = CAM_SCCB_SCL_PIN, .sda_pin = CAM_SCCB_SDA_PIN },
        .freq = CAM_SCCB_FREQ_HZ,
    },
    .reset_pin = CAM_RESET_PIN,
    .pwdn_pin  = CAM_PWDN_PIN,
}};

static const esp_video_init_cam_motor_config_t motor_config[] = {{
    .sccb_config = {
        .init_sccb = true,
        .i2c_config = { .port = CAM_SCCB_I2C_PORT, .scl_pin = CAM_SCCB_SCL_PIN, .sda_pin = CAM_SCCB_SDA_PIN },
        .freq = CAM_SCCB_FREQ_HZ,
    },
    /* The Pi 15-pin CSI connector routes none of these to the host. */
    .reset_pin  = -1,
    .pwdn_pin   = -1,
    .signal_pin = -1,
}};

static const esp_video_init_config_t cam_config = {
    .csi = csi_config,
    .cam_motor = motor_config,
};

#if IMAGE_OUT_SD
static sd_pwr_ctrl_handle_t s_pwr_handle = NULL;
static sdmmc_card_t *s_card = NULL;

static esp_err_t sd_mount(void)
{
    /* The P4 gates SD power through on-chip LDO_VO4 — enable it first. */
    sd_pwr_ctrl_ldo_config_t ldo_cfg = { .ldo_chan_id = SD_LDO_CHANNEL };
    ESP_RETURN_ON_FALSE(sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &s_pwr_handle) == ESP_OK,
                        ESP_FAIL, TAG, "SD LDO init failed");

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
    host.pwr_ctrl_handle = s_pwr_handle;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = SD_CLK_PIN; slot.cmd = SD_CMD_PIN;
    slot.d0 = SD_D0_PIN; slot.d1 = SD_D1_PIN; slot.d2 = SD_D2_PIN; slot.d3 = SD_D3_PIN;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount_cfg, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed (0x%x). Card inserted / FAT-formatted?", ret);
        return ret;
    }
    ESP_LOGI(TAG, "SD mounted; card=%s", s_card->cid.name);
    return ESP_OK;
}

/* Expand one RGB565 (LE) pixel to BGR-888 (BMP byte order). */
static inline void rgb565_to_bgr(uint16_t px, uint8_t *bgr)
{
    uint8_t r5 = (px >> 11) & 0x1f, g6 = (px >> 5) & 0x3f, b5 = px & 0x1f;
    bgr[0] = (b5 << 3) | (b5 >> 2);
    bgr[1] = (g6 << 2) | (g6 >> 4);
    bgr[2] = (r5 << 3) | (r5 >> 2);
}

static esp_err_t save_bmp565(const char *path, const uint8_t *rgb565, uint32_t w, uint32_t h)
{
    const uint32_t row_bytes = w * 3;                 /* 24-bit, no padding for even widths */
    const uint32_t img_bytes = row_bytes * h;
    const uint32_t file_bytes = 54 + img_bytes;

    uint8_t hdr[54] = {0};
    hdr[0] = 'B'; hdr[1] = 'M';
    hdr[2] = file_bytes; hdr[3] = file_bytes >> 8; hdr[4] = file_bytes >> 16; hdr[5] = file_bytes >> 24;
    hdr[10] = 54;                                     /* pixel data offset */
    hdr[14] = 40;                                     /* DIB header size   */
    hdr[18] = w; hdr[19] = w >> 8; hdr[20] = w >> 16; hdr[21] = w >> 24;
    hdr[22] = h; hdr[23] = h >> 8; hdr[24] = h >> 16; hdr[25] = h >> 24;
    hdr[26] = 1;                                      /* planes */
    hdr[28] = 24;                                     /* bpp */
    hdr[34] = img_bytes; hdr[35] = img_bytes >> 8; hdr[36] = img_bytes >> 16; hdr[37] = img_bytes >> 24;

    FILE *f = fopen(path, "wb");
    ESP_RETURN_ON_FALSE(f, ESP_FAIL, TAG, "fopen %s failed", path);
    fwrite(hdr, 1, sizeof(hdr), f);

    uint8_t *row = malloc(row_bytes);
    if (!row) { fclose(f); return ESP_ERR_NO_MEM; }

    /* BMP is bottom-up: write source row (h-1) first, row 0 last. */
    for (int32_t y = h - 1; y >= 0; y--) {
        const uint16_t *src = (const uint16_t *)(rgb565 + (uint32_t)y * w * 2);
        for (uint32_t x = 0; x < w; x++) {
            rgb565_to_bgr(src[x], &row[x * 3]);
        }
        fwrite(row, 1, row_bytes, f);
    }
    free(row);
    fclose(f);
    ESP_LOGI(TAG, "wrote %s (%" PRIu32 " bytes)", path, file_bytes);
    return ESP_OK;
}
#endif /* IMAGE_OUT_SD */

/* ---- Serial image transport --------------------------------------------- */
#if IMAGE_OUT_SERIAL
/*
 * The wire format and the three ways it can be silently corrupted live in
 * components/imx_serial_img, so the examples cannot drift apart on them. Short
 * version, since it is what the receiver keys on:
 *
 *   IMGSTART name=<n> fmt=<jpeg|rgb888> w=<w> h=<h> len=<N> crc32=<hex>
 *   <exactly N raw bytes>
 *   IMGEND
 */
static esp_err_t serial_send_jpeg(const char *name, const uint8_t *rgb888, uint32_t w, uint32_t h)
{
    jpeg_encoder_handle_t enc = NULL;
    jpeg_encode_engine_cfg_t eng = { .timeout_ms = 5000 };
    esp_err_t ret = jpeg_new_encoder_engine(&eng, &enc);
    ESP_RETURN_ON_ERROR(ret, TAG, "jpeg engine");

    /* Worst case a JPEG can exceed a naive guess, so allow 2/3 of the raw size. */
    size_t cap = w * h * 2;
    jpeg_encode_memory_alloc_cfg_t mem = { .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER };
    size_t out_alloc = 0;
    uint8_t *out = jpeg_alloc_encoder_mem(cap, &mem, &out_alloc);
    if (!out) {
        jpeg_del_encoder_engine(enc);
        ESP_LOGE(TAG, "no memory for JPEG output");
        return ESP_ERR_NO_MEM;
    }

    /*
     * YUV422, not 420. 420 needs a height that is a multiple of its 16-pixel
     * MCU; 1232 is 77*16 so it would divide cleanly here, but 422 is kept to
     * match the other examples and it holds more chroma detail on a frame that
     * may still get measured.
     */
    jpeg_encode_cfg_t cfg = {
        .width = w,
        .height = h,
        .src_type = JPEG_ENCODE_IN_FORMAT_RGB888,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
        .image_quality = JPEG_QUALITY,
    };
    uint32_t out_len = 0;
    uint32_t t0 = esp_log_timestamp();
    ret = jpeg_encoder_process(enc, &cfg, rgb888, w * h * 3, out, out_alloc, &out_len);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "JPEG q%d: %" PRIu32 " -> %" PRIu32 " bytes in %" PRIu32 " ms",
                 JPEG_QUALITY, w * h * 3, out_len, esp_log_timestamp() - t0);
        ret = imx_serial_send_blob(name, "jpeg", w, h, out, out_len, NULL);
    } else {
        ESP_LOGE(TAG, "JPEG encode failed: %s", esp_err_to_name(ret));
    }

    free(out);
    jpeg_del_encoder_engine(enc);
    return ret;
}
#endif /* IMAGE_OUT_SERIAL */


/* ---- Focus ------------------------------------------------------------- */

/*
 * The VCM is exposed on the same video device as the sensor, as the standard
 * V4L2_CID_FOCUS_ABSOLUTE control. The value is a raw 10-bit DAC code, not a
 * distance: bigger means the lens is pushed further out, i.e. focused closer.
 */

static bool focus_set(int fd, int pos)
{
    struct v4l2_ext_control c = { .id = V4L2_CID_FOCUS_ABSOLUTE, .value = pos };
    struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CID_CAMERA_CLASS, .count = 1, .controls = &c };

    return ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) == 0;
}

/*
 * Staging copy of the frame.
 *
 * The camera does not stop streaming while a frame is being sent. With
 * BUFFER_COUNT buffers and one of them dequeued in our hand, the driver runs
 * out of places to put incoming frames and recycles the one still being read -
 * so the tail of a long transfer arrives as newer frame data while the CRC was
 * computed over the original. Copying into private memory and requeueing
 * immediately decouples transfer time from the capture pipeline. PSRAM is
 * 32 MB; one frame is cheap.
 */
static uint8_t *s_stage = NULL;

static const uint8_t *stage_frame(int fd, struct v4l2_buffer *buf, uint32_t w, uint32_t h,
                                  uint8_t **buffer, bool *buffer_requeued)
{
    *buffer_requeued = false;
    size_t len = (size_t)w * h * 3;
    if (!s_stage) {
        s_stage = heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!s_stage) {
        ESP_LOGE(TAG, "no PSRAM for the staging frame; sending from the live buffer");
        return buffer[buf->index];
    }
    memcpy(s_stage, buffer[buf->index], len);
    if (ioctl(fd, VIDIOC_QBUF, buf) == 0) {
        *buffer_requeued = true;
    } else {
        ESP_LOGE(TAG, "requeueing staged frame buffer %u failed: errno=%d",
                 buf->index, errno);
    }
    return s_stage;
}

/*
 * Read one V4L2 control, or -1 if it is not available.
 *
 * esp_video routes S_/G_EXT_CTRLS only - it has no VIDIOC_G_CTRL case at all -
 * so the ext-controls form is the only one that works here.
 */
static int ctrl_get(int fd, uint32_t id)
{
    struct v4l2_ext_control c = { .id = id };
    struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c };

    if (ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) != 0) {
        return -1;
    }
    return c.value;
}

static bool isp_wb_gains_get(int isp_fd, float *red_gain, float *blue_gain)
{
    esp_video_isp_wb_t wb = {0};
    struct v4l2_ext_control control = {
        .id = V4L2_CID_USER_ESP_ISP_WB,
        .p_u8 = (uint8_t *)&wb,
        .size = sizeof(wb),
    };
    struct v4l2_ext_controls controls = {
        .ctrl_class = V4L2_CTRL_CLASS_USER,
        .count = 1,
        .controls = &control,
    };

    if (ioctl(isp_fd, VIDIOC_G_EXT_CTRLS, &controls) != 0) {
        return false;
    }
    *red_gain = wb.red_gain;
    *blue_gain = wb.blue_gain;
    return true;
}

static bool set_isp_awb_statistics(int isp_fd, bool enable)
{
    esp_video_isp_awb_t awb = {0};
    struct v4l2_ext_control control = {
        .id = V4L2_CID_USER_ESP_ISP_AWB,
        .p_u8 = (uint8_t *)&awb,
        .size = sizeof(awb),
    };
    struct v4l2_ext_controls controls = {
        .ctrl_class = V4L2_CID_USER_CLASS,
        .count = 1,
        .controls = &control,
    };

    if (ioctl(isp_fd, VIDIOC_G_EXT_CTRLS, &controls) != 0) {
        ESP_LOGE(TAG, "reading ISP AWB settings failed: errno=%d", errno);
        return false;
    }

    awb.enable = enable;
    if (ioctl(isp_fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
        ESP_LOGE(TAG, "setting ISP AWB statistics %s failed: errno=%d",
                 enable ? "enabled" : "disabled", errno);
        return false;
    }
    return true;
}

static bool apply_fixed_controls(int camera_fd, int isp_fd)
{
    struct v4l2_ext_control sensor_controls[] = {
        { .id = V4L2_CID_EXPOSURE, .value = FIXED_EXPOSURE_LINES },
        { .id = V4L2_CID_GAIN, .value = FIXED_GAIN_INDEX },
    };
    struct v4l2_ext_controls controls = {
        .ctrl_class = V4L2_CTRL_CLASS_USER,
        .count = sizeof(sensor_controls) / sizeof(sensor_controls[0]),
        .controls = sensor_controls,
    };
    if (ioctl(camera_fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
        ESP_LOGE(TAG, "setting fixed exposure/gain failed: errno=%d", errno);
        return false;
    }

    esp_video_isp_wb_t wb = {
        .enable = true,
        .red_gain = FIXED_RED_GAIN,
        .blue_gain = FIXED_BLUE_GAIN,
    };
    struct v4l2_ext_control wb_control = {
        .id = V4L2_CID_USER_ESP_ISP_WB,
        .p_u8 = (uint8_t *)&wb,
        .size = sizeof(wb),
    };
    controls = (struct v4l2_ext_controls) {
        .ctrl_class = V4L2_CTRL_CLASS_USER,
        .count = 1,
        .controls = &wb_control,
    };
    if (ioctl(isp_fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
        ESP_LOGE(TAG, "setting fixed ISP white-balance gains failed: errno=%d", errno);
        return false;
    }

    ESP_LOGI(TAG, "fixed settings: exposure=%d lines, gain index=%d, "
                  "red gain=%.3f, blue gain=%.3f",
             FIXED_EXPOSURE_LINES, FIXED_GAIN_INDEX, FIXED_RED_GAIN, FIXED_BLUE_GAIN);
    return true;
}

static bool configure_capture_automation(capture_mode_t mode, int isp_fd)
{
    bool automatic = mode == CAPTURE_MODE_FULL_RESOLUTION;
    esp_video_isp_pipeline_agc_status_t agc_status = automatic
            ? ESP_VIDEO_ISP_PIPELINE_AGC_ENABLE
            : ESP_VIDEO_ISP_PIPELINE_AGC_DISABLE;
    esp_err_t ret = esp_video_isp_pipeline_set_agc_status(agc_status);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "setting ISP auto exposure status failed: %s", esp_err_to_name(ret));
        return false;
    }
    if (!set_isp_awb_statistics(isp_fd, automatic)) {
        return false;
    }

    if (automatic) {
        ESP_LOGI(TAG, "automatic exposure, gain, and white balance enabled");
        return true;
    }
    ESP_LOGI(TAG, "automatic exposure and white balance disabled for fixed mosaic settings");
    return true;
}

/*
 * Mean luma of the frame, on a 0-255 scale, from the RGB888 buffer.
 *
 * Rec.601 weights on the expanded channels. Subsampled to a few thousand pixels
 * because this runs once per frame during warm-up and only needs to be
 * consistent enough to diagnose the capture.
 */
static uint32_t frame_luma(const uint8_t *rgb888, uint32_t w, uint32_t h)
{
    uint32_t n = w * h;
    uint32_t step = n > 4096 ? n / 4096 : 1;
    uint64_t sum = 0;
    uint32_t cnt = 0;

    for (uint32_t i = 0; i < n; i += step) {
        const uint8_t *p = &rgb888[i * 3];
        uint32_t r = p[0];
        uint32_t g = p[1];
        uint32_t b = p[2];
        sum += (r * 299 + g * 587 + b * 114) / 1000;
        cnt++;
    }

    return cnt ? (uint32_t)(sum / cnt) : 0;
}

typedef struct {
    int fd;
    int isp_fd;
    int type;
    uint32_t width;
    uint32_t height;
    uint8_t *buffer[BUFFER_COUNT];
    uint32_t buffer_len[BUFFER_COUNT];
    bool video_initialized;
    bool buffers_requested;
    bool streaming;
} camera_session_t;

static void camera_session_deinit(camera_session_t *camera)
{
    if (camera->streaming) {
        ioctl(camera->fd, VIDIOC_STREAMOFF, &camera->type);
        camera->streaming = false;
    }
    for (int i = 0; i < BUFFER_COUNT; i++) {
        if (camera->buffer[i] != NULL) {
            munmap(camera->buffer[i], camera->buffer_len[i]);
            camera->buffer[i] = NULL;
        }
    }
    if (camera->buffers_requested) {
        struct v4l2_requestbuffers req = {
            .count = 0,
            .type = camera->type,
            .memory = V4L2_MEMORY_MMAP,
        };
        if (ioctl(camera->fd, VIDIOC_REQBUFS, &req) != 0) {
            ESP_LOGE(TAG, "releasing capture buffers failed: errno=%d", errno);
        }
        camera->buffers_requested = false;
    }
    if (camera->isp_fd >= 0) {
        close(camera->isp_fd);
        camera->isp_fd = -1;
    }
    if (camera->fd >= 0) {
        close(camera->fd);
        camera->fd = -1;
    }
    if (camera->video_initialized) {
        esp_video_deinit();
        camera->video_initialized = false;
    }
#if IMAGE_OUT_SD
    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card);
    if (s_pwr_handle) {
        sd_pwr_ctrl_del_on_chip_ldo(s_pwr_handle);
        s_pwr_handle = NULL;
    }
#endif
}

static bool camera_session_init(camera_session_t *camera, capture_mode_t mode)
{
    *camera = (camera_session_t) {
        .fd = -1,
        .isp_fd = -1,
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
    };

#if IMAGE_OUT_SD
    if (sd_mount() != ESP_OK) {
        ESP_LOGE(TAG, "SD setup failed");
        return false;
    }
#endif
    if (esp_video_init(&cam_config) != ESP_OK) {
        ESP_LOGE(TAG, "esp_video_init failed");
        goto fail;
    }
    camera->video_initialized = true;

    camera->fd = open(CAM_DEV_PATH, O_RDONLY);
    if (camera->fd < 0) {
        ESP_LOGE(TAG, "open %s failed", CAM_DEV_PATH);
        goto fail;
    }
    if (mode == CAPTURE_MODE_FULL_RESOLUTION
            && !set_sensor_resolution(camera->fd, 1920, 1080)) {
        goto fail;
    }
    camera->isp_fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
    if (camera->isp_fd < 0) {
        ESP_LOGE(TAG, "open %s failed: errno=%d", ESP_VIDEO_ISP1_DEVICE_NAME, errno);
        goto fail;
    }
    struct timeval dqbuf_timeout = { .tv_sec = FRAME_WAIT_MS / 1000 };
    if (ioctl(camera->fd, VIDIOC_S_DQBUF_TIMEOUT, &dqbuf_timeout) != 0) {
        ESP_LOGE(TAG, "setting frame wait timeout failed: errno=%d", errno);
        goto fail;
    }

    /*
     * Flip the sensor before format negotiation so esp_video latches the
     * matching Bayer phase in the ISP.
     */
    if (FLIP_H || FLIP_V) {
        struct v4l2_ext_control c = { .id = V4L2_CID_HFLIP, .value = FLIP_H };
        struct v4l2_ext_controls cs = {
            .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c,
        };
        bool ok = ioctl(camera->fd, VIDIOC_S_EXT_CTRLS, &cs) == 0;
        c.id = V4L2_CID_VFLIP;
        c.value = FLIP_V;
        ok = (ioctl(camera->fd, VIDIOC_S_EXT_CTRLS, &cs) == 0) && ok;

        esp_cam_sensor_format_t cur = {0};
        if (ok && ioctl(camera->fd, VIDIOC_G_SENSOR_FMT, &cur) == 0) {
            ok = ioctl(camera->fd, VIDIOC_S_SENSOR_FMT, &cur) == 0;
        } else {
            ok = false;
        }
        ESP_LOGI(TAG, "flip: hmirror=%d vflip=%d%s", FLIP_H, FLIP_V,
                 ok ? "" : " (FAILED)");
    } else {
        ESP_LOGI(TAG, "flip: hmirror=0 vflip=0");
    }

    struct v4l2_format fmt = { .type = camera->type };
    if (ioctl(camera->fd, VIDIOC_G_FMT, &fmt) != 0) {
        ESP_LOGE(TAG, "reading camera format failed: errno=%d", errno);
        goto fail;
    }

    // Request RGB888
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB24;

    if (ioctl(camera->fd, VIDIOC_S_FMT, &fmt) != 0) {
        ESP_LOGE(TAG, "Failed to set RGB888 format");
        goto fail;
    }

    // Read back negotiated format
    if (ioctl(camera->fd, VIDIOC_G_FMT, &fmt) != 0) {
        ESP_LOGE(TAG, "Failed to read negotiated format");
        goto fail;
    }

    camera->width = fmt.fmt.pix.width;
    camera->height = fmt.fmt.pix.height;
    uint32_t fourcc = fmt.fmt.pix.pixelformat;
    ESP_LOGI(TAG, "format %" PRIu32 "x%" PRIu32 " fourcc=%c%c%c%c (0x%08" PRIx32 ")",
             camera->width, camera->height, (char)(fourcc & 0xff),
             (char)((fourcc >> 8) & 0xff), (char)((fourcc >> 16) & 0xff),
             (char)((fourcc >> 24) & 0xff), fourcc);
    if (fourcc != V4L2_PIX_FMT_RGB24) {
        ESP_LOGE(TAG, "RGB888 not supported by negotiated pipeline");
    }

    struct v4l2_requestbuffers req = {
        .count = BUFFER_COUNT,
        .type = camera->type,
        .memory = V4L2_MEMORY_MMAP,
    };
    if (ioctl(camera->fd, VIDIOC_REQBUFS, &req) != 0) {
        ESP_LOGE(TAG, "requesting capture buffers failed: errno=%d", errno);
        goto fail;
    }
    camera->buffers_requested = true;
    for (int i = 0; i < BUFFER_COUNT; i++) {
        struct v4l2_buffer b = {
            .type = camera->type,
            .memory = V4L2_MEMORY_MMAP,
            .index = i,
        };
        if (ioctl(camera->fd, VIDIOC_QUERYBUF, &b) != 0) {
            ESP_LOGE(TAG, "querying capture buffer %d failed: errno=%d", i, errno);
            goto fail;
        }
        camera->buffer[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE,
                                 MAP_SHARED, camera->fd, b.m.offset);
        if (camera->buffer[i] == NULL) {
            ESP_LOGE(TAG, "mapping capture buffer %d failed", i);
            goto fail;
        }
        camera->buffer_len[i] = b.length;
        if (ioctl(camera->fd, VIDIOC_QBUF, &b) != 0) {
            ESP_LOGE(TAG, "queueing capture buffer %d failed: errno=%d", i, errno);
            goto fail;
        }
    }

     if (!focus_set(camera->fd, FOCUS_POS)) {
        ESP_LOGE(TAG, "failed to set focus code %d - is the DW9807 detected?", FOCUS_POS);
        goto fail;
    }

    if (ioctl(camera->fd, VIDIOC_STREAMON, &camera->type) != 0) {
        ESP_LOGE(TAG, "starting camera stream failed: errno=%d", errno);
        goto fail;
    }
    camera->streaming = true;
    if (!configure_capture_automation(mode, camera->isp_fd)) {
        goto fail;
    }
    if (mode == CAPTURE_MODE_WINDOW
            && !apply_fixed_controls(camera->fd, camera->isp_fd)) {
        goto fail;
    }

#if CONFIG_ESP_VIDEO_DISABLE_ISP_ERROR_INTERRUPT
    isp_ll_enable_intr(ISP_LL_GET_HW(0), ISP_LL_EVENT_ERROR_MASK, false);
    ESP_LOGW(TAG, "ISP error IRQs masked; FIFO overflow still indicates a capture-path problem");
#endif
    return true;

fail:
    camera_session_deinit(camera);
    return false;
}

static bool capture_window(camera_session_t *camera, capture_mode_t mode, int window_num)
{
    const int captured_window = window_num;
    bool capture_succeeded = false;
    bool keeper_requeued = false;
    bool keeper_dequeued = false;
    struct v4l2_buffer buf = {0};
    int fd = camera->fd;
    if (mode == CAPTURE_MODE_WINDOW) {
        ESP_LOGI(TAG, "using sensor window %d", window_num);
    } else {
        ESP_LOGI(TAG, "capturing full sensor frame at 1920x1080");
    }

    const uint32_t w = camera->width;
    const uint32_t h = camera->height;

    ESP_LOGI(TAG, "   t (ms) | luma | exp | gain_idx | RED_GAIN | BLUE_GAIN");
    uint32_t t_start = esp_log_timestamp();
    uint32_t luma_prev = UINT32_MAX;
    int exp_prev = -2, gain_prev = -2;   /* -1 is "no such control", so start outside it */
    uint32_t frames_seen = 0;

    if (mode == CAPTURE_MODE_WINDOW) {
        /*
        * Recycle frames during ISP warm-up, then keep the last one. Exposure,
        * gain, and white balance are fixed and independent of the selected crop.
        */
        buf = (struct v4l2_buffer){ .type = camera->type, .memory = V4L2_MEMORY_MMAP };
        if (ioctl(fd, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "DQBUF failed or timed out after %" PRIu32 " frame(s): errno=%d",
                    frames_seen, errno);
            goto capture_done;
        }

        if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "requeueing frame buffer %u failed: errno=%d", buf.index, errno);
            goto capture_done;
        }

        if (ioctl(fd, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "DQBUF failed or timed out after %" PRIu32 " frame(s): errno=%d",
                    frames_seen, errno);
            goto capture_done;
        }
    } else {
        const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        struct v4l2_query_ext_ctrl q = { .id = V4L2_CID_EXPOSURE };
        if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &q) == 0) {
            ESP_LOGI(TAG, "AE headroom: exposure %lld..%lld lines",
                     (long long)q.minimum, (long long)q.maximum);
        }
        struct v4l2_querymenu qm = { .id = V4L2_CID_GAIN };
        int n = 0;
        long long top = 0;
        for (qm.index = 0; ioctl(fd, VIDIOC_QUERYMENU, &qm) == 0; qm.index++) {
            top = qm.value;
            n++;
        }
        if (n) {
            ESP_LOGI(TAG, "AE headroom: gain menu 0..%d, max %lld milli", n - 1, top);
        }

        uint32_t t_end = t_start + AIM_MS;
        uint32_t luma_first = 0, luma_last = 0;
        bool first = true;
        do {
            buf = (struct v4l2_buffer){ .type = type, .memory = V4L2_MEMORY_MMAP };
            if (ioctl(fd, VIDIOC_DQBUF, &buf) != 0)
                ESP_LOGE(TAG, "DQBUF failed");

            uint32_t luma = frame_luma(camera->buffer[buf.index], w, h);;
            luma_last = luma;
            if (first) { luma_first = luma; first = false; }
            /*
            * Print on any movement, in luma OR in what AE is asking the sensor
            * for. Luma alone is ambiguous: a flat column can mean AE converged,
            * or that it is still pushing and the scene will not respond.
            */
            int exp = ctrl_get(fd, V4L2_CID_EXPOSURE);
            int gidx = ctrl_get(fd, V4L2_CID_GAIN);
            float red_gain, blue_gain;
            uint32_t elapsed = esp_log_timestamp() - t_start;
            if (isp_wb_gains_get(camera->isp_fd, &red_gain, &blue_gain)) {
                ESP_LOGI(TAG, "   %6" PRIu32 " | %4" PRIu32 " | %4d | %d | %8.3f | %9.3f",
                         elapsed, luma, exp, gidx, red_gain, blue_gain);
            } else {
                ESP_LOGW(TAG, "reading ISP red/blue gains failed");
                ESP_LOGI(TAG, "   %6" PRIu32 " | %4" PRIu32 " | %4d | %d | unavailable",
                         elapsed, luma, exp, gidx);
            }
            luma_prev = luma;
            exp_prev = exp;
            gain_prev = gidx;

            if (esp_log_timestamp() < t_end) {
                ioctl(fd, VIDIOC_QBUF, &buf);            /* discard, keep streaming */
            }
        } while (esp_log_timestamp() < t_end);
    }

#if TEST_PATTERN
    ESP_LOGI(TAG, "enabling sensor test pattern");
    {
        struct v4l2_ext_control c = { .id = V4L2_CID_TEST_PATTERN, .value = 1};
        struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_IMAGE_PROC, .count = 1, .controls = &c };
        if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) != 0) {
            ESP_LOGW(TAG, "test pattern not accepted - capturing the live scene instead");
        } else {
            ESP_LOGW(TAG, "SENSOR TEST PATTERN TYPE1 ON - output is not a photo");
        }
    }
#else
    if (mode == CAPTURE_MODE_WINDOW) {
        ESP_LOGI(TAG, "selecting window %d", window_num);
        // prepare for the next window
        window_num++;
        if(window_num == 56)
            window_num = 0;

        struct v4l2_ext_control c = { .id = V4L2_CID_TEST_PATTERN, .value = 2 + window_num};
        struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_IMAGE_PROC, .count = 1, .controls = &c };
        if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) != 0) {
            ESP_LOGE(TAG, "selecting window %d failed: errno=%d", window_num, errno);
            ESP_LOGW(TAG, "==== done — window selection failed ====");
            return false;
        } else {
            ESP_LOGI(TAG, "selected sensor window %d", window_num);
        }
    }
#endif


    ESP_LOGI(TAG, "captured frame: bytesused=%" PRIu32 " (expected %" PRIu32 ")",
             buf.bytesused, w * h * 3);
    {
        const uint8_t *frame = stage_frame(fd, &buf, w, h, camera->buffer,
                                           &keeper_requeued);
#if HISTOGRAMS
        if (mode == CAPTURE_MODE_WINDOW) {
            hist_process_frame(frame, w, h, captured_window);
        }
#endif
#if IMAGE_OUT_SERIAL
        const char *name = mode == CAPTURE_MODE_FULL_RESOLUTION
                           ? "ov64a40_1920x1080" FLIP_SUFFIX
                           : "ov64a40" FLIP_SUFFIX;
        esp_err_t send_ret = serial_send_jpeg(name, frame, w, h);
        if (send_ret != ESP_OK) {
            ESP_LOGE(TAG, "serial image transfer failed: %s", esp_err_to_name(send_ret));
            goto capture_done;
        }
#endif
#if IMAGE_OUT_SD
        esp_err_t save_ret = save_bmp565(OUT_PATH, frame, w, h);
        if (save_ret != ESP_OK) {
            ESP_LOGE(TAG, "saving BMP failed: %s", esp_err_to_name(save_ret));
            goto capture_done;
        }
#else
        (void)frame;
#endif
        capture_succeeded = true;
    }

capture_done:
    if (keeper_dequeued && !keeper_requeued
            && ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
        ESP_LOGE(TAG, "requeueing keeper frame buffer %u failed: errno=%d",
                 buf.index, errno);
        capture_succeeded = false;
    }
    if (capture_succeeded) {
#if IMAGE_OUT_SD
        ESP_LOGI(TAG, "==== done — remove the SD card and open ov64a40.bmp on your PC ====");
#else
        ESP_LOGI(TAG, "==== done — frame sent over serial, no card needed ====");
#endif
    } else {
        ESP_LOGW(TAG, "==== done — capture ended without a saved or transmitted frame ====");
    }
    return capture_succeeded;
}

void app_main(void)
{
    ESP_LOGI(TAG, "OV64A40 snapshot");
    capture_mode_t mode;
    if (!read_capture_mode(&mode)) {
        ESP_LOGE(TAG, "capture mode selection failed");
        return;
    }

    camera_session_t camera;
    if (!camera_session_init(&camera, mode)) {
        ESP_LOGE(TAG, "camera session initialization failed");
        return;
    }
    if (mode == CAPTURE_MODE_FULL_RESOLUTION) {
        capture_window(&camera, mode, 0);
        camera_session_deinit(&camera);
        return;
    }
#if HISTOGRAMS
    else{ // if mode == CAPTURE_MODE_WINDOW
        if (!masks_load()) {
            ESP_LOGE(TAG, "masks not loaded");
        }
    }
#endif

    for (;;) {
        int window_num;
        if (!read_window_num(&window_num)) {
            ESP_LOGI(TAG, "==== done — invalid window number ====");
            continue;
        }
        capture_window(&camera, mode, window_num);
    }
}
