/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2013-2016 Nuand LLC
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#ifndef PATH_MAX
#define PATH_MAX MAX_PATH
#endif
#endif

#include <libbladeRF.h>

#include "log.h"
#include "rel_assert.h"
#define LOGGER_ID_STRING
#include "logger_entry.h"
#include "logger_id.h"

#include "backend/backend.h"
#include "backend/usb/usb.h"
#include "board/board.h"
#include "channel_policy.h"
#include "nios_pkt_retune2.h"
#include "range.h"
#include "board/bladerf2/rx_sweep_policy.h"

static int invalidate_rx_data_before_reconfigure(struct bladerf *dev,
                                                bladerf_channel ch,
                                                uint32_t reason);
static int invalidate_tx_data_before_reconfigure(struct bladerf *dev);
static void rx_reconfigure_complete(struct bladerf *dev,
                                   bladerf_channel ch);

static bool valid_public_channel(bladerf_channel ch)
{
    return bladerf_public_channel_valid(ch);
}

static bool valid_gain_mode(bladerf_gain_mode mode)
{
    switch (mode) {
        case BLADERF_GAIN_DEFAULT:
        case BLADERF_GAIN_MGC:
        case BLADERF_GAIN_FASTATTACK_AGC:
        case BLADERF_GAIN_SLOWATTACK_AGC:
        case BLADERF_GAIN_HYBRID_AGC:
            return true;
        default:
            return false;
    }
}

static bool valid_correction(bladerf_correction corr)
{
    switch (corr) {
        case BLADERF_CORR_DCOFF_I:
        case BLADERF_CORR_DCOFF_Q:
        case BLADERF_CORR_PHASE:
        case BLADERF_CORR_GAIN:
            return true;
        default:
            return false;
    }
}

static bool valid_correction_value(bladerf_correction corr,
                                   bladerf_correction_value value)
{
    switch (corr) {
        case BLADERF_CORR_DCOFF_I:
        case BLADERF_CORR_DCOFF_Q:
            return value >= -2048 && value <= 2048;
        case BLADERF_CORR_PHASE:
        case BLADERF_CORR_GAIN:
            return value >= -4096 && value <= 4096;
        default:
            return false;
    }
}
#include "conversions.h"
#include "driver/fx3_fw.h"
#include "device_calibration.h"
#include "streaming/async.h"
#include "version.h"

#include "expansion/xb100.h"
#include "expansion/xb200.h"
#include "expansion/xb300.h"

#include "devinfo.h"
#include "helpers/configfile.h"
#include "helpers/file.h"
#include "helpers/have_cap.h"
#include "helpers/interleave.h"

#define CHECK_NULL(...) do { \
    const void* _args[] = { __VA_ARGS__, NULL }; \
    for (size_t _i = 0; _i < ARRAY_SIZE(_args) - 1; ++_i) { \
        if (_args[_i] == NULL) { \
            log_error("%s:%d: Argument %zu is a NULL pointer\n", __FILE__, __LINE__, _i + 1); \
            return BLADERF_ERR_INVAL; \
        } \
    } \
} while (0)

#define CHECK_STATUS(fn)                                \
    do {                                                \
        status = fn;                                    \
        if (status != 0) {                              \
            log_error("%s: %s %s\n", __FUNCTION__, #fn, \
                      bladerf_strerror(status));        \
            goto error;                                 \
        }                                               \
    } while (0)


/******************************************************************************/
/* Private Function Declarations */
/******************************************************************************/

/**
 * Sets up the register configuration for oversample feature.
 *
 * @param       dev         Device handle
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
static int bladerf_set_oversample_register_config_locked(
    struct bladerf *dev);

/******************************************************************************/
/* Open / Close */
/******************************************************************************/

/* dev path becomes device specifier string (osmosdr-like) */
int bladerf_open(struct bladerf **dev, const char *dev_id)
{
    struct bladerf_devinfo devinfo;
    int status;

    *dev = NULL;

    /* Populate dev-info from string */
    status = str2devinfo(dev_id, &devinfo);
    if (!status) {
        status = bladerf_open_with_devinfo(dev, &devinfo);
    }

    return status;
}

int bladerf_open_with_devinfo(struct bladerf **opened_device,
                              struct bladerf_devinfo *devinfo)
{
    struct bladerf *dev;
    struct bladerf_devinfo any_device;
    unsigned int i;
    int status;

    if (devinfo == NULL) {
        bladerf_init_devinfo(&any_device);
        devinfo = &any_device;
    }

    *opened_device = NULL;

    dev = calloc(1, sizeof(struct bladerf));
    if (dev == NULL) {
        return BLADERF_ERR_MEM;
    }

    /* Open backend */
    status = backend_open(dev, devinfo);
    if (status != 0) {
        free(dev);
        return status;
    }

    /* Find matching board */
    for (i = 0; i < bladerf_boards_len; i++) {
        if (bladerf_boards[i]->matches(dev)) {
            dev->board = bladerf_boards[i];
            break;
        }
    }
    /* If no matching board was found */
    if (i == bladerf_boards_len) {
        dev->backend->close(dev);
        free(dev);
        return BLADERF_ERR_NODEV;
    }

    status = MUTEX_INIT(&dev->lock);
    if (status != THREAD_SUCCESS) {
        dev->backend->close(dev);
        free(dev);
        return BLADERF_ERR_UNEXPECTED;
    }

    /* Open board */
    status = dev->board->open(dev, devinfo);

    if (status < 0) {
        bladerf_close(dev);
        return status;
    }

    /* Load configuration file */
    status = config_load_options_file(dev);

    if (status < 0) {
        bladerf_close(dev);
        return status;
    }

    *opened_device = dev;

    return 0;
}

int bladerf_get_devinfo(struct bladerf *dev, struct bladerf_devinfo *info)
{
    if (dev) {
        MUTEX_LOCK(&dev->lock);
        memcpy(info, &dev->ident, sizeof(struct bladerf_devinfo));
        MUTEX_UNLOCK(&dev->lock);
        return 0;
    } else {
        return BLADERF_ERR_INVAL;
    }
}

int bladerf_get_backendinfo(struct bladerf *dev, struct bladerf_backendinfo *info)
{
    if (dev) {
        MUTEX_LOCK(&dev->lock);
        info->lock_count = 1;
        info->lock = &dev->lock;

        info->handle_count = 1;
        dev->backend->get_handle(dev, &info->handle);
        MUTEX_UNLOCK(&dev->lock);
        return 0;
    } else {
        return BLADERF_ERR_INVAL;
    }
}

void bladerf_close(struct bladerf *dev)
{
    if (dev) {
        log_debug("bladerf_close: board close begin\n");
        if (dev->board->pre_close) {
            dev->board->pre_close(dev);
        }
        MUTEX_LOCK(&dev->lock);

        dev->board->close(dev);
        log_debug("bladerf_close: board close complete\n");

        if (dev->backend) {
            log_debug("bladerf_close: backend close begin\n");
            dev->backend->close(dev);
            log_debug("bladerf_close: backend close complete\n");
        }

        /** Free gain table entries */
        for (int i = 0; i < NUM_GAIN_CAL_TBLS; i++) {
            gain_cal_tbl_free(&dev->gain_tbls[i]);
        }

        MUTEX_UNLOCK(&dev->lock);

        free(dev);
    }
}

/******************************************************************************/
/* FX3 Firmware (common to bladerf1 and bladerf2) */
/******************************************************************************/

int bladerf_jump_to_bootloader(struct bladerf *dev)
{
    int status;

    if (!dev->backend->jump_to_bootloader) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_BOOTLOADER);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);

    status = dev->board->tx_device_shutdown_begin != NULL
                 ? dev->board->tx_device_shutdown_begin(dev) : 0;
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->backend->jump_to_bootloader(dev);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));

    return status;
}

int bladerf_get_bootloader_list(struct bladerf_devinfo **devices)
{
    return probe(BACKEND_PROBE_FX3_BOOTLOADER, devices);
}

int bladerf_load_fw_from_bootloader(const char *device_identifier,
                                    bladerf_backend backend,
                                    uint8_t bus,
                                    uint8_t addr,
                                    const char *file)
{
    int status;
    uint8_t *buf;
    size_t buf_len;
    struct fx3_firmware *fw = NULL;
    struct bladerf_devinfo devinfo;

    if (device_identifier == NULL) {
        bladerf_init_devinfo(&devinfo);
        devinfo.backend  = backend;
        devinfo.usb_bus  = bus;
        devinfo.usb_addr = addr;
    } else {
        status = str2devinfo(device_identifier, &devinfo);
        if (status != 0) {
            return status;
        }
    }

    status = file_read_buffer(file, &buf, &buf_len);
    if (status != 0) {
        return status;
    }

    status = fx3_fw_parse(&fw, buf, buf_len);
    free(buf);
    if (status != 0) {
        return status;
    }

    assert(fw != NULL);

    status = backend_load_fw_from_bootloader(devinfo.backend, devinfo.usb_bus,
                                             devinfo.usb_addr, fw);

    fx3_fw_free(fw);

    return status;
}

int bladerf_get_fw_log(struct bladerf *dev, const char *filename)
{
    int status;
    FILE *f = NULL;
    logger_entry e;

    MUTEX_LOCK(&dev->lock);

    if (!have_cap(dev->board->get_capabilities(dev),
                  BLADERF_CAP_READ_FW_LOG_ENTRY)) {
        struct bladerf_version fw_version;

        if (dev->board->get_fw_version(dev, &fw_version) == 0) {
            log_debug("FX3 FW v%s does not support log retrieval.\n",
                      fw_version.describe);
        }

        status = BLADERF_ERR_UNSUPPORTED;
        goto error;
    }

    if (filename != NULL) {
        f = fopen(filename, "w");
        if (f == NULL) {
            switch (errno) {
                case ENOENT:
                    status = BLADERF_ERR_NO_FILE;
                    break;
                case EACCES:
                    status = BLADERF_ERR_PERMISSION;
                    break;
                default:
                    status = BLADERF_ERR_IO;
                    break;
            }
            goto error;
        }
    } else {
        f = stdout;
    }

    do {
        status = dev->backend->read_fw_log(dev, &e);
        if (status != 0) {
            log_debug("Failed to read FW log: %s\n", bladerf_strerror(status));
            goto error;
        }

        if (e == LOG_ERR) {
            fprintf(f, "<Unexpected error>,,\n");
        } else if (e != LOG_EOF) {
            uint8_t file_id;
            uint16_t line;
            uint16_t data;
            const char *src_file;

            logger_entry_unpack(e, &file_id, &line, &data);
            src_file = logger_id_string(file_id);

            fprintf(f, "%s, %u, 0x%04x\n", src_file, line, data);
        }
    } while (e != LOG_EOF && e != LOG_ERR);

error:
    MUTEX_UNLOCK(&dev->lock);

    if (f != NULL && f != stdout) {
        fclose(f);
    }

    return status;
}

/******************************************************************************/
/* Properties */
/******************************************************************************/

bladerf_dev_speed bladerf_device_speed(struct bladerf *dev)
{
    bladerf_dev_speed speed;
    MUTEX_LOCK(&dev->lock);

    speed = dev->board->device_speed(dev);

    MUTEX_UNLOCK(&dev->lock);
    return speed;
}

int bladerf_get_serial(struct bladerf *dev, char *serial)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    /** TODO: add deprecation warning */

    status = dev->board->get_serial(dev, serial);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_serial_struct(struct bladerf *dev,
                              struct bladerf_serial *serial)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    char serialstr[sizeof(serial->serial)];

    status = dev->board->get_serial(dev, serialstr);

    if (status >= 0) {
        strncpy(serial->serial, serialstr, sizeof(serial->serial));
        serial->serial[sizeof(serial->serial)-1] = '\0';
    }

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_fpga_size(struct bladerf *dev, bladerf_fpga_size *size)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_fpga_size(dev, size);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_fpga_bytes(struct bladerf *dev, size_t *size)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_fpga_bytes(dev, size);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_flash_size(struct bladerf *dev, uint32_t *size, bool *is_guess)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_flash_size(dev, size, is_guess);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_is_fpga_configured(struct bladerf *dev)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->is_fpga_configured(dev);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_fpga_source(struct bladerf *dev, bladerf_fpga_source *source)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_fpga_source(dev, source);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

const char *bladerf_get_board_name(struct bladerf *dev)
{
    return dev->board->name;
}

size_t bladerf_get_channel_count(struct bladerf *dev, bladerf_direction dir)
{
    return dev->board->get_channel_count(dev, dir);
}

/******************************************************************************/
/* Versions */
/******************************************************************************/

int bladerf_fpga_version(struct bladerf *dev, struct bladerf_version *version)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_fpga_version(dev, version);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_fw_version(struct bladerf *dev, struct bladerf_version *version)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_fw_version(dev, version);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

void bladerf_version(struct bladerf_version *version)
{
/* Sanity checks for version reporting mismatches */
#ifndef LIBBLADERF_API_VERSION
#error LIBBLADERF_API_VERSION is missing
#endif
#if LIBBLADERF_VERSION_MAJOR != ((LIBBLADERF_API_VERSION >> 24) & 0xff)
#error LIBBLADERF_API_VERSION: Major version mismatch
#endif
#if LIBBLADERF_VERSION_MINOR != ((LIBBLADERF_API_VERSION >> 16) & 0xff)
#error LIBBLADERF_API_VERSION: Minor version mismatch
#endif
#if LIBBLADERF_VERSION_PATCH != ((LIBBLADERF_API_VERSION >> 8) & 0xff)
#error LIBBLADERF_API_VERSION: Patch version mismatch
#endif
    version->major    = LIBBLADERF_VERSION_MAJOR;
    version->minor    = LIBBLADERF_VERSION_MINOR;
    version->patch    = LIBBLADERF_VERSION_PATCH;
    version->describe = LIBBLADERF_VERSION;
}

/******************************************************************************/
/* Enable/disable */
/******************************************************************************/

/* A TX enable starts a new link epoch, but it does not settle the TX frequency
 * certificate left by configuration done while TX was disabled: a
 * configuration fence (bladerf_sync_config(), sample rate, bandwidth) marks
 * the last retune completion faulted, and a tune made with TX off has no gate
 * cycle for the monitor to COMPLETE/RESUME. Either state fails every
 * bladerf_sync_tx() of the new epoch closed. Repeat the current frequency
 * through the same begin/tune/complete transaction bladerf_set_frequency()
 * uses, now that the gate can run. A refused reservation (pending scheduled
 * retunes, blocked recovery, gate abort) leaves the stream fail-closed. */
static void tx_revalidate_frequency_after_enable(struct bladerf *dev,
                                                 bladerf_channel ch)
{
    bladerf_frequency frequency = 0;
    int status;

    if (dev->board->tx_frequency_reconfigure_begin == NULL ||
        dev->board->tx_frequency_reconfigure_complete == NULL) {
        return;
    }

    MUTEX_LOCK(&dev->lock);
    status = dev->board->get_frequency(dev, ch, &frequency);
    MUTEX_UNLOCK(&dev->lock);
    if (status != 0 ||
        dev->board->tx_frequency_reconfigure_begin(dev, ch, frequency) != 0) {
        return;
    }

    MUTEX_LOCK(&dev->lock);
    status = bladerf_set_frequency_locked(dev, ch, frequency);
    MUTEX_UNLOCK(&dev->lock);
    dev->board->tx_frequency_reconfigure_complete(dev, ch, frequency, status);
    /* The gate release takes up to two monitor polls. Return with TX ready,
     * so a caller that schedules a timestamped burst right after the enable
     * does not spend its lead time inside the first bladerf_sync_tx(). A lost
     * or late certificate is reported by that call, as before. */
    if (status == 0 && dev->board->tx_wait_for_validity != NULL) {
        (void)dev->board->tx_wait_for_validity(dev);
    }
}

int bladerf_enable_module(struct bladerf *dev, bladerf_channel ch, bool enable)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }

    const bool starts_shared_rf_link_epoch =
        BLADERF_CHANNEL_IS_TX(ch) && enable;
    int status;
    if (starts_shared_rf_link_epoch &&
        dev->board->invalidate_rx_data != NULL) {
        status = dev->board->invalidate_rx_data(
            dev, ch, BLADERF_RF_INVALIDATE_MODULE);
    } else {
        status = invalidate_rx_data_before_reconfigure(
            dev, ch, BLADERF_RF_INVALIDATE_MODULE);
    }
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->enable_module(dev, ch, enable);

    MUTEX_UNLOCK(&dev->lock);
    if (starts_shared_rf_link_epoch &&
        dev->board->rx_reconfigure_complete != NULL) {
        dev->board->rx_reconfigure_complete(dev, ch);
    } else {
        rx_reconfigure_complete(dev, ch);
    }
    if (status == 0 && starts_shared_rf_link_epoch) {
        tx_revalidate_frequency_after_enable(dev, ch);
    }
    return status;
}

/******************************************************************************/
/* Gain */
/******************************************************************************/

static bool valid_gain_cal_channel(bladerf_channel ch)
{
    return valid_public_channel(ch);
}

/* Apply a gain target while dev->lock is held. Keeping this operation
 * separate lets compound gain-calibration changes reserve/fence RX once and
 * update the policy bit and physical gain as one serialized transaction. */
static int set_gain_locked(struct bladerf *dev, bladerf_channel ch, int gain,
                           bool clamp_corrected_gain,
                           bool *gain_applied_out)
{
    int status;
    bladerf_gain_mode gain_mode  = BLADERF_GAIN_MGC;
    bladerf_gain_mode restore_to = BLADERF_GAIN_MGC;
    bool restore_gain_mode       = false;
    bool restore_gain_mode_attempted = false;
    bool gain_applied            = false;
    bladerf_frequency freq;
    bladerf_gain old_gain_target;
    bladerf_gain assigned_gain = gain;
    old_gain_target = dev->gain_tbls[ch].gain_target;

    /* The RFIC only accepts a manual gain value while it is in MGC: the
     * AD936x driver rejects the write outright otherwise. Borrow MGC for the
     * duration of the write and hand the channel back in the mode the caller
     * chose, rather than silently leaving AGC switched off behind them.
     */
    if (BLADERF_CHANNEL_IS_TX(ch) == false) {
        status = dev->board->get_gain_mode(dev, ch, &gain_mode);
        if (status != 0) {
            log_error("Failed to get gain mode\n");
            goto error;
        }

        if (gain_mode != BLADERF_GAIN_MGC) {
            /* The mode write can fail after reaching the RFIC. Arrange the
             * rollback before issuing it so every exit restores the mode
             * whose state was observed above. */
            restore_to = gain_mode;
            restore_gain_mode = true;
            status = dev->board->set_gain_mode(dev, ch, BLADERF_GAIN_MGC);
            if (status != 0) {
                log_error("Failed to set gain mode\n");
                goto error;
            }
        }
    }

    dev->gain_tbls[ch].gain_target = gain;

    if (dev->gain_tbls[ch].enabled == true) {
        status = dev->board->get_frequency(dev, ch, &freq);
        if (status != 0) {
            log_error("Failed to get frequency for gain correction\n");
            goto error;
        }

        status = get_gain_correction(dev, freq, ch, &assigned_gain);
        if (status != 0) {
            log_error("Failed to calculate gain correction\n");
            goto error;
        }

        if (clamp_corrected_gain) {
            const struct bladerf_range *range = NULL;
            status = dev->board->get_gain_range(dev, ch, &range);
            if (status != 0 || range == NULL) {
                log_error("Failed to get gain range for correction\n");
                status = status != 0 ? status : BLADERF_ERR_UNEXPECTED;
                goto error;
            }
            if (assigned_gain < range->min) {
                log_warning("Power compensated gain below range [%" PRId64
                            ":%" PRId64 "]: %i; clamping\n",
                            range->min, range->max, assigned_gain);
                assigned_gain = range->min;
            } else if (assigned_gain > range->max) {
                log_warning("Power compensated gain above range [%" PRId64
                            ":%" PRId64 "]: %i; clamping\n",
                            range->min, range->max, assigned_gain);
                assigned_gain = range->max;
            }
        }
    }

    status = dev->board->set_gain(dev, ch, assigned_gain);
    if (status != 0) {
        log_error("Failed to set gain\n");
    } else {
        gain_applied = true;
    }

    if (restore_gain_mode) {
        restore_gain_mode_attempted = true;
        int restore_status = dev->board->set_gain_mode(dev, ch, restore_to);
        if (restore_status != 0) {
            log_error("Failed to restore gain mode\n");
            if (status == 0) {
                status = restore_status;
            }
        }
    }

error:
    if (restore_gain_mode && !restore_gain_mode_attempted) {
        int restore_status = dev->board->set_gain_mode(dev, ch, restore_to);
        if (restore_status != 0) {
            log_error("Failed to restore gain mode after gain setup failure\n");
            if (status == 0) {
                status = restore_status;
            }
        }
    }
    if (!gain_applied) {
        dev->gain_tbls[ch].gain_target = old_gain_target;
    }
    if (gain_applied_out != NULL) {
        *gain_applied_out = gain_applied;
    }
    return status;
}

int bladerf_set_gain(struct bladerf *dev, bladerf_channel ch, int gain)
{
    CHECK_NULL(dev);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    int status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_GAIN);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }
    status = set_gain_locked(dev, ch, gain, false, NULL);
    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_get_gain(struct bladerf *dev, bladerf_channel ch, int *gain)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(gain);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_gain(dev, ch, gain);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_set_gain_mode(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_gain_mode mode)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    if (!valid_gain_mode(mode)) {
        return BLADERF_ERR_INVAL;
    }
    /* No current bladeRF board exposes a TX gain-control mode. Reject it
     * before invalidating RX/TX state so an unsupported request cannot
     * disturb a live stream. */
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_GAIN_MODE);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->set_gain_mode(dev, ch, mode);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_get_gain_mode(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_gain_mode *mode)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(mode);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_gain_mode(dev, ch, mode);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_gain_modes(struct bladerf *dev,
                           bladerf_channel ch,
                           struct bladerf_gain_modes const **modes)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    return dev->board->get_gain_modes(dev, ch, modes);
}

int bladerf_get_gain_range(struct bladerf *dev,
                           bladerf_channel ch,
                           struct bladerf_range const **range)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(range);
    return dev->board->get_gain_range(dev, ch, range);
}

int bladerf_set_gain_stage(struct bladerf *dev,
                           bladerf_channel ch,
                           const char *stage,
                           bladerf_gain gain)
{
    int status;
    struct bladerf_range const *range = NULL;
    CHECK_NULL(dev);
    CHECK_NULL(stage);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    /* bladeRF2 exposes the digital RX gain stage for reads, but its AD9361
     * setter only programs the aggregate "full" stage. Reject this known
     * unsupported write before invalidating a certified RX stream. */
    if (dev->board != NULL && dev->board->name != NULL &&
        strcmp(dev->board->name, "bladerf2") == 0 &&
        !BLADERF_CHANNEL_IS_TX(ch) && strcmp(stage, "digital") == 0) {
        return BLADERF_ERR_INVAL;
    }
    status = dev->board->get_gain_stage_range(dev, ch, stage, &range);
    if (status != 0) {
        return status;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_GAIN);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = dev->board->set_gain_stage(dev, ch, stage, gain);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_get_gain_stage(struct bladerf *dev,
                           bladerf_channel ch,
                           const char *stage,
                           bladerf_gain *gain)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(stage);
    CHECK_NULL(gain);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_gain_stage(dev, ch, stage, gain);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_gain_stage_range(struct bladerf *dev,
                                 bladerf_channel ch,
                                 const char *stage,
                                 struct bladerf_range const **range)
{
    CHECK_NULL(dev);
    CHECK_NULL(stage);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    return dev->board->get_gain_stage_range(dev, ch, stage, range);
}

int bladerf_get_gain_stages(struct bladerf *dev,
                            bladerf_channel ch,
                            const char **stages,
                            size_t count)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    return dev->board->get_gain_stages(dev, ch, stages, count);
}

/******************************************************************************/
/* Sample Rate */
/******************************************************************************/

/* Public legacy RF configuration setters do not produce a new certified RX
 * epoch. Revoke any prior certificate before changing the RX signal path. */
static int invalidate_rx_data_before_reconfigure(struct bladerf *dev,
                                                bladerf_channel ch,
                                                uint32_t reason)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }

    if (!BLADERF_CHANNEL_IS_TX(ch) &&
        dev->board->invalidate_rx_data != NULL) {
        return dev->board->invalidate_rx_data(dev, ch, reason);
    }
    return 0;
}

/* Board-specific TX RF paths can be changed by legacy controls that do not
 * have a TX transition API. Caller holds dev->lock. */
static int invalidate_tx_data_before_reconfigure(struct bladerf *dev)
{
    CHECK_NULL(dev);
    if (dev->board->tx_config_change_begin != NULL) {
        return dev->board->tx_config_change_begin(dev);
    }
    return 0;
}

/* These AD9361 configuration calls can update RX state even when the caller
 * selected TX: sample-rate programming recalculates both clock chains, and TX
 * bandwidth programming reruns shared RX filter/TIA/ADC calibration. */
static bladerf_channel rx_shared_rfic_invalidation_channel(
    bladerf_channel ch)
{
    return BLADERF_CHANNEL_IS_TX(ch) ? BLADERF_CHANNEL_RX(0) : ch;
}

static void rx_reconfigure_complete(struct bladerf *dev, bladerf_channel ch)
{
    if (!BLADERF_CHANNEL_IS_TX(ch) &&
        dev->board->rx_reconfigure_complete != NULL) {
        dev->board->rx_reconfigure_complete(dev, ch);
    }
}

int bladerf_set_sample_rate(struct bladerf *dev,
                            bladerf_channel ch,
                            bladerf_sample_rate rate,
                            bladerf_sample_rate *actual)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    /* bladeRF2 rejects out-of-range rates in its setter, but this API must
     * revoke the RX epoch and fence both clock chains first. Preflight the
     * board's active range so a request known to be rejected has no RF side
     * effects; the setter retains its own check for a changing feature mode. */
    if (dev->board == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (dev->board->name != NULL &&
        strcmp(dev->board->name, "bladerf2") == 0) {
        const struct bladerf_range *range = NULL;
        if (dev->board->get_sample_rate_range == NULL) {
            return BLADERF_ERR_UNSUPPORTED;
        }
        WITH_MUTEX(&dev->lock, {
            status = dev->board->get_sample_rate_range(dev, ch, &range);
        });
        if (status != 0) {
            return status;
        }
        if (range == NULL) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (!is_within_range(range, rate)) {
            /* The active range depends on the feature mode (OVERSAMPLE
             * raises the minimum), so a concurrent mode change can turn an
             * accepted rate into this rejection. */
            log_error("Sample rate %u Hz is outside the active range "
                      "%" PRIi64 "-%" PRIi64 " Hz\n",
                      rate, range->min, range->max);
            return BLADERF_ERR_RANGE;
        }
    }
    bladerf_feature feature;
    const bladerf_channel rx_clock_channel =
        rx_shared_rfic_invalidation_channel(ch);

    status = invalidate_rx_data_before_reconfigure(
        dev, rx_clock_channel, BLADERF_RF_INVALIDATE_SAMPLE_RATE);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    feature = dev->feature;
    /* AD9361 rate programming updates both RX and TX clock chains. Fence TX
     * as well as RX before entering the board setter, regardless of which
     * channel the caller used to request the new rate. */
    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, rx_clock_channel);
        return status;
    }
    status = dev->board->set_sample_rate(dev, ch, rate, actual);
    /*****************************************************
      Sample rate assignments clear previous register
      values. We must reassign oversample register config
      for every set_samplerate().
    *******************************************************/
    if (status == 0 && (feature & BLADERF_FEATURE_OVERSAMPLE)) {
        int oversample_status =
            bladerf_set_oversample_register_config_locked(dev);
        if (oversample_status != 0) {
            log_error("Oversample register config failure\n");
            status = oversample_status;
        }
    }
    MUTEX_UNLOCK(&dev->lock);

    rx_reconfigure_complete(dev, rx_clock_channel);

    return status;
}

int bladerf_get_sample_rate(struct bladerf *dev,
                            bladerf_channel ch,
                            bladerf_sample_rate *rate)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(rate);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_sample_rate(dev, ch, rate);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_sample_rate_range(struct bladerf *dev,
                                  bladerf_channel ch,
                                  const struct bladerf_range **range)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(range);
    MUTEX_LOCK(&dev->lock);
    status = dev->board->get_sample_rate_range(dev, ch, range);
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_set_rational_sample_rate(struct bladerf *dev,
                                     bladerf_channel ch,
                                     struct bladerf_rational_rate *rate,
                                     struct bladerf_rational_rate *actual)
{
    int status;
    bladerf_feature feature;

    CHECK_NULL(dev);

    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }

    /* Validate the public rational representation before invalidating RX
     * state or forwarding it to a board implementation. Some implementations
     * divide by den while reducing/programming the requested rate. The board
     * callbacks ultimately take an unsigned-int sample rate; reject an
     * unrepresentable integral part here so narrowing cannot wrap a huge
     * request into a valid low sample rate. */
    if (rate == NULL || rate->den == 0) {
        return BLADERF_ERR_INVAL;
    }
    const uint64_t fractional_integer = rate->num / rate->den;
    if (rate->integer > UINT_MAX ||
        fractional_integer > UINT_MAX - rate->integer) {
        return BLADERF_ERR_RANGE;
    }

    const bladerf_channel rx_clock_channel =
        rx_shared_rfic_invalidation_channel(ch);

    status = invalidate_rx_data_before_reconfigure(
        dev, rx_clock_channel, BLADERF_RF_INVALIDATE_SAMPLE_RATE);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    feature = dev->feature;
    /* Rational-rate setters use the same shared AD9361 clock-chain update. */
    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, rx_clock_channel);
        return status;
    }
    status = dev->board->set_rational_sample_rate(dev, ch, rate, actual);

    /*****************************************************
      Register config for OVERSAMPLE operation

      Sample rate assignments clear previous register
      values. We must reassign for every set_samplerate().

      The reserved register writes run under the same lock as the
      clock-chain update so another RF configuration cannot interleave.
    *******************************************************/
    if (status == 0 && (feature & BLADERF_FEATURE_OVERSAMPLE)) {
        int oversample_status =
            bladerf_set_oversample_register_config_locked(dev);
        if (oversample_status != 0) {
            log_error("Oversample register config failure\n");
            status = oversample_status;
        }
    }
    MUTEX_UNLOCK(&dev->lock);

    rx_reconfigure_complete(dev, rx_clock_channel);

    return status;
}

int bladerf_get_rational_sample_rate(struct bladerf *dev,
                                     bladerf_channel ch,
                                     struct bladerf_rational_rate *rate)
{
    int status;
    CHECK_NULL(dev);
    if (rate == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_rational_sample_rate(dev, ch, rate);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Bandwidth */
/******************************************************************************/

int bladerf_set_bandwidth(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_bandwidth bandwidth,
                          bladerf_bandwidth *actual)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    const bladerf_channel rx_config_channel =
        rx_shared_rfic_invalidation_channel(ch);

    status = invalidate_rx_data_before_reconfigure(
        dev, rx_config_channel, BLADERF_RF_INVALIDATE_BANDWIDTH);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    /* AD9361 bandwidth updates recalibrate TX quadrature and can change RX
     * and TX filter state, so the TX RF certificate must be revoked before
     * the shared RFIC operation begins. */
    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, rx_config_channel);
        return status;
    }
    status = dev->board->set_bandwidth(dev, ch, bandwidth, actual);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, rx_config_channel);
    return status;
}

int bladerf_get_bandwidth(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_bandwidth *bandwidth)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(bandwidth);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_bandwidth(dev, ch, bandwidth);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_bandwidth_range(struct bladerf *dev,
                                bladerf_channel ch,
                                const struct bladerf_range **range)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(range);
    return dev->board->get_bandwidth_range(dev, ch, range);
}

/******************************************************************************/
/* Frequency */
/******************************************************************************/

int bladerf_set_frequency_locked(struct bladerf *dev,
                                 bladerf_channel ch,
                                 bladerf_frequency frequency)
{
    int status;
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    status = dev->board->set_frequency(dev, ch, frequency);

    if (dev->gain_tbls[ch].enabled && status == 0) {
        /* Use the same MGC borrow/restore path as an explicit gain update.
         * AD9361 rejects manual gain writes while AGC owns the gain stages. */
        status = set_gain_locked(dev, ch,
                                 dev->gain_tbls[ch].gain_target, true, NULL);
        if (status != 0) {
            log_error("Failed to set gain correction\n");
        }
    }

    return status;
}

int bladerf_set_frequency(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_frequency frequency)
{
    const struct bladerf_range *range = NULL;
    bool tx_frequency_reserved = false;
    int status;

    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    if (dev->board == NULL || dev->board->get_frequency_range == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    WITH_MUTEX(&dev->lock, {
        status = dev->board->get_frequency_range(dev, ch, &range);
    });
    if (status != 0) {
        return status;
    }
    if (range == NULL) {
        return BLADERF_ERR_UNEXPECTED;
    }
    if (frequency > INT64_MAX || !is_within_range(range, (int64_t)frequency)) {
        return BLADERF_ERR_RANGE;
    }

    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_FREQUENCY);
    if (status != 0) {
        return status;
    }

    if (BLADERF_CHANNEL_IS_TX(ch) &&
        dev->board->tx_frequency_reconfigure_begin != NULL) {
        status = dev->board->tx_frequency_reconfigure_begin(
            dev, ch, frequency);
        if (status != 0) {
            return status;
        }
        tx_frequency_reserved = true;
    }

    MUTEX_LOCK(&dev->lock);
    status = bladerf_set_frequency_locked(dev, ch, frequency);
    MUTEX_UNLOCK(&dev->lock);
    if (tx_frequency_reserved &&
        dev->board->tx_frequency_reconfigure_complete != NULL) {
        dev->board->tx_frequency_reconfigure_complete(
            dev, ch, frequency, status);
    }
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_get_frequency(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_frequency *frequency)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(frequency);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_frequency(dev, ch, frequency);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_frequency_range(struct bladerf *dev,
                                bladerf_channel ch,
                                const struct bladerf_range **range)
{
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(range);
    return dev->board->get_frequency_range(dev, ch, range);
}

int bladerf_select_band(struct bladerf *dev,
                        bladerf_channel ch,
                        bladerf_frequency frequency)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_RF_PORT);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            rx_reconfigure_complete(dev, ch);
            return status;
        }
    }

    status = dev->board->select_band(dev, ch, frequency);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

/******************************************************************************/
/* RF Ports*/
/******************************************************************************/

int bladerf_set_rf_port(struct bladerf *dev,
                        bladerf_channel ch,
                        const char *port)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch) || port == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (dev->board != NULL && dev->board->get_rf_ports != NULL) {
        const char *ports[8] = { NULL };
        bool found = false;
        int port_count;
        unsigned int i;

        WITH_MUTEX(&dev->lock, {
            port_count = dev->board->get_rf_ports(
                dev, ch, ports, sizeof(ports) / sizeof(ports[0]));
        });
        if (port_count < 0) {
            return port_count;
        }
        /* The current bladeRF boards expose at most three names. If a future
         * board reports a larger list, leave its validation to its setter. */
        if (port_count > 0 && port_count <=
                (int)(sizeof(ports) / sizeof(ports[0]))) {
            for (i = 0; i < (unsigned int)port_count; i++) {
                if (ports[i] != NULL && strcmp(ports[i], port) == 0) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                return BLADERF_ERR_INVAL;
            }
        }
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_RF_PORT);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            rx_reconfigure_complete(dev, ch);
            return status;
        }
    }

    status = dev->board->set_rf_port(dev, ch, port);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_get_rf_port(struct bladerf *dev,
                        bladerf_channel ch,
                        const char **port)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(port);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_rf_port(dev, ch, port);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_rf_ports(struct bladerf *dev,
                         bladerf_channel ch,
                         const char **ports,
                         unsigned int count)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_rf_ports(dev, ch, ports, count);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Scheduled Tuning */
/******************************************************************************/

int bladerf_get_quick_tune(struct bladerf *dev,
                           bladerf_channel ch,
                           struct bladerf_quick_tune *quick_tune)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(quick_tune);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_quick_tune(dev, ch, quick_tune);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_quick_tune_profile(struct bladerf *dev,
                                   bladerf_channel ch,
                                   const struct bladerf_quick_tune *quick_tune,
                                   uint8_t *profile)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(quick_tune);
    CHECK_NULL(profile);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_quick_tune_profile != NULL
                 ? dev->board->get_quick_tune_profile(dev, ch, quick_tune,
                                                      profile)
                 : BLADERF_ERR_UNSUPPORTED;

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_load_quick_tune_profile(struct bladerf *dev,
                                    bladerf_channel ch,
                                    const uint8_t *profile,
                                    uint16_t nios_slot,
                                    struct bladerf_quick_tune *quick_tune)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(profile);
    CHECK_NULL(quick_tune);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->load_quick_tune_profile != NULL
                 ? dev->board->load_quick_tune_profile(dev, ch, profile,
                                                       nios_slot, quick_tune)
                 : BLADERF_ERR_UNSUPPORTED;

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_rx_sweep_begin(struct bladerf *dev,
                           bladerf_channel ch,
                           uint64_t settle_samples)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch) || BLADERF_CHANNEL_IS_TX(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    status = dev->board->rx_sweep_begin != NULL
                 ? dev->board->rx_sweep_begin(dev, ch, settle_samples)
                 : BLADERF_ERR_UNSUPPORTED;
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_rx_sweep_schedule(struct bladerf *dev,
                              bladerf_channel ch,
                              bladerf_timestamp timestamp,
                              bladerf_frequency frequency,
                              const struct bladerf_quick_tune *quick_tune,
                              uint32_t *sequence)
{
    int status;
    CHECK_NULL(dev);
    if (sequence != NULL) {
        *sequence = 0;
    }
    if (!valid_public_channel(ch) || BLADERF_CHANNEL_IS_TX(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(quick_tune);
    if (!nios_pkt_retune2_route_valid(BLADERF_MODULE_RX, quick_tune->port,
                                      quick_tune->spdt)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    status = dev->board->rx_sweep_schedule != NULL
                 ? dev->board->rx_sweep_schedule(dev, ch, timestamp,
                                                 frequency, quick_tune,
                                                 sequence)
                 : BLADERF_ERR_UNSUPPORTED;
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_rx_sweep_completions(struct bladerf *dev,
                                 bladerf_channel ch,
                                 struct bladerf_rx_sweep_record *records,
                                 unsigned int max_records,
                                 unsigned int *count)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(count);
    *count = 0;
    if (!valid_public_channel(ch) || BLADERF_CHANNEL_IS_TX(ch) ||
        (records == NULL && max_records != 0)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    status = dev->board->rx_sweep_completions != NULL
                 ? dev->board->rx_sweep_completions(dev, ch, records,
                                                    max_records, count)
                 : BLADERF_ERR_UNSUPPORTED;
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_rx_sweep_end(struct bladerf *dev, bladerf_channel ch)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch) || BLADERF_CHANNEL_IS_TX(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    status = dev->board->rx_sweep_end != NULL
                 ? dev->board->rx_sweep_end(dev, ch)
                 : BLADERF_ERR_UNSUPPORTED;
    MUTEX_UNLOCK(&dev->lock);
    if (status != 0) {
        return status;
    }

    /* The RX LO is the last swept frequency, not the one the open epoch
     * was certified for. Revoke it like any other RX frequency change; a
     * new RX transition certifies the stream again. The invalidation takes
     * dev->lock itself. */
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_FREQUENCY);
    if (status == 0) {
        rx_reconfigure_complete(dev, ch);
    }
    return status;
}

unsigned int bladerf_rx_gain_table_region(bladerf_frequency frequency)
{
    return bladerf2_rx_gain_table_region(frequency);
}

bool bladerf_rx_sweep_label(const struct bladerf_rx_sweep_record *records,
                            unsigned int count,
                            bladerf_timestamp timestamp,
                            unsigned int *index)
{
    return bladerf2_rx_sweep_label(records, count, timestamp, index);
}

int bladerf_free_quick_tune(struct bladerf *dev,
                            bladerf_channel ch,
                            const struct bladerf_quick_tune *quick_tune)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->free_quick_tune(dev, ch, quick_tune);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_reset_quick_tunes(struct bladerf *dev, bladerf_channel ch)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->reset_quick_tunes(dev, ch);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_print_quick_tune(struct bladerf *dev, const struct bladerf_quick_tune *qt) {
    if (dev == NULL || qt == NULL) {
        log_error("Device handle or quick tune structure is NULL.\n");
        return BLADERF_ERR_INVAL;
    }

    const char *board_name = bladerf_get_board_name(dev);
    if (board_name == NULL) {
        log_error("Failed to get board name.\n");
        return BLADERF_ERR_UNEXPECTED;
    }

    printf("board: %s\n", board_name);
    if (strcmp(board_name, "bladerf1") == 0) {
        printf("freqsel: %u\n", qt->freqsel);
        printf("vcocap: %u\n", qt->vcocap);
        printf("nint: %u\n", qt->nint);
        printf("nfrac: %u\n", qt->nfrac);
        printf("flags: %u\n", qt->flags);
        printf("xb_gpio: %u\n", qt->xb_gpio);
    } else if (strcmp(board_name, "bladerf2") == 0) {
        printf("nios_profile: %u\n", qt->nios_profile);
        printf("rffe_profile: %u\n", qt->rffe_profile);
        printf("port: %u\n", qt->port);
        printf("spdt: %u\n", qt->spdt);
    } else {
        log_error("Unknown bladeRF board name: %s\n", board_name);
        return BLADERF_ERR_UNEXPECTED;
    }

    return 0;
}

int bladerf_schedule_retune(struct bladerf *dev,
                            bladerf_channel ch,
                            bladerf_timestamp timestamp,
                            bladerf_frequency frequency,
                            struct bladerf_quick_tune *quick_tune)

{
    int status;
    CHECK_NULL(dev);

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1) &&
        ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        return BLADERF_ERR_INVAL;
    }
    if (quick_tune == NULL && strcmp(dev->board->name, "bladerf2") == 0) {
        return BLADERF_ERR_INVAL;
    }
    if (quick_tune != NULL && strcmp(dev->board->name, "bladerf2") == 0 &&
        !nios_pkt_retune2_route_valid(
            BLADERF_CHANNEL_IS_TX(ch) ? BLADERF_MODULE_TX : BLADERF_MODULE_RX,
            quick_tune->port, quick_tune->spdt)) {
        return BLADERF_ERR_INVAL;
    }

    /* Inside an RX sweep session the completion record certifies the
     * samples; the stream is not revoked. */
    if (!BLADERF_CHANNEL_IS_TX(ch) && dev->board->rx_sweep_active != NULL) {
        bool sweep_active;

        MUTEX_LOCK(&dev->lock);
        sweep_active = dev->board->rx_sweep_active(dev, ch);
        status = sweep_active
                     ? dev->board->rx_sweep_schedule(dev, ch, timestamp,
                                                     frequency, quick_tune,
                                                     NULL)
                     : 0;
        MUTEX_UNLOCK(&dev->lock);
        if (sweep_active) {
            return status;
        }
    }

    /* A queued RX fastlock recall has no host completion event or valid-data
     * boundary. Revoke the current certificate before it can run; only a
     * later event-driven transition may establish RX IQ validity again. */
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_FREQUENCY);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);

    status = dev->board->schedule_retune != NULL
                 ? dev->board->schedule_retune(
                       dev, ch, timestamp, frequency, quick_tune)
                 : BLADERF_ERR_UNSUPPORTED;

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_cancel_scheduled_retunes(struct bladerf *dev, bladerf_channel ch)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->cancel_scheduled_retunes(dev, ch);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* DC/Phase/Gain Correction */
/******************************************************************************/

int bladerf_get_correction(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_correction corr,
                           bladerf_correction_value *value)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(value);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_correction(dev, ch, corr, value);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_set_correction(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_correction corr,
                           bladerf_correction_value value)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    if (!valid_correction(corr)) {
        return BLADERF_ERR_INVAL;
    }
    if (!valid_correction_value(corr, value)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_CORRECTION);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = dev->board->set_correction(dev, ch, corr, value);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

/******************************************************************************/
/* Trigger */
/******************************************************************************/

/* Validate trigger fields before revoking an RF data certificate. FPGA
 * trigger access currently supports only channel zero; keep this check here
 * so malformed requests cannot invalidate a stream before being rejected by
 * the board driver. */
static bool valid_trigger_channel_signal(bladerf_channel channel,
                                         bladerf_trigger_signal signal)
{
    if (channel != BLADERF_CHANNEL_RX(0) &&
        channel != BLADERF_CHANNEL_TX(0)) {
        return false;
    }

    switch (signal) {
        case BLADERF_TRIGGER_J71_4:
        case BLADERF_TRIGGER_J51_1:
        case BLADERF_TRIGGER_MINI_EXP_1:
        case BLADERF_TRIGGER_USER_0:
        case BLADERF_TRIGGER_USER_1:
        case BLADERF_TRIGGER_USER_2:
        case BLADERF_TRIGGER_USER_3:
        case BLADERF_TRIGGER_USER_4:
        case BLADERF_TRIGGER_USER_5:
        case BLADERF_TRIGGER_USER_6:
        case BLADERF_TRIGGER_USER_7:
            break;
        default:
            return false;
    }

    return true;
}

static bool valid_trigger_config(const struct bladerf_trigger *trigger)
{
    return valid_trigger_channel_signal(trigger->channel, trigger->signal) &&
           (trigger->role == BLADERF_TRIGGER_ROLE_DISABLED ||
           trigger->role == BLADERF_TRIGGER_ROLE_MASTER ||
            trigger->role == BLADERF_TRIGGER_ROLE_SLAVE);
}

int bladerf_trigger_init(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_trigger_signal signal,
                         struct bladerf_trigger *trigger)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_public_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->trigger_init(dev, ch, signal, trigger);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_trigger_arm(struct bladerf *dev,
                        const struct bladerf_trigger *trigger,
                        bool arm,
                        uint64_t resv1,
                        uint64_t resv2)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trigger);
    if (!valid_trigger_config(trigger)) {
        return BLADERF_ERR_INVAL;
    }

    if (!BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        status = invalidate_rx_data_before_reconfigure(
            dev, trigger->channel, BLADERF_RF_INVALIDATE_TRIGGER);
        if (status != 0) {
            return status;
        }
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = dev->board->trigger_arm(dev, trigger, arm, resv1, resv2);

    MUTEX_UNLOCK(&dev->lock);
    if (!BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        rx_reconfigure_complete(dev, trigger->channel);
    }
    return status;
}

int bladerf_trigger_fire(struct bladerf *dev,
                         const struct bladerf_trigger *trigger)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trigger);
    if (!valid_trigger_config(trigger)) {
        return BLADERF_ERR_INVAL;
    }

    if (!BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        status = invalidate_rx_data_before_reconfigure(
            dev, trigger->channel, BLADERF_RF_INVALIDATE_TRIGGER);
        if (status != 0) {
            return status;
        }
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = dev->board->trigger_fire(dev, trigger);

    MUTEX_UNLOCK(&dev->lock);
    if (!BLADERF_CHANNEL_IS_TX(trigger->channel)) {
        rx_reconfigure_complete(dev, trigger->channel);
    }
    return status;
}

int bladerf_trigger_state(struct bladerf *dev,
                          const struct bladerf_trigger *trigger,
                          bool *is_armed,
                          bool *has_fired,
                          bool *fire_requested,
                          uint64_t *reserved1,
                          uint64_t *reserved2)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trigger);
    if (!valid_public_channel(trigger->channel)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->trigger_state(dev, trigger, is_armed, has_fired,
                                       fire_requested, reserved1, reserved2);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Streaming */
/******************************************************************************/

int bladerf_init_stream(struct bladerf_stream **stream,
                        struct bladerf *dev,
                        bladerf_stream_cb callback,
                        void ***buffers,
                        size_t num_buffers,
                        bladerf_format format,
                        size_t samples_per_buffer,
                        size_t num_transfers,
                        void *data)
{
    int status;
    bladerf_sample_rate samp_rate;
    CHECK_NULL(stream);
    CHECK_NULL(dev);
    *stream = NULL;
    if (buffers != NULL) {
        *buffers = NULL;
    }
    if (num_buffers == 0 || num_transfers == 0 ||
        num_transfers > num_buffers || samples_per_buffer == 0) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    if (format == BLADERF_FORMAT_SC8_Q7 || format == BLADERF_FORMAT_SC8_Q7_META) {
        if (strcmp(bladerf_get_board_name(dev), "bladerf2") != 0) {
            log_error("bladeRF 2.0 required for 8bit format\n");
            MUTEX_UNLOCK(&dev->lock);
            return BLADERF_ERR_UNSUPPORTED;
        }
    }

    if (format == BLADERF_FORMAT_SC16_Q11_PACKED) {
        log_error("%s: Async interface does not support SC16_Q11_PACKED format\n", __FUNCTION__);
        MUTEX_UNLOCK(&dev->lock);
        return BLADERF_ERR_UNSUPPORTED;
    }

    status = dev->board->init_stream(stream, dev, callback, buffers,
                                     num_buffers, format, samples_per_buffer,
                                     num_transfers, data);

    if (status == 0 && *stream == NULL) {
        status = BLADERF_ERR_UNEXPECTED;
    }

    if (status == 0 && (*stream)->transfer_timeout != 0) {
        const double required_rate =
            ((double)num_transfers * (double)samples_per_buffer) /
            (double)(*stream)->transfer_timeout;

        if (dev->board->get_sample_rate(
                dev, BLADERF_MODULE_TX, &samp_rate) == 0 &&
            samp_rate != 0 && (double)samp_rate < required_rate) {
            log_warning("TX samples may be dropped.\n");
            log_warning("Condition to meet: samp_rate > num_transfers * samples_per_buffer / transfer_timeout\n");
        }

        if (dev->board->get_sample_rate(
                dev, BLADERF_MODULE_RX, &samp_rate) == 0 &&
            samp_rate != 0 && (double)samp_rate < required_rate) {
            log_warning("RX samples may be dropped.\n");
            log_warning("Condition to meet: samp_rate > num_transfers * samples_per_buffer / transfer_timeout\n");
        }
    }

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_stream(struct bladerf_stream *stream, bladerf_channel_layout layout)
{
    int status;
    if (stream == NULL || stream->dev == NULL) {
        return BLADERF_ERR_INVAL;
    }

    switch (layout) {
        case BLADERF_RX_X1:
        case BLADERF_RX_X2:
        case BLADERF_TX_X1:
        case BLADERF_TX_X2:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    if ((layout == BLADERF_RX_X2 || layout == BLADERF_TX_X2) &&
        stream->dev->board->get_channel_count != NULL &&
        stream->dev->board->get_channel_count(
            stream->dev,
            layout == BLADERF_RX_X2 ? BLADERF_RX : BLADERF_TX) < 2) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    MUTEX_LOCK(&stream->lock);
    if (stream->deinit_requested) {
        MUTEX_UNLOCK(&stream->lock);
        return BLADERF_ERR_ABORTED;
    }
    stream->active_stream_calls++;
    MUTEX_UNLOCK(&stream->lock);

    /* Async stream start configures shared FPGA sample-format controls too.
     * Revoke RX validity for either direction before the board starts it. */
    status = invalidate_rx_data_before_reconfigure(
        stream->dev, BLADERF_CHANNEL_RX(0),
        BLADERF_RF_INVALIDATE_STREAM_CONFIG);
    if (status != 0) {
        goto stream_call_done;
    }

    status = stream->dev->board->stream(stream, layout);
    rx_reconfigure_complete(stream->dev, BLADERF_CHANNEL_RX(0));

stream_call_done:
    MUTEX_LOCK(&stream->lock);
    if (stream->active_stream_calls > 0) {
        stream->active_stream_calls--;
    }
    MUTEX_UNLOCK(&stream->lock);
    return status;
}

int bladerf_submit_stream_buffer(struct bladerf_stream *stream,
                                 void *buffer,
                                 unsigned int timeout_ms)
{
    return stream->dev->board->submit_stream_buffer(stream, buffer, timeout_ms,
                                                    false);
}

int bladerf_submit_stream_buffer_nb(struct bladerf_stream *stream, void *buffer)
{
    return stream->dev->board->submit_stream_buffer(stream, buffer, 0, true);
}

void bladerf_deinit_stream(struct bladerf_stream *stream)
{
    if (stream) {
        stream->dev->board->deinit_stream(stream);
    }
}

int bladerf_set_stream_timeout(struct bladerf *dev,
                               bladerf_direction dir,
                               unsigned int timeout)
{
    int status;
    CHECK_NULL(dev);
    if (dir != BLADERF_RX && dir != BLADERF_TX) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->set_stream_timeout(dev, dir, timeout);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_stream_timeout(struct bladerf *dev,
                               bladerf_direction dir,
                               unsigned int *timeout)
{
    int status;
    CHECK_NULL(dev);
    if (timeout == NULL || (dir != BLADERF_RX && dir != BLADERF_TX)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_stream_timeout(dev, dir, timeout);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_sync_config(struct bladerf *dev,
                        bladerf_channel_layout layout,
                        bladerf_format format,
                        unsigned int num_buffers,
                        unsigned int buffer_size,
                        unsigned int num_transfers,
                        unsigned int stream_timeout)
{
    int status;
    CHECK_NULL(dev);

    switch (layout) {
        case BLADERF_RX_X1:
        case BLADERF_RX_X2:
        case BLADERF_TX_X1:
        case BLADERF_TX_X2:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    switch (format) {
        case BLADERF_FORMAT_SC16_Q11:
        case BLADERF_FORMAT_SC16_Q11_PACKED:
        case BLADERF_FORMAT_SC16_Q11_META:
        case BLADERF_FORMAT_PACKET_META:
        case BLADERF_FORMAT_SC8_Q7:
        case BLADERF_FORMAT_SC8_Q7_META:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    if ((layout == BLADERF_RX_X2 || layout == BLADERF_TX_X2) &&
        dev->board->get_channel_count != NULL &&
        dev->board->get_channel_count(
            dev, layout == BLADERF_RX_X2 ? BLADERF_RX : BLADERF_TX) < 2) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    if (format == BLADERF_FORMAT_SC8_Q7 ||
        format == BLADERF_FORMAT_SC8_Q7_META) {
        if (strcmp(bladerf_get_board_name(dev), "bladerf2") != 0 ||
            dev->board->get_capabilities == NULL ||
            !have_cap(dev->board->get_capabilities(dev),
                      BLADERF_CAP_FPGA_8BIT_SAMPLES)) {
            log_error("8bit stream format is unsupported by this "
                      "board/image\n");
            return BLADERF_ERR_UNSUPPORTED;
        }
    }

    if (format == BLADERF_FORMAT_PACKET_META &&
        (dev->board->get_capabilities == NULL ||
         !have_cap(dev->board->get_capabilities(dev),
                   BLADERF_CAP_FW_SHORT_PACKET) ||
         !have_cap(dev->board->get_capabilities(dev),
                   BLADERF_CAP_FPGA_PACKET_META))) {
        log_error("packet metadata format is unsupported by this "
                  "firmware/image\n");
        return BLADERF_ERR_UNSUPPORTED;
    }

    if (dev->board->sync_config_validate != NULL) {
        status = dev->board->sync_config_validate(dev, layout, format);
        if (status != 0) {
            return status;
        }
    }

    /* Stream format controls are shared FPGA state: timestamp, packet,
     * packed-sample, and 8-bit GPIO settings can affect either RF direction,
     * regardless of the layout passed to this call. Revoke both certificates
     * before the board mutates that shared data path. */
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_STREAM_CONFIG);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status =
        dev->board->sync_config(dev, layout, format, num_buffers, buffer_size,
                                num_transfers, stream_timeout);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_sync_tx(struct bladerf *dev,
                    void const *samples,
                    unsigned int num_samples,
                    struct bladerf_metadata *metadata,
                    unsigned int timeout_ms)
{
    CHECK_NULL(dev);
    CHECK_NULL(samples);
    return dev->board->sync_tx(dev, samples, num_samples, metadata, timeout_ms);
}

int bladerf_sync_rx(struct bladerf *dev,
                    void *samples,
                    unsigned int num_samples,
                    struct bladerf_metadata *metadata,
                    unsigned int timeout_ms)
{
    CHECK_NULL(dev);
    CHECK_NULL(samples);
    return dev->board->sync_rx(dev, samples, num_samples, metadata, timeout_ms);
}

int bladerf_sync_rx_discard(struct bladerf *dev,
                            unsigned int num_samples,
                            struct bladerf_metadata *metadata,
                            unsigned int timeout_ms)
{
    CHECK_NULL(dev);
    if (dev->board->sync_rx_discard == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    return dev->board->sync_rx_discard(dev, num_samples, metadata,
                                       timeout_ms);
}

int bladerf_get_timestamp(struct bladerf *dev,
                          bladerf_direction dir,
                          bladerf_timestamp *timestamp)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(timestamp);
    if (dir != BLADERF_RX && dir != BLADERF_TX) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_timestamp(dev, dir, timestamp);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_loss_event_count(struct bladerf *dev,
                                  bladerf_direction dir,
                                  uint64_t *count)
{
    int status;

    if (dev == NULL || count == NULL ||
        (dir != BLADERF_RX && dir != BLADERF_TX)) {
        return BLADERF_ERR_INVAL;
    }

    if (dev->board->get_loss_event_count == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_loss_event_count(dev, dir, count);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_interleave_stream_buffer(bladerf_channel_layout layout,
                                     bladerf_format format,
                                     unsigned int buffer_size,
                                     void *samples)
{
    return _interleave_interleave_buf(layout, format, buffer_size, samples);
}

int bladerf_deinterleave_stream_buffer(bladerf_channel_layout layout,
                                       bladerf_format format,
                                       unsigned int buffer_size,
                                       void *samples)
{
    return _interleave_deinterleave_buf(layout, format, buffer_size, samples);
}

/******************************************************************************/
/* FPGA/Firmware Loading/Flashing */
/******************************************************************************/

int bladerf_load_fpga(struct bladerf *dev, const char *fpga_file)
{
    uint8_t *buf = NULL;
    size_t buf_size;
    int status;

    status = file_read_buffer(fpga_file, &buf, &buf_size);
    if (status != 0) {
        log_error("Failed to read FPGA image: %s\n", bladerf_strerror(status));
        goto exit;
    }

    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_FPGA_RELOAD);
    if (status != 0) {
        goto exit;
    }

    MUTEX_LOCK(&dev->lock);
    status = invalidate_tx_data_before_reconfigure(dev);
    MUTEX_UNLOCK(&dev->lock);
    if (status != 0) {
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        goto exit;
    }

    status = dev->board->load_fpga(dev, buf, buf_size);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));

exit:
    free(buf);
    return status;
}

int bladerf_flash_fpga(struct bladerf *dev, const char *fpga_file)
{
    uint8_t *buf = NULL;
    size_t buf_size;
    int status;

    status = file_read_buffer(fpga_file, &buf, &buf_size);
    if (status != 0) {
        goto exit;
    }

    MUTEX_LOCK(&dev->lock);
    status = dev->board->flash_fpga(dev, buf, buf_size);
    MUTEX_UNLOCK(&dev->lock);

exit:
    free(buf);
    return status;
}

int bladerf_erase_stored_fpga(struct bladerf *dev)
{
    int status;
    MUTEX_LOCK(&dev->lock);

    status = dev->board->erase_stored_fpga(dev);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_flash_firmware(struct bladerf *dev, const char *firmware_file)
{
    uint8_t *buf = NULL;
    size_t buf_size;
    int status;

    status = file_read_buffer(firmware_file, &buf, &buf_size);
    if (status != 0) {
        goto exit;
    }

    MUTEX_LOCK(&dev->lock);
    status = dev->board->flash_firmware(dev, buf, buf_size);
    MUTEX_UNLOCK(&dev->lock);

exit:
    free(buf);
    return status;
}

int bladerf_device_reset(struct bladerf *dev)
{
    int status;

    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_DEVICE_RESET);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);

    status = dev->board->tx_device_shutdown_begin != NULL
                 ? dev->board->tx_device_shutdown_begin(dev) : 0;
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->board->device_reset(dev);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

/******************************************************************************/
/* Tuning mode */
/******************************************************************************/

int bladerf_set_tuning_mode(struct bladerf *dev, bladerf_tuning_mode mode)
{
    int status;

    CHECK_NULL(dev);

    if (mode != BLADERF_TUNING_MODE_HOST &&
        mode != BLADERF_TUNING_MODE_FPGA) {
        return BLADERF_ERR_INVAL;
    }

    if (mode == BLADERF_TUNING_MODE_FPGA &&
        (dev->board->get_capabilities == NULL ||
         !have_cap(dev->board->get_capabilities(dev),
                   BLADERF_CAP_FPGA_TUNING))) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_TUNING_MODE);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);

    status = dev->board->set_tuning_mode(dev, mode);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_tuning_mode(struct bladerf *dev, bladerf_tuning_mode *mode)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(mode);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_tuning_mode(dev, mode);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Loopback */
/******************************************************************************/

int bladerf_get_loopback_modes(struct bladerf *dev,
                               struct bladerf_loopback_modes const **modes)
{
    int status;

    CHECK_NULL(dev);

    status = dev->board->get_loopback_modes(dev, modes);

    return status;
}

bool bladerf_is_loopback_mode_supported(struct bladerf *dev,
                                        bladerf_loopback mode)
{
    struct bladerf_loopback_modes modes;
    struct bladerf_loopback_modes const *modesptr = &modes;
    int i, count;

    count = bladerf_get_loopback_modes(dev, &modesptr);

    for (i = 0; i < count; ++i) {
        if (modesptr[i].mode == mode) {
            return true;
        }
    }

    return false;
}

int bladerf_set_loopback(struct bladerf *dev, bladerf_loopback l)
{
    int status;
    CHECK_NULL(dev);
    if (!bladerf_is_loopback_mode_supported(dev, l)) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (l == BLADERF_LB_RFIC_BIST) {
        bladerf_tuning_mode tuning_mode;
        status = bladerf_get_tuning_mode(dev, &tuning_mode);
        if (status != 0) {
            return status;
        }
        if (tuning_mode != BLADERF_TUNING_MODE_HOST) {
            return BLADERF_ERR_UNSUPPORTED;
        }
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_LOOPBACK);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->board->set_loopback(dev, l);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_loopback(struct bladerf *dev, bladerf_loopback *l)
{
    int status;

    CHECK_NULL(dev);
    CHECK_NULL(l);

    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_loopback(dev, l);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Sample RX FPGA Mux */
/******************************************************************************/

int bladerf_set_rx_mux(struct bladerf *dev, bladerf_rx_mux mux)
{
    int status;
    CHECK_NULL(dev);
    switch (mux) {
        case BLADERF_RX_MUX_BASEBAND:
        case BLADERF_RX_MUX_12BIT_COUNTER:
        case BLADERF_RX_MUX_32BIT_COUNTER:
        case BLADERF_RX_MUX_DIGITAL_LOOPBACK:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RX_MUX);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->set_rx_mux(dev, mux);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_rx_mux(struct bladerf *dev, bladerf_rx_mux *mux)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(mux);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_rx_mux(dev, mux);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Low-level VCTCXO Tamer Mode */
/******************************************************************************/

int bladerf_set_vctcxo_tamer_mode(struct bladerf *dev,
                                  bladerf_vctcxo_tamer_mode mode)
{
    int status;
    CHECK_NULL(dev);
    if (mode != BLADERF_VCTCXO_TAMER_DISABLED &&
        mode != BLADERF_VCTCXO_TAMER_1_PPS &&
        mode != BLADERF_VCTCXO_TAMER_10_MHZ) {
        return BLADERF_ERR_INVAL;
    }
    if (dev->board->get_capabilities == NULL ||
        !have_cap(dev->board->get_capabilities(dev),
                  BLADERF_CAP_VCTCXO_TAMING_MODE)) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->set_vctcxo_tamer_mode(dev, mode);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_vctcxo_tamer_mode(struct bladerf *dev,
                                  bladerf_vctcxo_tamer_mode *mode)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(mode);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_vctcxo_tamer_mode(dev, mode);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Low-level VCTCXO Trim DAC access */
/******************************************************************************/

int bladerf_get_vctcxo_trim(struct bladerf *dev, uint16_t *trim)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trim);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->get_vctcxo_trim(dev, trim);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_trim_dac_read(struct bladerf *dev, uint16_t *trim)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trim);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->trim_dac_read(dev, trim);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_trim_dac_write(struct bladerf *dev, uint16_t trim)
{
    int status;
    CHECK_NULL(dev);
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->board->trim_dac_write(dev, trim);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_dac_read(struct bladerf *dev, uint16_t *trim)
{
    return bladerf_trim_dac_read(dev, trim);
}
int bladerf_dac_write(struct bladerf *dev, uint16_t trim)
{
    return bladerf_trim_dac_write(dev, trim);
}

/******************************************************************************/
/* Low-level Trigger control access */
/******************************************************************************/

int bladerf_read_trigger(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_trigger_signal trigger,
                         uint8_t *val)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(val);
    if (!valid_trigger_channel_signal(ch, trigger)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->read_trigger(dev, ch, trigger, val);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_write_trigger(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_trigger_signal trigger,
                          uint8_t val)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_trigger_channel_signal(ch, trigger)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_TRIGGER);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = dev->board->write_trigger(dev, ch, trigger, val);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

/******************************************************************************/
/* Low-level Wishbone Master access */
/******************************************************************************/
int bladerf_wishbone_master_read(struct bladerf *dev, uint32_t addr, uint32_t *data)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(data);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->wishbone_master_read(dev, addr, data);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_wishbone_master_write(struct bladerf *dev, uint32_t addr, uint32_t data)
{
    int status;
    CHECK_NULL(dev);
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_WISHBONE);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->board->wishbone_master_write(dev, addr, data);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

/******************************************************************************/
/* Low-level Configuration GPIO access */
/******************************************************************************/

int bladerf_config_gpio_read(struct bladerf *dev, uint32_t *val)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(val);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->config_gpio_read(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_config_gpio_write(struct bladerf *dev, uint32_t val)
{
    int status;
    CHECK_NULL(dev);
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CONFIG_GPIO);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = dev->board->config_gpio_write(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_config_gpio_write_raw(struct bladerf *dev, uint32_t val)
{
    int status;
    CHECK_NULL(dev);
    if (dev->board->config_gpio_write == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    MUTEX_LOCK(&dev->lock);
    status = dev->board->config_gpio_write(dev, val);
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Low-level SPI Flash access */
/******************************************************************************/

int bladerf_erase_flash(struct bladerf *dev,
                        uint32_t erase_block,
                        uint32_t count)
{
    int status;
    CHECK_NULL(dev);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->erase_flash(dev, erase_block, count);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_erase_flash_bytes(struct bladerf *dev,
                              uint32_t address,
                              uint32_t length)
{
    int      status;
    uint32_t eb;
    uint32_t count;

    CHECK_NULL(dev);
    if (dev->flash_arch == NULL || dev->flash_arch->ebsize_bytes == 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    /* Make sure address is aligned to an erase block boundary */
    if( (address % dev->flash_arch->ebsize_bytes) == 0 ) {
        /* Convert into units of flash pages */
        eb = address / dev->flash_arch->ebsize_bytes;
    } else {
        log_error("Address or length not aligned on a flash page boundary.\n");
        return BLADERF_ERR_INVAL;
    }

    /* Check for the case of erasing less than 1 erase block.
     * For example, the calibration data. If so, round up to 1 EB.
     * If erasing more than 1 EB worth of data, make sure the length
     * is aligned to an EB boundary. */
    if( (length > 0) && (length < dev->flash_arch->ebsize_bytes) ) {
        count = 1;
    } else if ((length % dev->flash_arch->ebsize_bytes) == 0) {
        /* Convert into units of flash pages */
        count = length  / dev->flash_arch->ebsize_bytes;
    } else {
        log_error("Address or length not aligned on a flash page boundary.\n");
        return BLADERF_ERR_INVAL;
    }

    status = bladerf_erase_flash(dev, eb, count);

    return status;
}

int bladerf_read_flash(struct bladerf *dev,
                       uint8_t *buf,
                       uint32_t page,
                       uint32_t count)
{
    int status;
    CHECK_NULL(dev);
    if (count != 0) {
        CHECK_NULL(buf);
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->read_flash(dev, buf, page, count);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_read_flash_bytes(struct bladerf *dev,
                             uint8_t *buf,
                             uint32_t address,
                             uint32_t length)
{
    int      status;
    uint32_t page;
    uint32_t count;

    CHECK_NULL(dev);
    if (length != 0) {
        CHECK_NULL(buf);
    }
    if (dev->flash_arch == NULL || dev->flash_arch->psize_bytes == 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    /* Check alignment */
    if( ((address % dev->flash_arch->psize_bytes) != 0) ||
        ((length  % dev->flash_arch->psize_bytes) != 0) ) {
        log_error("Address or length not aligned on a flash page boundary.\n");
        return BLADERF_ERR_INVAL;
    }

    /* Convert into units of flash pages */
    page  = address / dev->flash_arch->psize_bytes;
    count = length  / dev->flash_arch->psize_bytes;

    status = bladerf_read_flash(dev, buf, page, count);

    return status;
}

int bladerf_write_flash(struct bladerf *dev,
                        const uint8_t *buf,
                        uint32_t page,
                        uint32_t count)
{
    int status;
    CHECK_NULL(dev);
    if (count != 0) {
        CHECK_NULL(buf);
    }
    MUTEX_LOCK(&dev->lock);

    status = dev->board->write_flash(dev, buf, page, count);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_write_flash_bytes(struct bladerf *dev,
                              const uint8_t *buf,
                              uint32_t address,
                              uint32_t length)
{
    int      status;
    uint32_t page;
    uint32_t count;

    CHECK_NULL(dev);
    if (length != 0) {
        CHECK_NULL(buf);
    }
    if (dev->flash_arch == NULL || dev->flash_arch->psize_bytes == 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    /* Check alignment */
    if( ((address % dev->flash_arch->psize_bytes) != 0) ||
        ((length  % dev->flash_arch->psize_bytes) != 0) ) {
        log_error("Address or length not aligned on a flash page boundary.\n");
        return BLADERF_ERR_INVAL;
    }

    /* Convert address and length into units of flash pages */
    page  = address / dev->flash_arch->psize_bytes;
    count = length  / dev->flash_arch->psize_bytes;

    status = bladerf_write_flash(dev, buf, page, count);
    return status;
}

int bladerf_read_otp(struct bladerf *dev,
                       uint8_t *buf)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(buf);
    MUTEX_LOCK(&dev->lock);

    status = dev->backend->get_otp(dev, (char *)buf);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_write_otp(struct bladerf *dev,
                        uint8_t *buf)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(buf);
    MUTEX_LOCK(&dev->lock);

    status = dev->backend->write_otp(dev, (char *)buf);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_lock_otp(struct bladerf *dev)
{
    int status;
    CHECK_NULL(dev);
    MUTEX_LOCK(&dev->lock);

    status = dev->backend->lock_otp(dev);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Helpers & Miscellaneous */
/******************************************************************************/

const char * bladerf_format_to_string(bladerf_format format)
{
    switch (format) {
        case BLADERF_FORMAT_SC8_Q7:
            return "BLADERF_FORMAT_SC8_Q7";
        case BLADERF_FORMAT_SC8_Q7_META:
            return "BLADERF_FORMAT_SC8_Q7_META";
        case BLADERF_FORMAT_SC16_Q11_PACKED:
            return "BLADERF_FORMAT_SC16_Q11_PACKED";
        case BLADERF_FORMAT_SC16_Q11:
            return "BLADERF_FORMAT_SC16_Q11";
        case BLADERF_FORMAT_SC16_Q11_META:
            return "BLADERF_FORMAT_SC16_Q11_META";
        case BLADERF_FORMAT_PACKET_META:
            return "BLADERF_FORMAT_PACKET_META";

        default:
            assert(!"Invalid format");
            return "UNKNOWN";
    }
}

const char *bladerf_strerror(int error)
{
    switch (error) {
        case BLADERF_ERR_UNEXPECTED:
            return "An unexpected error occurred";
        case BLADERF_ERR_RANGE:
            return "Provided parameter was out of the allowable range";
        case BLADERF_ERR_INVAL:
            return "Invalid operation or parameter";
        case BLADERF_ERR_MEM:
            return "A memory allocation error occurred";
        case BLADERF_ERR_IO:
            return "File or device I/O failure";
        case BLADERF_ERR_TIMEOUT:
            return "Operation timed out";
        case BLADERF_ERR_NODEV:
            return "No devices available";
        case BLADERF_ERR_UNSUPPORTED:
            return "Operation not supported";
        case BLADERF_ERR_MISALIGNED:
            return "Misaligned flash access";
        case BLADERF_ERR_CHECKSUM:
            return "Invalid checksum";
        case BLADERF_ERR_NO_FILE:
            return "File not found";
        case BLADERF_ERR_UPDATE_FPGA:
            return "An FPGA update is required";
        case BLADERF_ERR_UPDATE_FW:
            return "A firmware update is required";
        case BLADERF_ERR_TIME_PAST:
            return "Requested timestamp is in the past";
        case BLADERF_ERR_QUEUE_FULL:
            return "Could not enqueue data into full queue";
        case BLADERF_ERR_FPGA_OP:
            return "An FPGA operation reported a failure";
        case BLADERF_ERR_PERMISSION:
            return "Insufficient permissions for the requested operation";
        case BLADERF_ERR_WOULD_BLOCK:
            return "The operation would block, but has been requested to be "
                   "non-blocking";
        case BLADERF_ERR_NOT_INIT:
            return "Insufficient initialization for the requested operation";
        case BLADERF_ERR_CALLBACK:
            return "Application stream callback failed";
        case BLADERF_ERR_ABORTED:
            return "Operation aborted by device close";
        case BLADERF_ERR_RX_HOST_STARVED:
            return "RX data lost: host did not drain samples before epoch "
                   "certification (FPGA GPIF timeout)";
        case 0:
            return "Success";
        default:
            return "Unknown error code";
    }
}

const char *bladerf_backend_str(bladerf_backend backend)
{
    return backend2str(backend);
}

void bladerf_log_set_verbosity(bladerf_log_level level)
{
    log_set_verbosity(level);
#if defined(LOG_SYSLOG_ENABLED)
    log_debug("Log verbosity has been set to: %d", level);
#endif
}

void bladerf_set_usb_reset_on_open(bool enabled)
{
#if ENABLE_USB_DEV_RESET_ON_OPEN
    bladerf_usb_reset_device_on_open = enabled;

    log_verbose("USB reset on open %s\n", enabled ? "enabled" : "disabled");
#else
    log_verbose("%s has no effect. "
                "ENABLE_USB_DEV_RESET_ON_OPEN not set at compile-time.\n",
                __FUNCTION__);
#endif
}

/******************************************************************************/
/* Expansion board APIs */
/******************************************************************************/

int bladerf_expansion_attach(struct bladerf *dev, bladerf_xb xb)
{
    int status;
    CHECK_NULL(dev);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->expansion_attach(dev, xb);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_expansion_get_attached(struct bladerf *dev, bladerf_xb *xb)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(xb);
    MUTEX_LOCK(&dev->lock);

    status = dev->board->expansion_get_attached(dev, xb);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/* XB100 */

int bladerf_expansion_gpio_read(struct bladerf *dev, uint32_t *val)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(val);
    MUTEX_LOCK(&dev->lock);

    status = xb100_gpio_read(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_expansion_gpio_write(struct bladerf *dev, uint32_t val)
{
    int status;
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_SHARED_PATH);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = xb100_gpio_write(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_expansion_gpio_masked_write(struct bladerf *dev,
                                        uint32_t mask,
                                        uint32_t val)
{
    int status;
    CHECK_NULL(dev);
    if (mask != 0) {
        status = invalidate_rx_data_before_reconfigure(
            dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_SHARED_PATH);
        if (status != 0) {
            return status;
        }
    }
    MUTEX_LOCK(&dev->lock);

    if (mask != 0) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
            return status;
        }
    }

    status = xb100_gpio_masked_write(dev, mask, val);

    MUTEX_UNLOCK(&dev->lock);
    if (mask != 0) {
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    }
    return status;
}

int bladerf_expansion_gpio_dir_read(struct bladerf *dev, uint32_t *val)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(val);
    MUTEX_LOCK(&dev->lock);

    status = xb100_gpio_dir_read(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_expansion_gpio_dir_write(struct bladerf *dev, uint32_t val)
{
    int status;
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_SHARED_PATH);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = xb100_gpio_dir_write(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_expansion_gpio_dir_masked_write(struct bladerf *dev,
                                            uint32_t mask,
                                            uint32_t val)
{
    int status;
    CHECK_NULL(dev);
    if (mask != 0) {
        status = invalidate_rx_data_before_reconfigure(
            dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_SHARED_PATH);
        if (status != 0) {
            return status;
        }
    }
    MUTEX_LOCK(&dev->lock);

    if (mask != 0) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
            return status;
        }
    }

    status = xb100_gpio_dir_masked_write(dev, mask, val);

    MUTEX_UNLOCK(&dev->lock);
    if (mask != 0) {
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    }
    return status;
}

/* XB200 */

static bool valid_xb200_channel(bladerf_channel ch)
{
    return ch == BLADERF_CHANNEL_RX(0) || ch == BLADERF_CHANNEL_TX(0);
}

static bool valid_xb200_filter(bladerf_xb200_filter filter)
{
    switch (filter) {
        case BLADERF_XB200_50M:
        case BLADERF_XB200_144M:
        case BLADERF_XB200_222M:
        case BLADERF_XB200_CUSTOM:
        case BLADERF_XB200_AUTO_1DB:
        case BLADERF_XB200_AUTO_3DB:
            return true;
        default:
            return false;
    }
}

static bool valid_xb200_path(bladerf_xb200_path path)
{
    return path == BLADERF_XB200_BYPASS || path == BLADERF_XB200_MIX;
}

int bladerf_xb200_set_filterbank(struct bladerf *dev,
                                 bladerf_channel ch,
                                 bladerf_xb200_filter filter)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb200_channel(ch) || !valid_xb200_filter(filter)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_RF_PORT);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = xb200_set_filterbank(dev, ch, filter);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_xb200_get_filterbank(struct bladerf *dev,
                                 bladerf_channel ch,
                                 bladerf_xb200_filter *filter)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb200_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(filter);
    MUTEX_LOCK(&dev->lock);

    status = xb200_get_filterbank(dev, ch, filter);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_xb200_set_path(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_xb200_path path)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb200_channel(ch) || !valid_xb200_path(path)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_RF_PORT);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = xb200_set_path(dev, ch, path);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);
    return status;
}

int bladerf_xb200_get_path(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_xb200_path *path)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb200_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(path);
    MUTEX_LOCK(&dev->lock);

    status = xb200_get_path(dev, ch, path);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/* XB300 */

static bool valid_xb300_trx(bladerf_xb300_trx trx)
{
    return trx == BLADERF_XB300_TRX_TX ||
           trx == BLADERF_XB300_TRX_RX ||
           trx == BLADERF_XB300_TRX_UNSET;
}

static bool valid_xb300_amplifier(bladerf_xb300_amplifier amp)
{
    return amp == BLADERF_XB300_AMP_PA ||
           amp == BLADERF_XB300_AMP_LNA ||
           amp == BLADERF_XB300_AMP_PA_AUX;
}

int bladerf_xb300_set_trx(struct bladerf *dev, bladerf_xb300_trx trx)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb300_trx(trx)) {
        return BLADERF_ERR_INVAL;
    }
    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_SHARED_PATH);
    if (status != 0) {
        return status;
    }
    MUTEX_LOCK(&dev->lock);

    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }

    status = xb300_set_trx(dev, trx);

    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_xb300_get_trx(struct bladerf *dev, bladerf_xb300_trx *trx)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(trx);
    MUTEX_LOCK(&dev->lock);

    status = xb300_get_trx(dev, trx);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_xb300_set_amplifier_enable(struct bladerf *dev,
                                       bladerf_xb300_amplifier amp,
                                       bool enable)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb300_amplifier(amp)) {
        return BLADERF_ERR_INVAL;
    }
    if (amp == BLADERF_XB300_AMP_LNA) {
        status = invalidate_rx_data_before_reconfigure(
            dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_GAIN);
        if (status != 0) {
            return status;
        }
    }
    MUTEX_LOCK(&dev->lock);

    if (amp != BLADERF_XB300_AMP_LNA) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            MUTEX_UNLOCK(&dev->lock);
            return status;
        }
    }

    status = xb300_set_amplifier_enable(dev, amp, enable);

    MUTEX_UNLOCK(&dev->lock);
    if (amp == BLADERF_XB300_AMP_LNA) {
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    }
    return status;
}

int bladerf_xb300_get_amplifier_enable(struct bladerf *dev,
                                       bladerf_xb300_amplifier amp,
                                       bool *enable)
{
    int status;
    CHECK_NULL(dev);
    if (!valid_xb300_amplifier(amp)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_NULL(enable);
    MUTEX_LOCK(&dev->lock);

    status = xb300_get_amplifier_enable(dev, amp, enable);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_xb300_get_output_power(struct bladerf *dev, float *val)
{
    int status;
    CHECK_NULL(dev);
    CHECK_NULL(val);
    MUTEX_LOCK(&dev->lock);

    status = xb300_get_output_power(dev, val);

    MUTEX_UNLOCK(&dev->lock);
    return status;
}

/******************************************************************************/
/* Features */
/******************************************************************************/

static const char *feature2str(bladerf_feature feature)
{
    switch (feature) {
        case BLADERF_FEATURE_DEFAULT: return "DEFAULT";
        case BLADERF_FEATURE_OVERSAMPLE: return "OVERSAMPLE";
        default: return "UNKNOWN FEATURE";
    }
}

static int validate_board_compatibility(const char *board_name, bladerf_feature feature)
{
    if (strcmp(board_name, "bladerf2") != 0 && feature == BLADERF_FEATURE_OVERSAMPLE) {
        log_error("BladeRF2 required for %s feature\n", feature2str(feature));
        return BLADERF_ERR_UNSUPPORTED;
    }
    return 0;
}

int bladerf_enable_feature(struct bladerf *dev, bladerf_feature feature, bool enable)
{
    log_verbose("%s feature %s\n", enable ? "Enabling" : "Disabling", feature2str(feature));
    int status;
    CHECK_NULL(dev);
    if (feature != BLADERF_FEATURE_DEFAULT &&
        feature != BLADERF_FEATURE_OVERSAMPLE) {
        return BLADERF_ERR_INVAL;
    }

    const char *board_name = bladerf_get_board_name(dev);

    if (enable) {
        status = validate_board_compatibility(board_name, feature);
        if (status != 0) {
            return status;
        }
    }

    status = invalidate_rx_data_before_reconfigure(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_FEATURE);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    status = invalidate_tx_data_before_reconfigure(dev);
    if (status != 0) {
        MUTEX_UNLOCK(&dev->lock);
        rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
        return status;
    }
    dev->feature = enable ? feature : BLADERF_FEATURE_DEFAULT;
    MUTEX_UNLOCK(&dev->lock);

    rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return 0;
}

int bladerf_get_feature(struct bladerf *dev, bladerf_feature* feature)
{
    CHECK_NULL(dev);
    CHECK_NULL(feature);
    MUTEX_LOCK(&dev->lock);
    *feature = dev->feature;
    MUTEX_UNLOCK(&dev->lock);

    return 0;
}

static int bladerf_set_oversample_register_config_locked(
    struct bladerf *dev) {
    static const struct {
        uint16_t address;
        uint8_t value;
    } registers[] = {
        { 0x003, 0xd4 }, /* OC register */
        { 0x002, 0xc0 }, /* TX enable and filter control */
        { 0x0c2, 0x9f }, { 0x0c3, 0x9f }, { 0x0c4, 0x9f },
        { 0x0c5, 0x9f }, { 0x0c6, 0x9f }, { 0x0c7, 0x00 },
        { 0x0c8, 0x00 }, { 0x0c9, 0x00 },
        { 0x1e0, 0x00 }, { 0x1e1, 0x00 }, { 0x1e2, 0x00 },
        { 0x1e3, 0x00 }, { 0x1e4, 0x00 }, { 0x1e5, 0x00 },
        { 0x1e6, 0x00 }, { 0x1e7, 0x00 }, { 0x1e8, 0x00 },
        { 0x1e9, 0x00 }, { 0x1ea, 0x00 }, { 0x1eb, 0x00 },
        { 0x1ec, 0x00 }, { 0x1ed, 0x00 }, { 0x1ee, 0x00 },
        { 0x1ef, 0x00 },
        { 0x3f6, 0x03 }, /* BIST data-port test configuration */
    };
    const char *board_name;
    int status;

    CHECK_NULL(dev);
    board_name = bladerf_get_board_name(dev);

    if (strcmp(board_name, "bladerf2") != 0) {
        log_error("Oversample register config only applicable\n"
                  "for the bladeRF 2.0");

        return BLADERF_ERR_UNSUPPORTED;
    }

    if (dev->board->set_rfic_register_reserved == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    /* The caller already owns dev->lock and the shared RF transition
     * reservation. Keep this multi-register preset atomic with the sample
     * rate change instead of recursively calling public setters. */
    for (size_t i = 0; i < ARRAY_SIZE(registers); ++i) {
        status = dev->board->set_rfic_register_reserved(
            dev, registers[i].address, registers[i].value);
        if (status != 0) {
            log_error("Oversample RFIC register write failed at 0x%03x: %s\n",
                      registers[i].address, bladerf_strerror(status));
            return status;
        }
    }

    return 0;
}

/******************************************************************************/
/* Calibration */
/******************************************************************************/

int bladerf_load_gain_calibration(struct bladerf *dev, bladerf_channel ch, const char* cal_file_loc)
{
    CHECK_NULL(dev);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    int status = 0;
    const char *board_name;
    char *full_path = NULL;
    char *full_path_bin = NULL;
    char *ext;
    bool lock_held = false;
    bool rx_reserved = false;
    bladerf_gain gain_target_after_load;
    size_t filename_len = PATH_MAX;
    char *filename = (char *)calloc(1, filename_len + 1);
    CHECK_NULL(filename);

    log_debug("Loading gain calibration\n");
    MUTEX_LOCK(&dev->lock);
    lock_held = true;

    board_name = bladerf_get_board_name(dev);
    if (strcmp(board_name, "bladerf2") != 0) {
        log_error("Gain calibration unsupported on this device: %s\n", board_name);
        status = BLADERF_ERR_UNSUPPORTED;
        goto error;
    }

    if (cal_file_loc != NULL) {
        if (strlen(cal_file_loc) >= filename_len) {
            log_error("Gain calibration path is too long (%zu >= %zu)\n",
                      strlen(cal_file_loc), filename_len);
            status = BLADERF_ERR_INVAL;
            goto error;
        }
        strcpy(filename, cal_file_loc);
    } else {
        log_debug("No calibration file specified, using serial number\n");
        strcpy(filename, dev->ident.serial);
        filename_len -= strlen(filename);

        if (BLADERF_CHANNEL_IS_TX(ch))
            strncat(filename, "_tx_gain_cal.tbl", filename_len);
        else
            strncat(filename, "_rx_gain_cal.tbl", filename_len);
    }

    full_path = file_find(filename);
    if (full_path == NULL) {
        log_error("Failed to find gain calibration file: %s\n", filename);
        status = BLADERF_ERR_NO_FILE;
        goto error;
    }
    log_debug("Gain calibration file found: %s\n", full_path);

    /** Convert to binary format if CSV */
    full_path_bin = (char*)malloc(strlen(full_path) + 1);
    if (full_path_bin == NULL) {
        status = BLADERF_ERR_MEM;
        goto error;
    }
    strcpy(full_path_bin, full_path);
    ext = strstr(full_path_bin, ".csv");
    if (ext) {
        log_debug("Converting gain calibration to binary format\n");
        strcpy(ext, ".tbl");
        status = gain_cal_csv_to_bin(dev, full_path, full_path_bin, ch);
        if (status != 0) {
            log_error("Failed to convert csv to binary: %s -> %s\n",
                full_path, full_path_bin);
            status = EXIT_FAILURE;
            goto error;
        }
    }

    /* Loading replaces the table and the subsequent gain reset applies that
     * table to RFIC state. Fence the affected RX/TX data before publishing
     * either change, then keep the reservation through the gain write. */
    MUTEX_UNLOCK(&dev->lock);
    lock_held = false;
    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_GAIN);
    if (status != 0) {
        goto error;
    }
    rx_reserved = true;

    MUTEX_LOCK(&dev->lock);
    lock_held = true;
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        status = invalidate_tx_data_before_reconfigure(dev);
        if (status != 0) {
            goto error;
        }
    }
    status = load_gain_calibration(dev, ch, full_path_bin);
    if (status != 0) {
        log_error("Failed to load calibration\n");
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }

    gain_target_after_load = dev->gain_tbls[ch].gain_target;
    /* The lock-held helper applies the loaded correction and restores the
     * gain mode it observed. No transition can certify RX between these
     * operations because the setter reservation remains active. */
    status = set_gain_locked(dev, ch, gain_target_after_load, false, NULL);
    if (status != 0) {
        log_error("%s: Failed to reset gain.\n", __FUNCTION__);
        goto error;
    }

error:
    if (full_path)
        free(full_path);
    if (full_path_bin)
        free(full_path_bin);
    if (filename)
        free(filename);

    if (lock_held) {
        MUTEX_UNLOCK(&dev->lock);
    }
    if (rx_reserved) {
        rx_reconfigure_complete(dev, ch);
    }
    return status;
}

int bladerf_enable_gain_calibration(struct bladerf *dev, bladerf_channel ch, bool en)
{
    CHECK_NULL(dev);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    int status;
    bool previous_enabled;
    bool gain_applied = false;
    bladerf_gain gain_target;

    MUTEX_LOCK(&dev->lock);
    if (dev->gain_tbls[ch].state == BLADERF_GAIN_CAL_UNINITIALIZED) {
        log_warning("%s: Gain calibration not loaded\n", __FUNCTION__);
        MUTEX_UNLOCK(&dev->lock);
        return 0;
    }
    MUTEX_UNLOCK(&dev->lock);

    status = invalidate_rx_data_before_reconfigure(
        dev, ch, BLADERF_RF_INVALIDATE_GAIN);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    if (dev->gain_tbls[ch].state == BLADERF_GAIN_CAL_UNINITIALIZED) {
        /* The table became unavailable after the preflight check. Do not
         * mutate device configuration or leave the setter reservation held. */
        status = 0;
    } else {
        status = 0;
        if (BLADERF_CHANNEL_IS_TX(ch)) {
            status = invalidate_tx_data_before_reconfigure(dev);
        }
        if (status == 0) {
            previous_enabled = dev->gain_tbls[ch].enabled;
            gain_target = dev->gain_tbls[ch].gain_target;
            dev->gain_tbls[ch].enabled = en;
            status = set_gain_locked(dev, ch, gain_target, false,
                                     &gain_applied);
            if (status != 0 && !gain_applied) {
                /* A failed gain write must not publish a calibration policy
                 * that the hardware never received. RX/TX stays fenced until
                 * the failed operation has been recovered. */
                dev->gain_tbls[ch].enabled = previous_enabled;
            }
        }
    }
    MUTEX_UNLOCK(&dev->lock);
    rx_reconfigure_complete(dev, ch);

    if (status != 0) {
        log_error("%s: Failed to reset gain.\n", __FUNCTION__);
        return status;
    }

    return status;
}

int bladerf_print_gain_calibration(struct bladerf *dev, bladerf_channel ch, bool with_entries)
{
    CHECK_NULL(dev);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    int status = 0;
    const char *board_name;
    struct bladerf_gain_cal_tbl table = {0};

    board_name = bladerf_get_board_name(dev);
    if (strcmp(board_name, "bladerf2") != 0) {
        log_error("Gain calibration unsupported on this device: %s\n", board_name);
        status = BLADERF_ERR_UNSUPPORTED;
        goto error;
    }

    status = bladerf_get_gain_calibration_copy(dev, ch, &table);
    if (status != 0) {
        bool uninitialized;
        MUTEX_LOCK(&dev->lock);
        uninitialized = dev->gain_tbls[ch].state ==
                        BLADERF_GAIN_CAL_UNINITIALIZED;
        MUTEX_UNLOCK(&dev->lock);
        if (!uninitialized) {
            goto error;
        }
        printf("Gain Calibration [%s]: uninitialized\n", channel2str(ch));
        return 0;
    }

    printf("Gain Calibration [%s]: loaded\n", channel2str(ch));
    printf("  Status: %s\n", table.enabled ? "enabled" : "disabled");
    printf("  Version: %i.%i.%i\n",
        table.version.major, table.version.minor, table.version.patch);
    printf("  Number of Entries: %u\n", table.n_entries);
    printf("  Start Frequency: %" PRIu64 " Hz\n", table.start_freq);
    printf("  Stop Frequency: %" PRIu64 " Hz\n", table.stop_freq);
    printf("  File Path: %s\n", table.file_path != NULL ? table.file_path : "");

    if (with_entries) {
        for (size_t i = 0; i < table.n_entries; i++) {
            printf("%" PRIu64 ",%f\n", table.entries[i].freq,
                   table.entries[i].gain_corr);
        }
    }

error:
    bladerf_free_gain_calibration_copy(&table);
    return status;
}

int bladerf_get_gain_calibration(struct bladerf *dev, bladerf_channel ch, const struct bladerf_gain_cal_tbl **tbl)
{
    CHECK_NULL(dev, tbl);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);

    if (dev->gain_tbls[ch].state != BLADERF_GAIN_CAL_LOADED) {
        log_error("%s: Gain calibration not loaded\n", __FUNCTION__);
        MUTEX_UNLOCK(&dev->lock);
        return BLADERF_ERR_UNEXPECTED;
    }

    *tbl = &(dev->gain_tbls[ch]);

    MUTEX_UNLOCK(&dev->lock);
    return 0;
}

int bladerf_get_gain_calibration_copy(
    struct bladerf *dev, bladerf_channel ch,
    struct bladerf_gain_cal_tbl *copy)
{
    const struct bladerf_gain_cal_tbl *source;
    size_t path_length = 0;
    int status = 0;

    CHECK_NULL(dev, copy);
    memset(copy, 0, sizeof(*copy));
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }

    MUTEX_LOCK(&dev->lock);
    source = &dev->gain_tbls[ch];
    if (source->state != BLADERF_GAIN_CAL_LOADED) {
        status = BLADERF_ERR_UNEXPECTED;
        goto unlock;
    }

    *copy = *source;
    copy->entries = NULL;
    copy->file_path = NULL;

    if (source->n_entries != 0) {
        if (source->entries == NULL) {
            status = BLADERF_ERR_UNEXPECTED;
            goto unlock;
        }
        copy->entries = calloc(source->n_entries, sizeof(*copy->entries));
        if (copy->entries == NULL) {
            status = BLADERF_ERR_MEM;
            goto unlock;
        }
        memcpy(copy->entries, source->entries,
               source->n_entries * sizeof(*copy->entries));
    }

    if (source->file_path != NULL) {
        while (path_length < source->file_path_len &&
               source->file_path[path_length] != '\0') {
            path_length++;
        }
        copy->file_path = malloc(path_length + 1);
        if (copy->file_path == NULL) {
            status = BLADERF_ERR_MEM;
            goto unlock;
        }
        memcpy(copy->file_path, source->file_path, path_length);
        copy->file_path[path_length] = '\0';
        copy->file_path_len = path_length;
    }

unlock:
    MUTEX_UNLOCK(&dev->lock);
    if (status != 0) {
        bladerf_free_gain_calibration_copy(copy);
    }
    return status;
}

void bladerf_free_gain_calibration_copy(struct bladerf_gain_cal_tbl *copy)
{
    if (copy == NULL) {
        return;
    }
    free(copy->entries);
    free(copy->file_path);
    memset(copy, 0, sizeof(*copy));
}

int bladerf_get_gain_target(struct bladerf *dev, bladerf_channel ch, int *gain_target)
{
    int status = 0;
    CHECK_NULL(dev, gain_target);
    if (!valid_gain_cal_channel(ch)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    bladerf_frequency current_frequency;
    struct bladerf_gain_cal_tbl *cal_table = &dev->gain_tbls[ch];
    struct bladerf_gain_cal_entry current_entry;
    bladerf_gain current_gain;
    bladerf_gain_mode gain_mode;


    if (dev->gain_tbls[ch].state == BLADERF_GAIN_CAL_UNINITIALIZED) {
        log_error("Gain calibration not loaded\n");
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }

    if (BLADERF_CHANNEL_IS_TX(ch) == true) {
        *gain_target = cal_table->gain_target;
        goto error;
    }

    CHECK_STATUS(dev->board->get_gain_mode(dev, ch, &gain_mode));

    if (gain_mode == BLADERF_GAIN_MGC) {
        *gain_target = cal_table->gain_target;
        goto error;
    }

    CHECK_STATUS(dev->board->get_gain(dev, ch, &current_gain));
    CHECK_STATUS(dev->board->get_frequency(dev, ch, &current_frequency));
    CHECK_STATUS(get_gain_cal_entry(cal_table, current_frequency, &current_entry));
    *gain_target = current_gain + current_entry.gain_corr;

error:
    MUTEX_UNLOCK(&dev->lock);
    return status;
}
