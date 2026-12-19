/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2017-2018 Nuand LLC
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

#include <string.h>
#include <limits.h>
#include <time.h>
#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
#include <errno.h>
#include <stdlib.h>
#endif
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
#include <stdlib.h>
#endif

#include <libbladeRF.h>

#include "bladeRF.h"
#include "host_config.h"
#include "helpers/timeout.h"

#include "log.h"
#define LOGGER_ID_STRING
#include "logger_id.h"
#include "rel_assert.h"

#include "backend/usb/nios_access.h"
#include "nios_pkt_16x64.h"
#include "nios_pkt_retune2.h"
#include "nios_pkt_8x32.h"
#include "../bladerf1/flash.h"
#include "board/board.h"
#include "capabilities.h"
#include "rx_spatial_fir_policy.h"
#include "rate_fir_policy.h"
#include "compatibility.h"

#include "ad936x.h"
#include "ad936x_helpers.h"
#include "rx_loss_counter_policy.h"
#include "axi_adc_core.h"

#include "driver/fpga_trigger.h"
#include "driver/fx3_fw.h"
#include "driver/ina219.h"
#include "driver/spi_flash.h"

#include "backend/backend_config.h"
#include "backend/usb/usb.h"

#include "streaming/async.h"
#include "streaming/metadata.h"
#include "streaming/sync.h"


/* no_os_axi_io has no context parameter; bind the device around direct ADI
 * calls that reach AXI, just as the host RFIC callbacks do. */
extern void bladerf2_axi_io_set_dev(struct bladerf *dev);

#include "conversions.h"
#include "devinfo.h"
#include "helpers/file.h"
#include "helpers/version.h"
#include "helpers/wallclock.h"
#include "iterators.h"
#include "version.h"

#include "bladerf2_common.h"
#include "common.h"
#include "rf_transition_policy.h"
#include "retune2_token_policy.h"
#include "rfic_rssi_policy.h"
#include "nios_ram_policy.h"

static uint64_t bladerf2_monotonic_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}


/******************************************************************************/
/* Forward declarations */
/******************************************************************************/

static int bladerf2_read_flash_vctcxo_trim(struct bladerf *dev, uint16_t *trim);
static int bladerf2_set_pll_refclk_internal(struct bladerf *dev,
                                            bladerf_frequency frequency,
                                            bool rx_reconfiguration_reserved);
static int bladerf2_set_sample_rate(struct bladerf *dev,
                                    bladerf_channel ch,
                                    bladerf_sample_rate rate,
                                    bladerf_sample_rate *actual);
static int bladerf2_tx_rf_config_change_begin(
    struct bladerf *dev, struct bladerf2_board_data *board_data);
static int bladerf2_tx_config_change_begin(struct bladerf *dev);
static int bladerf2_set_rfic_register_reserved(struct bladerf *dev,
                                               uint16_t address,
                                               uint8_t val);
static bool bladerf2_rx_retune_blocks_rf_config(
    struct bladerf2_board_data *board_data);
static int bladerf2_cancel_scheduled_retunes(struct bladerf *dev,
                                             bladerf_channel ch);


/******************************************************************************/
/* Constants */
/******************************************************************************/

// clang-format off

/* REFIN frequency range */
static struct bladerf_range const bladerf2_pll_refclk_range = {
    FIELD_INIT(.min, 5000000),
    FIELD_INIT(.max, 300000000),
    FIELD_INIT(.step, 1),
    FIELD_INIT(.scale, 1),
};

/* Loopback modes */
static struct bladerf_loopback_modes const bladerf2_loopback_modes[] = {
    {
        FIELD_INIT(.name, "none"),
        FIELD_INIT(.mode, BLADERF_LB_NONE)
    },
    {
        FIELD_INIT(.name, "firmware"),
        FIELD_INIT(.mode, BLADERF_LB_FIRMWARE)
    },
    {
        FIELD_INIT(.name, "rf_bist"),
        FIELD_INIT(.mode, BLADERF_LB_RFIC_BIST)
    },
};
// clang-format on


/******************************************************************************/
/* Low-level Initialization */
/******************************************************************************/

/* An INA219 failure aborts the open, so no handle is left to read the
 * controller state with; log it from here. Gateware without the read
 * answers FPGA_OP, which is logged too. */
static void bladerf2_log_nios_i2c_diag(struct bladerf *dev)
{
    uint32_t v[NIOS_PKT_8x32_I2C_DIAG_RECOVERY + 1] = { 0 };
    uint8_t field;
    int status = 0;

    for (field = 0; field <= NIOS_PKT_8x32_I2C_DIAG_RECOVERY; ++field) {
        status = nios_i2c_diag_read(dev, field, &v[field]);
        if (status != 0) {
            break;
        }
    }
    log_error("NIOS I2C diag: status=%d regs=0x%08x core=0x%08x "
              "failure=0x%08x failures=%u recovery=0x%08x\n",
              status, v[NIOS_PKT_8x32_I2C_DIAG_REGS],
              v[NIOS_PKT_8x32_I2C_DIAG_CORE],
              v[NIOS_PKT_8x32_I2C_DIAG_FAILURE],
              v[NIOS_PKT_8x32_I2C_DIAG_FAILURES],
              v[NIOS_PKT_8x32_I2C_DIAG_RECOVERY]);
}

static int _bladerf2_initialize(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_version required_fw_version, required_fpga_version;
    int status;

    /* Test for uninitialized dev struct */
    NULL_CHECK(dev);
    NULL_CHECK(dev->board_data);

    /* Initialize board_data struct and members */
    board_data = dev->board_data;

    /* Read FPGA version */
    CHECK_STATUS(
        dev->backend->get_fpga_version(dev, &board_data->fpga_version));

    log_verbose("Read FPGA version: %s\n", board_data->fpga_version.describe);

    /* Determine FPGA capabilities */
    board_data->capabilities |=
        bladerf2_get_fpga_capabilities(&board_data->fpga_version);

    log_verbose("Capability mask after FPGA load: 0x%016" PRIx64 "\n",
                board_data->capabilities);

    /* If the FPGA version check fails, just warn, but don't error out.
     *
     * If an error code caused this function to bail out, it would prevent a
     * user from being able to unload and reflash a bitstream being
     * "autoloaded" from SPI flash. */
    status =
        version_check(&bladerf2_fw_compat_table, &bladerf2_fpga_compat_table,
                      &board_data->fw_version, &board_data->fpga_version,
                      &required_fw_version, &required_fpga_version);
    if (status < 0) {
#if LOGGING_ENABLED
        if (BLADERF_ERR_UPDATE_FPGA == status) {
            log_error(
                "FPGA v%u.%u.%u was detected. Firmware v%u.%u.%u "
                "requires FPGA v%u.%u.%u or later. Please load a "
                "different FPGA version before continuing.\n\n",
                board_data->fpga_version.major, board_data->fpga_version.minor,
                board_data->fpga_version.patch, board_data->fw_version.major,
                board_data->fw_version.minor, board_data->fw_version.patch,
                required_fpga_version.major, required_fpga_version.minor,
                required_fpga_version.patch);
        } else if (BLADERF_ERR_UPDATE_FW == status) {
            log_error(
                "FPGA v%u.%u.%u was detected, which requires firmware "
                "v%u.%u.%u or later. The device firmware is currently "
                "v%u.%u.%u. Please upgrade the device firmware before "
                "continuing.\n\n",
                board_data->fpga_version.major, board_data->fpga_version.minor,
                board_data->fpga_version.patch, required_fw_version.major,
                required_fw_version.minor, required_fw_version.patch,
                board_data->fw_version.major, board_data->fw_version.minor,
                board_data->fw_version.patch);
        }
#endif

        if (version_greater_or_equal(&board_data->fw_version, &FW_LARGER_BUFFER_VERSION) &&
            version_less_than(&board_data->fpga_version, &FPGA_LARGER_BUFFER_VERSION)) {
            return BLADERF_ERR_UPDATE_FPGA;
        }

        if (version_greater_or_equal(&board_data->fpga_version, &FPGA_LARGER_BUFFER_VERSION) &&
            version_less_than(&board_data->fw_version, &FW_LARGER_BUFFER_VERSION)) {
            return BLADERF_ERR_UPDATE_FW;
        }
    }

    /* Set FPGA packet protocol */
    CHECK_STATUS(
        dev->backend->set_fpga_protocol(dev, BACKEND_FPGA_PROTOCOL_NIOSII));

    /* FX3 SYS_RST resets the command UART/session but deliberately leaves
     * NIOS running. A process that exited without close may therefore leave
     * an accepted RETUNE2 operation owning the AD9361. Reconcile both
     * directions immediately after protocol/capability validation, before
     * any further NIOS work or RFIC initialization. The clear path waits for
     * an in-flight PLL/TXQ owner to reach its real terminal state, so its
     * acknowledged completion is the ownership barrier. */
    if (have_cap(board_data->capabilities, BLADERF_CAP_SCHEDULED_RETUNE)) {
        CHECK_STATUS(dev->backend->retune2(
            dev, BLADERF_CHANNEL_RX(0), NIOS_PKT_RETUNE2_CLEAR_QUEUE,
            0, 0, 0, 0, 0));
        CHECK_STATUS(dev->backend->retune2(
            dev, BLADERF_CHANNEL_TX(0), NIOS_PKT_RETUNE2_CLEAR_QUEUE,
            0, 0, 0, 0, 0));
    }

    /* Initialize INA219 after the NIOS work queue has been reconciled. */
    status = ina219_init(dev, ina219_r_shunt);
    if (status < 0) {
        bladerf2_log_nios_i2c_diag(dev);
        return status;
    }

    /* Set tuning mode. This will trigger initialization of the RFIC.
     *
     * RFIC initialization consists of:
     *  - RFFE register initialization
     *  - RFIC initialization
     *  - Setting initial frequency
     *  - Setting up FIR filters
     *  - Disabling RX and TX on the RFIC
     *  - Muting the TX
     */
    CHECK_STATUS(dev->board->set_tuning_mode(dev, default_tuning_mode(dev)));

    /* Update device state */
    /* Initialize VCTCXO trim DAC to stored value */
    uint16_t *trimval = &(board_data->trimdac_stored_value);

    CHECK_STATUS(bladerf2_read_flash_vctcxo_trim(dev, trimval));
    CHECK_STATUS(dev->backend->ad56x1_vctcxo_trim_dac_write(dev, *trimval));

    board_data->trim_source = TRIM_SOURCE_TRIM_DAC;

    /* Configure PLL */
    bool rx_reconfiguration_reserved;
    WITH_MUTEX(&dev->lock, {
        rx_reconfiguration_reserved = board_data->rf_transition_setter_active;
    });
    if (rx_reconfiguration_reserved) {
        /* bladerf_load_fpga() owns this reservation across the image reload
         * and RFIC reinitialization. Re-entering the public setter here would
         * try to reserve RX a second time and fail closed with WOULD_BLOCK. */
        CHECK_STATUS(bladerf2_set_pll_refclk_internal(
            dev, BLADERF_REFIN_DEFAULT, true));
    } else {
        CHECK_STATUS(bladerf_set_pll_refclk(dev, BLADERF_REFIN_DEFAULT));
    }

    /* Reset current quick tune profile number */
    memset(board_data->quick_tune_rx_used, 0,
           sizeof(board_data->quick_tune_rx_used));
    memset(board_data->quick_tune_tx_used, 0,
           sizeof(board_data->quick_tune_tx_used));

    CHECK_STATUS(bladerf2_rx_fault_monitor_start(dev));

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->rfic_frequency_model_known = true;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    /* Publish initialized only after every RFIC/clock/monitor setup stage is
     * complete. FPGA reload uses STATE_FPGA_LOADED as its lifecycle fence, so
     * thread-safe board APIs cannot enter during the tail of reinitialization. */
    MUTEX_LOCK(&dev->lock);
    board_data->state = STATE_INITIALIZED;
    MUTEX_UNLOCK(&dev->lock);

    log_debug("%s: complete\n", __FUNCTION__);

    return 0;
}

/* Detect epoch-tag support only after stale scheduled-retune cleanup. The
 * contract stays off until a transition requests BLADERF_RF_REQUIRE_EPOCH_VALID:
 * stock clients (sync_config/enable_module/sync_rx) keep upstream semantics. */
static int bladerf2_rx_sfir_probe(struct bladerf *dev);

static int bladerf2_rx_epoch_contract_probe(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t status_word = 0;
    bool supported = false;
    int status = nios_rx_epoch_status_read(dev, &status_word);

    if (status == 0) {
        supported = (status_word &
                     NIOS_PKT_8x32_RX_EPOCH_STATUS_META_ENABLED) != 0;
    } else if (status != BLADERF_ERR_UNSUPPORTED) {
        return status;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->rf_transition_epoch_contract_enabled = false;
    board_data->rf_transition_epoch_certified = false;
    board_data->rf_transition_first_valid_timestamp = 0;
    if (supported) {
        board_data->rf_transition_epoch_id = (uint8_t)(
            (status_word >> NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
            NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    return 0;
}


/******************************************************************************
 *                        Generic Board Functions                             *
 ******************************************************************************/

/******************************************************************************/
/* Matches */
/******************************************************************************/

static bool bladerf2_matches(struct bladerf *dev)
{
    NULL_CHECK(dev);
    NULL_CHECK(dev->backend);

    uint16_t vid, pid;
    int status;

    status = dev->backend->get_vid_pid(dev, &vid, &pid);
    if (status < 0) {
        log_error("%s: get_vid_pid returned status %s\n", __FUNCTION__,
                  bladerf_strerror(status));
        return false;
    }

    if (USB_NUAND_VENDOR_ID == vid && USB_NUAND_BLADERF2_PRODUCT_ID == pid) {
        return true;
    }

    return false;
}


/******************************************************************************/
/* Open/close */
/******************************************************************************/

/* The image the open path loads when the FPGA is unconfigured: the first
 * hostedx<size>.rbf in the libbladeRF search path. *path is NULL if none
 * exists; the caller frees it. */
static int bladerf2_find_fpga_image(bladerf_fpga_size fpga_size, char **path)
{
    *path = NULL;
    switch (fpga_size) {
        case BLADERF_FPGA_A4:
            *path = file_find("hostedxA4.rbf");
            break;

        case BLADERF_FPGA_A5:
            *path = file_find("hostedxA5.rbf");
            break;

        case BLADERF_FPGA_A9:
            *path = file_find("hostedxA9.rbf");
            break;

        case BLADERF_FPGA_UNKNOWN:
            /* The size lives in the flash calibration region, and a board
             * whose calibration region has gone unreadable reports
             * UNKNOWN forever. This used to return outright, leaving such
             * a board with no gateware at all -- it could not even load
             * the stock image sitting in the search path.
             *
             * There are only three sizes for this board, so try each
             * name. Guessing the file name is safe; guessing the CONTENT
             * is not, and we do not: load_fpga rejects a bitstream that
             * does not match the device. */
            log_warning("Unknown FPGA size; trying each known image "
                        "name in the search path.\n");
            *path = file_find("hostedxA4.rbf");
            if (NULL == *path) {
                *path = file_find("hostedxA5.rbf");
            }
            if (NULL == *path) {
                *path = file_find("hostedxA9.rbf");
            }
            break;

        default:
            log_error("%s: invalid FPGA size: %d\n", __FUNCTION__,
                      fpga_size);
            return BLADERF_ERR_UNEXPECTED;
    }
    return 0;
}

static int bladerf2_open(struct bladerf *dev, struct bladerf_devinfo *devinfo)
{
    NULL_CHECK(dev);
    NULL_CHECK(dev->backend);

    struct bladerf2_board_data *board_data;
    struct bladerf_version required_fw_version;
    char *full_path;
    bladerf_dev_speed usb_speed;
    bool use_legacy_msg_size = false;
    size_t i;
    int ready, status;

    size_t const MAX_RETRIES = 30;

    /* Allocate board data */
    board_data = calloc(1, sizeof(struct bladerf2_board_data));
    if (NULL == board_data) {
        RETURN_ERROR_STATUS("calloc board_data", BLADERF_ERR_MEM);
    }
    dev->board_data = board_data;
    /* calloc's zero value is HOST, but no RFIC owner has been adopted yet.
     * Force set_tuning_mode() during first initialization to release any
     * FPGA-side owner left by a prior process before host initialization. */
    board_data->tuning_mode = (bladerf_tuning_mode)-1;
    board_data->rx_gain_table_planned = NIOS_PKT_RETUNE2_GT_UNKNOWN;
    status = MUTEX_INIT(&board_data->rx_async_epoch_lock);
    if (status != THREAD_SUCCESS) {
        free(board_data);
        dev->board_data = NULL;
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->rx_async_epoch_lock_initialized = true;
    status = MUTEX_INIT(&board_data->tx_loss_counter_lock);
    if (status != THREAD_SUCCESS) {
        MUTEX_DESTROY(&board_data->rx_async_epoch_lock);
        board_data->rx_async_epoch_lock_initialized = false;
        free(board_data);
        dev->board_data = NULL;
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->tx_loss_counter_lock_initialized = true;
    status = COND_INIT(&board_data->rx_async_epoch_cond);
    if (status != THREAD_SUCCESS) {
        MUTEX_DESTROY(&board_data->tx_loss_counter_lock);
        board_data->tx_loss_counter_lock_initialized = false;
        MUTEX_DESTROY(&board_data->rx_async_epoch_lock);
        board_data->rx_async_epoch_lock_initialized = false;
        free(board_data);
        dev->board_data = NULL;
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->rx_async_epoch_cond_initialized = true;
    status = MUTEX_INIT(&board_data->rf_transition_event_lock);
    if (status != THREAD_SUCCESS) {
        COND_DESTROY(&board_data->rx_async_epoch_cond);
        board_data->rx_async_epoch_cond_initialized = false;
        MUTEX_DESTROY(&board_data->tx_loss_counter_lock);
        board_data->tx_loss_counter_lock_initialized = false;
        MUTEX_DESTROY(&board_data->rx_async_epoch_lock);
        board_data->rx_async_epoch_lock_initialized = false;
        free(board_data);
        dev->board_data = NULL;
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->rf_transition_event_lock_initialized = true;
    board_data->phy = NULL;
    board_data->rfic_init_params = (void *)&bladerf2_rfic_init_params;

    /* Allocate flash architecture */
    dev->flash_arch = calloc(1, sizeof(struct bladerf_flash_arch));
    if (NULL == dev->flash_arch) {
        return BLADERF_ERR_MEM;
    }

    /* Initialize board data */
    board_data->fpga_version.describe = board_data->fpga_version_str;
    board_data->fw_version.describe   = board_data->fw_version_str;

    board_data->module_format[BLADERF_RX] = -1;
    board_data->module_format[BLADERF_TX] = -1;

    dev->flash_arch->status          = STATUS_FLASH_UNINITIALIZED;
    dev->flash_arch->manufacturer_id = 0x0;
    dev->flash_arch->device_id       = 0x0;

    board_data->rfic_reset_on_close = false;

    /* Read firmware version */
    CHECK_STATUS(dev->backend->get_fw_version(dev, &board_data->fw_version));

    log_verbose("Read Firmware version: %s\n", board_data->fw_version.describe);

    /* Determine firmware capabilities */
    board_data->capabilities |=
        bladerf2_get_fw_capabilities(&board_data->fw_version);

    log_verbose("Capability mask before FPGA load: 0x%016" PRIx64 "\n",
                board_data->capabilities);

    /* Update device state */
    board_data->state = STATE_FIRMWARE_LOADED;

    /* Wait until firmware is ready */
    for (i = 0; i < MAX_RETRIES; i++) {
        ready = dev->backend->is_fw_ready(dev);
        if (ready != 1) {
            if (0 == i) {
                log_info("Waiting for device to become ready...\n");
            } else {
                log_debug("Retry %02u/%02u.\n", i + 1, MAX_RETRIES);
            }
            usleep(1000000);
        } else {
            break;
        }
    }

    if (ready != 1) {
        RETURN_ERROR_STATUS("is_fw_ready", BLADERF_ERR_TIMEOUT);
    }

    /* Determine data message size */
    CHECK_STATUS(dev->backend->get_device_speed(dev, &usb_speed));

    use_legacy_msg_size = version_less_than(&board_data->fw_version, &FW_LARGER_BUFFER_VERSION);
    switch (usb_speed) {
        case BLADERF_DEVICE_SPEED_SUPER:
            board_data->msg_size = USB_MSG_SIZE_SS;
            if (use_legacy_msg_size)
                board_data->msg_size = USB_MSG_SIZE_SS_LEGACY;
            break;

        case BLADERF_DEVICE_SPEED_HIGH:
            board_data->msg_size = USB_MSG_SIZE_HS;
            if (use_legacy_msg_size)
                board_data->msg_size = USB_MSG_SIZE_HS_LEGACY;
            break;

        default:
            log_error("%s: unsupported device speed (%d)\n", __FUNCTION__,
                      usb_speed);
            return BLADERF_ERR_UNSUPPORTED;
    }

    log_debug("Size of a host<->FPGA message: %zu bytes\n", board_data->msg_size);
    if (use_legacy_msg_size) {
        log_warning("Using legacy message size. Consider upgrading firmware >= v%u.%u.%u and fpga >= v%u.%u.%u\n",
            FW_LARGER_BUFFER_VERSION.major, FW_LARGER_BUFFER_VERSION.minor, FW_LARGER_BUFFER_VERSION.patch,
            FPGA_LARGER_BUFFER_VERSION.major, FPGA_LARGER_BUFFER_VERSION.minor, FPGA_LARGER_BUFFER_VERSION.patch);
    }

    /* Verify that we have a sufficent firmware version before continuing. */
    status = version_check_fw(&bladerf2_fw_compat_table,
                              &board_data->fw_version, &required_fw_version);
    if (status != 0) {
#ifdef LOGGING_ENABLED
        if (BLADERF_ERR_UPDATE_FW == status) {
            log_warning("Firmware v%u.%u.%u was detected. libbladeRF v%s "
                        "requires firmware v%u.%u.%u or later. An upgrade via "
                        "the bootloader is required.\n\n",
                        &board_data->fw_version.major,
                        &board_data->fw_version.minor,
                        &board_data->fw_version.patch, LIBBLADERF_VERSION,
                        required_fw_version.major, required_fw_version.minor,
                        required_fw_version.patch);
        }
#endif
        return status;
    }

    /* Probe SPI flash architecture information */
    if (have_cap(board_data->capabilities, BLADERF_CAP_FW_FLASH_ID)) {
        status = spi_flash_read_flash_id(dev, &dev->flash_arch->manufacturer_id,
                                         &dev->flash_arch->device_id);
        if (status < 0) {
            log_error("Failed to probe SPI flash ID information.\n");
        }
    } else {
        log_debug("FX3 firmware v%u.%u.%u does not support SPI flash ID. A "
                  "firmware update is recommended in order to probe the SPI "
                  "flash ID information.\n",
                  board_data->fw_version.major, board_data->fw_version.minor,
                  board_data->fw_version.patch);
    }

    /* Decode SPI flash ID information to figure out its architecture.
     * We need to know a little about the flash architecture before we can
     * read anything from it, including FPGA size and other cal data.
     * If the firmware does not have the capability to get the flash ID,
     * sane defaults will be chosen.
     *
     * Not checking return code because it is irrelevant. */
    spi_flash_decode_flash_architecture(dev, &board_data->fpga_size);

    /* Get FPGA size */
    status = spi_flash_read_fpga_size(dev, &board_data->fpga_size);
    if (status < 0) {
        log_warning("FPGA-size calibration metadata is unavailable (%s); "
                    "the FPGA variant will remain unknown unless explicitly "
                    "overridden.\n", bladerf_strerror(status));
    }

    if (getenv("BLADERF_FORCE_FPGA_A9")) {
        log_info("BLADERF_FORCE_FPGA_A9 is set, assuming A9 FPGA\n");
        board_data->fpga_size = BLADERF_FPGA_A9;
    }

    if (getenv("BLADERF_FORCE_FPGA_A4")) {
        log_info("BLADERF_FORCE_FPGA_A4 is set, assuming A4 FPGA\n");
        board_data->fpga_size = BLADERF_FPGA_A4;
    }

    /* If the flash architecture could not be decoded earlier, try again now
     * that the FPGA size is known. */
    if (dev->flash_arch->status != STATUS_SUCCESS) {
        status =
            spi_flash_decode_flash_architecture(dev, &board_data->fpga_size);
        if (status < 0) {
            log_debug("Assumptions were made about the SPI flash architecture! "
                      "Flash commands may not function as expected.\n");
        }
    }

    /* Skip further work if BLADERF_FORCE_NO_FPGA_PRESENT is set */
    if (getenv("BLADERF_FORCE_NO_FPGA_PRESENT")) {
        log_debug("Skipping FPGA configuration and initialization - "
                  "BLADERF_FORCE_NO_FPGA_PRESENT is set.\n");
        return 0;
    }

    /* Check if FPGA is configured */
    status = dev->backend->is_fpga_configured(dev);
    if (status < 0) {
        RETURN_ERROR_STATUS("is_fpga_configured", status);
    } else if (1 == status) {
        board_data->state = STATE_FPGA_LOADED;
    } else if (status != 1) {
        /* Try searching for an FPGA in the config search path */
        CHECK_STATUS(bladerf2_find_fpga_image(board_data->fpga_size,
                                              &full_path));

        if (full_path != NULL) {
            uint8_t *buf;
            size_t buf_size;

            log_debug("Loading FPGA from: %s\n", full_path);

            status = file_read_buffer(full_path, &buf, &buf_size);
            free(full_path);
            full_path = NULL;

            if (status != 0) {
                RETURN_ERROR_STATUS("file_read_buffer", status);
            }

            CHECK_STATUS(dev->backend->load_fpga(dev, buf, buf_size));

            board_data->state = STATE_FPGA_LOADED;
        } else {
            log_warning("FPGA bitstream file not found.\n");
            log_warning("Skipping further initialization...\n");
            return 0;
        }
    }

    /* Initialize the board. _bladerf2_initialize() first selects and checks
     * the FPGA protocol, then drains retained NIOS work before RFIC access. */
    CHECK_STATUS(_bladerf2_initialize(dev));

    CHECK_STATUS(bladerf2_rx_epoch_contract_probe(dev));
    CHECK_STATUS(bladerf2_rx_sfir_probe(dev));

    return 0;
}

static void bladerf2_close(struct bladerf *dev)
{
    if (dev != NULL) {
        struct bladerf2_board_data *board_data = dev->board_data;
        struct controller_fns const *rfic;
        struct bladerf_flash_arch *flash_arch = dev->flash_arch;

        /* bladerf2_open() can fail while initializing its synchronization
         * primitives. Those paths clear board_data before returning, and the
         * generic open wrapper still calls board->close() during cleanup. */
        if (board_data == NULL) {
            bladerf2_close_partial_open(dev);
            return;
        }
        rfic = board_data->rfic;

        if (board_data != NULL) {
            bladerf_direction dir;

            /* The FPGA keeps trigger state after this process exits, and an
             * armed RX trigger withholds samples from the next session.
             * Clear it first, before any step below can fail or return, and
             * through the register path: the public disarm is fenced while an
             * RX transition is pending. */
            if (board_data->state >= STATE_INITIALIZED &&
                dev->backend->is_fpga_configured(dev)) {
                int trigger_status = fpga_trigger_disarm_all(dev);
                if (trigger_status != 0) {
                    log_error("%s: could not disarm triggers during close: "
                              "%s\n", __FUNCTION__,
                              bladerf_strerror(trigger_status));
                }
            }

            FOR_EACH_DIRECTION(dir)
            {
                size_t idx;
                bladerf_channel ch;

                FOR_EACH_CHANNEL(dir, 1, idx, ch)
                {
                    log_debug("bladerf2_close: sync_deinit begin channel=%u\n",
                              (unsigned)ch);
                    sync_deinit(&board_data->sync[ch]);
                    log_debug("bladerf2_close: sync_deinit complete channel=%u\n",
                              (unsigned)ch);

                    /* Tell the FX3 the direction is going away.
                     *
                     * sync_deinit() only tears down host-side structures, and
                     * putting the RFIC in standby further down is a
                     * control-plane operation: neither reaches the FX3 sample
                     * endpoint or its DMA channel. The firmware clears those
                     * from its RF_RX/RF_TX handler, and only on the disable
                     * transition, so a close that never disables leaves the
                     * data plane in whatever state the last stream left it.
                     * A later open then inherits it, and every RX transfer
                     * comes back timed out with zero bytes.
                     */
                    if (board_data->state >= STATE_INITIALIZED &&
                        dev->backend->is_fpga_configured(dev)) {
                        log_debug("bladerf2_close: disable module begin direction=%u\n",
                                  (unsigned)dir);
                        int status = dev->backend->enable_module(dev, dir, false);
                        log_debug("bladerf2_close: disable module complete direction=%u status=%d\n",
                                  (unsigned)dir, status);
                        if (status != 0) {
                            log_debug("%s: could not disable %s on close: %s\n",
                                      __FUNCTION__,
                                      (dir == BLADERF_RX) ? "RX" : "TX",
                                      bladerf_strerror(status));
                        }
                    }

                    /* Cancel scheduled retunes here to avoid the device
                     * retuning underneath the user should they open it again in
                     * the future.
                     *
                     * This is intended to help developers avoid a situation
                     * during debugging where they schedule "far" into the
                     * future, but hit a case where their program aborts or
                     * exits early. If we do not cancel these scheduled retunes,
                     * the device could start up and/or "unexpectedly" switch to
                     * a different frequency.
                     */
                    if (dev->backend->is_fpga_configured(dev) &&
                        have_cap(board_data->capabilities,
                                 BLADERF_CAP_SCHEDULED_RETUNE)) {
                        /* Close is the final owner of this handle. It must
                         * clear queued RX work even when the active epoch
                         * contract blocks a public queue cancellation. */
                        board_data->rf_transition_cancelling_scheduled_retunes =
                            true;
                        int status = dev->board->cancel_scheduled_retunes(
                            dev, ch);
                        board_data->rf_transition_cancelling_scheduled_retunes =
                            false;
                        if (status != 0) {
                            log_error("%s: could not cancel scheduled %s "
                                      "retunes during close: %s\n",
                                      __FUNCTION__,
                                      dir == BLADERF_TX ? "TX" : "RX",
                                      bladerf_strerror(status));
                        }
                    }
                }
            }

            if (rfic != NULL &&
                (board_data->state >= STATE_INITIALIZED ||
                 board_data->phy != NULL ||
                 board_data->calibration_faulted)) {
                int standby_status;
                bool force_deinitialize =
                    bladerf2_close_requires_rfic_deinitialize(
                        board_data->rfic_reset_on_close,
                        board_data->state >= STATE_INITIALIZED,
                        board_data->phy != NULL,
                        board_data->calibration_faulted);

                log_debug("bladerf2_close: RFIC standby begin\n");
                if (force_deinitialize) {
                    /* We need to fully de-initialize the RFIC, so it can be
                     * reset on the next open. This seems to be necessary after
                     * doing direct SPI control of the RFIC.
                     */
                    standby_status = rfic->deinitialize(dev);
                } else {
                    /* Put the RFIC into standby mode. This will shut down any
                     * current RF activity, but it will not lose the RF state.
                     */
                    standby_status = rfic->standby(dev);
                }
                if (standby_status != 0) {
                    log_error("%s: RFIC %s failed during close: %s\n",
                              __FUNCTION__,
                              force_deinitialize
                                  ? "deinitialization" : "standby",
                              bladerf_strerror(standby_status));
                    /* A failed standby/deinitialize leaves the RFFE state
                     * uncertain. Retry the stronger shutdown before
                     * releasing the board handle so a failed first control
                     * write does not leave RF activity enabled after close. */
                    int cleanup_status = rfic->deinitialize(dev);
                    if (cleanup_status != 0) {
                        log_error("%s: RFIC deinitialization retry also "
                                  "failed: %s\n", __FUNCTION__,
                                  bladerf_strerror(cleanup_status));
                    }
                }
                log_debug("bladerf2_close: RFIC standby complete\n");
            }

            if (board_data->rx_async_epoch_cond_initialized) {
                COND_DESTROY(&board_data->rx_async_epoch_cond);
                board_data->rx_async_epoch_cond_initialized = false;
            }
            if (board_data->rx_async_epoch_lock_initialized) {
                MUTEX_DESTROY(&board_data->rx_async_epoch_lock);
                board_data->rx_async_epoch_lock_initialized = false;
            }
            if (board_data->tx_loss_counter_lock_initialized) {
                MUTEX_DESTROY(&board_data->tx_loss_counter_lock);
                board_data->tx_loss_counter_lock_initialized = false;
            }
            if (board_data->rf_transition_event_lock_initialized) {
                MUTEX_DESTROY(&board_data->rf_transition_event_lock);
                board_data->rf_transition_event_lock_initialized = false;
            }

            free(board_data);
            board_data = NULL;
        }

        if (flash_arch != NULL) {
            free(flash_arch);
            flash_arch = NULL;
        }
    }
}

static void bladerf2_pre_close(struct bladerf *dev)
{
    /* Transition waiters may be sleeping on RX host-data or polling RFIC
     * state. Drain them before the board close path destroys their state. */
    bladerf2_rx_transition_waiters_close(dev);
    bladerf2_rx_fault_monitor_stop(dev);
}


/******************************************************************************/
/* Properties */
/******************************************************************************/

static bladerf_dev_speed bladerf2_device_speed(struct bladerf *dev)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    bladerf_dev_speed usb_speed;
    int status;

    status = dev->backend->get_device_speed(dev, &usb_speed);
    if (status < 0) {
        log_error("%s: get_device_speed failed: %s\n", __FUNCTION__,
                  bladerf_strerror(status));
        return BLADERF_DEVICE_SPEED_UNKNOWN;
    }

    return usb_speed;
}

static int bladerf2_get_serial(struct bladerf *dev, char *serial)
{
    CHECK_BOARD_STATE(STATE_UNINITIALIZED);
    NULL_CHECK(serial);

    // TODO: don't use strcpy
    strcpy(serial, dev->ident.serial);

    return 0;
}

static int bladerf2_get_fpga_size(struct bladerf *dev, bladerf_fpga_size *size)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(size);

    struct bladerf2_board_data *board_data = dev->board_data;

    *size = board_data->fpga_size;

    return 0;
}

static int bladerf2_get_fpga_bytes(struct bladerf *dev, size_t *size)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(size);

    struct bladerf2_board_data *board_data = dev->board_data;

    switch (board_data->fpga_size) {
        case BLADERF_FPGA_A4:
            *size = 2632660;
            break;

        case BLADERF_FPGA_A5:
            *size = 4244820;
            break;

        case BLADERF_FPGA_A9:
            *size = 12858972;
            break;

        default:
            log_debug("%s: unknown fpga_size: %x\n", board_data->fpga_size);
            return BLADERF_ERR_INVAL;
    }

    return 0;
}

static int bladerf2_get_flash_size(struct bladerf *dev,
                                   uint32_t *size,
                                   bool *is_guess)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(size);
    NULL_CHECK(is_guess);

    *size     = dev->flash_arch->tsize_bytes;
    *is_guess = (dev->flash_arch->status != STATUS_SUCCESS);

    return 0;
}

static int bladerf2_is_fpga_configured(struct bladerf *dev)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    return dev->backend->is_fpga_configured(dev);
}

static int bladerf2_get_fpga_source(struct bladerf *dev,
                                    bladerf_fpga_source *source)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(source);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (!have_cap(board_data->capabilities, BLADERF_CAP_FW_FPGA_SOURCE)) {
        log_debug("%s: not supported by firmware\n", __FUNCTION__);
        *source = BLADERF_FPGA_SOURCE_UNKNOWN;
        return BLADERF_ERR_UNSUPPORTED;
    }

    *source = dev->backend->get_fpga_source(dev);

    return 0;
}

static uint64_t bladerf2_get_capabilities(struct bladerf *dev)
{
    CHECK_BOARD_STATE(STATE_UNINITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    return board_data->capabilities;
}

static size_t bladerf2_get_channel_count(struct bladerf *dev,
                                         bladerf_direction dir)
{
    return 2;
}


/******************************************************************************/
/* Versions */
/******************************************************************************/

static int bladerf2_get_fpga_version(struct bladerf *dev,
                                     struct bladerf_version *version)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(version);

    struct bladerf2_board_data *board_data = dev->board_data;

    memcpy(version, &board_data->fpga_version, sizeof(*version));

    return 0;
}

static int bladerf2_get_fw_version(struct bladerf *dev,
                                   struct bladerf_version *version)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(version);

    struct bladerf2_board_data *board_data = dev->board_data;

    memcpy(version, &board_data->fw_version, sizeof(*version));

    return 0;
}


/******************************************************************************/
/* Enable/disable */
/******************************************************************************/

/* Declare a new RF link epoch to the FPGA before the datapath is enabled.
 *
 * The fabric treats `enable` as a long-lived level, not a start strobe,
 * because FX3 can restart at a different USB speed without it ever
 * dropping. So a new generation has to be announced explicitly, and
 * enable rising without one is a protocol violation the fabric aborts on:
 *
 *     enable = 1, enable_prev = 0, link_active = 0  ->  abort
 *
 * and the abort latches itself. Measured on hardware: without this call
 * the RX stream timed out with 0 of 131072 bytes on the very first
 * transfer, while the RFIC was alive and reporting RSSI.
 *
 * Speed is latched with the epoch because FX3 samples it exactly once, in
 * NuandRFLinkStart, and never rebuilds its DMA geometry afterwards. The
 * two sides have to agree on which speed this generation runs at.
 *
 * Gateware protocol v2 must acknowledge the new epoch and report no active
 * direction fault before enable succeeds. Version 1 cannot preserve a fault
 * across START and is rejected. Gateware that explicitly lacks the status
 * target keeps its historical best-effort path; an NIOS transport failure
 * is never treated as legacy.
 */
#define RF_LINK_STATUS_VERSION_MASK BLADERF2_RF_LINK_STATUS_VERSION_MASK
#define RF_LINK_STATUS_VERSION_2 BLADERF2_RF_LINK_STATUS_VERSION_2
#define RF_LINK_STATUS_RX_PREVIOUS_FAULT \
    BLADERF2_RF_LINK_STATUS_RX_PREVIOUS_FAULT
#define RF_LINK_STATUS_TX_PREVIOUS_FAULT \
    BLADERF2_RF_LINK_STATUS_TX_PREVIOUS_FAULT
#define RF_LINK_STATUS_RX_FAULT     (1u << 14)
#define RF_LINK_STATUS_TX_FAULT     (1u << 15)

static int bladerf2_tx_snapshot_before_shared_start(
    struct bladerf *dev, struct bladerf2_board_data *board_data);
int bladerf2_tx_gate_abort_fail_closed(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    uint32_t link_status);

static int announce_rf_link_epoch(struct bladerf *dev, bladerf_channel ch,
                                  bool snapshot_active_tx,
                                  bool *epoch_confirmed,
                                  bool *start_attempted,
                                  uint32_t *acknowledged_status)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_dev_speed speed = BLADERF_DEVICE_SPEED_UNKNOWN;
    uint32_t entry_status   = 0;
    /* START is shared. Require the newly enabled direction and any already
     * active opposite direction to consume this generation before either
     * stream is reported valid. */
    uint32_t const applied_bit = BLADERF_CHANNEL_IS_TX(ch)
        ? BLADERF2_RF_LINK_STATUS_TX_EPOCH_CURRENT
        : BLADERF2_RF_LINK_STATUS_RX_EPOCH_CURRENT;
    uint32_t const active_bit = BLADERF_CHANNEL_IS_TX(ch)
        ? BLADERF2_RF_LINK_STATUS_TX_LINK_ACTIVE
        : BLADERF2_RF_LINK_STATUS_RX_LINK_ACTIVE;
    uint32_t const fault_bit = BLADERF_CHANNEL_IS_TX(ch)
        ? RF_LINK_STATUS_TX_FAULT : RF_LINK_STATUS_RX_FAULT;
    uint32_t required_ack_mask = applied_bit;
    uint32_t required_active_mask = active_bit;
    uint32_t required_fault_mask = fault_bit;
    uint8_t entry_epoch_count = 0;
    bool strict_epoch = false;
    bool previous_rx_fault_reported = false;
    bool previous_snapshot_observation_valid = false;
    uint8_t previous_snapshot_epoch = 0;
    uint32_t previous_snapshot_flags = 0;
    int status;

    NULL_CHECK(epoch_confirmed);
    NULL_CHECK(start_attempted);
    NULL_CHECK(acknowledged_status);
    *epoch_confirmed = false;
    *start_attempted = false;
    *acknowledged_status = 0;

    if (BLADERF_CHANNEL_IS_TX(ch) && board_data->rf_link_dir_on[0]) {
        required_ack_mask |= BLADERF2_RF_LINK_STATUS_RX_EPOCH_CURRENT;
        required_active_mask |= BLADERF2_RF_LINK_STATUS_RX_LINK_ACTIVE;
        required_fault_mask |= RF_LINK_STATUS_RX_FAULT;
    } else if (!BLADERF_CHANNEL_IS_TX(ch) &&
               board_data->rf_link_dir_on[1]) {
        required_ack_mask |= BLADERF2_RF_LINK_STATUS_TX_EPOCH_CURRENT;
        required_active_mask |= BLADERF2_RF_LINK_STATUS_TX_LINK_ACTIVE;
        required_fault_mask |= RF_LINK_STATUS_TX_FAULT;
    }

    /* What the link looked like on arrival, before this session touches it.
     * Printed unconditionally at verbose because the captures that fail do
     * so silently, and the question "what state did the previous run leave"
     * cannot be answered after the fact. */
    status = nios_rf_link_status_read(dev, &entry_status);
    if (status == 0) {
        log_verbose("%s: link status on entry: 0x%08x "
                    "(rx_active=%u rx_abort=%u rx_fault=%u tx_fault=%u "
                    "rx_prev_fault=%u tx_prev_fault=%u epoch_both=%u "
                    "epoch_count=%u)\n",
                    __FUNCTION__, entry_status,
                    (entry_status >> 16) & 1, (entry_status >> 19) & 1,
                    (entry_status >> 14) & 1, (entry_status >> 15) & 1,
                    (entry_status >> 3) & 1, (entry_status >> 6) & 1,
                    (entry_status >> 10) & 1, (entry_status >> 20) & 0xff);
        strict_epoch = (entry_status & RF_LINK_STATUS_VERSION_MASK) ==
                       RF_LINK_STATUS_VERSION_2;
        if (!strict_epoch) {
            log_error("%s: unsupported RF-link status protocol 0x%08x\n",
                      __FUNCTION__, entry_status);
            return BLADERF_ERR_UNSUPPORTED;
        }
        entry_epoch_count = (uint8_t)(entry_status >> 20);
    } else if (status != BLADERF_ERR_FPGA_OP) {
        /* An unsupported target is the legacy-gateware compatibility case.
         * Transport failures (especially NIOS timeout) must never be
         * reinterpreted as old firmware and followed by a successful enable. */
        return status;
    } else {
        /* Without the status target this is legacy gateware. Do not probe
         * control writes: their FPGA_OP response cannot distinguish an
         * absent target from a rejected PIO readback. The old path has no
         * epoch contract to announce, so continue without touching it. */
        return 0;
    }

    status = dev->backend->get_device_speed(dev, &speed);
    if (status != 0) {
        log_debug("%s: cannot read device speed (%s); epoch not announced\n",
                  __FUNCTION__, bladerf_strerror(status));
        return strict_epoch ? status : 0;
    }

    /* Make FX3 restart its RF link before the epoch is declared.
     *
     * FX3 samples the USB speed once per RF link start and never rebuilds
     * pcktSize/burstLen/dmaCfg.size afterwards. Re-entering the RF_LINK alt
     * setting is the only way to make it start over, and the register
     * documentation in nios_pkt_8x32.h names it as a required step between
     * SET_SPEED and START. It was never implemented on this side.
     *
     * Without it, whether a capture works depends on which state FX3 happens
     * to be left in by the previous session -- measured as a strict pass/fail
     * alternation over six identical captures, with an identical host command
     * sequence in the passing and failing logs. */

    /* No STOP here. The previous epoch is ended where it ends -- in the
     * disable path below -- and every command in this register is a toggle,
     * so sending STOP twice for one stop is two stops, which leaves the
     * fabric a generation out of step with the host.
     *
     * Faults do not need clearing separately either: an accepted START
     * clears the whole sticky vector and abort_active in the same cycle
     * (fifo_writer.vhd:359, :414).
     */
    status = nios_rf_link_cfg_cmd(
        dev, NIOS_PKT_8x32_RF_LINK_CMD_SET_SPEED,
        (speed == BLADERF_DEVICE_SPEED_SUPER) ? 0 : 1);
    if (status != 0) {
        log_debug("%s: speed latch not accepted (%s); gateware may predate "
                  "the RF link epoch mechanism\n",
                  __FUNCTION__, bladerf_strerror(status));
        return strict_epoch ? status : 0;
    }

    /* Keep the sticky-fault snapshot adjacent to START: SET_SPEED and speed
     * lookup can take time during which the active TX path may fault. */
    if (snapshot_active_tx) {
        status = bladerf2_tx_snapshot_before_shared_start(dev, board_data);
        if (status != 0) {
            return status;
        }
    }

    /* No FX3 RF-link restart here. Cycling the alternate setting (NULL then
     * RF_LINK) was tried as the documented step between SET_SPEED and
     * START: the epoch counter kept running across it in every cycle, so
     * the fabric was never reset and FX3 never re-entered NuandRFLinkStart
     * (which pulses SYS_RST, fx3_firmware/src/rf.c). The step did nothing. */
    *start_attempted = true;
    status = nios_rf_link_cfg_cmd(
        dev, NIOS_PKT_8x32_RF_LINK_CMD_START, 0);
    if (status != 0) {
        log_debug("%s: link start not accepted (%s)\n",
                  __FUNCTION__, bladerf_strerror(status));
        return strict_epoch ? status : 0;
    }
    /* Wait for the fabric to say it consumed this epoch.
     *
     * Announcing and enabling are two separate USB transactions, and
     * nothing orders them inside the FPGA: the toggle still has to cross
     * into the sample clock domain and be acted on. If enable's rising
     * edge arrives first, the fabric sees a datapath enabled without an
     * epoch, which is the protocol violation it aborts on -- and the abort
     * latches itself.
     *
     * Measured before this wait existed: three identical capture attempts
     * gave 0, 200000 and 0 bytes. The announcement was correct and the
     * race decided the outcome.
     *
     * Bit 10 is "both directions have applied the current epoch". Sixteen
     * polls is far more than the crossing needs; it bounds the wait if the
     * gateware never answers, in which case streaming will fail visibly at
     * the transfer rather than hanging here.
     */
    for (unsigned attempt = 0; attempt < 16; attempt++) {
        uint32_t st = 0;
        bool previous_snapshot_stable = false;

        status = nios_rf_link_status_read(dev, &st);
        if (status != 0) {
            log_debug("%s: cannot read link status (%s)\n",
                      __FUNCTION__, bladerf_strerror(status));
            return strict_epoch ? status : 0;
        }

        if ((st & RF_LINK_STATUS_VERSION_MASK) !=
            RF_LINK_STATUS_VERSION_2) {
            return BLADERF_ERR_UNSUPPORTED;
        }
        const uint8_t observed_epoch_count = (uint8_t)(st >> 20);
        const uint32_t observed_previous_fault_flags = st &
            (RF_LINK_STATUS_RX_PREVIOUS_FAULT |
             RF_LINK_STATUS_TX_PREVIOUS_FAULT);
        if (observed_epoch_count != entry_epoch_count) {
            previous_snapshot_stable =
                bladerf2_rf_link_previous_fault_snapshot_stable(
                    previous_snapshot_observation_valid,
                    previous_snapshot_epoch, previous_snapshot_flags,
                    observed_epoch_count, observed_previous_fault_flags);
            previous_snapshot_observation_valid = true;
            previous_snapshot_epoch = observed_epoch_count;
            previous_snapshot_flags = observed_previous_fault_flags;
        }
        if (snapshot_active_tx &&
            (uint8_t)(st >> 20) != entry_epoch_count &&
            (st & (1u << 9)) != 0 &&
            (st & RF_LINK_STATUS_TX_PREVIOUS_FAULT) != 0 &&
            !board_data->tx_link_fault_reported) {
            uint32_t previous_status =
                (st & ~0x0ff00000u) |
                ((uint32_t)entry_epoch_count << 20);

            /* START clears the live fault vector. FPGA protocol v2 carries
             * the pre-START aggregate separately, tagged here to the epoch
             * that just ended, so a fault in the snapshot/START window is
             * still delivered before the new TX_LINK_VALID event. */
            board_data->tx_link_fault_reported = true;
            bladerf2_tx_stream_set_faulted(board_data, true);
            board_data->tx_recovery_blocked = true;
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_LINK_FAULT, 0, previous_status,
                BLADERF_ERR_FPGA_OP);
        }
        if (board_data->rf_link_dir_on[1]) {
            /* Keep the observed generation on failure as well as success so
             * TX_STATUS_UNAVAILABLE identifies the epoch whose ACK was lost. */
            board_data->tx_link_epoch_id = (uint8_t)(st >> 20);
            bladerf2_tx_stream_set_epoch_id(
                board_data, board_data->tx_link_epoch_id);
        }

        if ((uint8_t)(st >> 20) != entry_epoch_count &&
            (required_ack_mask & (1u << 8)) != 0 &&
            (st & (1u << 8)) != 0 &&
            (st & RF_LINK_STATUS_RX_PREVIOUS_FAULT) != 0 &&
            !previous_rx_fault_reported) {
            /* This describes the RX link generation that ended at START.
             * The RX epoch was already fenced for the shared transition;
             * preserve its hardware fault reason as a durable event without
             * revoking the new generation being established now. */
            bladerf2_rx_previous_link_fault_event(dev, st);
            previous_rx_fault_reported = true;
        }

        /* A direction bit left high by the preceding stream is not an ACK
         * for this START. Require both a new fabric generation and the
         * direction's acknowledgement before enabling the host stream. */
        const bool epoch_advanced =
            (uint8_t)(st >> 20) != entry_epoch_count;
        if (epoch_advanced &&
            (st & required_ack_mask) == required_ack_mask &&
            (st & required_fault_mask) != 0) {
            return BLADERF_ERR_FPGA_OP;
        }
        if (bladerf2_rf_link_epoch_ack_valid(
                entry_status, st, RF_LINK_STATUS_VERSION_MASK,
                RF_LINK_STATUS_VERSION_2, 0x0ff00000u,
                required_ack_mask, required_active_mask,
                required_fault_mask) &&
            previous_snapshot_stable) {
            log_verbose("%s: epoch applied after %u polls, status 0x%08x "
                        "(rx_abort=%u rx_fault=%u rx_prev_fault=%u "
                        "tx_prev_fault=%u epoch_count=%u)\n",
                        __FUNCTION__, attempt + 1, st,
                        (st >> 19) & 1, (st >> 14) & 1, (st >> 3) & 1,
                        (st >> 6) & 1, (st >> 20) & 0xff);
            *epoch_confirmed = true;
            *acknowledged_status = st;
            return 0;
        }

        if (attempt == 15) {
            log_verbose("%s: epoch NOT applied, final status 0x%08x "
                        "(rx_active=%u rx_abort=%u rx_fault=%u tx_fault=%u "
                        "rx_epoch=%u tx_epoch=%u violation=%u)\n",
                        __FUNCTION__, st,
                        (st >> 16) & 1, (st >> 19) & 1, (st >> 14) & 1,
                        (st >> 15) & 1, (st >> 8) & 1, (st >> 9) & 1,
                        (st >> 7) & 1);
        }
    }

    log_debug("%s: epoch not acknowledged by both directions; the stream "
              "may abort\n", __FUNCTION__);
    return strict_epoch ? BLADERF_ERR_TIMEOUT : 0;
}

/* Counterpart to announce_rf_link_epoch: drop link_active so the next
 * session starts from a link that is down rather than one still standing
 * from a process that has already exited. Best effort -- a gateware that
 * predates the command refuses it, which is the same as not calling it. */
static int end_rf_link_epoch(struct bladerf *dev)
{
    int status = nios_rf_link_cfg_cmd(dev, NIOS_PKT_8x32_RF_LINK_CMD_STOP, 0);

    if (status != 0) {
        log_debug("%s: link stop not accepted (%s)\n", __FUNCTION__,
                  bladerf_strerror(status));
    }
    return status;
}

static int bladerf2_update_channel_enable_masks(
    struct bladerf *dev, struct bladerf2_board_data *board_data)
{
    uint32_t rffe = 0;
    int status = dev->backend->rffe_control_read(dev, &rffe);

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    if (status == 0) {
        if (board_data->tx_channel_enable_mask_valid &&
            board_data->tx_channel_enable_mask !=
                (uint8_t)(((rffe >> RFFE_CONTROL_MIMO_TX_EN_0) & 1u) |
                          (((rffe >> RFFE_CONTROL_MIMO_TX_EN_1) & 1u) << 1))) {
            board_data->tx_channel_state_generation++;
        }
        board_data->rx_channel_enable_mask =
            (uint8_t)(((rffe >> RFFE_CONTROL_MIMO_RX_EN_0) & 1u) |
                      (((rffe >> RFFE_CONTROL_MIMO_RX_EN_1) & 1u) << 1));
        board_data->tx_channel_enable_mask =
            (uint8_t)(((rffe >> RFFE_CONTROL_MIMO_TX_EN_0) & 1u) |
                      (((rffe >> RFFE_CONTROL_MIMO_TX_EN_1) & 1u) << 1));
        board_data->rx_channel_enable_mask_valid = true;
        board_data->tx_channel_enable_mask_valid = true;
        board_data->rf_link_dir_on[0] =
            board_data->rx_channel_enable_mask != 0;
        board_data->rf_link_dir_on[1] =
            board_data->tx_channel_enable_mask != 0;
    } else {
        board_data->rx_channel_enable_mask_valid = false;
        board_data->tx_channel_enable_mask_valid = false;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return status;
}

/* A shared START clears sticky TX link faults. Snapshot the still-active TX
 * generation before issuing it so an underflow/fault cannot disappear at
 * the epoch boundary without a host-visible event. */
static int bladerf2_tx_snapshot_before_shared_start(
    struct bladerf *dev, struct bladerf2_board_data *board_data)
{
    uint32_t link_status = 0;
    uint64_t loss_count = 0;
    uint64_t loss_count_observation_sequence = 0;
    bool report_tx_loss_fault = false;
    bool report_tx_counter_reset = false;
    int status = nios_rf_link_status_read(dev, &link_status);

    if (status != 0 ||
        (link_status & RF_LINK_STATUS_VERSION_MASK) !=
            RF_LINK_STATUS_VERSION_2) {
        int error = status != 0 ? status : BLADERF_ERR_UNEXPECTED;
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_status_unavailable_reported = true;
        bladerf2_tx_stream_event(
            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, link_status,
            error);
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, link_status);
        return error;
    }

    board_data->tx_link_epoch_id = (uint8_t)(link_status >> 20);
    bladerf2_tx_stream_set_epoch_id(
        board_data, board_data->tx_link_epoch_id);
    if ((link_status & RF_LINK_STATUS_TX_FAULT) != 0 &&
        !board_data->tx_link_fault_reported) {
        board_data->tx_link_fault_reported = true;
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_recovery_blocked = true;
        bladerf2_tx_stream_event(
            dev, BLADERF_RF_EVT_TX_LINK_FAULT, 0, link_status,
            BLADERF_ERR_FPGA_OP);
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, link_status);
    }

    if (dev->board->get_loss_event_count == NULL) {
        status = BLADERF_ERR_UNSUPPORTED;
    } else {
        status = bladerf2_get_loss_event_count_with_sequence(
            dev, BLADERF_TX, &loss_count,
            &loss_count_observation_sequence);
    }
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    const bool loss_baseline_valid = board_data->tx_fpga_loss_count_valid;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (status != 0 || !loss_baseline_valid) {
        int error = status != 0 ? status : BLADERF_ERR_UNEXPECTED;
        if (!loss_baseline_valid) {
            board_data->tx_recovery_blocked = true;
        }
        if (!board_data->tx_status_unavailable_reported) {
            board_data->tx_status_unavailable_reported = true;
            bladerf2_tx_stream_set_faulted(board_data, true);
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, link_status,
                error);
        }
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, link_status);
        return error;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    if (loss_count_observation_sequence >
        board_data->tx_fpga_loss_count_observation_sequence) {
        if (loss_count > board_data->tx_fpga_loss_count_last) {
            board_data->tx_fpga_loss_count_last = loss_count;
            report_tx_loss_fault = true;
        } else if (loss_count < board_data->tx_fpga_loss_count_last) {
            board_data->tx_fpga_loss_count_last = loss_count;
            report_tx_loss_fault = true;
            report_tx_counter_reset = true;
        }
        board_data->tx_fpga_loss_count_observation_sequence =
            loss_count_observation_sequence;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (report_tx_loss_fault) {
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_recovery_blocked = true;
        if (report_tx_counter_reset) {
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_COUNTER_RESET,
                loss_count, link_status,
                BLADERF_ERR_UNEXPECTED);
        } else {
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_UNDERRUN, loss_count, 0,
                BLADERF_ERR_FPGA_OP);
        }
    }

    if (report_tx_loss_fault) {
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, link_status);
    }

    return 0;
}

static int bladerf2_fail_module_enable(struct bladerf *dev,
                                       bladerf_channel ch,
                                       int operation_status,
                                       bool shared_epoch_may_have_started)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    const bool is_tx = BLADERF_CHANNEL_IS_TX(ch);
    const unsigned int direction = is_tx ? 1u : 0u;
    int rollback_status = board_data->rfic->enable_module(dev, ch, false);
    int mask_status;

    if (rollback_status != 0) {
        log_error("%s: failed to disable %s after enable failure: %s\n",
                  __FUNCTION__, is_tx ? "TX" : "RX",
                  bladerf_strerror(rollback_status));
        board_data->rf_link_dir_on[direction] = true;
    }
    mask_status = bladerf2_update_channel_enable_masks(dev, board_data);
    if (is_tx || (shared_epoch_may_have_started &&
                  board_data->rf_link_dir_on[1])) {
        const bool report_status_unavailable =
            !board_data->tx_status_unavailable_reported;
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_recovery_blocked = shared_epoch_may_have_started ||
                                          rollback_status != 0 ||
                                          mask_status != 0;
        board_data->tx_status_unavailable_reported = true;
        if (report_status_unavailable) {
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, 0,
                operation_status);
        }
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, 0);
    }
    if (bladerf2_rf_link_stop_required(
            shared_epoch_may_have_started,
            board_data->rf_link_dir_on[0], board_data->rf_link_dir_on[1])) {
        (void)end_rf_link_epoch(dev);
    }

    return operation_status;
}

/* Re-write the last MGC gain requested through bladerf_set_gain(). Before
 * the first RX enable a manual-gain write does not read back from
 * REG_RX1_MANUAL_LMT_FULL_GAIN (measured 2026-10-19: write 0x24, read 0x4c),
 * and an RX LO move across a gain-table boundary re-maps that stale index:
 * set_gain(20) -> tune 2400->947.6 MHz -> enable gave 54 dB, full-scale IQ
 * for stock clients (srsRAN cell_search). */
static int bladerf2_rx_reapply_mgc_gain(struct bladerf *dev,
                                        bladerf_channel ch)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_gain_mode mode;
    int status;

    if (!board_data->rx_gain_api_known[ch >> 1]) {
        return 0;
    }
    status = board_data->rfic->get_gain_mode(dev, ch, &mode);
    if (status != 0 || mode != BLADERF_GAIN_MGC) {
        return status;
    }
    return board_data->rfic->set_gain(dev, ch,
                                      board_data->rx_gain_api_db[ch >> 1]);
}

static int bladerf2_enable_module(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bool enable)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    int status;

    /* ENSM/module transitions can invalidate a queued fastlock's assumption
     * that the requested RF path remains active until its timestamp. Require
     * queue reconciliation (or an explicit queue clear) before either RX or
     * TX module state changes. */
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    /* NIOS may still be retiring the last scheduled TX fastlock after the
     * host has observed its completion. Establish an acknowledged queue
     * boundary before the RFIC disable path reads or changes RFFE control. */
    if (!enable && BLADERF_CHANNEL_IS_TX(ch) &&
        have_cap(board_data->capabilities, BLADERF_CAP_SCHEDULED_RETUNE)) {
        bool gate_abort_pending;
        status = bladerf2_cancel_scheduled_retunes(dev, ch);
        if (status != 0) {
            return status;
        }
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        gate_abort_pending = board_data->tx_gate_abort_pending;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (gate_abort_pending) {
            status = bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
            if (status != 0) {
                return status;
            }
        }
    }

    if (enable) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        bool frequency_model_known = bladerf2_rfic_frequency_model_valid(
            board_data->rfic_reference_clock_known,
            board_data->rfic_frequency_model_known);
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!frequency_model_known) {
            return BLADERF_ERR_WOULD_BLOCK;
        }
        if (bladerf2_rfic_reference_clock_status(dev) != 0) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->rfic_reference_clock_known = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
    }

    if (BLADERF_CHANNEL_IS_TX(ch) &&
        (board_data->tx_frequency_reconfigure_active ||
         board_data->tx_rf_config_operation_active)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    /* After the RFIC path, not before it.
     *
     * rfic->enable_module ends in the BLADE_USB_CMD_RF_RX vendor command,
     * and stock FX3 firmware (fx3_firmware/src/bladeRF.c:397-400) pulses
     * GPIO_SYS_RST inside that command whenever both RX_EN and TX_EN are
     * low, then raises RX_EN in the same handler. So on the first enable of
     * a session the fabric is wiped and its enable input rises within the
     * same USB transaction -- there is no window for the host to declare
     * anything in between. An epoch announced before this point is erased
     * by it; measured as violation=1 at disable in every cycle.
     *
     * Announced after, the writer sits ARMED (enable high, FIFO in clear,
     * samples discarded) until the START, then streams. Gateware older
     * than that rule recorded one protocol violation here instead, which
     * the same START cleared (fifo_writer.vhd:359, :414); either way the
     * datapath streams. */
    if (enable) {
        bool const tx_direction_was_active = board_data->rf_link_dir_on[1];
        bool const rx_first_enable = !BLADERF_CHANNEL_IS_TX(ch) &&
                                     !board_data->rf_link_dir_on[0];
        bool const tx_first_enable = BLADERF_CHANNEL_IS_TX(ch) &&
                                     !board_data->rf_link_dir_on[1];
        bool const other_direction_active = BLADERF_CHANNEL_IS_TX(ch)
            ? board_data->rf_link_dir_on[0] : board_data->rf_link_dir_on[1];
        uint64_t rx_loss_count_baseline = 0;
        uint64_t tx_loss_count_baseline = 0;
        uint64_t tx_loss_count_sequence = 0;
        int rx_baseline_status = 0;
        int tx_baseline_status = 0;
        bool epoch_confirmed = false;
        bool start_attempted = false;
        bool tx_link_valid_event_emitted = false;
        uint32_t link_ack_status = 0;
        uint64_t const tx_transport_failure_baseline =
            bladerf2_tx_transport_failure_generation(board_data);

        if (tx_direction_was_active) {
            /* START is shared by RX and TX. Fence TX producers before RFIC or
             * FPGA state can move; the acknowledged new epoch below restores
             * admission only after the old link generation is retired. */
            bladerf2_tx_stream_set_faulted(board_data, true);
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_EPOCH_INVALID, 0, 0,
                BLADERF_ERR_WOULD_BLOCK);
        }

        /* The FPGA loss counters reset with the shared sample-domain reset,
         * not on every lane enable. If the other direction is already live,
         * preserve the counter value before changing this lane so earlier
         * losses are not attributed to the new stream. */
        enum bladerf2_rx_loss_baseline_point const rx_baseline_point =
            bladerf2_rx_loss_baseline_point(rx_first_enable,
                                            other_direction_active);
        if (rx_baseline_point == BLADERF2_RX_LOSS_BASELINE_BEFORE_ENABLE &&
            dev->board->get_loss_event_count != NULL) {
            rx_baseline_status = dev->board->get_loss_event_count(
                dev, BLADERF_RX, &rx_loss_count_baseline);
        } else if (rx_baseline_point ==
                   BLADERF2_RX_LOSS_BASELINE_BEFORE_ENABLE) {
            rx_baseline_status = BLADERF_ERR_UNSUPPORTED;
        }
        if (other_direction_active && tx_first_enable &&
            dev->board->get_loss_event_count != NULL) {
            tx_baseline_status =
                bladerf2_get_loss_event_count_with_sequence(
                    dev, BLADERF_TX, &tx_loss_count_baseline,
                    &tx_loss_count_sequence);
        } else if (other_direction_active && tx_first_enable) {
            tx_baseline_status = BLADERF_ERR_UNSUPPORTED;
        }
        if (rx_first_enable && other_direction_active &&
            rx_baseline_status != 0) {
            return rx_baseline_status;
        }
        if (tx_first_enable && other_direction_active &&
            tx_baseline_status != 0) {
            return tx_baseline_status;
        }

        status = board_data->rfic->enable_module(dev, ch, enable);
        if (status != 0) {
            return bladerf2_fail_module_enable(dev, ch, status, false);
        }
        /* With the other direction idle the FX3 resets the sample domain
         * only when both RX_EN and TX_EN GPIOs were low, so the RX loss
         * counter is not guaranteed to be zero here. Read it after
         * enable_module (after any such reset) and before START, while the
         * writer is ARMED with its FIFO in clear and cannot count. A baseline
         * of 0 reported losses accumulated by an earlier session as a loss
         * of this one (sdr-scanner live414: every fpga_rx_loss_counter event
         * followed a stream restart, counter 914 / 3884 / 3825). */
        if (rx_baseline_point == BLADERF2_RX_LOSS_BASELINE_AFTER_ENABLE &&
            dev->board->get_loss_event_count != NULL) {
            status = dev->board->get_loss_event_count(
                dev, BLADERF_RX, &rx_loss_count_baseline);
            if (status != 0) {
                return bladerf2_fail_module_enable(dev, ch, status, false);
            }
        }
        if (!BLADERF_CHANNEL_IS_TX(ch)) {
            status = bladerf2_update_channel_enable_masks(dev, board_data);
            if (status != 0) {
                return bladerf2_fail_module_enable(dev, ch, status, false);
            }
        } else {
            status = bladerf2_update_channel_enable_masks(dev, board_data);
            if (status != 0) {
                return bladerf2_fail_module_enable(dev, ch, status, false);
            }
        }
        if (tx_direction_was_active) {
            /* Fence monitor samples captured before the shared-epoch
             * transaction, including a transaction that aborts pre-START. */
            board_data->tx_channel_state_generation++;
        }
        status = announce_rf_link_epoch(dev, ch, tx_direction_was_active,
                                        &epoch_confirmed,
                                        &start_attempted,
                                        &link_ack_status);
        if (epoch_confirmed && board_data->rf_link_dir_on[1]) {
            board_data->tx_link_epoch_id =
                (uint8_t)(link_ack_status >> 20);
            bladerf2_tx_stream_set_epoch_id(
                board_data, board_data->tx_link_epoch_id);
        }
        if (status != 0) {
            return bladerf2_fail_module_enable(
                dev, ch, status, start_attempted);
        }
        if (rx_first_enable) {
            board_data->rx_fpga_loss_count_last = rx_loss_count_baseline;
            board_data->rx_fpga_loss_count_valid = true;
        }
        if (tx_first_enable && epoch_confirmed) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_fpga_loss_count_last = tx_loss_count_baseline;
            board_data->tx_fpga_loss_count_valid = true;
            board_data->tx_fpga_loss_count_observation_sequence =
                tx_loss_count_sequence;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_link_fault_reported = false;
            board_data->tx_epoch_invalid_reported = false;
            board_data->tx_rfic_state_valid_reported = false;
            board_data->tx_rfic_state_invalid_reported = false;
            board_data->tx_fir_configuration_invalid_reported = false;
            tx_link_valid_event_emitted = bladerf2_tx_stream_new_epoch(
                dev, link_ack_status, tx_transport_failure_baseline);
            if (tx_link_valid_event_emitted) {
                board_data->tx_recovery_blocked = false;
                board_data->tx_status_unavailable_reported = false;
            }
        } else if (tx_first_enable) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_fpga_loss_count_valid = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_tx_stream_set_faulted(board_data, true);
            board_data->tx_recovery_blocked = true;
            board_data->tx_status_unavailable_reported = true;
        } else if (board_data->rf_link_dir_on[1] && epoch_confirmed) {
            /* Any shared START with TX active establishes a new transport
             * generation and clears sticky link faults. The cumulative loss
             * counter remains in the same sample-domain reset generation. */
            board_data->tx_link_fault_reported = false;
            board_data->tx_epoch_invalid_reported = false;
            board_data->tx_rfic_state_valid_reported = false;
            board_data->tx_rfic_state_invalid_reported = false;
            board_data->tx_fir_configuration_invalid_reported = false;
            tx_link_valid_event_emitted = bladerf2_tx_stream_new_epoch(
                dev, link_ack_status, tx_transport_failure_baseline);
            if (tx_link_valid_event_emitted) {
                board_data->tx_recovery_blocked = false;
                board_data->tx_status_unavailable_reported = false;
            }
        } else if (board_data->rf_link_dir_on[1]) {
            bladerf2_tx_stream_set_faulted(board_data, true);
            board_data->tx_recovery_blocked = true;
            board_data->tx_status_unavailable_reported = true;
        }
        if (board_data->rf_link_dir_on[1] && !epoch_confirmed) {
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0,
                link_ack_status, BLADERF_ERR_UNSUPPORTED);
            (void)bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, link_ack_status);
        } else if (board_data->rf_link_dir_on[1] &&
                   epoch_confirmed && !tx_link_valid_event_emitted) {
            log_warning("%s: TX transport failed during shared START; "
                        "keeping link invalid until a later acknowledged "
                        "epoch\n", __FUNCTION__);
        }
        return 0;
    }

    /* Disable: end the epoch after the datapath is down, so the fabric sees
     * the stop with nothing still in flight.
     *
     * Closing the device is not enough to end an epoch. sys_reset comes
     * from FX3 on fx3_ctl(7), and FX3 asserts it on some opens and not
     * others -- measured as a strict pass/fail alternation over six
     * identical captures, where every failing run began with the previous
     * epoch still standing (status 0x1011df01, link active, epoch_count=1)
     * and every passing one began from a reset fabric (protocol version set,
     * epoch_count=0).
     *
     * So the host ends what the host began, rather than relying on a reset
     * that is not ours to schedule. */
    uint32_t st = 0;
    int link_status = nios_rf_link_status_read(dev, &st);
    const bool legacy_rf_link_unsupported =
        link_status == BLADERF_ERR_FPGA_OP ||
        (link_status == 0 &&
         (st & RF_LINK_STATUS_VERSION_MASK) != RF_LINK_STATUS_VERSION_2);
    {

        /* State of the link as the stream ends, with the epoch still
         * standing -- a STOP or new START clears its sticky fault vector. */
        if (link_status == 0) {
            log_verbose("%s: link status at %s disable: 0x%08x (rx_active=%u "
                        "tx_active=%u rx_abort=%u rx_fault=%u tx_fault=%u "
                        "rx_epoch=%u tx_epoch=%u epoch_count=%u)\n",
                        __FUNCTION__, BLADERF_CHANNEL_IS_TX(ch) ? "TX" : "RX",
                        st, (st >> 16) & 1, st & 1, (st >> 19) & 1,
                        (st >> 14) & 1, (st >> 15) & 1, (st >> 8) & 1,
                        (st >> 9) & 1, (st >> 20) & 0xff);
        }

        if (BLADERF_CHANNEL_IS_TX(ch)) {
            uint64_t tx_loss_count = 0;
            uint64_t tx_loss_count_observation_sequence = 0;
            int tx_loss_status = link_status == 0 &&
                                 dev->board->get_loss_event_count != NULL
                ? bladerf2_get_loss_event_count_with_sequence(
                    dev, BLADERF_TX, &tx_loss_count,
                    &tx_loss_count_observation_sequence)
                : (link_status != 0 ? link_status : BLADERF_ERR_UNSUPPORTED);
            bool report_link_fault = link_status == 0 &&
                (st & RF_LINK_STATUS_VERSION_MASK) ==
                    RF_LINK_STATUS_VERSION_2 &&
                (st & RF_LINK_STATUS_TX_FAULT) != 0 &&
                !board_data->tx_link_fault_reported;
            bool report_status_unavailable =
                (link_status != 0 ||
                 (st & RF_LINK_STATUS_VERSION_MASK) !=
                    RF_LINK_STATUS_VERSION_2 || tx_loss_status != 0) &&
                !board_data->tx_status_unavailable_reported;
            bool report_underrun = false;
            bool report_counter_reset = false;
            bool mark_loss_fault = false;

            if (report_link_fault) {
                board_data->tx_link_fault_reported = true;
                bladerf2_tx_stream_set_faulted(board_data, true);
            }
            if (report_status_unavailable) {
                board_data->tx_status_unavailable_reported = true;
                bladerf2_tx_stream_set_faulted(board_data, true);
            }
            if (tx_loss_status == 0) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                if (board_data->tx_fpga_loss_count_valid &&
                    tx_loss_count_observation_sequence >
                        board_data->
                            tx_fpga_loss_count_observation_sequence) {
                    if (tx_loss_count >
                        board_data->tx_fpga_loss_count_last) {
                        board_data->tx_fpga_loss_count_last = tx_loss_count;
                        mark_loss_fault = true;
                        report_underrun = true;
                    } else if (tx_loss_count <
                               board_data->tx_fpga_loss_count_last) {
                        board_data->tx_fpga_loss_count_last = tx_loss_count;
                        mark_loss_fault = true;
                        report_counter_reset = true;
                    }
                    board_data->tx_fpga_loss_count_observation_sequence =
                        tx_loss_count_observation_sequence;
                }
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
            if (mark_loss_fault) {
                bladerf2_tx_stream_set_faulted(board_data, true);
            }

            if (report_link_fault) {
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_LINK_FAULT, 0, st,
                    BLADERF_ERR_FPGA_OP);
            }
            if (report_underrun) {
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_UNDERRUN, tx_loss_count, 0,
                    BLADERF_ERR_FPGA_OP);
            }
            if (report_counter_reset) {
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_COUNTER_RESET, tx_loss_count, st,
                    BLADERF_ERR_UNEXPECTED);
            }
            if (report_status_unavailable) {
                int error = link_status != 0 ? link_status :
                    (tx_loss_status != 0 ? tx_loss_status :
                                           BLADERF_ERR_UNEXPECTED);
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE,
                    tx_loss_count, st, error);
            }
        }
    }

    int disable_status = board_data->rfic->enable_module(dev, ch, enable);
    status = disable_status;

    int mask_status = bladerf2_update_channel_enable_masks(dev, board_data);
    if (disable_status == 0 && mask_status != 0) {
        status = mask_status;
    }

    /* If the RFIC did not confirm the disable, keep monitoring the direction:
     * dropping this host-side bit would hide an active transmitter after an
     * ambiguous control failure. */
    if (disable_status == 0 && mask_status == 0) {
        if (BLADERF_CHANNEL_IS_TX(ch) &&
            board_data->tx_channel_enable_mask == 0) {
            bladerf2_tx_stream_set_faulted(board_data, true);
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_EPOCH_INVALID, 0, st,
                BLADERF_ERR_WOULD_BLOCK);
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_STREAM_STOPPED, 0, 0, 0);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_fpga_loss_count_valid = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_link_fault_reported = false;
            board_data->tx_epoch_invalid_reported = false;
            board_data->tx_rfic_state_valid_reported = false;
            board_data->tx_rfic_state_invalid_reported = false;
            board_data->tx_fir_configuration_invalid_reported = false;
            board_data->tx_recovery_blocked = false;
            board_data->tx_status_unavailable_reported = false;
        }
    } else if (BLADERF_CHANNEL_IS_TX(ch) && disable_status != 0) {
        /* The RFIC may still be transmitting after an ambiguous disable.
         * Report that uncertainty at the API boundary and keep the monitor
         * armed through rf_link_dir_on so a later hardware fault is visible. */
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_recovery_blocked = true;
        board_data->tx_status_unavailable_reported = true;
        bladerf2_tx_stream_event(
            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, 0,
            disable_status);
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, 0);
    } else if (BLADERF_CHANNEL_IS_TX(ch) && mask_status != 0) {
        bladerf2_tx_stream_set_faulted(board_data, true);
        board_data->tx_recovery_blocked = true;
        board_data->tx_status_unavailable_reported = true;
        bladerf2_tx_stream_event(
            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, 0, mask_status);
        (void)bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, 0);
    }

    if (disable_status == 0 && mask_status == 0 &&
        !board_data->rf_link_dir_on[0] &&
        !board_data->rf_link_dir_on[1]) {
        int stop_status = end_rf_link_epoch(dev);
        /* Old gateware rejects RF-link STOP with FPGA_OP; ignore that only
         * when the status read positively identified unsupported gateware.
         * A failed status read is not evidence of an old FPGA. */
        const bool stop_failure_is_actionable =
            bladerf2_rf_link_stop_failure_actionable(
                legacy_rf_link_unsupported, stop_status,
                BLADERF_ERR_FPGA_OP);
        if (stop_failure_is_actionable) {
            if (status == 0) {
                status = stop_status;
            }
            if (BLADERF_CHANNEL_IS_TX(ch)) {
                bladerf2_tx_stream_set_faulted(board_data, true);
                board_data->tx_recovery_blocked = true;
                board_data->tx_status_unavailable_reported = true;
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, st,
                    stop_status);
            }
        }
    }

    return status;
}


/******************************************************************************/
/* Gain */
/******************************************************************************/

static int bladerf2_get_gain_stage_range(struct bladerf *dev,
                                         bladerf_channel ch,
                                         char const *stage,
                                         struct bladerf_range const **range)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(range);

    struct bladerf_gain_range const *ranges = NULL;
    bladerf_frequency frequency             = 0;
    size_t i, ranges_len;

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        ranges     = bladerf2_tx_gain_ranges;
        ranges_len = ARRAY_SIZE(bladerf2_tx_gain_ranges);
    } else {
        ranges     = bladerf2_rx_gain_ranges;
        ranges_len = ARRAY_SIZE(bladerf2_rx_gain_ranges);
    }

    CHECK_STATUS(dev->board->get_frequency(dev, ch, &frequency));

    for (i = 0; i < ranges_len; ++i) {
        struct bladerf_gain_range const *r = &(ranges[i]);
        struct bladerf_range const *rfreq  = &(r->frequency);

        // if the frequency range matches, and either:
        //  both the range name and the stage name are null, or
        //  neither name is null and the strings match
        // then we found our match
        if (is_within_range(rfreq, frequency) &&
            ((NULL == r->name && NULL == stage) ||
             (r->name != NULL && stage != NULL &&
              (strcmp(r->name, stage) == 0)))) {
            *range = &(r->gain);
            return 0;
        }
    }

    return BLADERF_ERR_INVAL;
}

static int bladerf2_get_gain_range(struct bladerf *dev,
                                   bladerf_channel ch,
                                   struct bladerf_range const **range)
{
    return dev->board->get_gain_stage_range(dev, ch, NULL, range);
}

static int bladerf2_get_gain_modes(struct bladerf *dev,
                                   bladerf_channel ch,
                                   struct bladerf_gain_modes const **modes)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf_gain_modes const *mode_infos;
    unsigned int mode_infos_len;

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        mode_infos     = NULL;
        mode_infos_len = 0;
    } else {
        mode_infos     = bladerf2_rx_gain_modes;
        mode_infos_len = ARRAY_SIZE(bladerf2_rx_gain_modes);
    }

    if (modes != NULL) {
        *modes = mode_infos;
    }

    return mode_infos_len;
}

static int bladerf2_get_gain_stages(struct bladerf *dev,
                                    bladerf_channel ch,
                                    char const **stages,
                                    size_t count)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    NULL_CHECK(dev);

    struct bladerf_gain_range const *ranges = NULL;
    char const **names                      = NULL;
    size_t stage_count                      = 0;
    unsigned int ranges_len;
    size_t i, j;

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        *stages = NULL;
        return 0;
    });

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        ranges     = bladerf2_tx_gain_ranges;
        ranges_len = ARRAY_SIZE(bladerf2_tx_gain_ranges);
    } else {
        ranges     = bladerf2_rx_gain_ranges;
        ranges_len = ARRAY_SIZE(bladerf2_rx_gain_ranges);
    }

    names = calloc(ranges_len + 1, sizeof(char *));
    if (NULL == names) {
        RETURN_ERROR_STATUS("calloc names", BLADERF_ERR_MEM);
    }

    // Iterate through all the ranges...
    for (i = 0; i < ranges_len; ++i) {
        struct bladerf_gain_range const *range = &(ranges[i]);

        if (NULL == range->name) {
            // this is system gain, skip it
            continue;
        }

        // loop through the output array to make sure we record this one
        for (j = 0; j < ranges_len; ++j) {
            if (NULL == names[j]) {
                // Made it to the end of names without finding a match
                names[j] = range->name;
                ++stage_count;
                break;
            } else if (strcmp(range->name, names[j]) == 0) {
                // found a match, break
                break;
            }
        }
    }

    if (NULL != stages && 0 != count) {
        count = (stage_count < count) ? stage_count : count;

        for (i = 0; i < count; i++) {
            stages[i] = names[i];
        }
    }

    free((char **)names);
    return (int)stage_count;
}

static int bladerf2_get_gain_mode(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_gain_mode *mode)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(mode);

    struct bladerf2_board_data *board_data = dev->board_data;

    return board_data->rfic->get_gain_mode(dev, ch, mode);
}

static int bladerf2_set_gain_mode(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_gain_mode mode)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    return board_data->rfic->set_gain_mode(dev, ch, mode);
}

static int bladerf2_get_gain(struct bladerf *dev, bladerf_channel ch, int *gain)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(gain);

    struct bladerf2_board_data *board_data = dev->board_data;

    return board_data->rfic->get_gain(dev, ch, gain);
}

static int bladerf2_set_gain(struct bladerf *dev, bladerf_channel ch, int gain)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct bladerf_range const *range      = NULL;
    int status;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    CHECK_STATUS(dev->board->get_gain_range(dev, ch, &range));

    gain = clamp_to_range(range, gain);
    status = board_data->rfic->set_gain(dev, ch, gain);
    if (status == 0 && !BLADERF_CHANNEL_IS_TX(ch)) {
        board_data->rx_gain_api_known[ch >> 1] = true;
        board_data->rx_gain_api_db[ch >> 1]    = gain;
    }

    return status;
}

static int bladerf2_get_gain_stage(struct bladerf *dev,
                                   bladerf_channel ch,
                                   char const *stage,
                                   int *gain)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(stage);
    NULL_CHECK(gain);

    struct bladerf2_board_data *board_data = dev->board_data;

    return board_data->rfic->get_gain_stage(dev, ch, stage, gain);
}

static int bladerf2_set_gain_stage(struct bladerf *dev,
                                   bladerf_channel ch,
                                   char const *stage,
                                   int gain)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(stage);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct bladerf_range const *range      = NULL;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    CHECK_STATUS(dev->board->get_gain_stage_range(dev, ch, stage, &range));

    return board_data->rfic->set_gain_stage(dev, ch, stage,
                                            clamp_to_range(range, gain));
}


/******************************************************************************/
/* Sample Rate */
/******************************************************************************/

static int bladerf2_get_sample_rate_range(struct bladerf *dev,
                                          bladerf_channel ch,
                                          struct bladerf_range const **range)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    NULL_CHECK(range);

    *range = &bladerf2_sample_rate_range_base;

    if (dev->feature == BLADERF_FEATURE_OVERSAMPLE) {
        *range = &bladerf2_sample_rate_range_oversample;
    }

    return 0;
}

static int bladerf2_get_rational_sample_rate(struct bladerf *dev,
                                             bladerf_channel ch,
                                             struct bladerf_rational_rate *rate)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(rate);

    bladerf_sample_rate integer_rate;

    CHECK_STATUS(dev->board->get_sample_rate(dev, ch, &integer_rate));

    rate->integer = integer_rate;
    rate->num     = 0;
    rate->den     = 1;

    return 0;
}

static int bladerf2_set_rational_sample_rate(
    struct bladerf *dev,
    bladerf_channel ch,
    struct bladerf_rational_rate *rate,
    struct bladerf_rational_rate *actual)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(rate);

    bladerf_sample_rate integer_rate;

    integer_rate = (bladerf_sample_rate)(rate->integer + rate->num / rate->den);

    /* Keep rational and integer requests on the same board-level path. The
     * direct RFIC callback skips bladeRF2's 4x FIR transitions, intermediate
     * clock rates, and OVERSAMPLE conversion. */
    CHECK_STATUS(bladerf2_set_sample_rate(dev, ch, integer_rate, NULL));

    if (actual != NULL) {
        CHECK_STATUS(dev->board->get_rational_sample_rate(dev, ch, actual));
    }

    return 0;
}

static int bladerf2_get_sample_rate(struct bladerf *dev,
                                    bladerf_channel ch,
                                    bladerf_sample_rate *rate)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(rate);

    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_sample_rate double_rate;
    CHECK_STATUS(board_data->rfic->get_sample_rate(dev, ch, rate));

    /* OVERSAMPLE feature reports half of the actual
       sample rate so we have to double it on return */
    if (dev->feature == BLADERF_FEATURE_OVERSAMPLE) {
        double_rate = *rate*2;
        *rate = double_rate;
    }

    return 0;
}

static int bladerf2_set_sample_rate(struct bladerf *dev,
                                    bladerf_channel ch,
                                    bladerf_sample_rate rate,
                                    bladerf_sample_rate *actual)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    struct controller_fns const *rfic      = board_data->rfic;
    struct bladerf_range const *range      = NULL;
    bladerf_sample_rate current;
    struct bladerf2_rate_fir_plan plan;
    bladerf_rfic_rxfir rxfir;
    bladerf_rfic_txfir txfir;

    /* Range checking */
    CHECK_STATUS(dev->board->get_sample_rate_range(dev, ch, &range));

    if (!is_within_range(range, rate)) {
        log_error("Sample rate %.3f MHz is out of range\n"
                  "Available ranges:\n"
                  "  Normal operating range: %.3f MHz to %.3f MHz%s\n"
                  "  Oversample feature range: %.3f MHz to %.3f MHz%s\n",
                  rate/1e6,
                  bladerf2_sample_rate_range_base.min/1e6,
                  bladerf2_sample_rate_range_base.max/1e6,
                  (dev->feature == BLADERF_FEATURE_DEFAULT) ? " (current)" : "",
                  bladerf2_sample_rate_range_oversample.min/1e6,
                  bladerf2_sample_rate_range_oversample.max/1e6,
                  (dev->feature == BLADERF_FEATURE_OVERSAMPLE) ? " (current)" : "");
        return BLADERF_ERR_RANGE;
    }

    /* The 4x filter decision belongs to the AD9361 rate. The board getter
     * doubles it under OVERSAMPLE, so read the controller directly. */
    CHECK_STATUS(rfic->get_sample_rate(dev, ch, &current));

    plan = bladerf2_rate_fir_classify(
        current, rate, dev->feature == BLADERF_FEATURE_OVERSAMPLE,
        bladerf2_sample_rate_range_4x.min, bladerf2_sample_rate_range_4x.max);

    /* Get current filter status */
    if (plan.new_low || plan.old_low) {
        CHECK_STATUS(
            rfic->get_filter(dev, BLADERF_CHANNEL_RX(0), &rxfir, NULL));
        CHECK_STATUS(
            rfic->get_filter(dev, BLADERF_CHANNEL_TX(0), NULL, &txfir));
        bladerf2_rate_fir_actions(
            &plan,
            rxfir == BLADERF_RFIC_RXFIR_DEC4 &&
                txfir == BLADERF_RFIC_TXFIR_INT4,
            rxfir == BLADERF_RFIC_RXFIR_DEFAULT &&
                txfir == BLADERF_RFIC_TXFIR_DEFAULT);
    }

    /* If the requested sample rate is below the native range, we must implement
     * a 4x decimation/interpolation filter on the RFIC. */
    if (plan.new_low) {
        bool fir_set_failed = false;
        int status;

        if (plan.enter_4x) {
            bool tx_quad_was_manual = board_data->phy->manual_tx_quad_cal_en;
            log_info("%s: enabling 4x decimation/interpolation filters\n",
                      __FUNCTION__);

            /* DEC4 validates only from a rate whose clock chain leaves
             * ADC/2 / RX_SAMPL >= 8 (rate_fir_policy.h). */
            CHECK_STATUS(rfic->set_sample_rate(
                dev, ch, BLADERF2_RATE_FIR_INTERMEDIATE));

            /* The RX and TX FIRs form one sample-rate configuration. During
             * the RX half, the clock domains are temporarily 4:1; TX QUAD
             * calibration has no supported NCO mapping for that transient
             * ratio. Defer its automatic run until the matching TX FIR is
             * installed below. Preserve an explicit manual-calibration mode. */
            board_data->phy->manual_tx_quad_cal_en = true;
            status = rfic->set_filter(dev, BLADERF_CHANNEL_RX(0),
                                      BLADERF_RFIC_RXFIR_DEC4, 0);
            board_data->phy->manual_tx_quad_cal_en = tx_quad_was_manual;
            if (status < 0) {
                log_error("%s: could not set RX filter mode: %s\n",
                          __FUNCTION__, bladerf_strerror(status));
                fir_set_failed = true;
            }

            status = rfic->set_filter(dev, BLADERF_CHANNEL_TX(0), 0,
                                      BLADERF_RFIC_TXFIR_INT4);
            if (status < 0) {
                log_error("%s: could not set TX filter mode: %s\n",
                          __FUNCTION__, bladerf_strerror(status));
                fir_set_failed = true;
            }
        }

        /* Try to restore default operations if there was a failure */
        if (fir_set_failed) {
            int rx_restore_status, tx_restore_status;

            log_debug("%s: attempting to reset filters to default...\n",
                      __FUNCTION__);
            /* RX and TX FIRs are a paired sample-rate configuration. A
             * failed restore of one side must not suppress the restore
             * attempt for the other side; otherwise a transient calibration
             * failure can leave the second path in 4x mode. */
            rx_restore_status = rfic->set_filter(
                dev, BLADERF_CHANNEL_RX(0), BLADERF_RFIC_RXFIR_DEFAULT, 0);
            tx_restore_status = rfic->set_filter(
                dev, BLADERF_CHANNEL_TX(0), 0, BLADERF_RFIC_TXFIR_DEFAULT);
            if (rx_restore_status < 0) {
                log_error("%s: could not restore RX filter mode: %s\n",
                          __FUNCTION__, bladerf_strerror(rx_restore_status));
            }
            if (tx_restore_status < 0) {
                log_error("%s: could not restore TX filter mode: %s\n",
                          __FUNCTION__, bladerf_strerror(tx_restore_status));
            }

            return BLADERF_ERR_UNEXPECTED;
        }
    }

    /* The AD9361 doubles the sampling rate in OVERSAMPLE mode
       so we must halve the sampling rate prior to setting */
    if (dev->feature == BLADERF_FEATURE_OVERSAMPLE) {
        rate /= 2;
    }

    /* Leaving the sub-native range: restore the default filters BEFORE
     * applying the new rate, mirroring the low-rate path above.
     *
     * With the 4x interpolation filter still active, the AD9361 computes the
     * TX clock chain as (new rate * 4). Restoring 61.44 MSPS therefore asks
     * for 245.76 MHz, above MAX_TX_HB1 (160 MHz), and the transition fails:
     *
     *   ad9361_validate_trx_clock_chain: Failed TX max rate check
     *       (245760000 > 160000000)
     *   ad9361_calculate_rf_clock_chain: Failed to find suitable dividers:
     *       ADC clock below limit
     *
     * Both chains are validated together, so RX-only applications hit this
     * too. Resetting the filters after set_sample_rate() (as before) made
     * that reset unreachable, since CHECK_STATUS() had already returned.
     *
     * The intermediate-rate step is the same one the low-rate path above
     * takes.
     *
     * 30 MSPS works for both sides of the switch: it is inside the native
     * range (no FIR needed) and 30 * 4 = 120 MHz stays under MAX_TX_HB1, so
     * it is valid with the 4x filters still active and after they are
     * cleared. */
    if (plan.leave_4x) {
        log_info("%s: disabling 4x decimation/interpolation filters\n",
                  __FUNCTION__);

        CHECK_STATUS(rfic->set_sample_rate(
            dev, ch, BLADERF2_RATE_FIR_INTERMEDIATE));

        /* As when entering 4x mode, changing the RX FIR while the TX
         * interpolation filter is still active presents a transient
         * 30/120 MHz clock pair to AD9361 TX quadrature calibration.
         * That pair has no supported calibration NCO mapping. Defer the
         * automatic calibration until the TX FIR is restored below. */
        bool tx_quad_was_manual = board_data->phy->manual_tx_quad_cal_en;
        board_data->phy->manual_tx_quad_cal_en = true;
        int filter_status = rfic->set_filter(
            dev, BLADERF_CHANNEL_RX(0), BLADERF_RFIC_RXFIR_DEFAULT, 0);
        board_data->phy->manual_tx_quad_cal_en = tx_quad_was_manual;
        CHECK_STATUS(filter_status);

        CHECK_STATUS(rfic->set_filter(dev, BLADERF_CHANNEL_TX(0), 0,
                                      BLADERF_RFIC_TXFIR_DEFAULT));
    }

    /* Set the sample rate */
    CHECK_STATUS(rfic->set_sample_rate(dev, ch, rate));

    /* If requested, fetch the new sample rate and return it. */
    if (actual != NULL) {
        CHECK_STATUS(dev->board->get_sample_rate(dev, ch, actual));
    }

    /* Warn the user if this isn't achievable */
    check_total_sample_rate(dev);

    return 0;
}


/******************************************************************************/
/* Bandwidth */
/******************************************************************************/

static int bladerf2_get_bandwidth_range(struct bladerf *dev,
                                        bladerf_channel ch,
                                        struct bladerf_range const **range)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    NULL_CHECK(range);

    *range = &bladerf2_bandwidth_range;

    return 0;
}

static int bladerf2_get_bandwidth(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_bandwidth *bandwidth)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    return board_data->rfic->get_bandwidth(dev, ch, bandwidth);
}

static int bladerf2_set_bandwidth(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_bandwidth bandwidth,
                                  bladerf_bandwidth *actual)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    if (dev->feature == BLADERF_FEATURE_OVERSAMPLE) {
        log_warning("bandwidth assignements with oversample feature enabled yields unkown results\n");
    }

    struct bladerf2_board_data *board_data = dev->board_data;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    return board_data->rfic->set_bandwidth(dev, ch, bandwidth, actual);
}


/******************************************************************************/
/* Frequency */
/******************************************************************************/

static int bladerf2_get_frequency_range(struct bladerf *dev,
                                        bladerf_channel ch,
                                        const struct bladerf_range **range)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    NULL_CHECK(range);

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        *range = &bladerf2_tx_frequency_range;
    } else {
        *range = &bladerf2_rx_frequency_range;
    }

    return 0;
}

static bool bladerf2_rx_retune_blocks_rf_config(
    struct bladerf2_board_data *board_data)
{
    uint8_t pending_count;
    bool outcome_unknown;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    pending_count = board_data->rx_retune2_pending_count;
    outcome_unknown = board_data->rx_retune2_outcome_unknown;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    return bladerf2_rx_retune_blocks_rf_tune(pending_count, outcome_unknown);
}

static int bladerf2_select_band(struct bladerf *dev,
                                bladerf_channel ch,
                                bladerf_frequency frequency)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    return board_data->rfic->select_band(dev, ch, frequency);
}

int bladerf2_rfic_reference_clock_status(struct bladerf *dev)
{
    uint32_t config_gpio;
    uint32_t rffe_status;
    int status;

    if (dev == NULL || dev->backend == NULL) {
        return BLADERF_ERR_INVAL;
    }

    status = dev->backend->config_gpio_read(dev, &config_gpio);
    if (status != 0) {
        return status;
    }

    if ((config_gpio & (1u << CFG_GPIO_CLOCK_SELECT)) != 0 ||
        (config_gpio & (1u << CFG_GPIO_PLL_EN)) == 0) {
        /* CLKIN is the specified 38.4 MHz direct reference. With onboard
         * selection, a disabled ADF400x leaves the nominal VCTCXO running. */
        return 0;
    }

    status = dev->backend->rffe_control_read(dev, &rffe_status);
    if (status != 0) {
        return status;
    }

    return (rffe_status & (1u << RFFE_CONTROL_ADF_MUXOUT)) != 0
               ? 0 : BLADERF_ERR_FPGA_OP;
}

static int bladerf2_get_frequency(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_frequency *frequency)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(frequency);

    struct bladerf2_board_data *board_data = dev->board_data;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    bool model_known = bladerf2_rfic_frequency_model_valid(
        board_data->rfic_reference_clock_known,
        board_data->rfic_frequency_model_known);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (!model_known) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    int reference_status = bladerf2_rfic_reference_clock_status(dev);
    if (reference_status != 0) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rfic_reference_clock_known = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return BLADERF_ERR_WOULD_BLOCK;
    }

    return board_data->rfic->get_frequency(dev, ch, frequency);
}

static int bladerf2_set_frequency(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_frequency frequency)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    /* A queued NIOS RX fastlock can change the shared RFIC state independently
     * of the selected tuning owner. Fence both host- and FPGA-tuning setters
     * until its completion record is reconciled or the queue is cleared. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    uint8_t rx_retune_pending_count = board_data->rx_retune2_pending_count;
    bool rx_retune_outcome_unknown = board_data->rx_retune2_outcome_unknown;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (bladerf2_rx_retune_blocks_rf_tune(rx_retune_pending_count,
                                         rx_retune_outcome_unknown)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    bool model_known = bladerf2_rfic_frequency_model_valid(
        board_data->rfic_reference_clock_known,
        board_data->rfic_frequency_model_known);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (!model_known) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    int reference_status = bladerf2_rfic_reference_clock_status(dev);
    if (reference_status != 0) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rfic_reference_clock_known = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return BLADERF_ERR_WOULD_BLOCK;
    }

    struct ad9361_rf_phy *phy = board_data->phy;
    uint32_t table_before = phy != NULL ? phy->current_table : 0;
    int status = board_data->rfic->set_frequency(dev, ch, frequency);
    /* Only a gain-table reload re-maps the manual index. Re-writing gain on
     * every RX tune also ran inside event-driven retunes. */
    if (status == 0 && !BLADERF_CHANNEL_IS_TX(ch) && phy != NULL &&
        phy->current_table != table_before) {
        /* The RX LO is shared: a gain-table reload covers both lanes. */
        status = bladerf2_rx_reapply_mgc_gain(dev, BLADERF_CHANNEL_RX(0));
        if (status == 0) {
            status = bladerf2_rx_reapply_mgc_gain(dev, BLADERF_CHANNEL_RX(1));
        }
    }
    return status;
}

static int bladerf2_invalidate_rx_data(struct bladerf *dev, bladerf_channel ch,
                                       uint32_t reason)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    return bladerf2_rx_data_invalidate(dev, ch, reason);
}

static void bladerf2_reconfigure_complete_cb(struct bladerf *dev,
                                             bladerf_channel ch)
{
    if (!bladerf2_channel_valid(ch)) {
        return;
    }
    bladerf2_rx_reconfigure_complete(dev, ch);
}

int bladerf2_tx_gate_abort_fail_closed(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    uint32_t link_status)
{
    int status;
    bool report_abort_failure;
    uint64_t transport_failure_generation;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->tx_async_fault_flush_required = true;
    board_data->tx_async_fault_flush_generation++;
    board_data->tx_retune2_completion_faulted = true;
    board_data->tx_retune2_applied_waiting_rf_valid = false;
    board_data->tx_retune_recovery_pending = true;
    if (!board_data->tx_gate_abort_pending) {
        board_data->tx_gate_abort_failure_reported = false;
    }
    board_data->tx_gate_abort_pending = true;
    board_data->tx_retune_gate_release_requested = false;
    transport_failure_generation =
        board_data->tx_async_transport_failure_generation;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    status = nios_tx_retune_gate_abort(dev);
    if (status != 0) {
        board_data->tx_recovery_blocked = true;
        board_data->tx_status_unavailable_reported = true;
        bladerf2_tx_stream_set_faulted(board_data, true);
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        report_abort_failure =
            !board_data->tx_gate_abort_failure_reported;
        board_data->tx_gate_abort_failure_reported = true;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (report_abort_failure) {
            bladerf2_tx_stream_event(
                dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0,
                link_status, status);
        }
    } else {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (board_data->tx_async_transport_failure_generation ==
            transport_failure_generation) {
            board_data->tx_gate_abort_pending = false;
            board_data->tx_gate_abort_failure_reported = false;
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }
    return status;
}

static int bladerf2_tx_frequency_reconfigure_begin(
    struct bladerf *dev, bladerf_channel ch, bladerf_frequency target_hz)
{
    if (ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0;

    WITH_MUTEX(&dev->lock, {
        bool gate_abort_pending;
        uint8_t pending_count;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        gate_abort_pending = board_data->tx_gate_abort_pending;
        pending_count = board_data->tx_retune2_pending_count;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (board_data->rf_transition_setter_active ||
            board_data->tx_frequency_reconfigure_active ||
            board_data->tx_rf_config_operation_active ||
            pending_count != 0 ||
            board_data->tx_recovery_blocked || gate_abort_pending) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            /* The public API releases dev->lock between begin, LO write,
             * and completion. Reserve the whole interval so other RF
             * mutators and TX retunes cannot interleave with this tune. */
            board_data->tx_frequency_reconfigure_active = true;
            /* Invalidate any TX RFIC snapshot collected before this
             * configuration transaction began. */
            board_data->tx_channel_state_generation++;
            /* Only handles that have used the scheduled NIOS path can have
             * an outstanding queue. Preserve ordinary host tuning on older
             * firmware where retune2 is unavailable. */
            if (board_data->tx_retune2_failure_watch_active) {
                bool inject_queue_clear_failure = false;
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
                const char *requested_test =
                    getenv("BLADERF_TEST_RX_TRANSITION_STALL");
                inject_queue_clear_failure = requested_test != NULL &&
                    strcmp(requested_test,
                           "RUNTIME_TX_QUEUE_CLEAR_FAILURE") == 0;
#endif
                if (inject_queue_clear_failure) {
                    status = BLADERF_ERR_IO;
                } else if (dev->backend->retune2 == NULL) {
                    status = BLADERF_ERR_UNSUPPORTED;
                } else {
                    status = dev->backend->retune2(
                        dev, ch, NIOS_PKT_RETUNE2_CLEAR_QUEUE,
                        0, 0, 0, 0, 0);
                }
            }
            if (status == 0) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->tx_retune2_completion_faulted = true;
                board_data->tx_retune2_applied_waiting_rf_valid = false;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                board_data->tx_rfic_state_valid_reported = false;
                board_data->tx_retune_recovery_pending = true;
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_FREQUENCY_INVALID,
                    target_hz, 0, 0, 0);
                status = nios_tx_retune_gate_arm(dev, 0, true);
                if (status == 0) {
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    board_data->tx_retune_gate_release_requested = false;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                } else {
                    (void)bladerf2_tx_gate_abort_fail_closed(
                        dev, board_data, 0);
                    bladerf2_tx_retune_event(
                        dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                        target_hz, 0, 0, status);
                }
            } else {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->tx_retune2_completion_faulted = true;
                board_data->tx_retune2_applied_waiting_rf_valid = false;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                board_data->tx_retune_recovery_pending = true;
                board_data->tx_rfic_state_valid_reported = false;
                uint8_t pending_count;
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                pending_count = board_data->tx_retune2_pending_count;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    target_hz, 0, pending_count, status);
                /* Queue-clear failure leaves NIOS retunes unaccounted for.
                 * Revoke TX at the FPGA boundary and require a mute ACK
                 * before returning the failed direct tune. */
                (void)bladerf2_tx_gate_abort_fail_closed(
                    dev, board_data, 0);
            }
        }
        if (status != 0) {
            board_data->tx_frequency_reconfigure_active = false;
        }
    });

    return status;
}

static void bladerf2_tx_frequency_reconfigure_complete(
    struct bladerf *dev, bladerf_channel ch, bladerf_frequency target_hz,
    int tune_status)
{
    if (ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        return;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_frequency readback_hz = 0;
    int readback_status;
    uint8_t pending_count;

    WITH_MUTEX(&dev->lock, {
        /* Discard a monitor snapshot taken after invalidation began but
         * before the actual AD9361 tune completed. */
        board_data->tx_channel_state_generation++;
        readback_status = board_data->rfic->get_frequency(
            dev, ch, &readback_hz);
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        pending_count = board_data->tx_retune2_pending_count;
        board_data->tx_retune2_completion_faulted =
            tune_status != 0 || readback_status != 0 ||
            !bladerf2_rfic_frequency_matches(target_hz, readback_hz) ||
            bladerf2_retune_completion_unresolved(pending_count);
        board_data->tx_retune2_applied_waiting_rf_valid =
            tune_status == 0 && readback_status == 0 &&
            bladerf2_rfic_frequency_matches(target_hz, readback_hz) &&
            pending_count == 0;
        board_data->tx_retune2_applied_frequency_hz = readback_hz;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

        if (tune_status != 0) {
            (void)bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
        }
        if (tune_status == 0 && readback_status == 0 &&
            bladerf2_rfic_frequency_matches(target_hz, readback_hz)) {
            bladerf2_tx_retune_event(
                dev, BLADERF_RF_EVT_TX_RETUNE_APPLIED, target_hz,
                readback_hz, pending_count, tune_status);
        } else {
            bladerf2_tx_retune_event(
                dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                target_hz, readback_status == 0 ? readback_hz : 0,
                pending_count,
                readback_status != 0 ? readback_status :
                                       BLADERF_ERR_UNEXPECTED);
        }
        board_data->tx_frequency_reconfigure_active = false;
    });
}

static void bladerf2_rx_stream_overrun_cb(struct bladerf *dev,
                                         uint32_t source_flags,
                                         uint8_t epoch_id,
                                         uint64_t fpga_timestamp,
                                         bool fpga_timestamp_valid)
{
    bladerf2_rx_stream_overrun(dev, source_flags, epoch_id, fpga_timestamp,
                               fpga_timestamp_valid);
}

static void bladerf2_rx_sync_data_valid_cb(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t admission_monotonic_ns)
{
    bladerf2_rx_transition_note_first_packet_at(
        dev, metadata, layout, admission_monotonic_ns);
    bladerf2_rx_report_clipping(dev, metadata);
}

static uint32_t bladerf2_rx_sync_data_admission_reason(
    struct bladerf *dev, bladerf_channel_layout layout, uint8_t epoch_id,
    uint64_t timestamp, unsigned int samples,
    uint64_t *admission_monotonic_ns)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_metadata metadata = {0};
    uint32_t reason;

    if (dev == NULL || dev->board_data == NULL) {
        return BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
    }
    board_data = dev->board_data;
    metadata.timestamp = timestamp;
    metadata.actual_count = samples;
    metadata.rx_epoch_id = epoch_id;
    metadata.rx_epoch_id_valid = 1;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    reason = bladerf2_rx_sync_data_admission_reason_locked(
        board_data, &metadata, layout, admission_monotonic_ns);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return reason;
}

static void bladerf2_rx_async_note_withheld_source(
    struct bladerf *dev, uint32_t reason, const uint8_t *buffer,
    size_t length, size_t message_size)
{
    uint8_t source_epoch_id;

    if (buffer != NULL && length >= METADATA_HEADER_SIZE &&
        message_size >= METADATA_HEADER_SIZE &&
        metadata_get_rx_epoch_id(buffer, &source_epoch_id)) {
        bladerf2_rx_data_withheld_at(
            dev, reason, source_epoch_id, metadata_get_timestamp(buffer),
            true);
    } else {
        bladerf2_rx_data_withheld(dev, reason);
    }
}

static bool bladerf2_rx_async_buffer_valid(struct bladerf *dev,
                                           bladerf_channel_layout layout,
                                           bladerf_format format,
                                           const void *buffer,
                                           size_t length,
                                           struct bladerf_metadata *metadata)
{
    struct bladerf2_board_data *board_data;
    bool contract_enabled;
    bool epoch_valid;
    uint8_t epoch_id;
    uint8_t transition_epoch_id;
    uint32_t transaction_id;
    uint64_t first_valid_timestamp;
    size_t message_size;
    size_t bytes_per_sample;
    size_t timestamp_step;
    bool have_expected_timestamp;
    uint64_t expected_timestamp;
    uint64_t next_timestamp = 0;
    const uint8_t *bytes = buffer;
    enum metadata_rx_buffer_epoch_result validation;

    if ((layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return true;
    }
    if (dev == NULL || dev->board_data == NULL || buffer == NULL) {
        return false;
    }

    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    contract_enabled = board_data->rf_transition_epoch_contract_enabled;
    epoch_valid = board_data->rf_transition_epoch_certified;
    epoch_id = board_data->rf_transition_certified_epoch_id;
    transition_epoch_id = board_data->rf_transition_epoch_id;
    transaction_id = board_data->rf_transition_current_id;
    first_valid_timestamp = board_data->rf_transition_first_valid_timestamp;
    message_size = board_data->msg_size;
    have_expected_timestamp = board_data->rx_async_have_expected_timestamp &&
        board_data->rx_async_timestamp_epoch_id == epoch_id;
    expected_timestamp = board_data->rx_async_expected_timestamp;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    if (!contract_enabled) {
        return true;
    }
    /* PACKET_META reuses the epoch-tag word for its packet header, and raw
     * sample formats carry no epoch identity. Once callers require an epoch,
     * do not let either format bypass the gate. The event-only callback tells
     * asynchronous consumers that this transfer was withheld. */
    if (!metadata_rx_format_has_epoch_tag(format)) {
        bladerf2_rx_format_unsupported(dev, format, true);
        return false;
    }

#ifdef BLADERF_ENABLE_TEST_RX_EPOCH_METADATA_FAULT_INJECTION
    /* Exercise the actual async admission path with a corrupted first META
     * header. This is test-build-only and one-shot per open device; production
     * never mutates the USB transfer buffer. */
    const char *metadata_fault =
        getenv("BLADERF_TEST_RX_EPOCH_METADATA_FAULT");
    if (metadata_fault != NULL && metadata_fault[0] != '\0' &&
        (strcmp(metadata_fault, "stale_epoch") == 0 ||
         strcmp(metadata_fault, "pre_boundary") == 0) &&
        message_size >= METADATA_HEADER_SIZE &&
        length >= message_size) {
        bool inject = false;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (board_data->rf_transition_epoch_contract_enabled &&
            board_data->rf_transition_epoch_certified &&
            board_data->rf_transition_certified_epoch_id == epoch_id &&
            board_data->rf_transition_first_valid_timestamp ==
                first_valid_timestamp &&
            !board_data->test_rx_epoch_metadata_fault_injected) {
            board_data->test_rx_epoch_metadata_fault_injected = true;
            inject = true;
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

        if (inject) {
            uint8_t *mutable_bytes = (uint8_t *)(uintptr_t)buffer;
            if (strcmp(metadata_fault, "stale_epoch") == 0) {
                uint32_t stale_tag = HOST_TO_LE32(
                    METADATA_RX_EPOCH_TAG_VALID |
                    ((epoch_id - 1u) & METADATA_RX_EPOCH_ID_MASK));
                memcpy(&mutable_bytes[METADATA_RESV_OFFSET], &stale_tag,
                       sizeof(stale_tag));
            } else if (strcmp(metadata_fault, "pre_boundary") == 0) {
                uint64_t stale_timestamp =
                    HOST_TO_LE64(first_valid_timestamp - 1u);
                memcpy(&mutable_bytes[METADATA_TIMESTAMP_OFFSET],
                       &stale_timestamp, sizeof(stale_timestamp));
            }
        }
    }
#endif

    if (!epoch_valid) {
        /* The interval is already fenced from callers. Do not reinterpret
         * the intentionally suppressed transition interval as USB loss; the
         * next certified epoch establishes a fresh timestamp baseline. Keep
         * the source packet's FPGA epoch/timestamp when available so delayed
         * USB callbacks remain distinguishable from the current transition. */
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (metadata_rx_uncertified_snapshot_is_current(
                transaction_id, transition_epoch_id,
                board_data->rf_transition_current_id,
                board_data->rf_transition_epoch_id,
                board_data->rf_transition_epoch_certified)) {
            board_data->rx_async_have_expected_timestamp = false;
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        bladerf2_rx_async_note_withheld_source(
            dev, BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED, bytes, length,
            message_size);
        return false;
    }

    bytes_per_sample = samples_to_bytes(format, 1);
    if (message_size <= METADATA_HEADER_SIZE || bytes_per_sample == 0) {
        bladerf2_rx_format_unsupported(dev, format, true);
        return false;
    }
    timestamp_step = (message_size - METADATA_HEADER_SIZE) / bytes_per_sample;
    if (layout == BLADERF_RX_X2) {
        timestamp_step /= 2;
    }
    validation = metadata_rx_buffer_epoch_contiguous(
        bytes, length, message_size, epoch_id, first_valid_timestamp,
        have_expected_timestamp, expected_timestamp, timestamp_step,
        &next_timestamp);

    if (validation == METADATA_RX_BUFFER_CONTIGUOUS) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        /* Parsing the metadata can take long enough for a concurrent RFIC
         * setter to revoke this certificate. Recheck at the commit point so
         * a buffer validated against a stale snapshot cannot be admitted or
         * move the timestamp cursor past the invalidation. This lock is the
         * linearization point between async admission and epoch invalidation. */
        if (!bladerf2_rx_layout_satisfies_transition(
                board_data->rf_transition_rx_x2_host_data_required, layout)) {
            bladerf2_rx_transition_fail_first_host_data_locked(
                board_data, BLADERF_ERR_UNSUPPORTED);
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_rx_layout_unsupported(dev, layout, true);
            return false;
        }
        uint64_t now_ns = 0;
        if (bladerf_monotonic_now_ns(&now_ns) != 0) {
            now_ns = 0;
        }
        if (!bladerf2_rx_first_host_data_admissible(
                board_data->rf_transition_first_host_data_required,
                board_data->rf_transition_first_host_data_reported,
                board_data->rf_transition_first_host_data_deadline_ns,
                now_ns)) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_rx_async_note_withheld_source(
                dev, BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED, bytes, length,
                message_size);
            return false;
        }
        if (!bladerf2_rx_layout_matches_channel_mask(
                layout, board_data->rf_transition_current_channel,
                board_data->rx_channel_enable_mask_valid,
                board_data->rx_channel_enable_mask)) {
            uint64_t rejected_timestamp = metadata_get_timestamp(bytes);
            bladerf2_rx_transition_fail_first_host_data_locked(
                board_data, BLADERF_ERR_UNSUPPORTED);
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_rx_data_withheld_at(
                dev, BLADERF_RF_WITHHELD_RX_CHANNEL_SELECTION, epoch_id,
                rejected_timestamp, true);
            return false;
        }
        if (!metadata_rx_epoch_commit_timestamp(
                contract_enabled, epoch_valid, epoch_id,
                first_valid_timestamp,
                board_data->rf_transition_epoch_contract_enabled,
                board_data->rf_transition_epoch_certified,
                board_data->rf_transition_certified_epoch_id,
                board_data->rf_transition_first_valid_timestamp,
                next_timestamp,
                &board_data->rx_async_have_expected_timestamp,
                &board_data->rx_async_timestamp_epoch_id,
                &board_data->rx_async_expected_timestamp)) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_rx_async_note_withheld_source(
                dev, BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED, bytes, length,
                message_size);
            return false;
        }
        bladerf2_rx_data_rearm_notifications_locked(board_data);

        /* This callback runs at host transfer admission, after epoch and
         * timestamp validation but before either async delivery or sync-ring
         * insertion. Publish the event here for both paths: a transition
         * waiter must not require a simultaneous sync_rx reader merely to
         * prove that the first valid packet reached the host pipeline. A
         * later sync read still rechecks the epoch before exposing IQ. */
        struct bladerf_metadata first_packet = {0};
        first_packet.timestamp = metadata_get_timestamp(bytes);
        first_packet.actual_count = (unsigned int)(length / bytes_per_sample);
        first_packet.rx_epoch_id = epoch_id;
        first_packet.rx_epoch_id_valid = 1;
        for (size_t offset = 0; offset < length; offset += message_size) {
            first_packet.rx_clipping_flags |=
                metadata_get_rx_clipping_flags(bytes + offset);
        }
        if (metadata != NULL) {
            metadata->timestamp = first_packet.timestamp;
            metadata->rx_epoch_id = epoch_id;
            metadata->rx_epoch_id_valid = 1;
            metadata->rx_clipping_flags = first_packet.rx_clipping_flags;
        }
        if (now_ns != 0) {
            bladerf2_rx_transition_note_first_packet_epoch_locked_at(
                dev, &first_packet, layout, now_ns);
        } else {
            bladerf2_rx_transition_note_first_packet_epoch_locked(
                dev, &first_packet, layout);
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        bladerf2_rx_report_clipping(dev, &first_packet);
        return true;
    }

    if (validation == METADATA_RX_BUFFER_DISCONTINUITY) {
        /* Rebase after withholding this transfer. A subsequent contiguous
         * transfer can resume without accepting the discontinuous samples.
         * As with admission, a concurrent setter may revoke the epoch after
         * our snapshot; do not write a stale timestamp cursor into the new
         * configuration. */
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (!metadata_rx_epoch_commit_timestamp(
                contract_enabled, epoch_valid, epoch_id,
                first_valid_timestamp,
                board_data->rf_transition_epoch_contract_enabled,
                board_data->rf_transition_epoch_certified,
                board_data->rf_transition_certified_epoch_id,
                board_data->rf_transition_first_valid_timestamp,
                next_timestamp,
                &board_data->rx_async_have_expected_timestamp,
                &board_data->rx_async_timestamp_epoch_id,
                &board_data->rx_async_expected_timestamp)) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_rx_async_note_withheld_source(
                dev, BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED, bytes, length,
                message_size);
            return false;
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        /* One line per discontinuity, at most one per second: this runs on
         * the libusb event thread, the only thread that resubmits RX
         * transfers. A burst of gaps logged one line each (22 in 0.8 s on
         * 2026-10-20 09:41) blocks on the journal pipe exactly when the
         * stream is already behind. Suppressed lines are counted.
         * delta: expected vs received timestamp of the rejected buffer
         * (negative or one buffer = reordering, otherwise lost samples);
         * first_gap: first gap inside the transfer, message index and size. */
        {
            static uint64_t last_log_ns = 0;
            static unsigned suppressed = 0;
            struct timespec now_ts;
            clock_gettime(CLOCK_MONOTONIC, &now_ts);
            const uint64_t now_ns = (uint64_t)now_ts.tv_sec * 1000000000ULL +
                                    (uint64_t)now_ts.tv_nsec;
            if (last_log_ns != 0 && now_ns - last_log_ns < 1000000000ULL) {
                suppressed++;
            } else {
                size_t gap_msg = 0;
                int64_t gap = 0;
                for (size_t off = message_size; off < length; off += message_size) {
                    const uint64_t prev = metadata_get_timestamp(bytes + off - message_size);
                    const uint64_t cur = metadata_get_timestamp(bytes + off);
                    if (cur != prev + timestamp_step) {
                        gap_msg = off / message_size;
                        gap = (int64_t)(cur - prev - timestamp_step);
                        break;
                    }
                }
                log_warning("RX async timestamp discontinuity: epoch=%u delta=%" PRId64
                            " first_gap msg=%zu of %zu gap=%" PRId64
                            " suppressed_since_last=%u\n",
                            (unsigned)epoch_id,
                            (int64_t)(metadata_get_timestamp(bytes) - expected_timestamp),
                            gap_msg, length / message_size, gap, suppressed);
                last_log_ns = now_ns;
                suppressed = 0;
            }
        }
        bladerf2_rx_async_timestamp_discontinuity(
            dev, epoch_id, expected_timestamp);
    } else {
        uint8_t source_epoch_id;
        uint64_t source_timestamp;
        if (metadata_rx_buffer_invalid_source(
                bytes, length, message_size, epoch_id,
                first_valid_timestamp, &source_epoch_id,
                &source_timestamp)) {
            bladerf2_rx_data_withheld_at(
                dev, BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH,
                source_epoch_id, source_timestamp, true);
        } else {
            bladerf2_rx_data_withheld(
                dev, BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH);
        }
    }
    return false;
}

static uint64_t bladerf2_tx_async_buffer_generation(struct bladerf *dev)
{
    if (dev == NULL || dev->board_data == NULL) {
        return 0;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    uint64_t generation;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    generation = board_data->tx_async_admission_generation;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return generation;
}

static int bladerf2_tx_async_submit_lease_acquire(
    struct bladerf *dev, uint64_t admission_generation)
{
    struct bladerf2_board_data *board_data;
    bool admitted;

    if (dev == NULL || dev->board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    admitted = board_data->tx_async_admission_generation ==
                   admission_generation &&
        !board_data->tx_async_fault_flush_required &&
        bladerf2_tx_admission_allowed(
            board_data->tx_async_link_certified,
            board_data->tx_async_rfic_state_certified,
            board_data->tx_stream_faulted_async,
            board_data->tx_async_transport_faulted,
            board_data->tx_gate_abort_pending,
            board_data->tx_retune2_applied_waiting_rf_valid ||
                board_data->tx_retune_gate_release_requested,
            board_data->tx_retune2_pending_count,
            board_data->tx_retune2_completion_faulted,
            bladerf2_rfic_frequency_model_valid(
                board_data->rfic_reference_clock_known,
                board_data->rfic_frequency_model_known));
    if (admitted) {
        board_data->tx_async_submit_leases++;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return admitted ? 0 : BLADERF_ERR_WOULD_BLOCK;
}

static void bladerf2_tx_async_submit_lease_release(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL) {
        return;
    }
    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    if (board_data->tx_async_submit_leases != 0) {
        board_data->tx_async_submit_leases--;
    } else {
        log_error("TX async submit lease underflow\n");
        board_data->tx_recovery_blocked = true;
    }
    COND_BROADCAST(&board_data->rx_async_epoch_cond);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

static int bladerf2_wait_tx_async_idle(struct bladerf *dev,
                                       unsigned int timeout_ms)
{
    struct bladerf2_board_data *board_data;
    uint64_t start_ns = 0;
    int status = 0;

    if (dev == NULL || dev->board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;
    if (timeout_ms != 0 && bladerf_monotonic_now_ns(&start_ns) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    /* Waiting for zero while admission is open is not a barrier: a producer
     * could acquire another lease immediately after this function returns. */
    if (!board_data->tx_async_fault_flush_required) {
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return BLADERF_ERR_INVAL;
    }
    while (board_data->tx_async_submit_leases != 0) {
        if (timeout_ms == 0) {
            status = COND_WAIT(&board_data->rx_async_epoch_cond,
                               &board_data->rx_async_epoch_lock);
        } else {
            unsigned int remaining_ms;
            status = bladerf_timeout_remaining_ms(
                start_ns, timeout_ms, &remaining_ms);
            if (status == BLADERF_ERR_TIMEOUT) {
                break;
            }
            if (status == 0) {
                status = COND_TIMED_WAIT(
                    &board_data->rx_async_epoch_cond,
                    &board_data->rx_async_epoch_lock, remaining_ms);
            }
        }
        if (status == THREAD_TIMEOUT) {
            status = BLADERF_ERR_TIMEOUT;
            break;
        }
        if (status != 0) {
            if (status != BLADERF_ERR_TIMEOUT) {
                status = BLADERF_ERR_UNEXPECTED;
            }
            break;
        }
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return status;
}

static bool bladerf2_tx_note_first_data_admitted(
    struct bladerf *dev, uint64_t admission_generation)
{
    uint64_t loss_count = 0;
    int status;
    bool admitted;

    if (dev == NULL || dev->board_data == NULL || dev->board == NULL ||
        dev->board->get_loss_event_count == NULL) {
        return false;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    const bool generation_matches =
        board_data->tx_async_admission_generation == admission_generation;
    admitted = !board_data->tx_async_fault_flush_required &&
        bladerf2_tx_admission_allowed(
        board_data->tx_async_link_certified,
        board_data->tx_async_rfic_state_certified,
        board_data->tx_stream_faulted_async,
        board_data->tx_async_transport_faulted,
        board_data->tx_gate_abort_pending,
        board_data->tx_retune2_applied_waiting_rf_valid ||
            board_data->tx_retune_gate_release_requested,
        board_data->tx_retune2_pending_count,
        board_data->tx_retune2_completion_faulted,
        bladerf2_rfic_frequency_model_valid(
            board_data->rfic_reference_clock_known,
            board_data->rfic_frequency_model_known));
    const bool already_started = board_data->tx_first_data_admitted;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (!generation_matches || !admitted) {
        return false;
    }
    if (already_started) {
        return true;
    }

    /* Called after the backend accepted the first host buffer. Empty-FIFO
     * events before this boundary are startup; later increments are losses. */
    uint64_t observation_sequence = 0;
    status = bladerf2_get_loss_event_count_with_sequence(
        dev, BLADERF_TX, &loss_count, &observation_sequence);
    if (status != 0) {
        return false;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    admitted = !board_data->tx_async_fault_flush_required &&
        bladerf2_tx_admission_allowed(
        board_data->tx_async_link_certified,
        board_data->tx_async_rfic_state_certified,
        board_data->tx_stream_faulted_async,
        board_data->tx_async_transport_faulted,
        board_data->tx_gate_abort_pending,
        board_data->tx_retune2_applied_waiting_rf_valid ||
            board_data->tx_retune_gate_release_requested,
        board_data->tx_retune2_pending_count,
        board_data->tx_retune2_completion_faulted,
        bladerf2_rfic_frequency_model_valid(
            board_data->rfic_reference_clock_known,
            board_data->rfic_frequency_model_known));
    if (board_data->tx_async_admission_generation != admission_generation ||
        board_data->tx_async_fault_flush_required ||
        !admitted) {
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return false;
    }
    if (!board_data->tx_first_data_admitted) {
        board_data->tx_fpga_loss_count_last = loss_count;
        board_data->tx_fpga_loss_count_valid = true;
        board_data->tx_fpga_loss_count_observation_sequence =
            observation_sequence;
        board_data->tx_first_data_admitted = true;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return true;
}

static bool bladerf2_tx_async_buffer_valid(struct bladerf *dev)
{
    int status;
    if (dev == NULL || dev->board_data == NULL) {
        return false;
    }

    /* The FPGA START ACK precedes the monitor's RFIC PLL/ENSM/BBPLL
     * observation. Do not terminate an async stream in that narrow initial
     * state; wait for the positive status event. Faulted/revoked states are
     * rejected immediately. Readiness follows the monitor's status event. */
    status = bladerf2_tx_wait_for_validity(dev);
    if (status != 0) {
        struct bladerf2_board_data *board_data = dev->board_data;
        bool link_certified;
        bool rfic_certified;
        bool frequency_model_valid;
        bool stream_faulted;
        bool transport_faulted;
        bool gate_abort_pending;
        bool retune_applied_waiting;
        bool gate_release_requested;
        unsigned int pending_retunes;
        bool completion_faulted;
        char monitor_stage[sizeof(board_data->rx_fault_monitor_stage)] = {0};
        bool tx_direction_on;
        uint8_t tx_channel_mask;
        bool tx_frequency_reconfigure_active;
        bool tx_rf_config_operation_active;
        bool rf_transition_pending;
        bool rf_transition_setter_active;
        int board_state;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        link_certified = board_data->tx_async_link_certified;
        rfic_certified = board_data->tx_async_rfic_state_certified;
        frequency_model_valid = bladerf2_rfic_frequency_model_valid(
            board_data->rfic_reference_clock_known,
            board_data->rfic_frequency_model_known);
        stream_faulted = board_data->tx_stream_faulted_async;
        transport_faulted = board_data->tx_async_transport_faulted;
        gate_abort_pending = board_data->tx_gate_abort_pending;
        retune_applied_waiting =
            board_data->tx_retune2_applied_waiting_rf_valid;
        gate_release_requested =
            board_data->tx_retune_gate_release_requested;
        pending_retunes = board_data->tx_retune2_pending_count;
        completion_faulted = board_data->tx_retune2_completion_faulted;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        MUTEX_LOCK(&dev->lock);
        tx_direction_on = board_data->rf_link_dir_on[1];
        tx_channel_mask = board_data->tx_channel_enable_mask;
        tx_frequency_reconfigure_active =
            board_data->tx_frequency_reconfigure_active;
        tx_rf_config_operation_active =
            board_data->tx_rf_config_operation_active;
        rf_transition_pending = board_data->rf_transition_pending;
        rf_transition_setter_active =
            board_data->rf_transition_setter_active;
        board_state = board_data->state;
        MUTEX_UNLOCK(&dev->lock);
        if (board_data->rx_fault_monitor_sync_initialized) {
            MUTEX_LOCK(&board_data->rx_fault_monitor_lock);
            memcpy(monitor_stage, board_data->rx_fault_monitor_stage,
                   sizeof(monitor_stage));
            MUTEX_UNLOCK(&board_data->rx_fault_monitor_lock);
        }
        log_warning("Async TX validity wait failed: %s (link=%u rfic=%u "
                    "frequency_model=%u stream_fault=%u transport_fault=%u "
                    "gate_abort=%u applied_waiting=%u release_requested=%u "
                    "queued=%u completion_fault=%u tx_direction=%u "
                    "tx_mask=0x%x tune_active=%u config_active=%u "
                    "rx_transition=%u setter_active=%u board_state=%u "
                    "monitor_stage=%s)\n",
                    bladerf_strerror(status), link_certified, rfic_certified,
                    frequency_model_valid, stream_faulted, transport_faulted,
                    gate_abort_pending, retune_applied_waiting,
                    gate_release_requested, pending_retunes, completion_faulted,
                    tx_direction_on, tx_channel_mask,
                    tx_frequency_reconfigure_active,
                    tx_rf_config_operation_active, rf_transition_pending,
                    rf_transition_setter_active, board_state,
                    monitor_stage[0] != '\0' ? monitor_stage : "not-started");
        return false;
    }
    return true;
}

static bool bladerf2_tx_async_buffer_valid_now(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;
    bool frequency_model_valid;
    bool admitted;

    if (dev == NULL || dev->board_data == NULL) {
        return false;
    }

    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    frequency_model_valid = bladerf2_rfic_frequency_model_valid(
        board_data->rfic_reference_clock_known,
        board_data->rfic_frequency_model_known);
    admitted = !board_data->tx_async_fault_flush_required &&
        bladerf2_tx_admission_allowed(
        board_data->tx_async_link_certified,
        board_data->tx_async_rfic_state_certified,
        board_data->tx_stream_faulted_async,
        board_data->tx_async_transport_faulted,
        board_data->tx_gate_abort_pending,
        board_data->tx_retune2_applied_waiting_rf_valid ||
            board_data->tx_retune_gate_release_requested,
        board_data->tx_retune2_pending_count,
        board_data->tx_retune2_completion_faulted,
        frequency_model_valid);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    return admitted;
}

static int bladerf2_tx_async_buffer_timestamp_check(
    struct bladerf *dev, bladerf_format format,
    const struct bladerf_metadata *metadata,
    const void *buffer, size_t length)
{
    struct bladerf2_board_data *board_data;
    const uint8_t *bytes = buffer;
    bool have_scheduled_start = false;
    uint32_t scheduled_start_flags = 0;
    bladerf_timestamp target_timestamp = 0;

    if (dev == NULL || dev->board_data == NULL || buffer == NULL) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;

    if (format == BLADERF_FORMAT_PACKET_META) {
        size_t packet_length = length;
        uint32_t flags;
        if (metadata != NULL &&
            !metadata_tx_packet_length_bytes(
                length, metadata->actual_count, &packet_length)) {
            return BLADERF_ERR_CALLBACK;
        }
        if (packet_length < METADATA_HEADER_SIZE || packet_length > length) {
            return BLADERF_ERR_CALLBACK;
        }
        flags = metadata_get_flags(bytes);
        if ((flags & BLADERF_META_FLAG_TX_BURST_START) != 0 &&
            (flags & BLADERF_META_FLAG_TX_NOW) == 0) {
            target_timestamp = metadata_get_timestamp(bytes);
            scheduled_start_flags = flags;
            have_scheduled_start = true;
        }
    } else if (format == BLADERF_FORMAT_SC16_Q11_META ||
               format == BLADERF_FORMAT_SC8_Q7_META) {
        size_t offset;
        if (board_data->msg_size < METADATA_HEADER_SIZE || length == 0 ||
            length % board_data->msg_size != 0) {
            return BLADERF_ERR_CALLBACK;
        }
        for (offset = 0; offset < length; offset += board_data->msg_size) {
            const uint32_t flags = metadata_get_flags(bytes + offset);
            if ((flags & BLADERF_META_FLAG_TX_BURST_START) != 0 &&
                (flags & BLADERF_META_FLAG_TX_NOW) == 0) {
                target_timestamp = metadata_get_timestamp(bytes + offset);
                scheduled_start_flags = flags;
                have_scheduled_start = true;
                break;
            }
        }
    } else {
        return 0;
    }

    if (have_scheduled_start) {
        bladerf_timestamp current_timestamp;
        int status = bladerf_get_timestamp(
            dev, BLADERF_TX, &current_timestamp);
        if (status != 0) {
            return status;
        }
        if (!metadata_tx_start_timestamp_valid(
                scheduled_start_flags, target_timestamp,
                current_timestamp)) {
            return BLADERF_ERR_TIME_PAST;
        }
    }
    return 0;
}

static void bladerf2_tx_async_buffer_submitted(
    struct bladerf *dev, uint64_t admission_generation)
{
    /* Nonblocking streams cannot issue a NIOS counter read in their
     * admission query. Take the loss baseline only after backend acceptance. */
    if (!bladerf2_tx_note_first_data_admitted(
            dev, admission_generation)) {
        /* The buffer is already owned by the backend. Report/fence the fault
         * without returning a submission error that could make callers retry
         * and transmit the same buffer twice. */
        bladerf2_tx_async_transport_failure(dev, BLADERF_ERR_FPGA_OP);
    }
}


/******************************************************************************/
/* RF ports */
/******************************************************************************/

static int bladerf2_set_rf_port(struct bladerf *dev,
                                bladerf_channel ch,
                                const char *port)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data      = dev->board_data;
    struct ad9361_rf_phy *phy                   = board_data->phy;
    struct bladerf_rfic_port_name_map const *pm = NULL;
    unsigned int pm_len                         = 0;
    uint32_t port_id                            = UINT32_MAX;
    size_t i;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        log_debug("%s: FPGA command mode not supported\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    });

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        pm     = bladerf2_tx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_tx_port_map);
    } else {
        pm     = bladerf2_rx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_rx_port_map);
    }

    for (i = 0; i < pm_len; i++) {
        if (strcmp(pm[i].name, port) == 0) {
            port_id = pm[i].id;
            break;
        }
    }

    if (UINT32_MAX == port_id) {
        RETURN_INVAL("port", "is not valid");
    }

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        CHECK_AD936X(ad9361_set_tx_rf_port_output(phy, port_id));
        CHECK_STATUS(bladerf2_tx_quad_calibration_finalize(dev));
    } else {
        CHECK_AD936X(ad9361_set_rx_rf_port_input(phy, port_id));
    }

    return 0;
}

static int bladerf2_get_rf_port(struct bladerf *dev,
                                bladerf_channel ch,
                                char const **port)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(port);

    struct bladerf2_board_data *board_data      = dev->board_data;
    struct ad9361_rf_phy *phy                   = board_data->phy;
    struct bladerf_rfic_port_name_map const *pm = NULL;
    unsigned int pm_len                         = 0;
    uint32_t port_id;
    bool ok;
    size_t i;

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        log_debug("%s: FPGA command mode not supported\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    });

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        pm     = bladerf2_tx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_tx_port_map);
        CHECK_AD936X(ad9361_get_tx_rf_port_output(phy, &port_id));
    } else {
        pm     = bladerf2_rx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_rx_port_map);
        CHECK_AD936X(ad9361_get_rx_rf_port_input(phy, &port_id));
    }

    ok = false;

    for (i = 0; i < pm_len; i++) {
        if (port_id == pm[i].id) {
            *port = pm[i].name;
            ok    = true;
            break;
        }
    }

    if (!ok) {
        *port = "unknown";
        log_error("%s: unexpected port_id %u\n", __FUNCTION__, port_id);
        return BLADERF_ERR_UNEXPECTED;
    }

    return 0;
}

static int bladerf2_get_rf_ports(struct bladerf *dev,
                                 bladerf_channel ch,
                                 char const **ports,
                                 unsigned int count)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf_rfic_port_name_map const *pm = NULL;
    unsigned int pm_len;
    size_t i;

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        *ports = NULL;
        return 0;
    });

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        pm     = bladerf2_tx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_tx_port_map);
    } else {
        pm     = bladerf2_rx_port_map;
        pm_len = ARRAY_SIZE(bladerf2_rx_port_map);
    }

    if (ports != NULL) {
        count = (pm_len < count) ? pm_len : count;

        for (i = 0; i < count; i++) {
            ports[i] = pm[i].name;
        }
    }

    return pm_len;
}


/******************************************************************************/
/* Scheduled Tuning */
/******************************************************************************/

/* After get_quick_tune stored a profile in AD9361 slot `rffe` and NIOS
 * saved that slot into NIOS slot `nios`, both hold the words the ADI
 * driver just cached for `rffe`. In FPGA tuning mode there is no host
 * driver cache and nothing to record. */
static void bladerf2_record_nios_fastlock_words(
    struct bladerf2_board_data *board_data, bool tx, uint16_t nios,
    uint8_t rffe)
{
    struct bladerf2_nios_fastlock_words *slot =
        &board_data->nios_fastlock_words[tx ? 1 : 0][nios];
    const struct ad9361_fastlock_entry *entry;

    slot->valid = false;
    if (board_data->phy == NULL) {
        return;
    }
    entry = &board_data->phy->fastlock.entry[tx ? 1 : 0][rffe];
    if ((entry->flags & FASTLOOK_INIT) != 0) {
        memcpy(slot->words, entry->profile_data, sizeof(slot->words));
        slot->valid = true;
    }
}

static int bladerf2_get_quick_tune(struct bladerf *dev,
                                   bladerf_channel ch,
                                   struct bladerf_quick_tune *quick_tune)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(quick_tune);

    struct bladerf2_board_data *board_data = dev->board_data;

    /* get_quick_tune() writes the mutable AD9361 fastlock bank. The active
     * transition may already hold a quick-tune handle whose RFIC slot has not
     * yet been recalled, so reject profile creation until that transaction
     * finishes. */
    if (bladerf2_quick_tune_creation_blocked(
            board_data->rf_transition_pending)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    bool model_known = bladerf2_rfic_frequency_model_valid(
        board_data->rfic_reference_clock_known,
        board_data->rfic_frequency_model_known);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (!model_known) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (bladerf2_rfic_reference_clock_status(dev) != 0) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rfic_reference_clock_known = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return BLADERF_ERR_WOULD_BLOCK;
    }

    struct controller_fns const *rfic      = board_data->rfic;
    struct band_port_map const *pm         = NULL;
    const bool tx = BLADERF_CHANNEL_IS_TX(ch);
    uint16_t candidate_nios_profile = 0;
    uint8_t pending_count;
    bool outcome_unknown;
    bool found    = false;
    bool any_free = false;
    uint8_t *used = tx ? board_data->quick_tune_tx_used
                       : board_data->quick_tune_rx_used;
    unsigned int slot;
    unsigned int i;

    bladerf_frequency freq;

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1) &&
        ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        RETURN_INVAL_ARG("channel", ch, "is not valid");
    }

    CHECK_STATUS(dev->board->get_frequency(dev, ch, &freq));

    pm = _get_band_port_map_by_freq(ch, freq);

    /* A queued NIOS retune snapshots its NIOS profile, but the AD9361
     * fastlock profile remains in a small mutable bank until activation.
     * Do not let another quick-tune request overwrite either bank slot while
     * a queued operation can still consume it. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    pending_count = tx ? board_data->tx_retune2_pending_count
                       : board_data->rx_retune2_pending_count;
    outcome_unknown = tx
        ? pending_count == 0 && board_data->tx_retune2_completion_faulted
        : board_data->rx_retune2_outcome_unknown;
    for (slot = 0; slot < NUM_BBP_FASTLOCK_PROFILES; ++slot) {
        bool conflict = false;

        if (used[slot / 8] & (1u << (slot % 8))) {
            continue;
        }
        any_free = true;
        for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            const uint8_t rffe = slot % NUM_RFFE_FASTLOCK_PROFILES;

            if (tx ? board_data->tx_retune2_pending[i].valid &&
                         bladerf2_retune_profile_slot_conflicts(
                             slot, rffe,
                             board_data->tx_retune2_pending[i].nios_profile,
                             board_data->tx_retune2_pending[i].rffe_profile)
                   : board_data->rx_retune2_pending[i].valid &&
                         bladerf2_retune_profile_slot_conflicts(
                             slot, rffe,
                             board_data->rx_retune2_pending[i].nios_profile,
                             board_data->rx_retune2_pending[i].rffe_profile)) {
                conflict = true;
                break;
            }
        }
        if (!conflict) {
            candidate_nios_profile = (uint16_t)slot;
            found                  = true;
            break;
        }
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (outcome_unknown) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (!any_free) {
        log_error("All %d %s quick tune slots are in use; release some with "
                  "bladerf_free_quick_tune() or bladerf_reset_quick_tunes()\n",
                  NUM_BBP_FASTLOCK_PROFILES, tx ? "TX" : "RX");
        return BLADERF_ERR_UNEXPECTED;
    }
    if (!found) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    if (tx) {
        quick_tune->nios_profile = candidate_nios_profile;
        log_verbose("Quick tune assigned Nios TX fast lock index: %u\n",
                    quick_tune->nios_profile);
        quick_tune->rffe_profile =
            quick_tune->nios_profile % NUM_RFFE_FASTLOCK_PROFILES;
        log_verbose("Quick tune assigned RFFE TX fast lock index: %u\n",
                    quick_tune->rffe_profile);

        board_data->nios_fastlock_words[1][quick_tune->nios_profile].valid =
            false;
        /* Create a fast lock profile in the RFIC */
        CHECK_STATUS(
            rfic->store_fastlock_profile(dev, ch, quick_tune->rffe_profile));
        /* Once AD9361 fastlock state has been touched, make sure close
         * performs the existing RFIC recovery even if the later NIOS upload
         * fails. */
        board_data->rfic_reset_on_close = true;

        /* Save a copy of the TX fast lock profile to the Nios */
        CHECK_STATUS(dev->backend->rffe_fastlock_save(
            dev, true, quick_tune->rffe_profile, quick_tune->nios_profile));
        bladerf2_record_nios_fastlock_words(board_data, true,
                                            quick_tune->nios_profile,
                                            quick_tune->rffe_profile);

        /* Set the TX band */
        quick_tune->port = (pm->rfic_port << 6);

        /* Set the TX SPDTs */
        quick_tune->spdt = (pm->spdt << 6) | (pm->spdt << 4);

    } else {
        quick_tune->nios_profile = candidate_nios_profile;
        log_verbose("Quick tune assigned Nios RX fast lock index: %u\n",
                    quick_tune->nios_profile);
        quick_tune->rffe_profile =
            quick_tune->nios_profile % NUM_RFFE_FASTLOCK_PROFILES;
        log_verbose("Quick tune assigned RFFE RX fast lock index: %u\n",
                    quick_tune->rffe_profile);

        board_data->nios_fastlock_words[0][quick_tune->nios_profile].valid =
            false;
        /* Create a fast lock profile in the RFIC */
        CHECK_STATUS(
            rfic->store_fastlock_profile(dev, ch, quick_tune->rffe_profile));
        /* Mark recovery before the NIOS upload, which can still fail. */
        board_data->rfic_reset_on_close = true;

        /* Save a copy of the RX fast lock profile to the Nios */
        CHECK_STATUS(dev->backend->rffe_fastlock_save(
            dev, false, quick_tune->rffe_profile, quick_tune->nios_profile));
        bladerf2_record_nios_fastlock_words(board_data, false,
                                            quick_tune->nios_profile,
                                            quick_tune->rffe_profile);

        /* Set the RX bit */
        quick_tune->port = NIOS_PKT_RETUNE2_PORT_IS_RX_MASK;

        /* Set the RX band */
        if (pm->rfic_port < 3) {
            quick_tune->port |= (3 << (pm->rfic_port << 1));
        } else {
            quick_tune->port |= (1 << (pm->rfic_port - 3));
        }

        /* Set the RX SPDTs */
        quick_tune->spdt = (pm->spdt << 2) | (pm->spdt);
    }

    used[quick_tune->nios_profile / 8] |=
        (uint8_t)(1u << (quick_tune->nios_profile % 8));

    return 0;
}

static int bladerf2_free_quick_tune(struct bladerf *dev,
                                    bladerf_channel ch,
                                    const struct bladerf_quick_tune *quick_tune)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(quick_tune);

    struct bladerf2_board_data *board_data = dev->board_data;
    uint8_t *used = BLADERF_CHANNEL_IS_TX(ch) ? board_data->quick_tune_tx_used
                                              : board_data->quick_tune_rx_used;

    if (quick_tune->nios_profile >= NUM_BBP_FASTLOCK_PROFILES) {
        return BLADERF_ERR_INVAL;
    }

    used[quick_tune->nios_profile / 8] &=
        (uint8_t)~(1u << (quick_tune->nios_profile % 8));
    return 0;
}

static int bladerf2_reset_quick_tunes(struct bladerf *dev, bladerf_channel ch)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    memset(BLADERF_CHANNEL_IS_TX(ch) ? board_data->quick_tune_tx_used
                                     : board_data->quick_tune_rx_used,
           0, sizeof(board_data->quick_tune_rx_used));
    return 0;
}

#if BLADERF_QUICK_TUNE_NIOS_SLOTS != NUM_BBP_FASTLOCK_PROFILES
#error "BLADERF_QUICK_TUNE_NIOS_SLOTS must equal NUM_BBP_FASTLOCK_PROFILES"
#endif

#define QUICK_TUNE_PROFILE_FORMAT 1u
#define QUICK_TUNE_PROFILE_IDX_FORMAT 0
#define QUICK_TUNE_PROFILE_IDX_DIRECTION 1
#define QUICK_TUNE_PROFILE_IDX_PORT 2
#define QUICK_TUNE_PROFILE_IDX_SPDT 3
#define QUICK_TUNE_PROFILE_IDX_WORDS 4

static int bladerf2_quick_tune_profile_check(struct bladerf *dev,
                                             bladerf_channel ch)
{
    struct bladerf2_board_data *board_data = dev->board_data;

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1) &&
        ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        RETURN_INVAL_ARG("channel", ch, "is not valid");
    }
    if (!have_cap(board_data->capabilities,
                  BLADERF_CAP_FASTLOCK_PROFILE_UPLOAD) ||
        dev->backend->fastlock_profile_read == NULL ||
        dev->backend->fastlock_profile_write == NULL) {
        log_info("This FPGA version (%u.%u.%u) does not support fastlock "
                  "profile upload.\n",
                  board_data->fpga_version.major,
                  board_data->fpga_version.minor,
                  board_data->fpga_version.patch);
        return BLADERF_ERR_UNSUPPORTED;
    }
    return 0;
}

static int bladerf2_get_quick_tune_profile(
    struct bladerf *dev,
    bladerf_channel ch,
    const struct bladerf_quick_tune *quick_tune,
    uint8_t *profile)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(quick_tune);
    NULL_CHECK(profile);

    const bool tx = BLADERF_CHANNEL_IS_TX(ch);
    uint8_t words[NIOS_PKT_16x64_FASTLOCK_PROFILE_LEN];

    CHECK_STATUS(bladerf2_quick_tune_profile_check(dev, ch));
    if (quick_tune->nios_profile >= NUM_BBP_FASTLOCK_PROFILES ||
        !nios_pkt_retune2_route_valid(
            tx ? BLADERF_MODULE_TX : BLADERF_MODULE_RX, quick_tune->port,
            quick_tune->spdt)) {
        return BLADERF_ERR_INVAL;
    }

    /* Read the NIOS cache entry rather than the AD9361 bank through
     * ad9361_*_fastlock_save(). The NIOS entry is exactly what retune2
     * uploads before every recall of this quick tune. The RFIC slot is
     * shared by NIOS slots n and n + 8 and by every retune2 upload since
     * this quick tune was created, so it may already hold another
     * frequency; and in FPGA tuning mode the host has no AD9361 handle to
     * read it with. */
    CHECK_STATUS(dev->backend->fastlock_profile_read(
        dev, tx, (uint8_t)quick_tune->nios_profile, words));

    profile[QUICK_TUNE_PROFILE_IDX_FORMAT] = QUICK_TUNE_PROFILE_FORMAT;
    profile[QUICK_TUNE_PROFILE_IDX_DIRECTION] = tx ? 1 : 0;
    profile[QUICK_TUNE_PROFILE_IDX_PORT] = quick_tune->port;
    profile[QUICK_TUNE_PROFILE_IDX_SPDT] = quick_tune->spdt;
    memcpy(&profile[QUICK_TUNE_PROFILE_IDX_WORDS], words, sizeof(words));
    return 0;
}

static int bladerf2_load_quick_tune_profile(
    struct bladerf *dev,
    bladerf_channel ch,
    const uint8_t *profile,
    uint16_t nios_slot,
    struct bladerf_quick_tune *quick_tune)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(profile);
    NULL_CHECK(quick_tune);

    struct bladerf2_board_data *board_data = dev->board_data;
    const bool tx = BLADERF_CHANNEL_IS_TX(ch);
    const uint8_t port = profile[QUICK_TUNE_PROFILE_IDX_PORT];
    const uint8_t spdt = profile[QUICK_TUNE_PROFILE_IDX_SPDT];
    bool slot_busy = false;
    bool outcome_unknown;
    unsigned int i;

    CHECK_STATUS(bladerf2_quick_tune_profile_check(dev, ch));
    if (profile[QUICK_TUNE_PROFILE_IDX_FORMAT] != QUICK_TUNE_PROFILE_FORMAT ||
        profile[QUICK_TUNE_PROFILE_IDX_DIRECTION] != (tx ? 1 : 0) ||
        nios_slot >= NUM_BBP_FASTLOCK_PROFILES ||
        !nios_pkt_retune2_route_valid(
            tx ? BLADERF_MODULE_TX : BLADERF_MODULE_RX, port, spdt)) {
        return BLADERF_ERR_INVAL;
    }

    /* A pending retune2 entry commits its own snapshot back into its NIOS
     * slot when its RFIC upload finishes; NIOS rejects the write too, but
     * the host ledger also covers a request still in flight. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    outcome_unknown = tx
        ? board_data->tx_retune2_pending_count == 0 &&
              board_data->tx_retune2_completion_faulted
        : board_data->rx_retune2_outcome_unknown;
    for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
        if (tx ? board_data->tx_retune2_pending[i].valid &&
                     board_data->tx_retune2_pending[i].nios_profile ==
                         nios_slot
               : board_data->rx_retune2_pending[i].valid &&
                     board_data->rx_retune2_pending[i].nios_profile ==
                         nios_slot) {
            slot_busy = true;
            break;
        }
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (outcome_unknown || slot_busy) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    board_data->nios_fastlock_words[tx ? 1 : 0][nios_slot].valid = false;
    CHECK_STATUS(dev->backend->fastlock_profile_write(
        dev, tx, (uint8_t)nios_slot,
        &profile[QUICK_TUNE_PROFILE_IDX_WORDS]));
    memcpy(board_data->nios_fastlock_words[tx ? 1 : 0][nios_slot].words,
           &profile[QUICK_TUNE_PROFILE_IDX_WORDS],
           NIOS_PKT_16x64_FASTLOCK_PROFILE_LEN);
    board_data->nios_fastlock_words[tx ? 1 : 0][nios_slot].valid = true;

/* The slot now holds a profile owned by the caller; get_quick_tune must * not hand it out until it is freed. */ (tx ? board_data->quick_tune_tx_used : board_data->quick_tune_rx_used)[nios_slot / 8] |= (uint8_t)(1u << (nios_slot % 8)); 
    quick_tune->nios_profile = nios_slot;
    quick_tune->rffe_profile =
        (uint8_t)(nios_slot % NUM_RFFE_FASTLOCK_PROFILES);
    quick_tune->port = port;
    quick_tune->spdt = spdt;
    return 0;
}

/* NIOS retune completion may omit RFIC readback in HOST tuning mode. The host
 * reconciles its current RFIC owner's LO and final TX calibration before
 * admitting the completed retune. */
int bladerf2_quick_tune_readback(
    struct bladerf *dev, bladerf_channel ch, uint16_t nios_profile,
    uint8_t profile,
    bladerf_frequency expected_frequency,
    bladerf_frequency *readback_frequency)
{
    int status = bladerf2_quick_tune_lo_readback(
        dev, ch, nios_profile, profile, expected_frequency,
        readback_frequency);

    if (status == 0 && BLADERF_CHANNEL_IS_TX(ch) &&
        ((struct bladerf2_board_data *)dev->board_data)->rfic->command_mode ==
            RFIC_COMMAND_HOST) {
        status = bladerf2_tx_quad_calibration_finalize(dev);
        return status < 0 ? errno_ad9361_to_bladerf(status) : 0;
    }
    return status;
}

int bladerf2_quick_tune_lo_readback(
    struct bladerf *dev, bladerf_channel ch, uint16_t nios_profile,
    uint8_t profile,
    bladerf_frequency expected_frequency,
    bladerf_frequency *readback_frequency)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    struct controller_fns const *rfic = board_data->rfic;

    if (rfic->command_mode == RFIC_COMMAND_HOST) {
        const unsigned int dir = BLADERF_CHANNEL_IS_TX(ch) ? 1 : 0;

        if (board_data->phy == NULL || profile >= NUM_RFFE_FASTLOCK_PROFILES) {
            return BLADERF_ERR_UNEXPECTED;
        }
        /* NIOS just uploaded NIOS slot nios_profile into this AD9361 slot;
         * the driver's cached words may belong to another profile. */
        bladerf2_fastlock_cache_after_nios_recall(
            &board_data->phy->fastlock.entry[dir][profile],
            nios_profile < NUM_BBP_FASTLOCK_PROFILES
                ? &board_data->nios_fastlock_words[dir][nios_profile]
                : NULL);

        int status = ad9361_fastlock_sync_current_lo(
            board_data->phy, BLADERF_CHANNEL_IS_TX(ch), profile,
            expected_frequency, readback_frequency);
        return status < 0 ? errno_ad9361_to_bladerf(status) : 0;
    }

    /* In FPGA tuning mode the NIOS owns the AD9361 context. A successful
     * retune2 NOW response is only accepted after profile_activate() has
     * read the live PLL profile and committed that frequency to the NIOS
     * RFIC model, so query the same owner instead of dereferencing the
     * intentionally absent host PHY. */
    int status = rfic->get_frequency(dev, ch, readback_frequency);
    if (status != 0) {
        return status;
    }

    if (expected_frequency != 0 &&
        !bladerf2_rfic_frequency_matches(expected_frequency,
                                         *readback_frequency)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    return 0;
}

/* Tokened NOW retunes consume their terminal record synchronously in the
 * caller. Rebase the background monitor counters so it does not later treat
 * that same record as an orphaned deferred transition. A timed-out wait keeps
 * the old baseline so a late terminal record remains observable. */
static void bladerf2_retune2_rebase_now_counters(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    bladerf_channel ch)
{
    bladerf_module const module = BLADERF_CHANNEL_IS_TX(ch)
        ? BLADERF_MODULE_TX : BLADERF_MODULE_RX;
    uint32_t success_count;
    uint32_t failure_count;

    if (nios_retune2_success_count_read(dev, module, &success_count) != 0 ||
        nios_retune2_failure_count_read(dev, module, &failure_count) != 0) {
        return;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    if (module == BLADERF_MODULE_TX) {
        board_data->tx_retune2_success_count_last = success_count;
        board_data->tx_retune2_success_count_valid = true;
        board_data->tx_retune2_failure_count_last = failure_count;
        board_data->tx_retune2_failure_count_valid = true;
    } else {
        board_data->rx_retune2_success_count_last = success_count;
        board_data->rx_retune2_success_count_valid = true;
        board_data->rx_retune2_failure_count_last = failure_count;
        board_data->rx_retune2_failure_count_valid = true;
        board_data->rx_retune2_failure_watch_active = false;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

int bladerf2_schedule_retune_sequenced(
    struct bladerf *dev,
    bladerf_channel ch,
    bladerf_timestamp timestamp,
    bladerf_frequency frequency,
    const struct bladerf_quick_tune *quick_tune,
    uint32_t sweep_sequence)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(quick_tune);

    if (quick_tune->nios_profile >= NUM_BBP_FASTLOCK_PROFILES ||
        quick_tune->rffe_profile >= NUM_RFFE_FASTLOCK_PROFILES ||
        !nios_pkt_retune2_route_valid(
            BLADERF_CHANNEL_IS_TX(ch) ? BLADERF_MODULE_TX : BLADERF_MODULE_RX,
            quick_tune->port, quick_tune->spdt)) {
        return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    uint8_t rx_retune_pending_count = board_data->rx_retune2_pending_count;
    bool rx_retune_outcome_unknown = board_data->rx_retune2_outcome_unknown;
    bool frequency_model_known = bladerf2_rfic_frequency_model_valid(
        board_data->rfic_reference_clock_known,
        board_data->rfic_frequency_model_known);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (bladerf2_retune2_blocks_schedule(
            rx_retune_pending_count, rx_retune_outcome_unknown,
            BLADERF_CHANNEL_IS_TX(ch), timestamp == BLADERF_RETUNE_NOW)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (!frequency_model_known) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (board_data->phy != NULL && board_data->phy->pdata != NULL &&
        bladerf2_rf_tune_peer_lo_unknown(
            BLADERF_CHANNEL_IS_TX(ch),
            board_data->phy->pdata->fdd &&
                !board_data->phy->pdata->fdd_independent_mode,
            board_data->phy->current_rx_lo_freq != 0,
            board_data->phy->current_tx_lo_freq != 0)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (bladerf2_rfic_reference_clock_status(dev) != 0) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rfic_reference_clock_known = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return BLADERF_ERR_WOULD_BLOCK;
    }
    uint32_t success_count;
    uint32_t tx_retune_failure_baseline = 0;
    uint32_t rx_retune_failure_baseline = 0;
    uint32_t rx_retune_success_baseline = 0;
    uint32_t retune2_session_generation = 0;
    uint16_t retune2_request_token = 0;
    bool watch_rx_retune_failure =
        !BLADERF_CHANNEL_IS_TX(ch) &&
        (timestamp != BLADERF_RETUNE_NOW ||
         have_cap(board_data->capabilities,
                  BLADERF_CAP_RETUNE2_REQUEST_TOKEN));
    uint8_t pending_slot = UINT8_MAX;
    uint8_t rx_pending_slot = UINT8_MAX;
    uint8_t rx_gain_table = 0;
    unsigned int i;

    if (board_data->tx_frequency_reconfigure_active ||
        board_data->tx_rf_config_operation_active ||
        (BLADERF_CHANNEL_IS_TX(ch) &&
         board_data->rf_transition_setter_active)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    /* An ordinary scheduled retune has no host completion event or
     * first-valid boundary. The public API has already revoked RX validity
     * and fenced sync/async META admission before the queue write. A new
     * transition cancels this queue before establishing a later valid epoch. */
    if (bladerf2_rx_scheduled_retune_blocked(
            !BLADERF_CHANNEL_IS_TX(ch), board_data->rf_transition_pending,
            board_data->rf_transition_scheduling_quick_tune)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    if (!have_cap(board_data->capabilities, BLADERF_CAP_SCHEDULED_RETUNE)) {
        log_debug("This FPGA version (%u.%u.%u) does not support "
                  "scheduled retunes.\n",
                  board_data->fpga_version.major,
                  board_data->fpga_version.minor,
                  board_data->fpga_version.patch);

        return BLADERF_ERR_UNSUPPORTED;
    }

    if (have_cap(board_data->capabilities,
                 BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        CHECK_STATUS(nios_command_session_generation_read(
            dev, &retune2_session_generation));
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        retune2_request_token =
            bladerf2_retune2_token_next(
                &board_data->retune2_request_token_next);
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }

    /* The recall changes the LO, not the RX gain table: name the table this
     * LO needs so NIOS loads it before the recall when it differs. */
    if (!BLADERF_CHANNEL_IS_TX(ch)) {
        rx_gain_table = bladerf2_rx_retune_gain_table(
            dev, frequency, sweep_sequence != 0,
            rx_retune_pending_count == 0, !rx_retune_outcome_unknown);
        if (rx_gain_table != 0 && sweep_sequence == 0) {
            /* A session uploads at begin. Here on every retune, not only a
             * crossing: the first one, usually with an idle queue, seeds
             * NIOS, and an unchanged gain costs no packet. */
            CHECK_STATUS(bladerf2_rx_gain_table_index_upload(dev));
        }
    }

    /* A queued RX retune revokes the RX data certificate before reaching
     * this function. Capture the NIOS failure counter before enqueue so a
     * later asynchronous profile-load/activation failure cannot disappear
     * between queue acceptance and the next event-driven transition. */
    if (watch_rx_retune_failure) {
        CHECK_STATUS(nios_retune2_failure_count_read(
            dev, BLADERF_MODULE_RX, &rx_retune_failure_baseline));

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        bool rx_success_count_valid =
            board_data->rx_retune2_success_count_valid;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!rx_success_count_valid) {
            CHECK_STATUS(nios_retune2_success_count_read(
                dev, BLADERF_MODULE_RX, &rx_retune_success_baseline));
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (!board_data->rx_retune2_success_count_valid) {
                board_data->rx_retune2_success_count_last =
                    rx_retune_success_baseline;
                board_data->rx_retune2_success_count_valid = true;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (board_data->rx_retune2_pending_count >=
            NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            if (!board_data->rx_retune2_pending[i].valid) {
                rx_pending_slot = (uint8_t)i;
                break;
            }
        }
        if (rx_pending_slot == UINT8_MAX) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        board_data->rx_retune2_pending[rx_pending_slot].timestamp = timestamp;
        board_data->rx_retune2_pending[rx_pending_slot].requested_frequency_hz =
            frequency;
        board_data->rx_retune2_pending[rx_pending_slot].nios_profile =
            quick_tune->nios_profile;
        board_data->rx_retune2_pending[rx_pending_slot].rffe_profile =
            quick_tune->rffe_profile;
        board_data->rx_retune2_pending[rx_pending_slot].request_token =
            retune2_request_token;
        board_data->rx_retune2_pending[rx_pending_slot].session_generation =
            retune2_session_generation;
        board_data->rx_retune2_pending[rx_pending_slot].sweep_sequence =
            sweep_sequence;
        board_data->rx_retune2_pending[rx_pending_slot].gain_table =
            rx_gain_table;
        board_data->rx_retune2_pending[rx_pending_slot].valid = true;
        board_data->rx_retune2_pending_count++;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }

    if (BLADERF_CHANNEL_IS_TX(ch)) {
        bool gate_abort_pending;
        bool success_count_valid;
        bool failure_count_valid;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        gate_abort_pending = board_data->tx_gate_abort_pending;
        success_count_valid = board_data->tx_retune2_success_count_valid;
        failure_count_valid = board_data->tx_retune2_failure_count_valid;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (board_data->tx_recovery_blocked || gate_abort_pending) {
            return BLADERF_ERR_WOULD_BLOCK;
        }
        /* NIOS retains this counter across host close/open. Capture its
         * baseline before arming the FPGA gate or sending this request;
         * otherwise the monitor can mistake an earlier session's nonzero
         * count for a failure of the new TX tune. */
        if (!failure_count_valid) {
            CHECK_STATUS(nios_retune2_failure_count_read(
                dev, BLADERF_MODULE_TX, &tx_retune_failure_baseline));
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (!board_data->tx_retune2_failure_count_valid) {
                board_data->tx_retune2_failure_count_last =
                    tx_retune_failure_baseline;
                board_data->tx_retune2_failure_count_valid = true;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }
        if (!success_count_valid) {
            CHECK_STATUS(nios_retune2_success_count_read(
                dev, BLADERF_MODULE_TX, &success_count));
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (!board_data->tx_retune2_success_count_valid) {
                board_data->tx_retune2_success_count_last = success_count;
                board_data->tx_retune2_success_count_valid = true;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }
        /* Revoke host TX admission and publish invalidity before touching
         * the FPGA gate. This closes the concurrent-send window while the
         * NIOS command and CDC acknowledgement are in flight. */
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        /* The monitor can retire queued requests while the NIOS counter
         * read above is in flight. Revalidate and reserve atomically with
         * the pending ledger. */
        if (board_data->tx_gate_abort_pending ||
            board_data->tx_retune2_pending_count >=
                NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            if (!board_data->tx_retune2_pending[i].valid) {
                pending_slot = (uint8_t)i;
                break;
            }
        }
        if (pending_slot == UINT8_MAX) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        board_data->tx_retune2_pending[pending_slot].timestamp = timestamp;
        board_data->tx_retune2_pending[pending_slot].requested_frequency_hz =
            frequency;
        board_data->tx_retune2_pending[pending_slot].nios_profile =
            quick_tune->nios_profile;
        board_data->tx_retune2_pending[pending_slot].rffe_profile =
            quick_tune->rffe_profile;
        board_data->tx_retune2_pending[pending_slot].request_token =
            retune2_request_token;
        board_data->tx_retune2_pending[pending_slot].session_generation =
            retune2_session_generation;
        board_data->tx_retune2_pending[pending_slot].valid = true;
        board_data->tx_retune2_pending_count++;
        board_data->tx_retune2_completion_faulted = true;
        board_data->tx_retune2_applied_waiting_rf_valid = false;
        board_data->tx_rfic_state_valid_reported = false;
        board_data->tx_retune_recovery_pending = true;
        board_data->tx_channel_state_generation++;
        /* Invalidate callback snapshots even if this retune starts and
         * completes while a callback is outside the board-state lock. */
        board_data->tx_async_admission_generation++;
        uint8_t pending_count = board_data->tx_retune2_pending_count;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        bladerf2_tx_retune_event(
            dev, BLADERF_RF_EVT_TX_RETUNE_PENDING, frequency, 0,
            pending_count, 0);

        /* Arm the FPGA baseband fence before the timestamped RFPLL request
         * can execute. One gate stays muted across all queued retunes and is
         * released only after the queue and RFIC state are both confirmed. */
        int gate_status = nios_tx_retune_gate_arm(
            dev, timestamp == BLADERF_RETUNE_NOW ? 0 : timestamp,
            timestamp == BLADERF_RETUNE_NOW);
        if (gate_status != 0) {
            (void)bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_retune2_pending[pending_slot].valid = false;
            board_data->tx_retune2_pending_count--;
            pending_count = board_data->tx_retune2_pending_count;
            board_data->tx_retune2_completion_faulted = true;
            board_data->tx_retune2_applied_waiting_rf_valid = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_channel_state_generation++;
            bladerf2_tx_retune_event(
                dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                frequency, 0, pending_count, gate_status);
            return gate_status;
        }
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->tx_retune_gate_release_requested = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }

    dev->nios_retune_trace.valid = false;
    /* NIOS_PROFILE[15:8] on the wire is the RX gain-table byte. */
    int status = dev->backend->retune2(dev, ch, timestamp,
                                       (uint16_t)(quick_tune->nios_profile |
                                                  (rx_gain_table << 8)),
                                       quick_tune->rffe_profile,
                                       quick_tune->port, quick_tune->spdt,
                                       retune2_request_token);
    if (!BLADERF_CHANNEL_IS_TX(ch)) {
        board_data->rx_gain_table_planned =
            status == 0 && rx_gain_table != 0
                ? (uint8_t)NIOS_PKT_RETUNE2_GT_TO(rx_gain_table)
                : (uint8_t)NIOS_PKT_RETUNE2_GT_UNKNOWN;
    }
    if (timestamp == BLADERF_RETUNE_NOW && retune2_request_token != 0 &&
        dev->nios_retune_trace.valid &&
        dev->nios_retune_trace.status == 0 &&
        !dev->nios_retune_trace.retune2_terminal_unknown) {
        bladerf2_retune2_rebase_now_counters(dev, board_data, ch);
    }
    if (status != 0) {
        /* nios_access records the transport result before nios_retune2 maps
         * a completed NIOS rejection to a host error. A zero transport result
         * therefore proves the scheduled command was rejected explicitly;
         * it was not accepted into the NIOS queue. */
        bool const request_response_complete =
            dev->nios_retune_trace.valid &&
            dev->nios_retune_trace.status == 0;
        bool const request_terminal_unknown =
            dev->nios_retune_trace.valid &&
            dev->nios_retune_trace.retune2_terminal_unknown;
        bool const request_outcome_known = request_response_complete &&
                                           !request_terminal_unknown;
        bool const request_now_outcome_known =
            timestamp == BLADERF_RETUNE_NOW && request_outcome_known;
        bool const request_rejected = bladerf2_retune2_request_rejected(
            timestamp != BLADERF_RETUNE_NOW,
            dev->nios_retune_trace.valid,
            dev->nios_retune_trace.status == 0);

        if (!BLADERF_CHANNEL_IS_TX(ch)) {
            if (watch_rx_retune_failure) {
                if (request_rejected || request_now_outcome_known) {
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    if (rx_pending_slot <
                            NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH &&
                        board_data->rx_retune2_pending[rx_pending_slot].valid) {
                        board_data->rx_retune2_pending[rx_pending_slot].valid =
                            false;
                        if (board_data->rx_retune2_pending_count != 0) {
                            board_data->rx_retune2_pending_count--;
                        }
                    }
                    if (board_data->rx_retune2_pending_count == 0) {
                        board_data->rx_retune2_failure_watch_active = false;
                        board_data->rx_retune2_status_unavailable_reported =
                            false;
                    }
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                } else {
                    if (!board_data->rx_retune2_failure_count_valid) {
                        board_data->rx_retune2_failure_count_last =
                            rx_retune_failure_baseline;
                        board_data->rx_retune2_failure_count_valid = true;
                    }
                    /* A missing or mismatched USB response can follow NIOS
                     * queue acceptance. Retain the ledger until completion
                     * or an acknowledged queue clear resolves that outcome. */
                    bladerf2_rx_retune_watch_begin(
                        &board_data->rx_retune2_failure_watch_active,
                        &board_data->rx_retune2_failure_watch_generation,
                        &board_data->rx_retune2_status_unavailable_reported);
                }
            } else if (!request_now_outcome_known) {
                /* NOW has no deferred completion record. If its response was
                 * lost or the terminal wait expired, only a successful queue
                 * clear can prove that no delayed command remains capable of
                 * changing the LO. */
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->rx_retune2_outcome_unknown = true;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }

            /* Only an ambiguous transport result makes the applied RF state
             * unknown. A complete NIOS response that rejected a scheduled
             * request is a known failure and must not be reported as missing
             * status. */
            struct bladerf_rf_event event = {0};
            event.host_monotonic_ns = bladerf2_monotonic_ns();
            event.event_type = (request_rejected ||
                                request_now_outcome_known)
                ? BLADERF_RF_EVT_RX_RETUNE_FAILED
                : BLADERF_RF_EVT_RX_RETUNE_STATUS_UNAVAILABLE;
            event.fpga_state = BLADERF_RF_STATE_ERROR;
            event.requested_rx_lo_hz = frequency;
            event.error_code = status;
            bladerf2_rf_event_append(board_data, &event);
            if (!request_rejected) {
                ad9361_fastlock_invalidate_current_lo(board_data->phy, false);
                if (!request_now_outcome_known) {
                    board_data->rx_retune2_status_unavailable_reported = true;
                }
            }
        }
        if (BLADERF_CHANNEL_IS_TX(ch)) {
            (void)bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (request_outcome_known) {
                board_data->tx_retune2_pending[pending_slot].valid = false;
                if (board_data->tx_retune2_pending_count != 0) {
                    board_data->tx_retune2_pending_count--;
                }
            }
            uint8_t pending_count = board_data->tx_retune2_pending_count;
            board_data->tx_retune2_completion_faulted = true;
            board_data->tx_retune2_applied_waiting_rf_valid = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            /* A complete NIOS rejection is terminal and retires this
             * request. If the USB outcome is ambiguous, retain its ledger
             * identity so a later success/failure record can still be
             * correlated exactly. */
            board_data->tx_retune2_failure_watch_active =
                board_data->tx_retune2_pending_count != 0 ||
                !request_outcome_known;
            if (request_outcome_known) {
                bladerf2_tx_retune_failure_detail_event(
                    dev, timestamp == BLADERF_RETUNE_NOW ? 0 : timestamp,
                    frequency,
                    dev->nios_retune_trace.device_failure_stage, status);
            } else {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    frequency, 0, pending_count, status);
            }
        }
        return status;
    }
    if (watch_rx_retune_failure) {
        if (timestamp == BLADERF_RETUNE_NOW &&
            retune2_request_token != 0) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (rx_pending_slot <
                    NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH &&
                board_data->rx_retune2_pending[rx_pending_slot].valid) {
                board_data->rx_retune2_pending[rx_pending_slot].valid = false;
                if (board_data->rx_retune2_pending_count != 0) {
                    board_data->rx_retune2_pending_count--;
                }
            }
            if (board_data->rx_retune2_pending_count == 0) {
                board_data->rx_retune2_failure_watch_active = false;
                board_data->rx_retune2_status_unavailable_reported = false;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        } else {
            if (!board_data->rx_retune2_failure_count_valid) {
                board_data->rx_retune2_failure_count_last =
                    rx_retune_failure_baseline;
                board_data->rx_retune2_failure_count_valid = true;
            }
            bladerf2_rx_retune_watch_begin(
                &board_data->rx_retune2_failure_watch_active,
                &board_data->rx_retune2_failure_watch_generation,
                &board_data->rx_retune2_status_unavailable_reported);
        }
    }
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        if (timestamp == BLADERF_RETUNE_NOW) {
            bladerf_frequency readback_frequency = 0;
            int readback_status;
            uint8_t pending_count;

            board_data->tx_retune2_failure_watch_active = true;
            /* Nios recalls the TX fastlock profile directly in the RFIC;
             * that does not update ADI's host clock-tree cache. Verify the
             * selected profile's PLL words, as the RX transition path does. */
            readback_status = bladerf2_quick_tune_readback(
                dev, ch, quick_tune->nios_profile, quick_tune->rffe_profile,
                frequency,
                &readback_frequency);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_retune2_pending[pending_slot].valid = false;
            board_data->tx_retune2_pending_count--;
            pending_count = board_data->tx_retune2_pending_count;
            board_data->tx_retune2_completion_faulted =
                bladerf2_retune_completion_unresolved(pending_count);
            board_data->tx_retune2_failure_watch_active = pending_count != 0;
            board_data->tx_retune2_applied_waiting_rf_valid =
                readback_status == 0 &&
                (frequency == 0 ||
                 bladerf2_rfic_frequency_matches(frequency,
                                                 readback_frequency)) &&
                pending_count == 0;
            board_data->tx_retune2_applied_frequency_hz = readback_frequency;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (readback_status != 0 ||
                (frequency != 0 &&
                 !bladerf2_rfic_frequency_matches(
                     frequency, readback_frequency))) {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    frequency, readback_status == 0 ? readback_frequency : 0,
                    pending_count,
                    readback_status != 0 ? readback_status :
                                           BLADERF_ERR_UNEXPECTED);
                return readback_status != 0 ? readback_status :
                                              BLADERF_ERR_UNEXPECTED;
            }
            bladerf2_tx_retune_event(
                dev, BLADERF_RF_EVT_TX_RETUNE_APPLIED, frequency,
                readback_frequency, pending_count, 0);
            return 0;
        }
        /* NIOS's request response only confirms queue insertion. Keep the
         * deferred execution-failure counter under observation for TX for
         * the remainder of this handle, even if the queue is later cleared:
         * an execution error may already have occurred before cancellation. */
        board_data->tx_retune2_failure_watch_active = true;
    }

    if (!BLADERF_CHANNEL_IS_TX(ch) && timestamp == BLADERF_RETUNE_NOW) {
        bladerf_frequency readback_frequency = 0;
        int readback_status = bladerf2_quick_tune_readback(
            dev, ch, quick_tune->nios_profile, quick_tune->rffe_profile,
            frequency,
            &readback_frequency);
        if (readback_status != 0) {
            struct bladerf_rf_event event = {0};
            event.host_monotonic_ns = bladerf2_monotonic_ns();
            event.event_type = BLADERF_RF_EVT_RX_RETUNE_FAILED;
            event.fpga_state = BLADERF_RF_STATE_ERROR;
            event.requested_rx_lo_hz = frequency;
            event.readback_rx_lo_hz = readback_status == 0
                ? readback_frequency : 0;
            event.error_code = readback_status != 0
                ? readback_status : BLADERF_ERR_UNEXPECTED;
            bladerf2_rf_event_append(board_data, &event);
            ad9361_fastlock_invalidate_current_lo(board_data->phy, false);
            return event.error_code;
        }
        /* NIOS reports success only with the table of this LO's region
         * loaded (nios_pkt_retune2.h Note 3). */
        if (rx_gain_table != 0) {
            bladerf2_rx_gain_table_loaded(
                board_data, NIOS_PKT_RETUNE2_GT_TO(rx_gain_table));
        }
    }

    /* Leave the RFIC in fastlock mode across fastlock-to-fastlock hops.
     * Exiting after every recall runs the AD9361 force-control/VCO
     * recovery sequence and removes the latency benefit of fastlock.
     * Before the next ordinary host tune, _rfic_host_set_frequency()
     * calls ad9361_fastlock_exit_foreign() and releases those controls.
     * This is also safe for a future-timestamp recall: host tuning performs
     * the same exit when it next takes ownership of the RFPLL. */

    return 0;
}

static int bladerf2_schedule_retune(struct bladerf *dev,
                                    bladerf_channel ch,
                                    bladerf_timestamp timestamp,
                                    bladerf_frequency frequency,
                                    struct bladerf_quick_tune *quick_tune)
{
    return bladerf2_schedule_retune_sequenced(dev, ch, timestamp, frequency,
                                              quick_tune, 0);
}

static int bladerf2_cancel_scheduled_retunes(struct bladerf *dev,
                                             bladerf_channel ch)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct {
        uint64_t timestamp;
        uint64_t requested_frequency_hz;
        uint16_t nios_profile;
        uint16_t request_token;
        uint32_t session_generation;
        bool valid;
    } rx_pending_snapshot[NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH] = {{0}};
    struct bladerf2_board_data *board_data = dev->board_data;
    bool epoch_contract_enabled;
    bool sync_epoch_filter_enabled;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    epoch_contract_enabled = board_data->rf_transition_epoch_contract_enabled;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    sync_epoch_filter_enabled =
        board_data->sync[BLADERF_RX].initialized &&
        sync_rx_epoch_filter_enabled(&board_data->sync[BLADERF_RX]);

    /* Public RX cancellation can remove a fastlock operation already issued
     * by an event-driven transition. That would leave RF-port/profile state
     * unconfirmed even if the LO readback happens to match. The transaction
     * begin path sets the scoped internal-cancel flag around its own queue
     * cleanup before arming the new epoch. */
    if (bladerf2_rx_scheduled_retune_cancel_blocked(
            !BLADERF_CHANNEL_IS_TX(ch), board_data->rf_transition_pending,
            epoch_contract_enabled, sync_epoch_filter_enabled,
            board_data->rf_transition_cancelling_scheduled_retunes)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    if (!have_cap(board_data->capabilities, BLADERF_CAP_SCHEDULED_RETUNE)) {
        log_debug("This FPGA version (%u.%u.%u) does not support "
                  "scheduled retunes.\n",
                  board_data->fpga_version.major,
                  board_data->fpga_version.minor,
                  board_data->fpga_version.patch);

        return BLADERF_ERR_UNSUPPORTED;
    }

    int status = dev->backend->retune2(
        dev, ch, NIOS_PKT_RETUNE2_CLEAR_QUEUE, 0, 0, 0, 0, 0);
    if (status == 0 && !BLADERF_CHANNEL_IS_TX(ch)) {
        uint8_t pending_count;
        bool outcome_unknown;
        uint32_t success_count = 0;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        pending_count = board_data->rx_retune2_pending_count;
        outcome_unknown = board_data->rx_retune2_outcome_unknown;
        for (unsigned int i = 0;
             i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            rx_pending_snapshot[i].timestamp =
                board_data->rx_retune2_pending[i].timestamp;
            rx_pending_snapshot[i].requested_frequency_hz =
                board_data->rx_retune2_pending[i].requested_frequency_hz;
            rx_pending_snapshot[i].nios_profile =
                board_data->rx_retune2_pending[i].nios_profile;
            rx_pending_snapshot[i].request_token =
                board_data->rx_retune2_pending[i].request_token;
            rx_pending_snapshot[i].session_generation =
                board_data->rx_retune2_pending[i].session_generation;
            rx_pending_snapshot[i].valid =
                board_data->rx_retune2_pending[i].valid;
        }
        board_data->rx_retune2_pending_count = 0;
        board_data->rx_retune2_outcome_unknown = false;
        for (unsigned int i = 0;
             i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            board_data->rx_retune2_pending[i].valid = false;
        }
        board_data->rx_retune2_status_unavailable_reported = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (pending_count != 0 || outcome_unknown) {
            /* Queue clear is a safe scheduling boundary, but it does not tell
             * us whether a just-due profile ran before the clear. */
            ad9361_fastlock_invalidate_current_lo(board_data->phy, false);
        }
        int success_count_status = nios_retune2_success_count_read(
            dev, BLADERF_MODULE_RX, &success_count);
        if (success_count_status == 0) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->rx_retune2_success_count_last = success_count;
            board_data->rx_retune2_success_count_valid = true;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        } else {
            ad9361_fastlock_invalidate_current_lo(board_data->phy, false);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->rx_retune2_success_count_valid = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (!board_data->rx_retune2_status_unavailable_reported) {
                struct bladerf_rf_event event = {0};
                event.host_monotonic_ns = bladerf2_monotonic_ns();
                event.event_type = BLADERF_RF_EVT_RX_RETUNE_STATUS_UNAVAILABLE;
                event.fpga_state = BLADERF_RF_STATE_ERROR;
                event.error_code = success_count_status;
                bladerf2_rf_event_append(board_data, &event);
                board_data->rx_retune2_status_unavailable_reported = true;
            }
        }
    }
    if (status == 0 && !BLADERF_CHANNEL_IS_TX(ch) &&
        board_data->rx_retune2_failure_watch_active) {
        uint32_t failure_count = 0;
        const int count_status = nios_retune2_failure_count_read(
            dev, BLADERF_MODULE_RX, &failure_count);
        const enum bladerf2_rx_retune_watch_event watch_event =
            bladerf2_rx_retune_watch_observation(
                board_data->rx_retune2_failure_watch_active,
                board_data->rx_retune2_failure_watch_generation,
                board_data->rx_retune2_failure_watch_generation,
                count_status == 0,
                board_data->rx_retune2_failure_count_valid,
                board_data->rx_retune2_failure_count_last,
                failure_count);
        struct bladerf_rf_event event = {0};

        /* A successful queue clear is the boundary after which an old
         * scheduled RX recall cannot affect a subsequently certified epoch.
         * Reconcile its deferred failure counter here, before the transition
         * starts, then retire this watch. Keeping it active for the lifetime
         * of the handle would turn unrelated later NIOS read errors into RX
         * validity failures. */
        if (watch_event ==
            BLADERF2_RX_RETUNE_WATCH_STATUS_UNAVAILABLE) {
            if (count_status == 0) {
                /* The counter reset or wrapped. Use the observed value as a
                 * fresh baseline so this retired queue cannot contaminate
                 * the next request's failure delta. */
                board_data->rx_retune2_failure_count_last = failure_count;
                board_data->rx_retune2_failure_count_valid = true;
            } else {
                /* Re-seed from the next request's pre-enqueue snapshot. */
                board_data->rx_retune2_failure_count_valid = false;
            }
            if (!board_data->rx_retune2_status_unavailable_reported) {
                event.event_type =
                    BLADERF_RF_EVT_RX_RETUNE_STATUS_UNAVAILABLE;
                event.error_code = count_status != 0
                    ? count_status : BLADERF_ERR_UNEXPECTED;
                board_data->rx_retune2_status_unavailable_reported = true;
            }
        } else {
            board_data->rx_retune2_status_unavailable_reported = false;
            if (watch_event == BLADERF2_RX_RETUNE_WATCH_FAILED) {
                bool exact_records = have_cap(
                    board_data->capabilities,
                    BLADERF_CAP_RETUNE2_REQUEST_TOKEN);
                uint32_t failure_delta = failure_count -
                    board_data->rx_retune2_failure_count_last;
                bool exact_records_valid = exact_records &&
                    failure_delta <=
                        NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;

                if (exact_records_valid) {
                    for (uint32_t offset = 0; offset < failure_delta;
                         ++offset) {
                        uint64_t scheduled_timestamp = 0;
                        uint16_t nios_profile = 0;
                        uint8_t failure_stage =
                            NIOS_PKT_RETUNE2_FAILURE_NONE;
                        uint32_t session_generation = 0;
                        uint16_t request_token = 0;
                        int record_status =
                            nios_retune2_failure_completion_read(
                                dev, BLADERF_MODULE_RX,
                                board_data->rx_retune2_failure_count_last +
                                    1u + offset,
                                &scheduled_timestamp, &nios_profile,
                                &failure_stage, &session_generation,
                                &request_token);
                        bool request_found = false;
                        for (unsigned int i = 0;
                             record_status == 0 && i <
                                 NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;
                             ++i) {
                            if (rx_pending_snapshot[i].valid &&
                                bladerf2_retune_failure_matches(
                                    rx_pending_snapshot[i].timestamp,
                                    rx_pending_snapshot[i].nios_profile,
                                    rx_pending_snapshot[i].session_generation,
                                    rx_pending_snapshot[i].request_token,
                                    scheduled_timestamp, nios_profile,
                                    session_generation, request_token)) {
                                request_found = true;
                                rx_pending_snapshot[i].valid = false;
                                struct bladerf_rf_event failure_event = {0};
                                failure_event.host_monotonic_ns =
                                    bladerf2_monotonic_ns();
                                failure_event.fpga_timestamp =
                                    scheduled_timestamp;
                                failure_event.requested_rx_lo_hz =
                                    rx_pending_snapshot[i].
                                        requested_frequency_hz;
                                failure_event.rfic_status = failure_stage;
                                failure_event.fpga_state =
                                    BLADERF_RF_STATE_ERROR;
                                failure_event.event_type =
                                    BLADERF_RF_EVT_RX_RETUNE_FAILED;
                                /* This queue clear was requested by the
                                 * application (explicit cancel or an RX
                                 * transition), so a request NIOS reports
                                 * CANCELLED for it was superseded, not
                                 * failed. Keep it visible and distinct. */
                                failure_event.flags =
                                    BLADERF_RF_EVENT_F_NIOS_FAILURE_STAGE_VALID |
                                    (bladerf2_retune_failure_superseded(
                                         failure_stage)
                                         ? BLADERF_RF_EVENT_F_RETUNE_SUPERSEDED
                                         : 0u);
                                failure_event.error_code =
                                    BLADERF_ERR_FPGA_OP;
                                bladerf2_rf_event_append(board_data,
                                                         &failure_event);
                                break;
                            }
                        }
                        if (record_status != 0 || !request_found) {
                            exact_records_valid = false;
                            event.error_code = record_status != 0
                                ? record_status : BLADERF_ERR_UNEXPECTED;
                            break;
                        }
                    }
                }
                if (!exact_records_valid) {
                    event.event_type = exact_records
                        ? BLADERF_RF_EVT_RX_RETUNE_STATUS_UNAVAILABLE
                        : BLADERF_RF_EVT_RX_RETUNE_FAILED;
                    if (event.error_code == 0) {
                        event.error_code = exact_records
                            ? BLADERF_ERR_UNEXPECTED
                            : BLADERF_ERR_FPGA_OP;
                    }
                }
            }
            if (count_status == 0) {
                board_data->rx_retune2_failure_count_last = failure_count;
                board_data->rx_retune2_failure_count_valid = true;
            }
        }

        if (event.event_type != 0) {
            (void)bladerf_monotonic_now_ns(&event.host_monotonic_ns);
            event.fpga_state = BLADERF_RF_STATE_ERROR;
            event.flags = failure_count;
            bladerf2_rf_event_append(board_data, &event);
        }
        bladerf2_rx_retune_watch_retire(
            &board_data->rx_retune2_failure_watch_active,
            &board_data->rx_retune2_failure_watch_generation);
    }
    const bool tx_queue_cleared = status == 0 && BLADERF_CHANNEL_IS_TX(ch);
    if (tx_queue_cleared) {
        uint8_t pending_count;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        pending_count = board_data->tx_retune2_pending_count;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (pending_count != 0) {
            int gate_status = bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
            if (gate_status != 0) {
                status = gate_status;
            }
        }
        /* Preserve an in-flight COMPLETE/RESUME handshake when the queue was
         * already empty. Clearing this flag without aborting the gate loses
         * the FPGA's one-shot RESUME event and can leave an otherwise valid
         * TX path muted indefinitely. */
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->tx_retune_gate_release_requested =
            bladerf2_tx_retune_release_request_after_cancel(
                board_data->tx_retune_gate_release_requested,
                pending_count);
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        board_data->tx_channel_state_generation++;
        if (pending_count != 0) {
            unsigned int i;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            pending_count = board_data->tx_retune2_pending_count;
            if (pending_count != 0) {
                board_data->tx_retune2_pending_count = 0;
                board_data->tx_retune2_completion_faulted = true;
                board_data->tx_retune2_applied_waiting_rf_valid = false;
                for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                    board_data->tx_retune2_pending[i].valid = false;
                }
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (pending_count != 0) {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    0, 0, 0, BLADERF_ERR_WOULD_BLOCK);
            }
        }
    }
    return status;
}


/******************************************************************************/
/* DC/Phase/Gain Correction */
/******************************************************************************/

// clang-format off
static const struct {
    struct {
        uint16_t reg[2];        /* Low/High band */
        unsigned int shift;     /* Value scaling */
    } corr[4];
} ad9361_correction_reg_table[4] = {
    [BLADERF_CHANNEL_RX(0)].corr = {
        [BLADERF_CORR_DCOFF_I] = {
            FIELD_INIT(.reg, {0, 0}),  /* More complex look up */
            FIELD_INIT(.shift, 0),
        },
        [BLADERF_CORR_DCOFF_Q] = {
            FIELD_INIT(.reg, {0, 0}),  /* More complex look up */
            FIELD_INIT(.shift, 0),
        },
        [BLADERF_CORR_PHASE] = {
            FIELD_INIT(.reg, {  AD936X_REG_RX1_INPUT_A_PHASE_CORR,
                                AD936X_REG_RX1_INPUT_BC_PHASE_CORR  }),
            FIELD_INIT(.shift, 6),
        },
        [BLADERF_CORR_GAIN] = {
            FIELD_INIT(.reg, {  AD936X_REG_RX1_INPUT_A_GAIN_CORR,
                                AD936X_REG_RX1_INPUT_BC_GAIN_CORR   }),
            FIELD_INIT(.shift, 6),
        }
    },
    [BLADERF_CHANNEL_RX(1)].corr = {
        [BLADERF_CORR_DCOFF_I] = {
            FIELD_INIT(.reg, {0, 0}), /* More complex look up */
            FIELD_INIT(.shift, 0),
        },
        [BLADERF_CORR_DCOFF_Q] = {
            FIELD_INIT(.reg, {0, 0}), /* More complex look up */
            FIELD_INIT(.shift, 0),
        },
        [BLADERF_CORR_PHASE] = {
            FIELD_INIT(.reg, {  AD936X_REG_RX2_INPUT_A_PHASE_CORR,
                                AD936X_REG_RX2_INPUT_BC_PHASE_CORR  }),
            FIELD_INIT(.shift, 6),
        },
        [BLADERF_CORR_GAIN] = {
            FIELD_INIT(.reg, {  AD936X_REG_RX2_INPUT_A_GAIN_CORR,
                                AD936X_REG_RX2_INPUT_BC_GAIN_CORR   }),
            FIELD_INIT(.shift, 6),
        }
    },
    [BLADERF_CHANNEL_TX(0)].corr = {
        [BLADERF_CORR_DCOFF_I] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX1_OUT_1_OFFSET_I,
                                AD936X_REG_TX1_OUT_2_OFFSET_I   }),
            FIELD_INIT(.shift, 5),
        },
        [BLADERF_CORR_DCOFF_Q] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX1_OUT_1_OFFSET_Q,
                                AD936X_REG_TX1_OUT_2_OFFSET_Q   }),
            FIELD_INIT(.shift, 5),
        },
        [BLADERF_CORR_PHASE] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX1_OUT_1_PHASE_CORR,
                                AD936X_REG_TX1_OUT_2_PHASE_CORR }),
            FIELD_INIT(.shift, 6),
        },
        [BLADERF_CORR_GAIN] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX1_OUT_1_GAIN_CORR,
                                AD936X_REG_TX1_OUT_2_GAIN_CORR  }),
            FIELD_INIT(.shift, 6),
        }
    },
    [BLADERF_CHANNEL_TX(1)].corr = {
        [BLADERF_CORR_DCOFF_I] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX2_OUT_1_OFFSET_I,
                                AD936X_REG_TX2_OUT_2_OFFSET_I   }),
            FIELD_INIT(.shift, 5),
        },
        [BLADERF_CORR_DCOFF_Q] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX2_OUT_1_OFFSET_Q,
                                AD936X_REG_TX2_OUT_2_OFFSET_Q   }),
            FIELD_INIT(.shift, 5),
        },
        [BLADERF_CORR_PHASE] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX2_OUT_1_PHASE_CORR,
                                AD936X_REG_TX2_OUT_2_PHASE_CORR }),
            FIELD_INIT(.shift, 6),
        },
        [BLADERF_CORR_GAIN] = {
            FIELD_INIT(.reg, {  AD936X_REG_TX2_OUT_1_GAIN_CORR,
                                AD936X_REG_TX2_OUT_2_GAIN_CORR  }),
            FIELD_INIT(.shift, 6),
        }
    },
};

static const struct {
    uint16_t reg_top;
    uint16_t reg_bot;
} ad9361_correction_rx_dcoff_reg_table[4][2][2] = {
    /* Channel 1 */
    [BLADERF_CHANNEL_RX(0)] = {
        /* A band */
        {
            /* I */
            {AD936X_REG_INPUT_A_OFFSETS_1, AD936X_REG_RX1_INPUT_A_OFFSETS},
            /* Q */
            {AD936X_REG_RX1_INPUT_A_OFFSETS, AD936X_REG_RX1_INPUT_A_Q_OFFSET},
        },
        /* B/C band */
        {
            /* I */
            {AD936X_REG_INPUT_BC_OFFSETS_1, AD936X_REG_RX1_INPUT_BC_OFFSETS},
            /* Q */
            {AD936X_REG_RX1_INPUT_BC_OFFSETS, AD936X_REG_RX1_INPUT_BC_Q_OFFSET},
        },
    },
    /* Channel 2 */
    [BLADERF_CHANNEL_RX(1)] = {
        /* A band */
        {
            /* I */
            {AD936X_REG_RX2_INPUT_A_I_OFFSET, AD936X_REG_RX2_INPUT_A_OFFSETS},
            /* Q */
            {AD936X_REG_RX2_INPUT_A_OFFSETS, AD936X_REG_INPUT_A_OFFSETS_1},
        },
        /* B/C band */
        {
            /* I */
            {AD936X_REG_RX2_INPUT_BC_I_OFFSET, AD936X_REG_RX2_INPUT_BC_OFFSETS},
            /* Q */
            {AD936X_REG_RX2_INPUT_BC_OFFSETS, AD936X_REG_INPUT_BC_OFFSETS_1},
        },
    },
};

static const int ad9361_correction_force_bit[2][4][2] = {
    [0] = {
        [BLADERF_CORR_DCOFF_I] = {2, 6},
        [BLADERF_CORR_DCOFF_Q] = {2, 6},
        [BLADERF_CORR_PHASE]   = {0, 4},
        [BLADERF_CORR_GAIN]    = {0, 4},
    },
    [1] = {
        [BLADERF_CORR_DCOFF_I] = {3, 7},
        [BLADERF_CORR_DCOFF_Q] = {3, 7},
        [BLADERF_CORR_PHASE]   = {1, 5},
        [BLADERF_CORR_GAIN]    = {1, 5},
    },
};
// clang-format on

static int bladerf2_get_rx_dcoff_by_band(struct bladerf *dev,
                                         bladerf_channel ch,
                                         bladerf_correction corr,
                                         bool low_band,
                                         int16_t *value)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy = board_data->phy;
    bool is_q = corr == BLADERF_CORR_DCOFF_Q;
    uint16_t data;
    int32_t val;
    uint8_t data_top, data_bot;

    NULL_CHECK(value);
    val = ad9361_spi_read(
        phy->spi,
        ad9361_correction_rx_dcoff_reg_table[ch][low_band][is_q].reg_top);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(top)", val);
    }
    data_top = val;
    val = ad9361_spi_read(
        phy->spi,
        ad9361_correction_rx_dcoff_reg_table[ch][low_band][is_q].reg_bot);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(bottom)", val);
    }
    data_bot = val;

    if (ch == BLADERF_CHANNEL_RX(0)) {
        if (!is_q) {
            data = ((data_top & 0x0f) << 6) | (data_bot >> 2);
        } else {
            data = ((data_top & 0x03) << 8) | data_bot;
        }
    } else if (!is_q) {
        data = (data_top << 2) | ((data_bot >> 6) & 0x03);
    } else {
        data = ((data_top & 0x3f) << 4) | (data_bot >> 4);
    }

    data <<= 3;
    *value = data | ((data & (1 << 12)) ? 0xf000 : 0x0000);
    return 0;
}

static void bladerf2_pack_rx_dcoff_words(const uint16_t words[2][2],
                                         uint8_t regs[5])
{
    regs[0] = words[0][1] & 0xff;
    regs[1] = ((words[0][0] & 0x3f) << 2) |
              ((words[0][1] >> 8) & 0x03);
    regs[2] = ((words[0][0] >> 6) & 0x0f) |
              ((words[1][1] & 0x0f) << 4);
    regs[3] = ((words[1][1] >> 4) & 0x3f) |
              ((words[1][0] & 0x03) << 6);
    regs[4] = (words[1][0] >> 2) & 0xff;
}

static int bladerf2_get_correction(struct bladerf *dev,
                                   bladerf_channel ch,
                                   bladerf_correction corr,
                                   int16_t *value)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(value);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy              = board_data->phy;
    bool low_band;
    uint16_t reg, data;
    unsigned int shift;
    int32_t val;

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        log_debug("%s: FPGA command mode not supported\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    });

    /* Validate channel */
    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1) &&
        ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        RETURN_INVAL_ARG("channel", ch, "is not valid");
    }

    /* Validate correction */
    if (corr != BLADERF_CORR_DCOFF_I && corr != BLADERF_CORR_DCOFF_Q &&
        corr != BLADERF_CORR_PHASE && corr != BLADERF_CORR_GAIN) {
        RETURN_ERROR_STATUS("corr", BLADERF_ERR_UNSUPPORTED);
    }

    /* Look up band */
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        uint32_t mode;

        CHECK_AD936X(ad9361_get_tx_rf_port_output(phy, &mode));

        low_band = (mode != AD936X_TXA);
    } else {
        uint32_t mode;

        CHECK_AD936X(ad9361_get_rx_rf_port_input(phy, &mode));

        /* Check if RX RF port mode is supported */
        if (mode != AD936X_A_BALANCED && mode != AD936X_B_BALANCED &&
            mode != AD936X_C_BALANCED) {
            RETURN_ERROR_STATUS("mode", BLADERF_ERR_UNSUPPORTED);
        }

        low_band = (mode != AD936X_A_BALANCED);
    }

    if ((corr == BLADERF_CORR_DCOFF_I || corr == BLADERF_CORR_DCOFF_Q) &&
        (ch & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
        return bladerf2_get_rx_dcoff_by_band(dev, ch, corr, low_band, value);
    }

    {
        /* Look up correction register and value shift in table */
        reg   = ad9361_correction_reg_table[ch].corr[corr].reg[low_band];
        shift = ad9361_correction_reg_table[ch].corr[corr].shift;

        /* Read register and scale value */
        val = ad9361_spi_read(phy->spi, reg);
        if (val < 0) {
            RETURN_ERROR_AD9361("ad9361_spi_read(reg)", val);
        }

        /* Scale 8-bit to 12-bit/13-bit */
        data = val << shift;

        /* Sign extend value */
        if (shift == 5) {
            *value = data | ((data & (1 << 12)) ? 0xf000 : 0x0000);
        } else {
            *value = data | ((data & (1 << 13)) ? 0xc000 : 0x0000);
        }
    }

    return 0;
}

/* The four RX RF-DC correction words share five AD9361 bytes. With the
 * calibrated RX1 CGOUT inversion enabled, writing one packed component while
 * force is active can change its neighbors. Snapshot the logical words,
 * disable both lane force bits, write a coherent packed image, then restore
 * the requested force state. */
static int bladerf2_set_rx_dcoff_correction(struct bladerf *dev,
                                             bladerf_channel ch,
                                             bladerf_correction corr,
                                             int16_t value,
                                             bool low_band)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy = board_data->phy;
    const bladerf_channel rx1 = BLADERF_CHANNEL_RX(0);
    const bladerf_channel rx2 = BLADERF_CHANNEL_RX(1);
    bool rx1_inverted;
    uint16_t regs[5];
    uint8_t new_regs[5], rollback_regs[5];
    int16_t logical[2][2];
    uint16_t old_words[2][2], words[2][2];
    uint8_t old_force, new_force, force_mask;
    int32_t val;
    int status;
    unsigned int written = 0;

    val = ad9361_spi_read(phy->spi, AD936X_REG_INVERT_BITS);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(invert)", val);
    }
    rx1_inverted = (val & AD936X_INVERT_RX1_RF_DC_CGOUT_WORD) != 0;

    status = bladerf2_get_rx_dcoff_by_band(
        dev, rx1, BLADERF_CORR_DCOFF_I, low_band, &logical[0][0]);
    if (status == 0) status = bladerf2_get_rx_dcoff_by_band(
        dev, rx1, BLADERF_CORR_DCOFF_Q, low_band, &logical[0][1]);
    if (status == 0) status = bladerf2_get_rx_dcoff_by_band(
        dev, rx2, BLADERF_CORR_DCOFF_I, low_band, &logical[1][0]);
    if (status == 0) status = bladerf2_get_rx_dcoff_by_band(
        dev, rx2, BLADERF_CORR_DCOFF_Q, low_band, &logical[1][1]);
    if (status != 0) {
        return status;
    }
    for (unsigned int lane = 0; lane < 2; lane++) {
        for (unsigned int component = 0; component < 2; component++) {
            int32_t scaled = (int32_t)logical[lane][component] >> 3;
            if (lane == 0 && rx1_inverted) {
                scaled = -scaled;
            }
            old_words[lane][component] =
                (uint16_t)((uint32_t)scaled & 0x3ff);
        }
    }

    logical[ch == rx1 ? 0 : 1][corr == BLADERF_CORR_DCOFF_Q ? 1 : 0] = value;
    for (unsigned int lane = 0; lane < 2; lane++) {
        for (unsigned int component = 0; component < 2; component++) {
            int32_t scaled = (int32_t)logical[lane][component] >> 3;
            if (lane == 0 && rx1_inverted) {
                scaled = -scaled;
            }
            words[lane][component] = (uint16_t)((uint32_t)scaled & 0x3ff);
        }
    }

    regs[0] = ad9361_correction_rx_dcoff_reg_table[rx1][low_band][1].reg_bot;
    regs[1] = ad9361_correction_rx_dcoff_reg_table[rx1][low_band][1].reg_top;
    regs[2] = ad9361_correction_rx_dcoff_reg_table[rx1][low_band][0].reg_top;
    regs[3] = ad9361_correction_rx_dcoff_reg_table[rx2][low_band][1].reg_top;
    regs[4] = ad9361_correction_rx_dcoff_reg_table[rx2][low_band][0].reg_top;

    bladerf2_pack_rx_dcoff_words(words, new_regs);
    bladerf2_pack_rx_dcoff_words(old_words, rollback_regs);

    val = ad9361_spi_read(phy->spi, AD936X_REG_FORCE_BITS);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(force)", val);
    }
    old_force = val;
    force_mask =
        (1u << ad9361_correction_force_bit[0][BLADERF_CORR_DCOFF_I][0]) |
        (1u << ad9361_correction_force_bit[1][BLADERF_CORR_DCOFF_I][0]) |
        (1u << ad9361_correction_force_bit[0][BLADERF_CORR_DCOFF_I][1]) |
        (1u << ad9361_correction_force_bit[1][BLADERF_CORR_DCOFF_I][1]);
    uint8_t band_force_mask =
        (1u << ad9361_correction_force_bit[0][BLADERF_CORR_DCOFF_I]
                                           [low_band]) |
        (1u << ad9361_correction_force_bit[1][BLADERF_CORR_DCOFF_I]
                                           [low_band]);
    new_force = (old_force & (uint8_t)~force_mask) |
                (old_force & band_force_mask) |
                (1u << ad9361_correction_force_bit[ch >> 1][corr][low_band]);

    status = ad9361_spi_write(phy->spi, AD936X_REG_FORCE_BITS,
                               old_force & (uint8_t)~force_mask);
    if (status < 0) {
        int restore = ad9361_spi_write(phy->spi, AD936X_REG_FORCE_BITS,
                                       old_force);
        if (restore < 0) {
            log_error("%s: failed to restore force register (%" PRId32
                      ") after force-clear error (%" PRId32 ")\n",
                      __FUNCTION__, restore, status);
        }
        RETURN_ERROR_AD9361("ad9361_spi_write(force clear)", status);
    }

    for (written = 0; written < ARRAY_SIZE(regs); written++) {
        status = ad9361_spi_write(phy->spi, regs[written], new_regs[written]);
        if (status < 0) {
            break;
        }
    }

    if (status >= 0) {
        status = ad9361_spi_write(phy->spi, AD936X_REG_FORCE_BITS, new_force);
    }
    if (status < 0) {
        int rollback_status = 0;
        (void)ad9361_spi_write(phy->spi, AD936X_REG_FORCE_BITS,
                               old_force & (uint8_t)~force_mask);
        for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
            int rollback = ad9361_spi_write(phy->spi, regs[i],
                                            rollback_regs[i]);
            if (rollback < 0 && rollback_status == 0) {
                rollback_status = rollback;
            }
        }
        int rollback = ad9361_spi_write(phy->spi, AD936X_REG_FORCE_BITS,
                                        old_force);
        if (rollback < 0 && rollback_status == 0) {
            rollback_status = rollback;
        }
        if (rollback_status < 0) {
            log_error("%s: RX DC correction rollback failed (%" PRId32
                      ") after SPI error (%" PRId32 ")\n",
                      __FUNCTION__, rollback_status, status);
        }
        RETURN_ERROR_AD9361("ad9361_spi_write(rx_dc_offset)", status);
    }

    return 0;
}

static int bladerf2_set_correction(struct bladerf *dev,
                                   bladerf_channel ch,
                                   bladerf_correction corr,
                                   int16_t value)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy              = board_data->phy;
    bool low_band;
    uint16_t reg, data;
    uint16_t correction_regs[2];
    uint8_t old_correction[2], new_correction[2];
    uint8_t old_force, new_force;
    unsigned int correction_reg_count = 1;
    unsigned int shift;
    int32_t val;
    int status;

    /* Correction writes use the shared AD9361 SPI path. Keep them out of the
     * way of a timestamped NIOS RX fastlock operation. */
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        log_debug("%s: FPGA command mode not supported\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    });

    /* Validate channel */
    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1) &&
        ch != BLADERF_CHANNEL_TX(0) && ch != BLADERF_CHANNEL_TX(1)) {
        RETURN_INVAL_ARG("channel", ch, "is not valid");
    }

    /* Validate correction */
    if (corr != BLADERF_CORR_DCOFF_I && corr != BLADERF_CORR_DCOFF_Q &&
        corr != BLADERF_CORR_PHASE && corr != BLADERF_CORR_GAIN) {
        RETURN_ERROR_STATUS("corr", BLADERF_ERR_UNSUPPORTED);
    }

    /* Look up band */
    if (BLADERF_CHANNEL_IS_TX(ch)) {
        uint32_t mode;

        CHECK_AD936X(ad9361_get_tx_rf_port_output(phy, &mode));

        low_band = (mode != AD936X_TXA);
    } else {
        uint32_t mode;

        CHECK_AD936X(ad9361_get_rx_rf_port_input(phy, &mode));

        /* Check if RX RF port mode is supported */
        if (mode != AD936X_A_BALANCED && mode != AD936X_B_BALANCED &&
            mode != AD936X_C_BALANCED) {
            RETURN_ERROR_STATUS("mode", BLADERF_ERR_UNSUPPORTED);
        }

        low_band = (mode != AD936X_A_BALANCED);
    }

    if ((corr == BLADERF_CORR_DCOFF_I || corr == BLADERF_CORR_DCOFF_Q) &&
        (ch & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
        return bladerf2_set_rx_dcoff_correction(
            dev, ch, corr, value, low_band);
    }

    /* Look up correction register and value shift in the table. RX DC
     * offsets were handled above as a five-byte coherent transaction. */
    reg   = ad9361_correction_reg_table[ch].corr[corr].reg[low_band];
    shift = ad9361_correction_reg_table[ch].corr[corr].shift;
    correction_regs[0] = reg;

    val = ad9361_spi_read(phy->spi, reg);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(correction)", val);
    }
    old_correction[0] = val;

    /* Scale 12-bit/13-bit to 8-bit */
    data = (value >> shift) & 0xff;
    new_correction[0] = data & 0xff;

    reg = (BLADERF_CHANNEL_IS_TX(ch)) ? AD936X_REG_TX_FORCE_BITS
                                      : AD936X_REG_FORCE_BITS;

    /* Read the force state before touching correction registers. */
    val = ad9361_spi_read(phy->spi, reg);
    if (val < 0) {
        RETURN_ERROR_AD9361("ad9361_spi_read(force)", val);
    }
    old_force = val;

    new_force = old_force |
        (1 << ad9361_correction_force_bit[ch >> 1][corr][low_band]);

    for (unsigned int i = 0; i < correction_reg_count; i++) {
        status = ad9361_spi_write(phy->spi, correction_regs[i],
                                  new_correction[i]);
        if (status < 0) {
            int rollback_status = 0;

            /* A failed SPI write may have reached the RFIC. Restore the
             * failing byte and every preceding byte before returning. */
            for (unsigned int j = 0; j <= i; j++) {
                int rollback = ad9361_spi_write(
                    phy->spi, correction_regs[j], old_correction[j]);
                if (rollback < 0 && rollback_status == 0)
                    rollback_status = rollback;
            }
            if (rollback_status < 0) {
                log_error("%s: correction rollback failed (%" PRId32
                          ") after write error (%" PRId32 ")\n",
                          __FUNCTION__, rollback_status, status);
            }
            RETURN_ERROR_AD9361("ad9361_spi_write(correction)", status);
        }
    }

    status = ad9361_spi_write(phy->spi, reg, new_force);
    if (status < 0) {
        int rollback_status = 0;
        int rollback = ad9361_spi_write(phy->spi, reg, old_force);

        if (rollback < 0)
            rollback_status = rollback;
        for (unsigned int i = 0; i < correction_reg_count; i++) {
            rollback = ad9361_spi_write(phy->spi, correction_regs[i],
                                        old_correction[i]);
            if (rollback < 0 && rollback_status == 0)
                rollback_status = rollback;
        }
        if (rollback_status < 0) {
            log_error("%s: force/correction rollback failed (%" PRId32
                      ") after force write error (%" PRId32 ")\n",
                      __FUNCTION__, rollback_status, status);
        }
        RETURN_ERROR_AD9361("ad9361_spi_write(force)", status);
    }

    return 0;
}


/******************************************************************************/
/* Trigger */
/******************************************************************************/

static int bladerf2_trigger_init(struct bladerf *dev,
                                 bladerf_channel ch,
                                 bladerf_trigger_signal signal,
                                 struct bladerf_trigger *trigger)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(trigger);

    return fpga_trigger_init(dev, ch, signal, trigger);
}

static int bladerf2_trigger_arm(struct bladerf *dev,
                                struct bladerf_trigger const *trigger,
                                bool arm,
                                uint64_t resv1,
                                uint64_t resv2)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(trigger);

    return fpga_trigger_arm(dev, trigger, arm);
}

static int bladerf2_trigger_fire(struct bladerf *dev,
                                 struct bladerf_trigger const *trigger)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(trigger);

    return fpga_trigger_fire(dev, trigger);
}

static int bladerf2_trigger_state(struct bladerf *dev,
                                  struct bladerf_trigger const *trigger,
                                  bool *is_armed,
                                  bool *has_fired,
                                  bool *fire_requested,
                                  uint64_t *resv1,
                                  uint64_t *resv2)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(trigger);
    NULL_CHECK(is_armed);
    NULL_CHECK(has_fired);
    NULL_CHECK(fire_requested);

    /* Reserved for future metadata (e.g., trigger counts, timestamp) */
    if (resv1 != NULL) {
        *resv1 = 0;
    }

    if (resv2 != NULL) {
        *resv2 = 0;
    }

    return fpga_trigger_state(dev, trigger, is_armed, has_fired,
                              fire_requested);
}


/******************************************************************************/
/* Streaming */
/******************************************************************************/

static int bladerf2_init_stream(struct bladerf_stream **stream,
                                struct bladerf *dev,
                                bladerf_stream_cb callback,
                                void ***buffers,
                                size_t num_buffers,
                                bladerf_format format,
                                size_t samples_per_buffer,
                                size_t num_transfers,
                                void *user_data)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    return async_init_stream(stream, dev, callback, buffers, num_buffers,
                             format, samples_per_buffer, num_transfers,
                             user_data);
}

static int bladerf2_stream(struct bladerf_stream *stream,
                           bladerf_channel_layout layout)
{
    bladerf_direction dir = layout & BLADERF_DIRECTION_MASK;
    struct bladerf2_board_data *board_data = stream->dev->board_data;
    bool epoch_contract_enabled = false;
    bool rx_x2_layout_required = false;
    bool rx_layout_unsupported = false;
    bool tx_data_already_admitted = false;
    bool epochless_rx_format =
        dir == BLADERF_RX &&
        !metadata_rx_format_has_epoch_tag(stream->format);
    int rv;

    switch (layout) {
        case BLADERF_RX_X1:
        case BLADERF_RX_X2:
        case BLADERF_TX_X1:
        case BLADERF_TX_X2:
            break;
        default:
            return -EINVAL;
    }

    /* Reject formats that cannot carry RX epoch identity before starting
     * USB transfers. Some formats (notably PACKET_META) may never produce a
     * completed transfer, so callback-side withholding cannot notify users. */
    WITH_MUTEX(&stream->dev->lock, {
        if (dir == BLADERF_RX) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            epoch_contract_enabled =
                board_data->rf_transition_epoch_contract_enabled;
            rx_x2_layout_required =
                board_data->rf_transition_rx_x2_host_data_required;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        } else {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            tx_data_already_admitted =
                board_data->tx_first_data_admitted;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }

        if (dir == BLADERF_RX &&
            !bladerf2_rx_layout_satisfies_transition(
                rx_x2_layout_required, layout)) {
            rv = BLADERF_ERR_UNSUPPORTED;
            rx_layout_unsupported = true;
        } else if (epoch_contract_enabled && epochless_rx_format) {
            rv = BLADERF_ERR_UNSUPPORTED;
        } else {
            rv = 0;
        }
        if (rv == 0) {
            /* No TX samples can be in flight before the first buffer is
             * admitted in a link epoch. Initial async stream setup occurs
             * after module enable; fencing here would revoke that fresh
             * epoch before the first callback can submit data. Once a buffer
             * has been admitted, format changes still fence TX before
             * touching the shared GPIOs. */
            if (dir == BLADERF_TX && tx_data_already_admitted) {
                CHECK_STATUS_LOCKED(
                    bladerf2_tx_config_change_begin(stream->dev));
            }
            CHECK_STATUS_LOCKED(
                perform_format_config(stream->dev, dir, stream->format));
            if (epochless_rx_format) {
                board_data->rx_async_epochless_stream_count++;
            }
            if (dir == BLADERF_RX && layout == BLADERF_RX_X1) {
                board_data->rx_async_x1_stream_count++;
            }
        }
    });

    /* bladerf_stream() reserves RX validity before entering this blocking
     * board callback because format GPIOs are shared by RX and TX. The
     * reservation protects perform_format_config(), but must not span
     * async_run_stream(): TX's RFIC validity monitor is gated while an RX
     * configuration setter is active, and the first async TX buffer waits
     * for that monitor before it can be submitted. Release after the format
     * change is committed and before the worker starts. The generic wrapper's
     * completion callback remains an idempotent fallback on return/error. */
    if (rv == 0 && stream->dev->board->rx_reconfigure_complete != NULL) {
        stream->dev->board->rx_reconfigure_complete(
            stream->dev, BLADERF_CHANNEL_RX(0));
    }

    if (rx_layout_unsupported) {
        bladerf2_rx_layout_unsupported(stream->dev, layout, true);
        return rv;
    }
    if (rv == BLADERF_ERR_UNSUPPORTED) {
        bladerf2_rx_format_unsupported(stream->dev, stream->format, false);
        return rv;
    }

    rv = async_run_stream(stream, layout);

    WITH_MUTEX(&stream->dev->lock, {
        int deconfig_status = perform_format_deconfig(stream->dev, dir);
        if (epochless_rx_format &&
            board_data->rx_async_epochless_stream_count > 0) {
            board_data->rx_async_epochless_stream_count--;
        }
        if (dir == BLADERF_RX && layout == BLADERF_RX_X1 &&
            board_data->rx_async_x1_stream_count > 0) {
            board_data->rx_async_x1_stream_count--;
        }
        if (deconfig_status < 0) {
            rv = deconfig_status;
        }
    });

    return rv;
}

static int bladerf2_submit_stream_buffer(struct bladerf_stream *stream,
                                         void *buffer,
                                         unsigned int timeout_ms,
                                         bool nonblock)
{
    size_t len;
    len = async_stream_buf_bytes(stream);
    return async_submit_stream_buffer(stream, buffer, &len, timeout_ms, nonblock);
}

static void bladerf2_deinit_stream(struct bladerf_stream *stream)
{
    async_deinit_stream(stream);
}

static int bladerf2_set_stream_timeout(struct bladerf *dev,
                                       bladerf_direction dir,
                                       unsigned int timeout)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&board_data->sync[dir].lock,
               { board_data->sync[dir].stream_config.timeout_ms = timeout; });

    return 0;
}

static int bladerf2_get_stream_timeout(struct bladerf *dev,
                                       bladerf_direction dir,
                                       unsigned int *timeout)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(timeout);

    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&board_data->sync[dir].lock,
               { *timeout = board_data->sync[dir].stream_config.timeout_ms; });

    return 0;
}

static int bladerf2_sync_config_validate(struct bladerf *dev,
                                        bladerf_channel_layout layout,
                                        bladerf_format format)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    bool require_rx_x2_host_data;
    (void)format;

    if ((layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return 0;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    require_rx_x2_host_data =
        board_data->rf_transition_rx_x2_host_data_required;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    if (!bladerf2_rx_layout_satisfies_transition(
            require_rx_x2_host_data, layout)) {
        /* Report and reject before bladerf_sync_config() revokes the active
         * stream's certified epoch. */
        bladerf2_rx_layout_unsupported(dev, layout, true);
        return BLADERF_ERR_UNSUPPORTED;
    }
    return 0;
}

static int bladerf2_sync_config(struct bladerf *dev,
                                bladerf_channel_layout layout,
                                bladerf_format format,
                                unsigned int num_buffers,
                                unsigned int buffer_size,
                                unsigned int num_transfers,
                                unsigned int stream_timeout)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    bladerf_direction dir = layout & BLADERF_DIRECTION_MASK;
    bool preserve_rx_epoch_contract = false;
    bool require_rx_x2_host_data = false;
    int status;

    if (dir == BLADERF_RX) {
        bool epoch_contract_enabled;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        epoch_contract_enabled =
            board_data->rf_transition_epoch_contract_enabled;
        require_rx_x2_host_data =
            board_data->rf_transition_rx_x2_host_data_required;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        /* The contract can be enabled by transition_begin() before a sync
         * stream exists. Preserve it across stream creation/replacement so
         * raw formats cannot bypass the metadata fence in that call order. */
        preserve_rx_epoch_contract = epoch_contract_enabled ||
            sync_rx_epoch_filter_enabled(&board_data->sync[BLADERF_RX]);
    }

    if (dir == BLADERF_RX &&
        !bladerf2_rx_layout_satisfies_transition(
            require_rx_x2_host_data, layout)) {
        bladerf2_rx_layout_unsupported(dev, layout, true);
        return BLADERF_ERR_UNSUPPORTED;
    }

    /* A certified sync RX stream can receive a complete USB transfer window
     * as soon as the FPGA opens an epoch, before the application thread wakes
     * from transition_wait() and starts draining sync_rx(). Keep enough ring
     * capacity for that in-flight window plus one further window of scheduling
     * headroom. Without this, the RX_X2 default 64 buffers / 32 transfers has
     * only 32 spare slots: the 33rd completion can overrun before the first
     * sync read begins. This is native queue capacity, not caller-side discard
     * or timing policy.
     */
    if (dir == BLADERF_RX &&
        (format == BLADERF_FORMAT_SC16_Q11_META ||
         format == BLADERF_FORMAT_SC8_Q7_META)) {
        if (num_transfers > UINT_MAX / 3u) {
            return BLADERF_ERR_INVAL;
        }
        const unsigned int min_rx_meta_buffers = num_transfers * 3u;
        if (num_buffers < min_rx_meta_buffers) {
            log_info("Increasing RX META ring from %u to %u buffers for "
                     "%u in-flight transfers\n", num_buffers,
                     min_rx_meta_buffers, num_transfers);
            num_buffers = min_rx_meta_buffers;
        }
    }

    /* Replacing a certified META stream discards the parser's epoch filter.
     * Refuse formats that cannot carry the identity, and reinstall a
     * fail-closed filter after META reconfiguration so only a later
     * transition can certify samples on the new stream. */
    if (!metadata_rx_format_allowed_for_epoch_contract(
            preserve_rx_epoch_contract, format)) {
        bladerf2_rx_format_unsupported(dev, format, false);
        return BLADERF_ERR_UNSUPPORTED;
    }

    if (dev->feature == BLADERF_FEATURE_OVERSAMPLE
        && (format == BLADERF_FORMAT_SC16_Q11 || format == BLADERF_FORMAT_SC16_Q11_META)) {
        log_error("16bit format unsupported with OVERSAMPLE feature enabled\n");
        return BLADERF_ERR_UNSUPPORTED;
    }

    switch (layout) {
        case BLADERF_RX_X1:
        case BLADERF_RX_X2:
        case BLADERF_TX_X1:
        case BLADERF_TX_X2:
            break;
        default:
            return -EINVAL;
    }

    status = perform_format_config(dev, dir, format);
    if (0 == status) {
        status = sync_init(&board_data->sync[dir], dev, layout, format,
                           num_buffers, buffer_size, board_data->msg_size,
                           num_transfers, stream_timeout);
        if (status == 0 && preserve_rx_epoch_contract) {
            status = sync_rx_epoch_require_transition(
                &board_data->sync[BLADERF_RX]);
        }
        if (status != 0) {
            perform_format_deconfig(dev, dir);
        }
    }

    return status;
}

static int bladerf2_sync_tx(struct bladerf *dev,
                            void const *samples,
                            unsigned int num_samples,
                            struct bladerf_metadata *metadata,
                            unsigned int timeout_ms)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    bool tx_admission_allowed;
    bool tx_readiness_waited;

    if (!board_data->sync[BLADERF_TX].initialized) {
        RETURN_INVAL("sync tx", "not initialized");
    }

    /* A TX link fault, terminal USB error, or unobserved underrun invalidates
     * the submitted stream. Do not silently accept more IQ until a confirmed
     * new link epoch restores callback-safe TX admission state. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    tx_admission_allowed = bladerf2_tx_admission_allowed(
        board_data->tx_async_link_certified,
        board_data->tx_async_rfic_state_certified,
        board_data->tx_stream_faulted_async,
        board_data->tx_async_transport_faulted,
        board_data->tx_gate_abort_pending,
        board_data->tx_retune2_applied_waiting_rf_valid ||
            board_data->tx_retune_gate_release_requested,
        board_data->tx_retune2_pending_count,
        board_data->tx_retune2_completion_faulted,
        bladerf2_rfic_frequency_model_valid(
            board_data->rfic_reference_clock_known,
            board_data->rfic_frequency_model_known));
    tx_readiness_waited = !tx_admission_allowed;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (!tx_admission_allowed) {
        /* START ACK can precede RFIC certification, and an RFIC certificate
         * can precede the TX gate's RESUME event. Wait for both; fail if a
         * real fault revokes the epoch. */
        int validity_status = bladerf2_tx_wait_for_validity(dev);
        if (validity_status != 0) {
            bool link_certified;
            bool rfic_certified;
            bool stream_faulted;
            bool transport_faulted;
            bool gate_abort_pending;
            bool completion_faulted;
            uint8_t pending_retunes;
            uint8_t tx_channel_mask;
            bool reference_clock_known;
            bool frequency_model_known;
            bool tx_direction_on;
            char monitor_stage[sizeof(board_data->rx_fault_monitor_stage)] = {0};
            uint64_t monitor_stage_started_ns = 0;
            uint64_t monitor_stage_elapsed_ms = 0;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            link_certified = board_data->tx_async_link_certified;
            rfic_certified = board_data->tx_async_rfic_state_certified;
            stream_faulted = board_data->tx_stream_faulted_async;
            transport_faulted = board_data->tx_async_transport_faulted;
            gate_abort_pending = board_data->tx_gate_abort_pending;
            completion_faulted = board_data->tx_retune2_completion_faulted;
            pending_retunes = board_data->tx_retune2_pending_count;
            tx_channel_mask = board_data->tx_channel_enable_mask;
            tx_direction_on = board_data->rf_link_dir_on[1];
            frequency_model_known = board_data->rfic_frequency_model_known;
            reference_clock_known = board_data->rfic_reference_clock_known;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (board_data->rx_fault_monitor_sync_initialized) {
                MUTEX_LOCK(&board_data->rx_fault_monitor_lock);
                memcpy(monitor_stage, board_data->rx_fault_monitor_stage,
                       sizeof(monitor_stage));
                monitor_stage_started_ns =
                    board_data->rx_fault_monitor_stage_started_ns;
                MUTEX_UNLOCK(&board_data->rx_fault_monitor_lock);
                const uint64_t now_ns = bladerf2_monotonic_ns();
                if (now_ns >= monitor_stage_started_ns) {
                    monitor_stage_elapsed_ms =
                        (now_ns - monitor_stage_started_ns) / 1000000ULL;
                }
            }
            log_warning("%s: TX stream is invalid; stop and re-enable TX "
                        "before submitting more samples (certificate=%s, "
                        "link=%u rfic=%u stream_fault=%u transport_fault=%u "
                        "gate_abort=%u pending_retunes=%u completion_fault=%u "
                        "reference_clock=%u frequency_model=%u "
                        "tx_direction=%u channel_mask=0x%x "
                        "monitor_stage=%s monitor_stage_ms=%llu)\n",
                        __FUNCTION__, bladerf_strerror(validity_status),
                        link_certified, rfic_certified, stream_faulted,
                        transport_faulted, gate_abort_pending, pending_retunes,
                        completion_faulted, reference_clock_known,
                        frequency_model_known, tx_direction_on,
                        tx_channel_mask, monitor_stage[0] != '\0'
                            ? monitor_stage : "not-started",
                        (unsigned long long)monitor_stage_elapsed_ms);
            return BLADERF_ERR_FPGA_OP;
        }
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        tx_admission_allowed = bladerf2_tx_admission_allowed(
            board_data->tx_async_link_certified,
            board_data->tx_async_rfic_state_certified,
            board_data->tx_stream_faulted_async,
            board_data->tx_async_transport_faulted,
            board_data->tx_gate_abort_pending,
            board_data->tx_retune2_applied_waiting_rf_valid ||
                board_data->tx_retune_gate_release_requested,
            board_data->tx_retune2_pending_count,
            board_data->tx_retune2_completion_faulted,
            bladerf2_rfic_frequency_model_valid(
                board_data->rfic_reference_clock_known,
                board_data->rfic_frequency_model_known));
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!tx_admission_allowed) {
            return BLADERF_ERR_FPGA_OP;
        }
    }

    /* A timed burst can expire while startup/retune validity is being
     * confirmed. Never report successful submission for a timestamp that
     * passed while the FPGA gate was muted. */
    if (tx_readiness_waited && metadata != NULL &&
        (board_data->sync[BLADERF_TX].stream_config.format ==
             BLADERF_FORMAT_SC16_Q11_META ||
         board_data->sync[BLADERF_TX].stream_config.format ==
             BLADERF_FORMAT_PACKET_META) &&
        (metadata->flags & BLADERF_META_FLAG_TX_BURST_START) != 0 &&
        (metadata->flags & BLADERF_META_FLAG_TX_NOW) == 0) {
        bladerf_timestamp current_timestamp;
        int timestamp_status = bladerf_get_timestamp(
            dev, BLADERF_TX, &current_timestamp);
        if (timestamp_status != 0) {
            return timestamp_status;
        }
        if (!metadata_timestamp_at_or_after(metadata->timestamp,
                                             current_timestamp)) {
            return BLADERF_ERR_TIME_PAST;
        }
    }

    return sync_tx(&board_data->sync[BLADERF_TX], samples, num_samples,
                   metadata, timeout_ms);
}

static int bladerf2_sync_rx(struct bladerf *dev,
                            void *samples,
                            unsigned int num_samples,
                            struct bladerf_metadata *metadata,
                            unsigned int timeout_ms)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (!board_data->sync[BLADERF_RX].initialized) {
        RETURN_INVAL("sync rx", "not initialized");
    }

    return sync_rx(&board_data->sync[BLADERF_RX], samples, num_samples,
                   metadata, timeout_ms);
}

static int bladerf2_sync_rx_discard(struct bladerf *dev,
                                    unsigned int num_samples,
                                    struct bladerf_metadata *metadata,
                                    unsigned int timeout_ms)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (!board_data->sync[BLADERF_RX].initialized) {
        RETURN_INVAL("sync rx discard", "not initialized");
    }

    return sync_rx_discard(&board_data->sync[BLADERF_RX], num_samples,
                           metadata, timeout_ms);
}

static int bladerf2_get_timestamp(struct bladerf *dev,
                                  bladerf_direction dir,
                                  bladerf_timestamp *value)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(value);

    return dev->backend->get_timestamp(dev, dir, value);
}

int bladerf2_get_loss_event_count_with_sequence(
    struct bladerf *dev, bladerf_direction dir, uint64_t *count,
    uint64_t *observation_sequence)
{
    int status;
    uint32_t lo = 0, hi_before = 0, hi_after = 0;
    uint64_t snapshot = 0;
    uint8_t base;
    unsigned int attempt;

    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(count);

    if (dir != BLADERF_RX && dir != BLADERF_TX) {
        return BLADERF_ERR_INVAL;
    }

    /* Serialize the captured low/high PIO reads. TX callers that use the
     * count as a fault boundary also receive a sequence so a monitor sample
     * captured before that boundary cannot be applied afterward. */
    MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->
               tx_loss_counter_lock);

    /* Halves 0/1 are RX, 2/3 are TX. FPGA exposes each 64-bit counter as two
     * PIO words from one captured register, but the NIOS transactions can
     * straddle a low-word carry. Use high-low-high to prove both halves came
     * from the same 64-bit snapshot. */
    base = (dir == BLADERF_TX) ? 2 : 0;
    for (attempt = 0; attempt < 4; ++attempt) {
        status = nios_loss_counter_read(dev, base + 1, &hi_before);
        if (status != 0) {
            goto out;
        }
        status = nios_loss_counter_read(dev, base, &lo);
        if (status != 0) {
            goto out;
        }
        status = nios_loss_counter_read(dev, base + 1, &hi_after);
        if (status != 0) {
            goto out;
        }
        snapshot = 0;
        if (bladerf2_loss_counter_snapshot(
                hi_before, lo, hi_after, &snapshot)) {
            *count = snapshot;
            if (dir == BLADERF_TX) {
                struct bladerf2_board_data *board_data = dev->board_data;
                board_data->tx_loss_counter_sequence++;
                if (observation_sequence != NULL) {
                    *observation_sequence =
                        board_data->tx_loss_counter_sequence;
                }
            }
            status = 0;
            goto out;
        }
    }

    status = BLADERF_ERR_WOULD_BLOCK;
out:
    MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->
                 tx_loss_counter_lock);
    return status;
}

static int bladerf2_get_loss_event_count(struct bladerf *dev,
                                          bladerf_direction dir,
                                          uint64_t *count)
{
    return bladerf2_get_loss_event_count_with_sequence(
        dev, dir, count, NULL);
}


/******************************************************************************/
/* FPGA/Firmware Loading/Flashing */
/******************************************************************************/

static int bladerf2_load_fpga(struct bladerf *dev,
                              uint8_t const *buf,
                              size_t length)
{
    struct bladerf2_board_data *board_data;
    struct controller_fns const *rfic = NULL;
    bladerf_rfic_init_state rfic_state = BLADERF_RFIC_INIT_STATE_OFF;
    int prior_board_state;
    uint32_t rffe_control;
    int restore_status;
    int fpga_status;
    int monitor_status;
    bool monitor_was_started = false;
    bool recovery_ok = true;

    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(buf);

    board_data = dev->board_data;
    MUTEX_LOCK(&dev->lock);
    prior_board_state = board_data->state;
    MUTEX_UNLOCK(&dev->lock);

    if (!is_valid_fpga_size(dev, board_data->fpga_size, length)) {
        RETURN_INVAL("fpga file", "incorrect file size");
    }

    if (board_data->state >= STATE_FPGA_LOADED) {
        /* Replacing the FPGA while an RF direction is active tears down the
         * USB stream underneath its worker. Require RX/TX to be disabled.
         * This check is only available when an FPGA is already loaded. */
        CHECK_STATUS(dev->backend->rffe_control_read(dev, &rffe_control));
        if (rffe_control & (1u << RFFE_CONTROL_ENABLE)) {
            return BLADERF_ERR_WOULD_BLOCK;
        }

        /* Publish the lifecycle boundary while holding the same mutex used
         * by thread-safe RFIC getters/setters. The public load wrapper does
         * not hold dev->lock across this callback because initialization
         * re-enters board operations. Board APIs must nevertheless stop
         * reaching the PHY while it is being removed/recreated. */
        MUTEX_LOCK(&dev->lock);
        board_data->state = STATE_FIRMWARE_LOADED;
        board_data->rfic_lifecycle_active = true;
        MUTEX_UNLOCK(&dev->lock);

        monitor_was_started = board_data->rx_fault_monitor_started;
        /* The monitor can reconcile fastlock state through board_data->phy.
         * Join it before deinitialize can consume that PHY. */
        bladerf2_rx_fault_monitor_stop(dev);

        /* FPGA reload resets RFIC-side state. Drop the old controller's
         * software cache before loading, otherwise _bladerf2_initialize()
         * sees a stale "already initialized" PHY and skips rebuilding it. */
        rfic = board_data->rfic;
        if (rfic != NULL) {
            CHECK_STATUS(rfic->get_init_state(dev, &rfic_state));
            if (rfic_state != BLADERF_RFIC_INIT_STATE_OFF) {
                CHECK_STATUS(rfic->deinitialize(dev));
            }
        }

        /* _bladerf2_initialize() starts the RX fault monitor after a
         * successful reload. It has already been joined above so its thread,
         * mutex, and condition variable can be initialized again safely. */
    }

    int status;
#ifdef BLADERF_ENABLE_TEST_FPGA_LOAD_FAILURE_INJECTION
    /* Exercise the recovery path after stopping the old monitor without
     * sending any reconfiguration bytes to the FPGA. The per-device latch
     * makes this environment-variable hook one-shot. */
    if (rfic != NULL &&
            !board_data->test_fpga_load_failure_injected &&
            getenv("BLADERF_TEST_FAIL_FPGA_RELOAD_ONCE") != NULL) {
        board_data->test_fpga_load_failure_injected = true;
        status = BLADERF_ERR_UNEXPECTED;
    } else
#endif
    {
        status = dev->backend->load_fpga(dev, buf, length);
    }
    if (status != 0) {
        /* Do not assume that a failed backend transfer left the previous
         * image running. Only restore RFIC operations if the FPGA still
         * reports configured; otherwise make every FPGA-dependent board
         * operation fail its normal state check until a fresh image loads. */
        fpga_status = dev->backend->is_fpga_configured(dev);
#ifdef BLADERF_ENABLE_TEST_FPGA_LOAD_FAILURE_INJECTION
        if (getenv("BLADERF_TEST_FPGA_RELOAD_REPORT_UNCONFIGURED") != NULL) {
            fpga_status = 0;
        }
#endif
        if (fpga_status != 1) {
            MUTEX_LOCK(&dev->lock);
            board_data->state = STATE_FIRMWARE_LOADED;
            MUTEX_UNLOCK(&dev->lock);
            log_error("FPGA load failed and no configured image could be "
                      "confirmed (status=%d); device requires a fresh FPGA "
                      "load before RF operations.\n", fpga_status);
            return status;
        }

        /* The old image is still configured. Restore the RFIC controller,
         * while preserving the primary FPGA-load failure for the caller. */
        if (rfic != NULL && rfic_state != BLADERF_RFIC_INIT_STATE_OFF) {
            restore_status = rfic->initialize(dev);
            if (restore_status != 0) {
                MUTEX_LOCK(&dev->lock);
                board_data->state = STATE_FIRMWARE_LOADED;
                MUTEX_UNLOCK(&dev->lock);
                recovery_ok = false;
                log_error("Failed to restore RFIC controller after FPGA load "
                          "failure: %s\n", bladerf_strerror(restore_status));
            }
        }

        if (recovery_ok) {
            MUTEX_LOCK(&dev->lock);
            board_data->state = prior_board_state;
            MUTEX_UNLOCK(&dev->lock);
        }

        if (recovery_ok && monitor_was_started) {
            monitor_status = bladerf2_rx_fault_monitor_start(dev);
            if (monitor_status != 0) {
                /* A device without fault monitoring cannot safely admit new
                 * RX data. Keep the handle open for cleanup/reload, but block
                 * normal FPGA-dependent operations. */
                if (rfic != NULL && rfic_state != BLADERF_RFIC_INIT_STATE_OFF) {
                    int standby_status = rfic->standby(dev);
                    if (standby_status != 0) {
                        log_error("Failed to place RFIC in standby after RX "
                                  "fault monitor restart failure: %s\n",
                                  bladerf_strerror(standby_status));
                        /* The board is about to be blocked from normal RF
                         * use. Retry the stronger shutdown because standby
                         * failure can leave RFFE enable state uncertain. */
                        int cleanup_status = rfic->deinitialize(dev);
                        if (cleanup_status != 0) {
                            log_error("RFIC deinitialization retry after "
                                      "fault monitor failure also failed: "
                                      "%s\n",
                                      bladerf_strerror(cleanup_status));
                        }
                    }
                }
                MUTEX_LOCK(&dev->lock);
                board_data->state = STATE_FIRMWARE_LOADED;
                MUTEX_UNLOCK(&dev->lock);
                log_error("Failed to restart RX fault monitor after FPGA "
                          "load failure: %s\n",
                          bladerf_strerror(monitor_status));
            }
        }
        MUTEX_LOCK(&dev->lock);
        if ((int)board_data->state == prior_board_state) {
            board_data->rfic_lifecycle_active = false;
        }
        MUTEX_UNLOCK(&dev->lock);
        return status;
    }

    /* Update device state. The new image booted a fresh NIOS: a tagged RFIC
     * command still pending from the old image has no result to resolve,
     * and its sequence/ID would alias the new image's first command. */
    MUTEX_LOCK(&dev->lock);
    board_data->state = STATE_FPGA_LOADED;
    if (board_data->rfic_wq_pending) {
        log_warning("FPGA reload dropped pending RFIC command 0x%04x "
                    "(transaction=%u); it did not complete on the old "
                    "image and is not re-sent\n",
                    board_data->rfic_wq_pending_addr,
                    (unsigned int)board_data->rfic_wq_pending_id);
    }
    board_data->rfic_wq_pending = false;
    board_data->rfic_wq_pending_adopted = false;
    board_data->rfic_wq_pending_result_valid = false;
    board_data->rfic_boot_nonce_valid = false;
    MUTEX_UNLOCK(&dev->lock);

    status = _bladerf2_initialize(dev);
    if (status != 0) {
        MUTEX_LOCK(&dev->lock);
        board_data->state = STATE_FIRMWARE_LOADED;
        MUTEX_UNLOCK(&dev->lock);
        return status;
    }
    status = bladerf2_rx_epoch_contract_probe(dev);
    if (status != 0) {
        MUTEX_LOCK(&dev->lock);
        board_data->state = STATE_FIRMWARE_LOADED;
        MUTEX_UNLOCK(&dev->lock);
        return status;
    }

    MUTEX_LOCK(&dev->lock);
    board_data->rfic_lifecycle_active = false;
    MUTEX_UNLOCK(&dev->lock);

    return 0;
}

static int bladerf2_flash_fpga(struct bladerf *dev,
                               uint8_t const *buf,
                               size_t length)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(buf);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (!is_valid_fpga_size(dev, board_data->fpga_size, length)) {
        RETURN_INVAL("fpga file", "incorrect file size");
    }

    return spi_flash_write_fpga_bitstream(dev, buf, length);
}

static int bladerf2_erase_stored_fpga(struct bladerf *dev)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    return spi_flash_erase_fpga(dev);
}

static int bladerf2_flash_firmware(struct bladerf *dev,
                                   uint8_t const *buf,
                                   size_t length)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(buf);

    char const env_override[] = "BLADERF_SKIP_FW_SIZE_CHECK";

    /* Sanity check firmware length.
     *
     * TODO in the future, better sanity checks can be performed when
     *      using the bladerf image format currently used to backup/restore
     *      calibration data
     */
    if (!getenv(env_override) && !is_valid_fw_size(length)) {
        log_info("Detected potentially invalid firmware file.\n");
        log_info("Define BLADERF_SKIP_FW_SIZE_CHECK in your environment "
                 "to skip this check.\n");
        RETURN_INVAL_ARG("firmware size", length, "is not valid");
    }

    return spi_flash_write_fx3_fw(dev, buf, length);
}

static int bladerf2_device_reset(struct bladerf *dev)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    /* The public reset wrapper has already revoked TX admission through the
     * shutdown-specific callback, which must work while recovery is blocked. */
    return dev->backend->device_reset(dev);
}


/******************************************************************************/
/* Tuning mode */
/******************************************************************************/

static inline bool _supports_fpga_tuning(struct bladerf *dev)
{
    extern struct controller_fns const rfic_fpga_control;

    struct bladerf2_board_data *board_data = dev->board_data;

    return (have_cap(board_data->capabilities, BLADERF_CAP_FPGA_TUNING) &&
            rfic_fpga_control.is_present(dev));
}

static int bladerf2_set_tuning_mode(struct bladerf *dev,
                                    bladerf_tuning_mode mode)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    extern struct controller_fns const rfic_host_control;
    extern struct controller_fns const rfic_fpga_control;

    struct bladerf2_board_data *board_data  = dev->board_data;
    struct controller_fns const *rfic_new   = NULL;
    struct controller_fns const *rfic_other = NULL;

    bladerf_tuning_mode mode_other;
    bladerf_rfic_init_state init_state;
    int status;

    log_info("%s: New tuning mode: %s\n", __FUNCTION__, tuningmode2str(mode));

    switch (mode) {
        case BLADERF_TUNING_MODE_HOST:
            rfic_new   = &rfic_host_control;
            rfic_other = _supports_fpga_tuning(dev) ? &rfic_fpga_control : NULL;
            mode_other = BLADERF_TUNING_MODE_FPGA;
            break;

        case BLADERF_TUNING_MODE_FPGA:
            /* Test capability */
            if (!_supports_fpga_tuning(dev)) {
                log_debug("%s: The loaded FPGA version (%u.%u.%u) does not "
                          "support FPGA RFIC control\n",
                          __FUNCTION__, board_data->fpga_version.major,
                          board_data->fpga_version.minor,
                          board_data->fpga_version.patch);
                return BLADERF_ERR_UNSUPPORTED;
            }

            /* Handing the RFIC to NIOS runs _rfic_initialize(), which
             * clears RFFE control and re-initializes the AD9361 under any
             * configured stream. Keep the hand-over outside streaming and
             * fail closed; transitions are certified again only after the
             * caller reconfigures the stream under the new owner. */
            if (board_data->module_format[BLADERF_RX] != (bladerf_format)-1 ||
                board_data->module_format[BLADERF_TX] != (bladerf_format)-1) {
                log_error("%s: refusing to hand the RFIC to the FPGA while a "
                          "module is still configured for streaming\n",
                          __FUNCTION__);
                return BLADERF_ERR_INVAL;
            }

            rfic_new   = &rfic_fpga_control;
            rfic_other = &rfic_host_control;
            mode_other = BLADERF_TUNING_MODE_HOST;
            break;

        default:
            log_error("%s: invalid tuning mode (%d)\n", mode);
            return BLADERF_ERR_INVAL;
    }

    if (board_data->tuning_mode != mode) {
        uint8_t rx_pending_count;
        bool rx_outcome_unknown;
        bool rx_failure_watch_active;

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        rx_pending_count = board_data->rx_retune2_pending_count;
        rx_outcome_unknown = board_data->rx_retune2_outcome_unknown;
        rx_failure_watch_active =
            board_data->rx_retune2_failure_watch_active;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

        if (bladerf2_tuning_mode_change_requires_rx_queue_clear(
                rx_pending_count, rx_outcome_unknown,
                rx_failure_watch_active)) {
            /* NIOS may still apply a queued RX profile after RFIC ownership
             * changes. Clear it through the same acknowledged path used by
             * event-driven transitions, which also reconciles completion and
             * failure counters and invalidates uncertain LO state. */
            board_data->rf_transition_cancelling_scheduled_retunes = true;
            status = bladerf2_cancel_scheduled_retunes(
                dev, BLADERF_CHANNEL_RX(0));
            board_data->rf_transition_cancelling_scheduled_retunes = false;
            if (status != 0) {
                return status;
            }
        }

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rfic_frequency_model_known = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }

    /* Changing RFIC ownership invalidates any prior TX completion state.
     * Startup has no active TX certificate, so only fence a live TX path. */
    uint8_t pending_count;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    pending_count = board_data->tx_retune2_pending_count;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (board_data->rf_link_dir_on[1] ||
        board_data->tx_rfic_state_valid_reported ||
        board_data->tx_retune2_failure_watch_active ||
        pending_count != 0) {
        CHECK_STATUS(bladerf2_tx_rf_config_change_begin(dev, board_data));
    }

    /* Release the previous owner before handing the PHY to another control
     * path. An OFF status is fail-closed, but may follow a failed standby
     * operation that retained a partial PHY or left RFFE controls uncertain;
     * deinitialize() is required to retry that cleanup as well. */
    if (NULL != rfic_other) {
        CHECK_STATUS(rfic_other->get_init_state(dev, &init_state));

        if (init_state != BLADERF_RFIC_INIT_STATE_OFF) {
            log_debug("%s: %s %s RFIC control\n", __FUNCTION__, "Releasing",
                      tuningmode2str(mode_other));
        }

        CHECK_STATUS(rfic_other->deinitialize(dev));
    }

    /* Set board data */
    board_data->rfic        = rfic_new;
    board_data->tuning_mode = mode;

    /* Bring RFIC to initialized state. A successful initialize() rebuilds
     * the owner's AD9361 clock tree from the fixed 38.4 MHz reference
     * (ad936x_params.c) for either owner, and NIOS rejects raw host AD9361
     * writes while it holds a PHY (rfic_direct_ad9361_write_allowed), so the
     * frequency model is known again for HOST and FPGA alike. Leaving it
     * unknown after an FPGA hand-over made every later set/get_frequency and
     * enable_module return BLADERF_ERR_WOULD_BLOCK. */
    CHECK_STATUS(rfic_new->get_init_state(dev, &init_state));

    switch (init_state) {
        case BLADERF_RFIC_INIT_STATE_OFF:
            log_debug("%s: %s %s RFIC control\n", __FUNCTION__, "Initializing",
                      tuningmode2str(mode));
            status = rfic_new->initialize(dev);
            if (status == 0) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->rfic_frequency_model_known = true;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
            return status;

        case BLADERF_RFIC_INIT_STATE_STANDBY:
            log_debug("%s: %s %s RFIC control\n", __FUNCTION__, "Restoring",
                      tuningmode2str(mode));
            status = rfic_new->initialize(dev);
            if (status == 0) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->rfic_frequency_model_known = true;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
            return status;

        case BLADERF_RFIC_INIT_STATE_ON:
            log_debug("%s: %s %s RFIC control\n", __FUNCTION__, "Maintaining",
                      tuningmode2str(mode));
            return 0;

        default:
            log_error("%s: invalid RFIC initialization state (%d)\n",
                      init_state);
            return BLADERF_ERR_UNEXPECTED;
    }
}

static int bladerf2_get_tuning_mode(struct bladerf *dev,
                                    bladerf_tuning_mode *mode)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(mode);

    struct bladerf2_board_data *board_data = dev->board_data;

    *mode = board_data->tuning_mode;

    return 0;
}


/******************************************************************************/
/* Loopback */
/******************************************************************************/

static int bladerf2_get_loopback_modes(
    struct bladerf *dev, struct bladerf_loopback_modes const **modes)
{
    if (modes != NULL) {
        *modes = bladerf2_loopback_modes;
    }

    return ARRAY_SIZE(bladerf2_loopback_modes);
}

static int bladerf2_set_loopback(struct bladerf *dev, bladerf_loopback mode)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy              = board_data->phy;
    bool firmware_loopback                 = false;
    int32_t bist_loopback                  = 0;

    IF_COMMAND_MODE(dev, RFIC_COMMAND_FPGA, {
        if (BLADERF_LB_RFIC_BIST == mode) {
            log_error(
                "%s: RFIC BIST requires HOST tuning mode (currently FPGA). "
                "Check BLADERF_DEFAULT_TUNING_MODE env var.\n",
                __FUNCTION__);
            return BLADERF_ERR_UNSUPPORTED;
        }
    });

    switch (mode) {
        case BLADERF_LB_NONE:
            break;
        case BLADERF_LB_FIRMWARE:
            firmware_loopback = true;
            break;
        case BLADERF_LB_RFIC_BIST:
            bist_loopback = 1;
            break;
        default:
            log_error("%s: unknown loopback mode (%d)\n", __FUNCTION__, mode);
            return BLADERF_ERR_UNEXPECTED;
    }

    IF_COMMAND_MODE(dev, RFIC_COMMAND_HOST, {
        /* Set digital loopback state */
        bladerf2_axi_io_set_dev(dev);
        int32_t status = ad9361_bist_loopback(phy, bist_loopback);
        bladerf2_axi_io_set_dev(NULL);
        CHECK_AD936X(status);
    });

    /* Set firmware loopback state */
    CHECK_STATUS(dev->backend->set_firmware_loopback(dev, firmware_loopback));

    return 0;
}

static int bladerf2_get_loopback(struct bladerf *dev, bladerf_loopback *mode)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(mode);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy              = board_data->phy;
    int32_t ad9361_loopback = 0;
    bool fw_loopback;

    /* Read firwmare loopback */
    CHECK_STATUS(dev->backend->get_firmware_loopback(dev, &fw_loopback));

    if (fw_loopback) {
        *mode = BLADERF_LB_FIRMWARE;
        return 0;
    }

    IF_COMMAND_MODE(dev, RFIC_COMMAND_HOST, {
        /* Read AD9361 bist loopback */
        CHECK_AD936X(ad9361_get_bist_loopback(phy, &ad9361_loopback));

        if (ad9361_loopback == 1) {
            *mode = BLADERF_LB_RFIC_BIST;
            return 0;
        }
    });

    *mode = BLADERF_LB_NONE;

    return 0;
}


/******************************************************************************/
/* Sample RX FPGA Mux */
/******************************************************************************/

static int bladerf2_set_rx_mux(struct bladerf *dev, bladerf_rx_mux mode)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t rx_mux_val, config_gpio;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    /* Validate desired mux mode */
    switch (mode) {
        case BLADERF_RX_MUX_BASEBAND:
        case BLADERF_RX_MUX_12BIT_COUNTER:
        case BLADERF_RX_MUX_32BIT_COUNTER:
        case BLADERF_RX_MUX_DIGITAL_LOOPBACK:
            rx_mux_val = ((uint32_t)mode) << BLADERF_GPIO_RX_MUX_SHIFT;
            break;

        default:
            log_debug("Invalid RX mux mode setting passed to %s(): %d\n", mode,
                      __FUNCTION__);
            RETURN_INVAL_ARG("bladerf_rx_mux", mode, "is invalid");
    }

    CHECK_STATUS(dev->backend->config_gpio_read(dev, &config_gpio));

    /* Clear out and assign the associated RX mux bits */
    config_gpio &= ~BLADERF_GPIO_RX_MUX_MASK;
    config_gpio |= rx_mux_val;

    CHECK_STATUS(dev->backend->config_gpio_write(dev, config_gpio));

    return 0;
}

static int bladerf2_get_rx_mux(struct bladerf *dev, bladerf_rx_mux *mode)
{
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(mode);

    bladerf_rx_mux val;
    uint32_t config_gpio;

    CHECK_STATUS(dev->backend->config_gpio_read(dev, &config_gpio));

    /* Extract RX mux bits */
    config_gpio &= BLADERF_GPIO_RX_MUX_MASK;
    config_gpio >>= BLADERF_GPIO_RX_MUX_SHIFT;
    val = config_gpio;

    /* Ensure it's a valid/supported value */
    switch (val) {
        case BLADERF_RX_MUX_BASEBAND:
        case BLADERF_RX_MUX_12BIT_COUNTER:
        case BLADERF_RX_MUX_32BIT_COUNTER:
        case BLADERF_RX_MUX_DIGITAL_LOOPBACK:
            *mode = val;
            break;

        default:
            *mode = BLADERF_RX_MUX_INVALID;
            log_debug("Invalid rx mux mode %d read from config gpio\n", val);
            return BLADERF_ERR_UNEXPECTED;
    }

    return 0;
}


/******************************************************************************/
/* Low-level VCTCXO Tamer Mode */
/******************************************************************************/

static int bladerf2_set_vctcxo_tamer_mode(struct bladerf *dev,
                                          bladerf_vctcxo_tamer_mode mode)
{
    return BLADERF_ERR_UNSUPPORTED;
}

static int bladerf2_get_vctcxo_tamer_mode(struct bladerf *dev,
                                          bladerf_vctcxo_tamer_mode *mode)
{
    return BLADERF_ERR_UNSUPPORTED;
}


/******************************************************************************/
/* Low-level VCTCXO Trim DAC access */
/******************************************************************************/

static int _bladerf2_get_trim_dac_enable(struct bladerf *dev, bool *enable)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(enable);

    uint16_t trim;

    // Read current trim DAC setting
    CHECK_STATUS(dev->backend->ad56x1_vctcxo_trim_dac_read(dev, &trim));

    // Determine if it's enabled...
    *enable = (TRIMDAC_EN_ACTIVE == (trim >> TRIMDAC_EN));

    log_debug("trim DAC is %s\n", (*enable ? "enabled" : "disabled"));

    if ((trim >> TRIMDAC_EN) != TRIMDAC_EN_ACTIVE &&
        (trim >> TRIMDAC_EN) != TRIMDAC_EN_HIGHZ) {
        log_warning("unknown trim DAC state: 0x%x\n", (trim >> TRIMDAC_EN));
    }

    return 0;
}

static int _bladerf2_set_trim_dac_enable(struct bladerf *dev, bool enable)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    uint16_t trim;
    bool current_state;

    // See if we have anything to do
    CHECK_STATUS(_bladerf2_get_trim_dac_enable(dev, &current_state));

    if (enable == current_state) {
        log_debug("trim DAC already %s, nothing to do\n",
                  enable ? "enabled" : "disabled");
        return 0;
    }

    // Read current trim DAC setting
    CHECK_STATUS(dev->backend->ad56x1_vctcxo_trim_dac_read(dev, &trim));

    // Set the trim DAC to high z if applicable
    if (!enable && trim != (TRIMDAC_EN_HIGHZ << TRIMDAC_EN)) {
        board_data->trimdac_last_value = trim;
        log_debug("saving current trim DAC value: 0x%04x\n", trim);
        trim = TRIMDAC_EN_HIGHZ << TRIMDAC_EN;
    } else if (enable && trim == (TRIMDAC_EN_HIGHZ << TRIMDAC_EN)) {
        trim = board_data->trimdac_last_value;
        log_debug("restoring old trim DAC value: 0x%04x\n", trim);
    }

    // Write back the trim DAC setting
    CHECK_STATUS(dev->backend->ad56x1_vctcxo_trim_dac_write(dev, trim));

    // Update our state flag
    board_data->trim_source = enable ? TRIM_SOURCE_TRIM_DAC : TRIM_SOURCE_NONE;

    return 0;
}

/**
 * @brief      Read the VCTCXO trim value from the SPI flash
 *
 * Retrieves the factory VCTCXO value from the SPI flash. This function
 * should not be used while sample streaming is in progress.
 *
 * @param      dev   Device handle
 * @param      trim  Pointer to populate with the trim value
 *
 * @return     0 on success, value from \ref RETCODES list on failure
 */
static int bladerf2_read_flash_vctcxo_trim(struct bladerf *dev, uint16_t *trim)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(trim);

    int status;

    status = spi_flash_read_vctcxo_trim(dev, trim);
    if (status < 0) {
        log_warning("VCTCXO trim calibration is unavailable (%s); using "
                    "fallback DAC trim 0x1ffc. RF frequency accuracy may "
                    "be affected.\n", bladerf_strerror(status));
        *trim = 0x1ffc;
        return 0;
    }

    return status;
}

static int bladerf2_get_vctcxo_trim(struct bladerf *dev, uint16_t *trim)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(trim);

    struct bladerf2_board_data *board_data = dev->board_data;

    *trim = board_data->trimdac_stored_value;

    return 0;
}

static int bladerf2_trim_dac_read(struct bladerf *dev, uint16_t *trim)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(trim);

    return dev->backend->ad56x1_vctcxo_trim_dac_read(dev, trim);
}

static int bladerf2_trim_dac_write(struct bladerf *dev, uint16_t trim)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    uint16_t trim_control = (trim >> TRIMDAC_EN) & TRIMDAC_EN_MASK;
    uint16_t trim_value   = trim & TRIMDAC_MASK;
    bool enable;

    log_debug("requested trim 0x%04x (control 0x%01x value 0x%04x)\n", trim,
              trim_control, trim_value);

    // Is the trimdac enabled?
    CHECK_STATUS(_bladerf2_get_trim_dac_enable(dev, &enable));

    // If the trimdac is not enabled, save this value for later but don't
    // apply it.
    if (!enable && trim_control != TRIMDAC_EN_HIGHZ) {
        log_warning("trim DAC is disabled. New value will be saved until "
                    "trim DAC is enabled\n");
        board_data->trimdac_last_value = trim_value;
        return 0;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->rfic_reference_clock_known = false;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    return dev->backend->ad56x1_vctcxo_trim_dac_write(dev, trim);
}


/******************************************************************************/
/* Low-level Trigger control access */
/******************************************************************************/

static int bladerf2_read_trigger(struct bladerf *dev,
                                 bladerf_channel ch,
                                 bladerf_trigger_signal trigger,
                                 uint8_t *val)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);

    return fpga_trigger_read(dev, ch, trigger, val);
}

static int bladerf2_write_trigger(struct bladerf *dev,
                                  bladerf_channel ch,
                                  bladerf_trigger_signal trigger,
                                  uint8_t val)
{
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    return fpga_trigger_write(dev, ch, trigger, val);
}

/******************************************************************************/
/* Low-level Wishbone Master access */
/******************************************************************************/

static int bladerf2_wishbone_master_read(struct bladerf *dev, uint32_t addr, uint32_t *data)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(data);

    return dev->backend->wishbone_master_read(dev, addr, data);
}

static int bladerf2_wishbone_master_write(struct bladerf *dev, uint32_t addr, uint32_t data)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    int status = dev->backend->wishbone_master_write(dev, addr, data);
    if (status == 0) {
        /* Reassert mute after an untyped FPGA-bus write. The stock image has
         * no Wishbone target, but a compatible image may expose TX controls
         * on this path. */
        uint8_t pending_count;
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        pending_count = board_data->tx_retune2_pending_count;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (board_data->rf_link_dir_on[1] ||
            board_data->tx_retune2_failure_watch_active ||
            pending_count != 0) {
            status = bladerf2_tx_gate_abort_fail_closed(
                dev, board_data, 0);
        }
    }
    return status;
}

/* Board callback for legacy public controls whose implementation lives in
 * the generic layer. The caller holds dev->lock. */
static int bladerf2_tx_config_change_begin(struct bladerf *dev)
{
    return bladerf2_tx_rf_config_change_begin(dev, dev->board_data);
}

/* Reset and bootloader handoff are escape paths from a faulted TX state. Do
 * not use the ordinary configuration fence here: it intentionally refuses a
 * new RF change while recovery is blocked. Revoke host admission first,
 * publish the loss, and best-effort mute an active/queued TX path; teardown
 * must still proceed if the gate command itself cannot be acknowledged. */
static int bladerf2_tx_device_shutdown_begin(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    uint8_t pending_count;
    bool gate_may_be_active;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->tx_channel_state_generation++;
    board_data->tx_rfic_state_valid_reported = false;
    board_data->tx_retune_recovery_pending = true;
    board_data->tx_recovery_blocked = true;
    board_data->tx_stream_faulted_async = true;
    board_data->tx_async_admission_generation++;
    board_data->tx_async_link_certified = false;
    board_data->tx_retune2_completion_faulted = true;
    board_data->tx_retune2_applied_waiting_rf_valid = false;
    pending_count = board_data->tx_retune2_pending_count;
    gate_may_be_active = board_data->rf_link_dir_on[1] ||
        board_data->tx_retune2_failure_watch_active || pending_count != 0;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    bladerf2_tx_stream_event(
        dev, BLADERF_RF_EVT_TX_CONFIGURATION_INVALID, 0, 0, 0);

    if (gate_may_be_active) {
        (void)bladerf2_tx_gate_abort_fail_closed(dev, board_data, 0);
    }

    return 0;
}


/******************************************************************************/
/* Low-level Configuration GPIO access */
/******************************************************************************/

static int bladerf2_config_gpio_read(struct bladerf *dev, uint32_t *val)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);

    return dev->backend->config_gpio_read(dev, val);
}

static int bladerf2_config_gpio_write(struct bladerf *dev, uint32_t val)
{
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t readback = 0;
    int status;

    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->rfic_reference_clock_known = false;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    status = dev->backend->config_gpio_write(dev, val);
    if (status != 0) {
        return status;
    }

    /* A full-register write temporarily invalidates the cached reference
     * model. Re-establish it only after exact GPIO readback and the hardware
     * reference-lock check succeed; this keeps benign writeback operations
     * from permanently disabling later event-driven RX transitions. */
    status = dev->backend->config_gpio_read(dev, &readback);
    if (status != 0) {
        return status;
    }
    if (readback != val) {
        return BLADERF_ERR_UNEXPECTED;
    }
    status = bladerf2_rfic_reference_clock_status(dev);
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->rfic_reference_clock_known = true;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return 0;
}


/******************************************************************************/
/* Low-level SPI Flash access */
/******************************************************************************/

static int bladerf2_erase_flash(struct bladerf *dev,
                                uint32_t erase_block,
                                uint32_t count)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    return spi_flash_erase(dev, erase_block, count);
}

static int bladerf2_read_flash(struct bladerf *dev,
                               uint8_t *buf,
                               uint32_t page,
                               uint32_t count)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(buf);

    return spi_flash_read(dev, buf, page, count);
}

static int bladerf2_write_flash(struct bladerf *dev,
                                uint8_t const *buf,
                                uint32_t page,
                                uint32_t count)
{
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(buf);

    return spi_flash_write(dev, buf, page, count);
}


/******************************************************************************/
/* Expansion support */
/******************************************************************************/

static int bladerf2_expansion_attach(struct bladerf *dev, bladerf_xb xb)
{
    return BLADERF_ERR_UNSUPPORTED;
}

static int bladerf2_expansion_get_attached(struct bladerf *dev, bladerf_xb *xb)
{
    NULL_CHECK(xb);

    *xb = BLADERF_XB_NONE;

    return 0;
}


/******************************************************************************/
/* Board binding */
/******************************************************************************/

struct board_fns const bladerf2_board_fns = {
    FIELD_INIT(.matches, bladerf2_matches),
    FIELD_INIT(.open, bladerf2_open),
    FIELD_INIT(.pre_close, bladerf2_pre_close),
    FIELD_INIT(.close, bladerf2_close),
    FIELD_INIT(.device_speed, bladerf2_device_speed),
    FIELD_INIT(.get_serial, bladerf2_get_serial),
    FIELD_INIT(.get_fpga_size, bladerf2_get_fpga_size),
    FIELD_INIT(.get_fpga_bytes, bladerf2_get_fpga_bytes),
    FIELD_INIT(.get_flash_size, bladerf2_get_flash_size),
    FIELD_INIT(.is_fpga_configured, bladerf2_is_fpga_configured),
    FIELD_INIT(.get_fpga_source, bladerf2_get_fpga_source),
    FIELD_INIT(.get_capabilities, bladerf2_get_capabilities),
    FIELD_INIT(.get_channel_count, bladerf2_get_channel_count),
    FIELD_INIT(.get_fpga_version, bladerf2_get_fpga_version),
    FIELD_INIT(.get_fw_version, bladerf2_get_fw_version),
    FIELD_INIT(.set_gain, bladerf2_set_gain),
    FIELD_INIT(.get_gain, bladerf2_get_gain),
    FIELD_INIT(.set_gain_mode, bladerf2_set_gain_mode),
    FIELD_INIT(.get_gain_mode, bladerf2_get_gain_mode),
    FIELD_INIT(.get_gain_modes, bladerf2_get_gain_modes),
    FIELD_INIT(.get_gain_range, bladerf2_get_gain_range),
    FIELD_INIT(.set_gain_stage, bladerf2_set_gain_stage),
    FIELD_INIT(.get_gain_stage, bladerf2_get_gain_stage),
    FIELD_INIT(.get_gain_stage_range, bladerf2_get_gain_stage_range),
    FIELD_INIT(.get_gain_stages, bladerf2_get_gain_stages),
    FIELD_INIT(.set_sample_rate, bladerf2_set_sample_rate),
    FIELD_INIT(.set_rational_sample_rate, bladerf2_set_rational_sample_rate),
    FIELD_INIT(.get_sample_rate, bladerf2_get_sample_rate),
    FIELD_INIT(.get_sample_rate_range, bladerf2_get_sample_rate_range),
    FIELD_INIT(.get_rational_sample_rate, bladerf2_get_rational_sample_rate),
    FIELD_INIT(.set_bandwidth, bladerf2_set_bandwidth),
    FIELD_INIT(.get_bandwidth, bladerf2_get_bandwidth),
    FIELD_INIT(.get_bandwidth_range, bladerf2_get_bandwidth_range),
    FIELD_INIT(.get_frequency, bladerf2_get_frequency),
    FIELD_INIT(.set_frequency, bladerf2_set_frequency),
    FIELD_INIT(.set_rfic_register_reserved,
               bladerf2_set_rfic_register_reserved),
    FIELD_INIT(.invalidate_rx_data, bladerf2_invalidate_rx_data),
    FIELD_INIT(.tx_config_change_begin, bladerf2_tx_config_change_begin),
    FIELD_INIT(.tx_device_shutdown_begin,
               bladerf2_tx_device_shutdown_begin),
    FIELD_INIT(.rx_reconfigure_complete, bladerf2_reconfigure_complete_cb),
    FIELD_INIT(.tx_frequency_reconfigure_begin,
               bladerf2_tx_frequency_reconfigure_begin),
    FIELD_INIT(.tx_frequency_reconfigure_complete,
               bladerf2_tx_frequency_reconfigure_complete),
    FIELD_INIT(.tx_wait_for_validity, bladerf2_tx_wait_for_validity),
    FIELD_INIT(.rx_stream_overrun, bladerf2_rx_stream_overrun_cb),
    FIELD_INIT(.rx_sync_data_valid, bladerf2_rx_sync_data_valid_cb),
    FIELD_INIT(.rx_sync_data_admission_reason,
               bladerf2_rx_sync_data_admission_reason),
    FIELD_INIT(.rx_async_stream_overrun, bladerf2_rx_async_stream_overrun),
    FIELD_INIT(.rx_worker_stream_overrun,
               bladerf2_rx_worker_stream_overrun),
    FIELD_INIT(.rx_data_withheld, bladerf2_rx_data_withheld),
    FIELD_INIT(.rx_data_withheld_at, bladerf2_rx_data_withheld_at),
    FIELD_INIT(.rx_async_buffer_valid, bladerf2_rx_async_buffer_valid),
    FIELD_INIT(.tx_async_buffer_valid, bladerf2_tx_async_buffer_valid),
    FIELD_INIT(.tx_async_buffer_valid_now,
               bladerf2_tx_async_buffer_valid_now),
    FIELD_INIT(.tx_async_buffer_timestamp_check,
               bladerf2_tx_async_buffer_timestamp_check),
    FIELD_INIT(.tx_async_buffer_generation,
               bladerf2_tx_async_buffer_generation),
    FIELD_INIT(.tx_async_submit_lease_acquire,
               bladerf2_tx_async_submit_lease_acquire),
    FIELD_INIT(.tx_async_submit_lease_release,
               bladerf2_tx_async_submit_lease_release),
    FIELD_INIT(.wait_tx_async_idle, bladerf2_wait_tx_async_idle),
    FIELD_INIT(.tx_async_buffer_submitted,
               bladerf2_tx_async_buffer_submitted),
    FIELD_INIT(.tx_async_transport_failure,
               bladerf2_tx_async_transport_failure),
    FIELD_INIT(.get_frequency_range, bladerf2_get_frequency_range),
    FIELD_INIT(.select_band, bladerf2_select_band),
    FIELD_INIT(.set_rf_port, bladerf2_set_rf_port),
    FIELD_INIT(.get_rf_port, bladerf2_get_rf_port),
    FIELD_INIT(.get_rf_ports, bladerf2_get_rf_ports),
    FIELD_INIT(.get_quick_tune, bladerf2_get_quick_tune),
    FIELD_INIT(.free_quick_tune, bladerf2_free_quick_tune),
    FIELD_INIT(.reset_quick_tunes, bladerf2_reset_quick_tunes),
    FIELD_INIT(.schedule_retune, bladerf2_schedule_retune),
    FIELD_INIT(.cancel_scheduled_retunes, bladerf2_cancel_scheduled_retunes),
    FIELD_INIT(.get_quick_tune_profile, bladerf2_get_quick_tune_profile),
    FIELD_INIT(.load_quick_tune_profile, bladerf2_load_quick_tune_profile),
    FIELD_INIT(.rx_sweep_active, bladerf2_rx_sweep_active),
    FIELD_INIT(.rx_sweep_begin, bladerf2_rx_sweep_begin),
    FIELD_INIT(.rx_sweep_schedule, bladerf2_rx_sweep_schedule),
    FIELD_INIT(.rx_sweep_completions, bladerf2_rx_sweep_completions),
    FIELD_INIT(.rx_sweep_end, bladerf2_rx_sweep_end),
    FIELD_INIT(.get_correction, bladerf2_get_correction),
    FIELD_INIT(.set_correction, bladerf2_set_correction),
    FIELD_INIT(.trigger_init, bladerf2_trigger_init),
    FIELD_INIT(.trigger_arm, bladerf2_trigger_arm),
    FIELD_INIT(.trigger_fire, bladerf2_trigger_fire),
    FIELD_INIT(.trigger_state, bladerf2_trigger_state),
    FIELD_INIT(.enable_module, bladerf2_enable_module),
    FIELD_INIT(.init_stream, bladerf2_init_stream),
    FIELD_INIT(.stream, bladerf2_stream),
    FIELD_INIT(.submit_stream_buffer, bladerf2_submit_stream_buffer),
    FIELD_INIT(.deinit_stream, bladerf2_deinit_stream),
    FIELD_INIT(.set_stream_timeout, bladerf2_set_stream_timeout),
    FIELD_INIT(.get_stream_timeout, bladerf2_get_stream_timeout),
    FIELD_INIT(.sync_config_validate, bladerf2_sync_config_validate),
    FIELD_INIT(.sync_config, bladerf2_sync_config),
    FIELD_INIT(.sync_tx, bladerf2_sync_tx),
    FIELD_INIT(.sync_rx, bladerf2_sync_rx),
    FIELD_INIT(.sync_rx_discard, bladerf2_sync_rx_discard),
    FIELD_INIT(.get_timestamp, bladerf2_get_timestamp),
    FIELD_INIT(.get_loss_event_count, bladerf2_get_loss_event_count),
    FIELD_INIT(.load_fpga, bladerf2_load_fpga),
    FIELD_INIT(.flash_fpga, bladerf2_flash_fpga),
    FIELD_INIT(.erase_stored_fpga, bladerf2_erase_stored_fpga),
    FIELD_INIT(.flash_firmware, bladerf2_flash_firmware),
    FIELD_INIT(.device_reset, bladerf2_device_reset),
    FIELD_INIT(.set_tuning_mode, bladerf2_set_tuning_mode),
    FIELD_INIT(.get_tuning_mode, bladerf2_get_tuning_mode),
    FIELD_INIT(.get_loopback_modes, bladerf2_get_loopback_modes),
    FIELD_INIT(.set_loopback, bladerf2_set_loopback),
    FIELD_INIT(.get_loopback, bladerf2_get_loopback),
    FIELD_INIT(.get_rx_mux, bladerf2_get_rx_mux),
    FIELD_INIT(.set_rx_mux, bladerf2_set_rx_mux),
    FIELD_INIT(.set_vctcxo_tamer_mode, bladerf2_set_vctcxo_tamer_mode),
    FIELD_INIT(.get_vctcxo_tamer_mode, bladerf2_get_vctcxo_tamer_mode),
    FIELD_INIT(.get_vctcxo_trim, bladerf2_get_vctcxo_trim),
    FIELD_INIT(.trim_dac_read, bladerf2_trim_dac_read),
    FIELD_INIT(.trim_dac_write, bladerf2_trim_dac_write),
    FIELD_INIT(.read_trigger, bladerf2_read_trigger),
    FIELD_INIT(.write_trigger, bladerf2_write_trigger),
    FIELD_INIT(.wishbone_master_read, bladerf2_wishbone_master_read),
    FIELD_INIT(.wishbone_master_write, bladerf2_wishbone_master_write),
    FIELD_INIT(.config_gpio_read, bladerf2_config_gpio_read),
    FIELD_INIT(.config_gpio_write, bladerf2_config_gpio_write),
    FIELD_INIT(.erase_flash, bladerf2_erase_flash),
    FIELD_INIT(.read_flash, bladerf2_read_flash),
    FIELD_INIT(.write_flash, bladerf2_write_flash),
    FIELD_INIT(.expansion_attach, bladerf2_expansion_attach),
    FIELD_INIT(.expansion_get_attached, bladerf2_expansion_get_attached),
    FIELD_INIT(.name, "bladerf2"),
};


/******************************************************************************
 ******************************************************************************
 *                         bladeRF2-specific Functions *
 ******************************************************************************
 ******************************************************************************/

/******************************************************************************/
/* Bias Tee Control */
/******************************************************************************/

int bladerf_get_bias_tee(struct bladerf *dev, bladerf_channel ch, bool *enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    NULL_CHECK(enable);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t reg;
        uint32_t shift;

        shift = BLADERF_CHANNEL_IS_TX(ch) ? RFFE_CONTROL_TX_BIAS_EN
                                          : RFFE_CONTROL_RX_BIAS_EN;

        /* Read RFFE control register */
        CHECK_STATUS_LOCKED(dev->backend->rffe_control_read(dev, &reg));

        /* Check register value */
        *enable = (reg >> shift) & 0x1;
    });

    return 0;
}

int bladerf_set_bias_tee(struct bladerf *dev, bladerf_channel ch, bool enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (!bladerf2_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }

    bool owns_reservation = false;
    int status = 0;

    if (!BLADERF_CHANNEL_IS_TX(ch)) {
        status = bladerf2_rx_data_invalidate(
            dev, ch, BLADERF_RF_INVALIDATE_RF_PORT);
        if (status != 0) {
            return status;
        }
        owns_reservation = true;
    }

    WITH_MUTEX(&dev->lock, {
        uint32_t reg;
        uint32_t shift;

        if (!BLADERF_CHANNEL_IS_TX(ch) &&
            bladerf2_rx_retune_blocks_rf_config(dev->board_data)) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else if (BLADERF_CHANNEL_IS_TX(ch)) {
            status = bladerf2_tx_rf_config_change_begin(
                dev, dev->board_data);
        }

        shift = BLADERF_CHANNEL_IS_TX(ch) ? RFFE_CONTROL_TX_BIAS_EN
                                          : RFFE_CONTROL_RX_BIAS_EN;

        if (status == 0) {
            status = dev->backend->rffe_control_read(dev, &reg);
        }
        if (status == 0) {
            /* Clear register value */
            reg &= ~(1 << shift);

            /* Set register value */
            if (enable) {
                reg |= (1 << shift);
            }

            /* Write register value */
            log_debug("%s: rffe_control_write %08x\n", __FUNCTION__, reg);
            status = dev->backend->rffe_control_write(dev, reg);
        }
    });

    if (owns_reservation) {
        bladerf2_rx_reconfigure_complete(dev, ch);
    }
    return status;
}


/******************************************************************************/
/* Low level RFIC Accessors */
/******************************************************************************/

int bladerf_get_rfic_register(struct bladerf *dev,
                              uint16_t address,
                              uint8_t *val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);
    if (address != AD936X_ADDR(address)) {
        return BLADERF_ERR_INVAL;
    }

    WITH_MUTEX(&dev->lock, {
        uint64_t data;

        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }

        address |= (AD936X_READ | AD936X_CNT(1));

        CHECK_AD936X_LOCKED(dev->backend->ad9361_spi_read(dev, address, &data));

        *val = (data >> 56) & 0xff;
    });

    return 0;
}

int bladerf_get_rffe_control(struct bladerf *dev, uint32_t *value)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(value);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(dev->backend->rffe_control_read(dev, value));
    });

    return 0;
}

int bladerf_get_nios_ram_usage(struct bladerf *dev,
                               struct bladerf_nios_ram_usage *usage)
{
    uint32_t v[4];
    unsigned int attempt;
    uint8_t field;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(usage);

    MUTEX_LOCK(&dev->lock);
    for (attempt = 0; attempt < 4; ++attempt) {
        for (field = 0; field < 4; ++field) {
            status = nios_ram_usage_read(dev, field, &v[field]);
            if (status != 0) {
                goto out;
            }
        }
        if (bladerf2_nios_ram_usage_consistent(v)) {
            usage->untouched = v[NIOS_PKT_8x32_NIOS_RAM_UNTOUCHED];
            usage->heap = v[NIOS_PKT_8x32_NIOS_RAM_HEAP];
            usage->stack = v[NIOS_PKT_8x32_NIOS_RAM_STACK];
            usage->region = v[NIOS_PKT_8x32_NIOS_RAM_REGION];
            goto out;
        }
    }
    status = BLADERF_ERR_WOULD_BLOCK;
out:
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_get_fpga_image_path(struct bladerf *dev, char *path, size_t len)
{
    struct bladerf2_board_data *board_data;
    char *found = NULL;
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(path);

    board_data = dev->board_data;
    status = bladerf2_find_fpga_image(board_data->fpga_size, &found);
    if (status != 0) {
        return status;
    }
    if (found == NULL) {
        return BLADERF_ERR_NO_FILE;
    }
    if (strlen(found) >= len) {
        free(found);
        return BLADERF_ERR_INVAL;
    }
    strcpy(path, found);
    free(found);
    return 0;
}

int bladerf_get_nios_i2c_diag(struct bladerf *dev,
                              struct bladerf_nios_i2c_diag *diag)
{
    uint32_t v[NIOS_PKT_8x32_I2C_DIAG_RECOVERY + 1];
    uint8_t field;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(diag);

    MUTEX_LOCK(&dev->lock);
    for (field = 0; field <= NIOS_PKT_8x32_I2C_DIAG_RECOVERY; ++field) {
        status = nios_i2c_diag_read(dev, field, &v[field]);
        if (status != 0) {
            break;
        }
    }
    MUTEX_UNLOCK(&dev->lock);
    if (status == 0) {
        diag->regs = v[NIOS_PKT_8x32_I2C_DIAG_REGS];
        diag->core = v[NIOS_PKT_8x32_I2C_DIAG_CORE];
        diag->failure = v[NIOS_PKT_8x32_I2C_DIAG_FAILURE];
        diag->failures = v[NIOS_PKT_8x32_I2C_DIAG_FAILURES];
        diag->recovery = v[NIOS_PKT_8x32_I2C_DIAG_RECOVERY];
    }
    return status;
}


int bladerf_get_rx_fpga_iqcor_mask(struct bladerf *dev, uint8_t *mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(mask);
    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint8_t result = 0;
        bladerf2_axi_io_set_dev(dev);
        for (uint8_t ch = 0; ch < 4; ++ch) {
            uint32_t value = 0;
            int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                       AXI_ADC_REG_CHAN_CNTRL(ch), &value);
            if (ret < 0) {
                bladerf2_axi_io_set_dev(NULL);
                MUTEX_UNLOCK(__lock);
                return errno_ad9361_to_bladerf(ret);
            }
            if (value & AXI_ADC_IQCOR_ENB) {
                result |= (uint8_t)(1u << ch);
            }
        }
        bladerf2_axi_io_set_dev(NULL);
        *mask = result;
    });
    return 0;
}

int bladerf_get_rx_fpga_adc_chan_regs(struct bladerf *dev, uint8_t ch,
                                      uint32_t regs[4])
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(regs);
    if (ch > 3) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;

    const uint32_t addr0 = AXI_ADC_REG_CHAN_CNTRL(ch);
    const uint32_t addr1 = AXI_ADC_REG_CHAN_CNTRL_1(ch);
    const uint32_t addr2 = AXI_ADC_REG_CHAN_CNTRL_2(ch);
    const uint32_t addr3 = AXI_ADC_REG_CHAN_CNTRL_3(ch);
    const uint32_t addr[4] = { addr0, addr1, addr2, addr3 };
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        bladerf2_axi_io_set_dev(dev);
        for (int i = 0; i < 4; ++i) {
            int32_t ret = axi_adc_read(board_data->phy->rx_adc, addr[i], &regs[i]);
            if (ret < 0) {
                bladerf2_axi_io_set_dev(NULL);
                MUTEX_UNLOCK(__lock);
                return errno_ad9361_to_bladerf(ret);
            }
        }
        bladerf2_axi_io_set_dev(NULL);
    });
    return 0;
}

int bladerf_set_rx_fpga_iqcor_mask(struct bladerf *dev, uint8_t mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (mask & 0xf0) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            bladerf2_axi_io_set_dev(dev);
            for (uint8_t ch = 0; ch < 4; ++ch) {
                uint32_t value = 0;
                int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                           AXI_ADC_REG_CHAN_CNTRL(ch), &value);
                if (ret == 0) {
                    if (mask & (1u << ch)) {
                        value |= AXI_ADC_IQCOR_ENB;
                    } else {
                        value &= ~AXI_ADC_IQCOR_ENB;
                    }
                    ret = axi_adc_write(board_data->phy->rx_adc,
                                        AXI_ADC_REG_CHAN_CNTRL(ch), value);
                }
                if (ret < 0) {
                    status = errno_ad9361_to_bladerf(ret);
                    break;
                }
            }
            bladerf2_axi_io_set_dev(NULL);
        }
    });
    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_rx_fpga_dcfilt_mask(struct bladerf *dev, uint8_t *mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(mask);
    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint8_t result = 0;
        bladerf2_axi_io_set_dev(dev);
        for (uint8_t ch = 0; ch < 4; ++ch) {
            uint32_t value = 0;
            int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                       AXI_ADC_REG_CHAN_CNTRL(ch), &value);
            if (ret < 0) {
                bladerf2_axi_io_set_dev(NULL);
                MUTEX_UNLOCK(__lock);
                return errno_ad9361_to_bladerf(ret);
            }
            if (value & AXI_ADC_DCFILT_ENB) {
                result |= (uint8_t)(1u << ch);
            }
        }
        bladerf2_axi_io_set_dev(NULL);
        *mask = result;
    });
    return 0;
}

int bladerf_set_rx_fpga_dcfilt_mask(struct bladerf *dev, uint8_t mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (mask & 0xf0) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            bladerf2_axi_io_set_dev(dev);
            for (uint8_t ch = 0; ch < 4; ++ch) {
                uint32_t value = 0;
                int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                           AXI_ADC_REG_CHAN_CNTRL(ch), &value);
                if (ret == 0) {
                    if (mask & (1u << ch)) {
                        value |= AXI_ADC_DCFILT_ENB;
                    } else {
                        value &= ~AXI_ADC_DCFILT_ENB;
                    }
                    ret = axi_adc_write(board_data->phy->rx_adc,
                                        AXI_ADC_REG_CHAN_CNTRL(ch), value);
                }
                if (ret < 0) {
                    status = errno_ad9361_to_bladerf(ret);
                    break;
                }
            }
            bladerf2_axi_io_set_dev(NULL);
        }
    });
    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_rx_fpga_adc_channel_control(struct bladerf *dev,
                                             uint32_t values[4])
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(values);
    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        bladerf2_axi_io_set_dev(dev);
        for (uint8_t ch = 0; ch < 4; ++ch) {
            int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                       AXI_ADC_REG_CHAN_CNTRL(ch),
                                       &values[ch]);
            if (ret < 0) {
                bladerf2_axi_io_set_dev(NULL);
                MUTEX_UNLOCK(__lock);
                return errno_ad9361_to_bladerf(ret);
            }
        }
        bladerf2_axi_io_set_dev(NULL);
    });
    return 0;
}

int bladerf_set_rx_fpga_adc_enable_mask(struct bladerf *dev, uint8_t mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (mask & 0xf0) {
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL ||
            board_data->phy->rx_adc == NULL) {
            MUTEX_UNLOCK(__lock);
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            bladerf2_axi_io_set_dev(dev);
            for (uint8_t ch = 0; ch < 4; ++ch) {
                uint32_t value = 0;
                int32_t ret = axi_adc_read(board_data->phy->rx_adc,
                                           AXI_ADC_REG_CHAN_CNTRL(ch), &value);
                if (ret == 0) {
                    if (mask & (1u << ch)) {
                        value |= AXI_ADC_ENABLE;
                    } else {
                        value &= ~AXI_ADC_ENABLE;
                    }
                    ret = axi_adc_write(board_data->phy->rx_adc,
                                        AXI_ADC_REG_CHAN_CNTRL(ch), value);
                }
                if (ret < 0) {
                    status = errno_ad9361_to_bladerf(ret);
                    break;
                }
            }
            bladerf2_axi_io_set_dev(NULL);
        }
    });
    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

/* Bits 31:28 of the dwell status word are the analyzer version marker
 * (bladerf_core.vhd, dwell_status_word(31 downto 28) <= "0001"). Hosted
 * gateware shares the same FPGA version number as sweep but does not
 * implement this block, and those bits read back 0 there -- so the FPGA
 * version alone cannot tell the two apart. A silent zero would look like
 * a valid "nothing frozen, nothing triggered" reading and would not be
 * one, so every dwell entry point checks this first. */
#define DWELL_STATUS_VERSION_SHIFT 28
#define DWELL_STATUS_VERSION_MASK  0xfu

int bladerf_set_dwell_sync(struct bladerf *dev, bool value)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t reg;

        CHECK_STATUS_LOCKED(dev->backend->rffe_control_read(dev, &reg));

        reg &= ~(1u << RFFE_CONTROL_SYNC_IN);
        if (value) {
            reg |= (1u << RFFE_CONTROL_SYNC_IN);
        }

        log_debug("%s: rffe_control_write %08x\n", __FUNCTION__, reg);
        CHECK_STATUS_LOCKED(dev->backend->rffe_control_write(dev, reg));
    });

    return 0;
}

static int dwell_analyzer_present(struct bladerf *dev)
{
    uint32_t status;
    int rv = nios_dwell_status_read(dev, &status);

    if (rv != 0) {
        return rv;
    }

    if (((status >> DWELL_STATUS_VERSION_SHIFT) & DWELL_STATUS_VERSION_MASK) == 0) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    return 0;
}

int bladerf_get_dwell_status(struct bladerf *dev, uint32_t *value)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(value);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(dwell_analyzer_present(dev));
        CHECK_STATUS_LOCKED(nios_dwell_status_read(dev, value));
    });

    return 0;
}

int bladerf_set_dwell_cfg(struct bladerf *dev, uint64_t threshold,
                          uint8_t settle_sel)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (settle_sel > 3) {
        return BLADERF_ERR_INVAL;
    }

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(dwell_analyzer_present(dev));
        CHECK_STATUS_LOCKED(
            nios_dwell_cfg_write(dev, threshold, settle_sel));
    });

    return 0;
}

/******************************************************************************
 *  RX spatial FIR (doc/development/rx-spatial-mimo-fir-design.md 2.5, 3, 4) *
 ******************************************************************************/

/* Bounds the epoch prepare/fence and the wait for EPOCH_VALID of one
 * commit transaction (two calls, each with this budget). */
#define BLADERF2_SFIR_TRANSACTION_TIMEOUT_MS 2000u
/* Fenced identity waits for the level to reach the fabric before COMPLETE. */
#define BLADERF2_SFIR_FORCE_WAIT_NS   (100ULL * 1000ULL * 1000ULL)
#define BLADERF2_SFIR_FORCE_POLL_US   200u

struct bladerf2_sfir_apply_ctx {
    struct bladerf2_board_data *board_data;
    bool identity_level; /* true: force identity; false: commit */
    uint8_t tag;
    bool bank_identity;
};

static uint64_t bladerf2_sfir_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

int bladerf2_rx_sfir_force_identity(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rx_sfir_supported &&
            board_data->rx_sfir_may_be_active) {
            status = nios_rx_sfir_identity(dev);
            if (status == 0) {
                board_data->rx_sfir_may_be_active = false;
                board_data->rx_sfir_host_generation++;
                board_data->rx_sfir_epoch_id = 0;
                board_data->rx_sfir_transaction_id = 0;
            } else {
                log_error("%s: identity write failed: %s\n", __FUNCTION__,
                          bladerf_strerror(status));
            }
        }
    });

    return status;
}

/* Runs inside the RX epoch fence (bladerf2_rx_epoch_reconfigure) or, with
 * no epoch contract, directly under dev->lock. NIOS has already waited for
 * the commit echo; the status word must then show the tag. A forced
 * identity is a level without NIOS acknowledgement, so wait here for the
 * fabric to report it before COMPLETE can be issued. */
static int bladerf2_rx_sfir_apply(struct bladerf *dev, void *context)
{
    struct bladerf2_sfir_apply_ctx *ctx = context;
    uint32_t word = 0;
    int status;

    if (ctx->identity_level) {
        const uint64_t deadline_ns =
            bladerf2_sfir_now_ns() + BLADERF2_SFIR_FORCE_WAIT_NS;

        status = nios_rx_sfir_identity(dev);
        while (status == 0) {
            status = nios_rx_sfir_status_read(dev, &word);
            if (status == 0 &&
                bladerf2_sfir_status_decode(word).force_identity &&
                bladerf2_sfir_status_decode(word).bypass) {
                return 0;
            }
            if (status == 0 && bladerf2_sfir_now_ns() > deadline_ns) {
                status = BLADERF_ERR_TIMEOUT;
            }
            if (status == 0) {
                usleep(BLADERF2_SFIR_FORCE_POLL_US);
            }
        }
        return status;
    }

    status = nios_rx_sfir_commit(dev, ctx->tag);
    if (status == 0) {
        status = nios_rx_sfir_status_read(dev, &word);
    }
    if (status == 0) {
        status = bladerf2_sfir_commit_verify(word, ctx->tag,
                                             ctx->bank_identity);
        if (status != 0) {
            log_error("%s: commit tag 0x%02x not confirmed, status 0x%08x\n",
                      __FUNCTION__, ctx->tag, word);
        }
    }
    return status;
}

/* Common tail of set/reset: run the apply step fenced (epoch contract) or
 * directly, then publish the result. On failure the transition machinery
 * has already aborted the epoch; force identity as the fail-closed state. */
static int bladerf2_rx_sfir_run(struct bladerf *dev,
                                struct bladerf2_sfir_apply_ctx *ctx)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    bool contract_enabled;
    uint8_t epoch_id = 0;
    uint32_t transaction_id = 0;
    int status;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    contract_enabled = board_data->rf_transition_epoch_contract_enabled;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    if (contract_enabled) {
        const struct bladerf2_rx_epoch_apply apply = {
            .fn = bladerf2_rx_sfir_apply,
            .ctx = ctx,
            .event_flags = BLADERF_RF_EVENT_F_SPATIAL_FIR,
        };
        status = bladerf2_rx_epoch_reconfigure(
            dev, &apply, BLADERF2_SFIR_TRANSACTION_TIMEOUT_MS, &epoch_id,
            &transaction_id);
    } else {
        WITH_MUTEX(&dev->lock, {
            status = bladerf2_rx_sfir_apply(dev, ctx);
        });
    }

    WITH_MUTEX(&dev->lock, {
        if (status == 0) {
            board_data->rx_sfir_epoch_id = epoch_id;
            board_data->rx_sfir_transaction_id = transaction_id;
            if (ctx->identity_level || ctx->bank_identity) {
                board_data->rx_sfir_may_be_active = false;
            }
            if (!ctx->identity_level) {
                board_data->rx_sfir_tag = ctx->tag;
            }
        } else {
            /* Unknown fabric state: keep the hooks armed. */
            board_data->rx_sfir_may_be_active = true;
        }
    });

    if (status != 0) {
        int identity_status = bladerf2_rx_sfir_force_identity(dev);
        log_error("%s: %s failed: %s (identity %s)\n", __FUNCTION__,
                  ctx->identity_level ? "identity" : "commit",
                  bladerf_strerror(status),
                  identity_status == 0 ? "forced" : "write failed");
    }
    return status;
}

/* Open-time probe, after the RX epoch probe. Fabric state survives a host
 * close/reopen (only SYS_RST resets it), so a new handle forces identity
 * rather than inherit an earlier handle's W. */
static int bladerf2_rx_sfir_probe(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t word = 0;
    bool supported = false;
    int status = nios_rx_sfir_status_read(dev, &word);

    if (status == 0) {
        supported = bladerf2_sfir_status_supported(word);
    } else if (status != BLADERF_ERR_UNSUPPORTED) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        board_data->rx_sfir_supported = supported;
        board_data->rx_sfir_may_be_active = supported;
        board_data->rx_sfir_host_generation = 0;
        board_data->rx_sfir_tag = 0;
        board_data->rx_sfir_epoch_id = 0;
        board_data->rx_sfir_transaction_id = 0;
    });
    log_debug("%s: RX spatial FIR %s (status 0x%08x)\n", __FUNCTION__,
              supported ? "present" : "absent", word);

    return supported ? bladerf2_rx_sfir_force_identity(dev) : 0;
}

static void bladerf2_rx_sfir_fill_status(
    struct bladerf2_board_data *board_data, uint32_t word,
    struct bladerf_rx_spatial_fir_status *st)
{
    const struct bladerf2_sfir_status_fields f =
        bladerf2_sfir_status_decode(word);

    st->host_generation = board_data->rx_sfir_host_generation;
    st->fpga_tag = f.tag;
    st->bypass_active = f.bypass;
    st->identity = f.identity;
    st->both_lanes = f.both_lanes;
    st->sat_rx1 = f.sat_rx1;
    st->sat_rx2 = f.sat_rx2;
    st->rx_epoch_id = board_data->rx_sfir_epoch_id;
    st->rx_transaction_id = board_data->rx_sfir_transaction_id;
}

/* bladerf2_sfir_fence_ready() under the locks that own its inputs. Caller
 * holds dev->lock; the contract flag is read under rx_async_epoch_lock. */
static int bladerf2_rx_sfir_fence_ready_locked(struct bladerf *dev,
                                               bool contract_enabled)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = bladerf2_sfir_fence_ready(contract_enabled,
                                           board_data->rf_link_dir_on[0]);
    if (status != 0) {
        log_error("%s: RX is disabled; an epoch-fenced spatial FIR change "
                  "needs RX samples\n", __FUNCTION__);
    }
    return status;
}

static bool bladerf2_rx_sfir_contract_enabled(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    bool enabled;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    enabled = board_data->rf_transition_epoch_contract_enabled;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return enabled;
}

int bladerf_set_rx_spatial_fir(struct bladerf *dev,
                               const int16_t coef[2][2][5][2])
{
    uint32_t words[BLADERF2_SFIR_NUM_COEF];
    struct bladerf2_sfir_apply_ctx ctx = {0};
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(coef);

    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf2_sfir_pack_bank(coef, words);
    ctx.board_data = board_data;
    ctx.identity_level = false;
    ctx.bank_identity = bladerf2_sfir_bank_is_identity(words);
    const bool contract_enabled = bladerf2_rx_sfir_contract_enabled(dev);

    WITH_MUTEX(&dev->lock, {
        if (!board_data->rx_sfir_supported) {
            status = BLADERF_ERR_UNSUPPORTED;
        }
        if (status == 0) {
            status = bladerf2_rx_sfir_fence_ready_locked(dev,
                                                         contract_enabled);
        }
        /* W is estimated for one gain state; AGC changes gain without the
         * host, so a W under AGC is wrong by construction. */
        for (int c = 0; status == 0 && c < 2; c++) {
            bladerf_gain_mode mode = BLADERF_GAIN_DEFAULT;
            status = dev->board->get_gain_mode(dev, BLADERF_CHANNEL_RX(c),
                                               &mode);
            if (status == 0 && mode != BLADERF_GAIN_MGC) {
                status = BLADERF_ERR_UNSUPPORTED;
            }
        }
        if (status == 0) {
            board_data->rx_sfir_host_generation++;
            ctx.tag = bladerf2_sfir_tag_for_generation(
                board_data->rx_sfir_host_generation);
            board_data->rx_sfir_may_be_active = true;
            /* Shadow bank only: no effect on samples until the commit. */
            for (unsigned int m = 0;
                 status == 0 && m < BLADERF2_SFIR_NUM_COEF; m++) {
                status = nios_rx_sfir_write(dev, (uint8_t)m, words[m]);
            }
        }
    });
    if (status == BLADERF_ERR_UNSUPPORTED || status == BLADERF_ERR_NOT_INIT) {
        return status;
    }
    if (status != 0) {
        (void)bladerf2_rx_sfir_force_identity(dev);
        return status;
    }

    return bladerf2_rx_sfir_run(dev, &ctx);
}

int bladerf_reset_rx_spatial_fir(struct bladerf *dev)
{
    struct bladerf2_sfir_apply_ctx ctx = {0};
    bool supported;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;
    const bool contract_enabled = bladerf2_rx_sfir_contract_enabled(dev);
    WITH_MUTEX(&dev->lock, {
        supported = board_data->rx_sfir_supported;
        if (supported) {
            status = bladerf2_rx_sfir_fence_ready_locked(dev,
                                                         contract_enabled);
        }
        if (supported && status == 0) {
            board_data->rx_sfir_host_generation++;
            board_data->rx_sfir_may_be_active = true;
        }
    });
    if (!supported) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (status != 0) {
        return status;
    }

    ctx.board_data = board_data;
    ctx.identity_level = true;
    return bladerf2_rx_sfir_run(dev, &ctx);
}

int bladerf_get_rx_spatial_fir_status(struct bladerf *dev,
                                      struct bladerf_rx_spatial_fir_status *st)
{
    uint32_t word = 0;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(st);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (!board_data->rx_sfir_supported) {
            status = BLADERF_ERR_UNSUPPORTED;
        } else {
            status = nios_rx_sfir_status_read(dev, &word);
        }
        if (status == 0 && !bladerf2_sfir_status_supported(word)) {
            status = BLADERF_ERR_UNSUPPORTED;
        }
        if (status == 0) {
            bladerf2_rx_sfir_fill_status(board_data, word, st);
        }
    });

    return status;
}

int bladerf_get_rx_spatial_fir(struct bladerf *dev,
                               int16_t coef[2][2][5][2],
                               struct bladerf_rx_spatial_fir_status *st)
{
    uint32_t words[BLADERF2_SFIR_NUM_COEF];
    uint32_t word = 0;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (!board_data->rx_sfir_supported) {
            status = BLADERF_ERR_UNSUPPORTED;
        } else {
            status = nios_rx_sfir_status_read(dev, &word);
        }
        if (status == 0 && !bladerf2_sfir_status_supported(word)) {
            status = BLADERF_ERR_UNSUPPORTED;
        }
        if (status == 0 && coef != NULL) {
            const struct bladerf2_sfir_status_fields f =
                bladerf2_sfir_status_decode(word);
            if (f.identity) {
                bladerf2_sfir_identity_bank(words);
            } else if (f.tag != board_data->rx_sfir_tag) {
                /* The NIOS mirror describes the last commit of this
                 * handle only while the fabric still runs its tag. */
                status = BLADERF_ERR_UNEXPECTED;
            } else {
                for (unsigned int m = 0;
                     status == 0 && m < BLADERF2_SFIR_NUM_COEF; m++) {
                    status = nios_rx_sfir_mirror_read(dev, (uint8_t)m,
                                                      &words[m]);
                }
            }
            if (status == 0) {
                bladerf2_sfir_unpack_bank(words, coef);
            }
        }
        if (status == 0 && st != NULL) {
            bladerf2_rx_sfir_fill_status(board_data, word, st);
        }
    });

    return status;
}

int bladerf_get_dwell_summary(struct bladerf *dev,
                              struct bladerf_dwell_summary *summary)
{
    uint32_t words[BLADERF_DWELL_WORD_COUNT];
    uint32_t gen;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(summary);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(dwell_analyzer_present(dev));
        CHECK_STATUS_LOCKED(nios_dwell_summary_read(dev, words, &gen));
    });

    summary->energy_sum = ((uint64_t)words[BLADERF_DWELL_WORD_ENERGY_HI] << 32)
                         | (uint64_t)words[BLADERF_DWELL_WORD_ENERGY_LO];
    summary->peak = words[BLADERF_DWELL_WORD_PEAK];
    summary->clip_count = words[BLADERF_DWELL_WORD_CLIP_COUNT];
    summary->sample_count = words[BLADERF_DWELL_WORD_SAMPLE_COUNT];
    summary->first_timestamp =
        ((uint64_t)words[BLADERF_DWELL_WORD_TS_HI] << 32)
        | (uint64_t)words[BLADERF_DWELL_WORD_TS_LO];
    summary->mean_power = words[BLADERF_DWELL_WORD_MEAN_POWER];
    summary->noise_floor = ((uint64_t)words[BLADERF_DWELL_WORD_FLOOR_HI] << 32)
                          | (uint64_t)words[BLADERF_DWELL_WORD_FLOOR_LO];
    summary->peak_window =
        ((uint64_t)words[BLADERF_DWELL_WORD_PEAKWIN_HI] << 32)
        | (uint64_t)words[BLADERF_DWELL_WORD_PEAKWIN_LO];
    summary->first_window = words[BLADERF_DWELL_WORD_FIRST_WINDOW];
    summary->verdict = words[BLADERF_DWELL_WORD_VERDICT];
    summary->generation = gen;

    return 0;
}

/* Raw AD9361 or ADF400x writes can change TX frequency or clock state, so they
 * must not bypass the TX certificate/gate used by frequency setters.
 * Caller holds dev->lock to serialize this fence with all other RFIC changes. */
static int bladerf2_tx_rf_config_change_begin(
    struct bladerf *dev, struct bladerf2_board_data *board_data)
{
    const bool tx_active = board_data->rf_link_dir_on[1];
    const bool queue_may_exist =
        board_data->tx_retune2_failure_watch_active;
    const bool recovery_was_blocked = board_data->tx_recovery_blocked;
    uint8_t pending_count;
    uint8_t rx_pending_count;
    bool gate_abort_pending;
    bool rx_outcome_unknown;
    int status = 0;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    gate_abort_pending = board_data->tx_gate_abort_pending;
    pending_count = board_data->tx_retune2_pending_count;
    rx_pending_count = board_data->rx_retune2_pending_count;
    rx_outcome_unknown = board_data->rx_retune2_outcome_unknown;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    if (bladerf2_tx_rf_config_change_blocked(
            board_data->rfic_lifecycle_active,
            board_data->rf_transition_pending,
            board_data->tx_frequency_reconfigure_active,
            board_data->tx_rf_config_operation_active,
            recovery_was_blocked, gate_abort_pending, rx_pending_count,
            rx_outcome_unknown)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    board_data->tx_channel_state_generation++;
    board_data->tx_rfic_state_valid_reported = false;
    board_data->tx_retune_recovery_pending = true;
    /* A new configuration fence is recoverable through the normal TX retune
     * protocol once the gate is confirmed muted. Preserve any hard block
     * already raised by an earlier independent fault. */
    board_data->tx_recovery_blocked = recovery_was_blocked;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->tx_stream_faulted_async = true;
    board_data->tx_async_admission_generation++;
    board_data->tx_async_link_certified = false;
    board_data->tx_retune2_completion_faulted = true;
    board_data->tx_retune2_applied_waiting_rf_valid = false;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    bladerf2_tx_stream_event(
        dev, BLADERF_RF_EVT_TX_CONFIGURATION_INVALID, 0, 0, 0);

    if (queue_may_exist) {
        if (dev->backend->retune2 == NULL) {
            status = BLADERF_ERR_UNSUPPORTED;
        } else {
            status = dev->backend->retune2(
                dev, BLADERF_CHANNEL_TX(0),
                NIOS_PKT_RETUNE2_CLEAR_QUEUE, 0, 0, 0, 0, 0);
        }
        if (status == 0 && pending_count != 0) {
            unsigned int i;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->tx_retune2_pending_count = 0;
            for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                board_data->tx_retune2_pending[i].valid = false;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            bladerf2_tx_retune_event(
                dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                0, 0, 0, BLADERF_ERR_WOULD_BLOCK);
        }
    }

    if (tx_active || queue_may_exist || pending_count != 0) {
        const int abort_status = bladerf2_tx_gate_abort_fail_closed(
            dev, board_data, 0);
        if (status == 0) {
            status = abort_status;
        }
    }

    if (status != 0) {
        board_data->tx_recovery_blocked = true;
    }

    if (status != 0 && !board_data->tx_status_unavailable_reported) {
        board_data->tx_status_unavailable_reported = true;
        bladerf2_tx_stream_event(
            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0, 0, status);
    }

    return status;
}

/* The PLL and reference-clock setters perform several control transactions
 * with dev->lock released between them. Keep a handle-level reservation over
 * the whole operation so a direct/scheduled TX tune cannot start midway. */
static int bladerf2_tx_rf_config_operation_begin(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0;

    WITH_MUTEX(&dev->lock, {
        if (board_data->tx_frequency_reconfigure_active ||
            board_data->tx_rf_config_operation_active) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            status = bladerf2_tx_rf_config_change_begin(dev, board_data);
            if (status == 0) {
                board_data->tx_rf_config_operation_active = true;
            }
        }
    });

    return status;
}

static void bladerf2_tx_rf_config_operation_complete(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        board_data->tx_rf_config_operation_active = false;
    });
}

static int bladerf2_set_rfic_register_reserved(struct bladerf *dev,
                                               uint16_t address,
                                               uint8_t val)
{
#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
    uint16_t reg_address = address;
#endif

    address |= (AD936X_WRITE | AD936X_CNT(1));

#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
    /* Test-only fault for public/configuration register writes. The
     * transition fault hook covers SPI writes made by RX retunes; this one
     * verifies legacy multi-register configuration fails closed too. */
    const char *fault_address =
        getenv("BLADERF_TEST_SPI_FAIL_RFIC_REGISTER");
    if (fault_address != NULL && fault_address[0] != '\0') {
        char *end = NULL;
        unsigned long parsed = strtoul(fault_address, &end, 0);
        if (end != fault_address && *end == '\0' && parsed ==
            (unsigned long)reg_address) {
            return BLADERF_ERR_IO;
        }
    }
#endif

    int status = dev->backend->ad9361_spi_write(
        dev, address, (((uint64_t)val) << 56));
    /* This backend already returns libbladeRF statuses; only no-OS ADI
     * errors should pass through errno_ad9361_to_bladerf(). */
    return status;
}

int bladerf_set_rfic_register(struct bladerf *dev,
                              uint16_t address,
                              uint8_t val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (address != AD936X_ADDR(address)) {
        return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        status = bladerf2_tx_rf_config_change_begin(dev, board_data);
        if (status == 0) {
            /* Raw writes to the AD9361 fastlock programming interface can
             * alter the hardware profile bank without updating no-OS's
             * cached profile image. Retune verification must then read that
             * profile from hardware instead of certifying the stale cache. */
            if (address >= REG_RX_FAST_LOCK_PROGRAM_ADDR &&
                address <= REG_RX_FAST_LOCK_PROGRAM_CTRL) {
                ad9361_fastlock_invalidate_cache(board_data->phy, false);
            } else if (address >= REG_TX_FAST_LOCK_PROGRAM_ADDR &&
                       address <= REG_TX_FAST_LOCK_PROGRAM_CTRL) {
                ad9361_fastlock_invalidate_cache(board_data->phy, true);
            }
            bool gain_only_register =
                bladerf2_rfic_register_is_gain_only(address);
            /* The generic raw-register API can modify RFPLL/clock-divider
             * state without updating ADI's cached clock tree. Preserve that
             * fail-closed behavior except for the two documented RX manual
             * gain registers, which do not touch the clock model. */
            if (!gain_only_register) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->rfic_frequency_model_known = false;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
            board_data->rfic_reset_on_close = true;
            /* Raw register writes can target FIR configuration/enable
             * registers; the cached enum is no longer authoritative even
             * when the SPI operation reports an error after taking effect. */
            if (!gain_only_register) {
                board_data->rxfir_known = false;
                board_data->txfir_known = false;
            }
            if (board_data->phy != NULL &&
                (address == AD936X_REG_CALIBRATION_CONFIG_1 ||
                 address == AD936X_REG_DC_OFFSET_CONFIG2)) {
                /* Raw tracking-register writes bypass no-OS's cached
                 * enable state. Require the supported tracking API to
                 * reapply the complete register set before reporting it. */
                board_data->phy->tracking_config_valid = false;
            }
            status = bladerf2_set_rfic_register_reserved(dev, address, val);
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    if (status < 0) {
        log_error("%s: AD9361 register write failed: %s\n", __FUNCTION__,
                  bladerf_strerror(status));
    } else if (status == 0 && (address == 0x109 || address == 0x10c)) {
        /* A raw manual-gain index bypasses the band-dependent gain table
         * (no-OS selects a different table per band, and get_gain adds the
         * per-frequency offset), so the same index is a different gain at
         * different frequencies. Compare the resulting API gain with the
         * last gain requested through bladerf_set_gain() and say so, instead
         * of leaving the lanes silently different. */
        const bladerf_channel ch = BLADERF_CHANNEL_RX(address == 0x109 ? 0 : 1);
        struct bladerf2_board_data *bd = dev->board_data;
        bool known;
        bool rx_on;
        int wanted;
        int actual = 0;

        MUTEX_LOCK(&bd->rx_async_epoch_lock);
        known  = bd->rx_gain_api_known[ch >> 1];
        rx_on  = bd->rf_link_dir_on[0];
        wanted = bd->rx_gain_api_db[ch >> 1];
        MUTEX_UNLOCK(&bd->rx_async_epoch_lock);

        /* The applied-gain readback is only meaningful while the RX path is
         * running; otherwise the lane sits outside the RX state and reads a
         * default. Skip the comparison then and stop trusting the old
         * request. */
        if (!rx_on) {
            MUTEX_LOCK(&bd->rx_async_epoch_lock);
            bd->rx_gain_api_known[ch >> 1] = false;
            MUTEX_UNLOCK(&bd->rx_async_epoch_lock);
        } else if (dev->board->get_gain(dev, ch, &actual) == 0) {
            if (known && actual != wanted) {
                log_warning("%s: raw write 0x%03x=0x%02x set RX%u gain to %d dB "
                            "but the last bladerf_set_gain() request was %d dB; "
                            "the raw index bypasses the band-dependent gain "
                            "table\n",
                            __FUNCTION__, address, val, (unsigned)(ch >> 1) + 1,
                            actual, wanted);
            } else if (!known) {
                log_warning("%s: raw write 0x%03x=0x%02x set RX%u gain to %d dB "
                            "without a bladerf_set_gain() request; the index "
                            "is band-dependent\n",
                            __FUNCTION__, address, val, (unsigned)(ch >> 1) + 1,
                            actual);
            }
            MUTEX_LOCK(&bd->rx_async_epoch_lock);
            bd->rx_gain_api_known[ch >> 1] = true;
            bd->rx_gain_api_db[ch >> 1]    = actual;
            MUTEX_UNLOCK(&bd->rx_async_epoch_lock);
        }
    }

    return status;
}

/* ADI's tracking-control helper rewrites REG_CALIBRATION_CONFIG_1 and
 * unconditionally enables phase/gain correction application. Keep the
 * explicit correction-bypass mode coherent across tracking-mask changes:
 * no QEC lane means all QEC words are neutralized and their application is
 * disabled; with a QEC lane selected, retain only that lane's adaptive words
 * so a per-lane QEC experiment cannot inherit the other lane's prior state.
 */
static int bladerf2_apply_rx_correction_bypass_tracking_mask(
    struct bladerf2_board_data *board_data, uint8_t qec_mask)
{
    static const uint16_t qec_regs[2][4] = {
        { AD936X_REG_RX1_INPUT_A_PHASE_CORR,
          AD936X_REG_RX1_INPUT_A_GAIN_CORR,
          AD936X_REG_RX1_INPUT_BC_PHASE_CORR,
          AD936X_REG_RX1_INPUT_BC_GAIN_CORR },
        { AD936X_REG_RX2_INPUT_A_PHASE_CORR,
          AD936X_REG_RX2_INPUT_A_GAIN_CORR,
          AD936X_REG_RX2_INPUT_BC_PHASE_CORR,
          AD936X_REG_RX2_INPUT_BC_GAIN_CORR }
    };
    struct ad9361_rf_phy *phy = board_data->phy;
    int status = 0;
    size_t lane, reg;

    if (!board_data->rx_corrections_bypass_saved) {
        return 0;
    }
    if (phy == NULL) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    for (lane = 0; lane < 2 && status == 0; lane++) {
        if ((qec_mask & (1u << lane)) != 0) {
            continue;
        }
        for (reg = 0; reg < ARRAY_SIZE(qec_regs[lane]); reg++) {
            int adi_status = ad9361_spi_write(phy->spi,
                                              qec_regs[lane][reg], 0);
            if (adi_status < 0) {
                status = errno_ad9361_to_bladerf(adi_status);
                break;
            }
        }
    }

    if (status == 0 && qec_mask == 0) {
        int cfg = ad9361_spi_read(phy->spi, AD936X_REG_CALIBRATION_CONFIG_1);
        if (cfg < 0) {
            status = errno_ad9361_to_bladerf(cfg);
        } else {
            int adi_status = ad9361_spi_write(
                phy->spi, AD936X_REG_CALIBRATION_CONFIG_1,
                (uint8_t)cfg & (uint8_t)~0xc0);
            if (adi_status < 0) {
                status = errno_ad9361_to_bladerf(adi_status);
            }
        }
    }

    return status;
}

int bladerf_set_rx_qec_tracking(struct bladerf *dev,
                                bladerf_channel channel, bool enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (channel != BLADERF_CHANNEL_RX(0) &&
        channel != BLADERF_CHANNEL_RX(1)) {
        return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        status = bladerf2_tx_rf_config_change_begin(dev, board_data);
        if (status == 0) {
            uint8_t mask = 0;
            int adi_status = ad9361_get_rx_quad_track_mask(
                board_data->phy, &mask);
            if (adi_status == 0) {
                uint8_t bit = channel == BLADERF_CHANNEL_RX(0) ? 0x01 : 0x02;
                mask = enable ? (uint8_t)(mask | bit) :
                                (uint8_t)(mask & (uint8_t)~bit);
                adi_status = ad9361_set_rx_quad_track_mask(
                    board_data->phy, mask);
            }
            status = adi_status < 0 ?
                     errno_ad9361_to_bladerf(adi_status) : 0;
            if (status == 0) {
                status = bladerf2_apply_rx_correction_bypass_tracking_mask(
                    board_data, mask);
            }
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    if (status < 0) {
        log_error("%s: RX QEC tracking update failed: %s\n", __FUNCTION__,
                  bladerf_strerror(status));
    }
    return status;
}

int bladerf_set_rx_tracking_config(struct bladerf *dev, bool bbdc_enable,
                                   bool rfdc_enable, uint8_t qec_mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (qec_mask & ~0x03) {
        return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        status = bladerf2_tx_rf_config_change_begin(dev, board_data);
        if (status == 0) {
            int adi_status = ad9361_set_rx_tracking_config(
                board_data->phy, bbdc_enable, rfdc_enable, qec_mask);
            status = adi_status < 0 ?
                     errno_ad9361_to_bladerf(adi_status) : 0;
            if (status == 0) {
                status = bladerf2_apply_rx_correction_bypass_tracking_mask(
                    board_data, qec_mask);
            }
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    if (status < 0) {
        log_error("%s: RX tracking configuration failed: %s\n", __FUNCTION__,
                  bladerf_strerror(status));
    } else if (!bbdc_enable) {
        log_warning("RX BB-DC tracking is disabled. RX IQ may retain a "
                    "lane-dependent DC component; raw RMS/level measurements "
                    "and DC-sensitive acquisition may be misleading.\n");
    }
    return status;
}

int bladerf_set_bist_tone(struct bladerf *dev,
                          bladerf_bist_tone_mode mode,
                          uint32_t frequency_hz, uint32_t level_db,
                          uint8_t channel_mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (mode < BLADERF_BIST_TONE_DISABLE ||
        mode > BLADERF_BIST_TONE_RX || channel_mask & ~0x0f) {
        return BLADERF_ERR_INVAL;
    }

    enum ad9361_bist_mode adi_mode;
    switch (mode) {
        case BLADERF_BIST_TONE_DISABLE:
            adi_mode = BIST_DISABLE;
            break;
        case BLADERF_BIST_TONE_TX:
            adi_mode = BIST_INJ_TX;
            break;
        case BLADERF_BIST_TONE_RX:
            adi_mode = BIST_INJ_RX;
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        status = bladerf2_tx_rf_config_change_begin(dev, board_data);
        if (status == 0) {
            int adi_status = ad9361_bist_tone(
                board_data->phy, adi_mode, frequency_hz, level_db,
                channel_mask);
            status = adi_status < 0 ?
                     errno_ad9361_to_bladerf(adi_status) : 0;
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_rx_qec_tracking(struct bladerf *dev,
                                bladerf_channel channel, bool *enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(enable);
    if (channel != BLADERF_CHANNEL_RX(0) &&
        channel != BLADERF_CHANNEL_RX(1)) {
        return BLADERF_ERR_INVAL;
    }

    int status = 0;
    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint8_t mask = 0;
        int adi_status = ad9361_get_rx_quad_track_mask(board_data->phy,
                                                       &mask);
        if (adi_status < 0) {
            status = errno_ad9361_to_bladerf(adi_status);
        } else {
            uint8_t bit = channel == BLADERF_CHANNEL_RX(0) ? 0x01 : 0x02;
            *enable = (mask & bit) != 0;
        }
    });
    return status;
}

int bladerf_get_rx_tracking_config(struct bladerf *dev, bool *bbdc_enable,
                                   bool *rfdc_enable, uint8_t *qec_mask)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(bbdc_enable);
    NULL_CHECK(rfdc_enable);
    NULL_CHECK(qec_mask);

    int status = 0;
    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint8_t bbdc = 0;
        uint8_t rfdc = 0;
        uint8_t mask = 0;
        int adi_status = ad9361_get_rx_tracking_config(
            board_data->phy, &bbdc, &rfdc, &mask);
        if (adi_status < 0) {
            status = errno_ad9361_to_bladerf(adi_status);
        } else {
            *bbdc_enable = bbdc != 0;
            *rfdc_enable = rfdc != 0;
            *qec_mask = mask;
        }
    });
    return status;
}

int bladerf_get_rx_bbdc_tracking_words(struct bladerf *dev,
                                       bladerf_channel channel,
                                       uint16_t *i_word,
                                       uint16_t *q_word)
{
    const uint8_t channel_select = 0x80;
    const uint8_t update_words = 0x40;
    uint8_t original = 0;
    uint8_t control = 0;
    uint8_t i_msb = 0, i_lsb = 0, q_msb = 0, q_lsb = 0;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(i_word);
    NULL_CHECK(q_word);
    if (channel != BLADERF_CHANNEL_RX(0) &&
        channel != BLADERF_CHANNEL_RX(1)) {
        return BLADERF_ERR_INVAL;
    }

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active || board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }

        int adi_status = ad9361_spi_read(
            board_data->phy->spi, REG_BB_DC_OFFSET_FAST_SETTLE_SHIFT);
        if (adi_status < 0) {
            status = errno_ad9361_to_bladerf(adi_status);
        } else {
            original = (uint8_t)adi_status;
            control = original & (uint8_t)~(channel_select | update_words);
            if (channel == BLADERF_CHANNEL_RX(0)) {
                control |= channel_select;
            }

            /* D6 must transition high to latch the selected channel's
             * current tracking words into 0x1A2..0x1A5. */
            adi_status = ad9361_spi_write(
                board_data->phy->spi, REG_BB_DC_OFFSET_FAST_SETTLE_SHIFT,
                control);
            if (adi_status >= 0) {
                adi_status = ad9361_spi_write(
                    board_data->phy->spi,
                    REG_BB_DC_OFFSET_FAST_SETTLE_SHIFT,
                    control | update_words);
            }
            if (adi_status < 0) {
                status = errno_ad9361_to_bladerf(adi_status);
            }
            if (status == 0) {
                adi_status = ad9361_spi_read(
                    board_data->phy->spi, REG_BB_TRACK_CORR_WORD_I_MSB);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    i_msb = (uint8_t)adi_status;
                }
            }
            if (status == 0) {
                adi_status = ad9361_spi_read(
                    board_data->phy->spi, REG_BB_TRACK_CORR_WORD_I_LSB);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    i_lsb = (uint8_t)adi_status;
                }
            }
            if (status == 0) {
                adi_status = ad9361_spi_read(
                    board_data->phy->spi, REG_BB_TRACK_CORR_WORD_Q_MSB);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    q_msb = (uint8_t)adi_status;
                }
            }
            if (status == 0) {
                adi_status = ad9361_spi_read(
                    board_data->phy->spi, REG_BB_TRACK_CORR_WORD_Q_LSB);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    q_lsb = (uint8_t)adi_status;
                }
            }

            /* Restore the readback mux/latch control even if a word read
             * failed; these controls are not part of the RX data epoch. */
            adi_status = ad9361_spi_write(
                board_data->phy->spi, REG_BB_DC_OFFSET_FAST_SETTLE_SHIFT,
                original);
            if (adi_status < 0 && status == 0) {
                status = errno_ad9361_to_bladerf(adi_status);
            }
        }
    });

    if (status == 0) {
        *i_word = ((uint16_t)(i_msb & 0x7f) << 8) | i_lsb;
        *q_word = ((uint16_t)(q_msb & 0x7f) << 8) | q_lsb;
    }
    return status;
}

int bladerf_set_rx_corrections_bypass(struct bladerf *dev, bool bypass)
{
    static const uint16_t correction_regs[] = {
        REG_CALIBRATION_CONFIG_1,
        AD936X_REG_RX1_INPUT_A_PHASE_CORR,
        AD936X_REG_RX1_INPUT_A_GAIN_CORR,
        AD936X_REG_RX2_INPUT_A_PHASE_CORR,
        AD936X_REG_RX2_INPUT_A_GAIN_CORR,
        AD936X_REG_RX1_INPUT_A_Q_OFFSET,
        AD936X_REG_RX1_INPUT_A_OFFSETS,
        AD936X_REG_INPUT_A_OFFSETS_1,
        AD936X_REG_RX2_INPUT_A_OFFSETS,
        AD936X_REG_RX2_INPUT_A_I_OFFSET,
        AD936X_REG_RX1_INPUT_BC_PHASE_CORR,
        AD936X_REG_RX1_INPUT_BC_GAIN_CORR,
        AD936X_REG_RX2_INPUT_BC_PHASE_CORR,
        AD936X_REG_RX2_INPUT_BC_GAIN_CORR,
        AD936X_REG_RX1_INPUT_BC_Q_OFFSET,
        AD936X_REG_RX1_INPUT_BC_OFFSETS,
        AD936X_REG_INPUT_BC_OFFSETS_1,
        AD936X_REG_RX2_INPUT_BC_OFFSETS,
        AD936X_REG_RX2_INPUT_BC_I_OFFSET,
        REG_RX1_BB_DC_WORD_I_MSB, REG_RX1_BB_DC_WORD_I_LSB,
        REG_RX1_BB_DC_WORD_Q_MSB, REG_RX1_BB_DC_WORD_Q_LSB,
        REG_RX2_BB_DC_WORD_I_MSB, REG_RX2_BB_DC_WORD_I_LSB,
        REG_RX2_BB_DC_WORD_Q_MSB, REG_RX2_BB_DC_WORD_Q_LSB,
        REG_BB_TRACK_CORR_WORD_I_MSB, REG_BB_TRACK_CORR_WORD_I_LSB,
        REG_BB_TRACK_CORR_WORD_Q_MSB, REG_BB_TRACK_CORR_WORD_Q_LSB,
    };
    struct bladerf2_board_data *board_data;
    struct ad9361_rf_phy *phy;
    uint8_t saved[ARRAY_SIZE(correction_regs)];
    bool bbdc = false, rfdc = false;
    uint8_t saved_bbdc = 0, saved_rfdc = 0;
    uint8_t qec_mask = 0;
    uint8_t saved_force = 0;
    uint32_t rx_input = AD936X_A_BALANCED;
    bool low_band = false;
    size_t i;
    bool changes_started = false;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    board_data = dev->board_data;
    if (bladerf2_rx_retune_blocks_rf_config(board_data)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_RFIC_REG);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        phy = board_data->phy;
        if (board_data->rfic_lifecycle_active || phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        status = bladerf2_tx_rf_config_change_begin(dev, board_data);
        if (status != 0) {
            MUTEX_UNLOCK(__lock);
            return status;
        }

        if (bypass && board_data->rx_corrections_bypass_saved) {
            status = 0;
        } else if (!bypass && !board_data->rx_corrections_bypass_saved) {
            status = BLADERF_ERR_INVAL;
        } else if (bypass) {
            for (i = 0; i < ARRAY_SIZE(correction_regs); i++) {
                int value = ad9361_spi_read(phy->spi, correction_regs[i]);
                if (value < 0) {
                    status = errno_ad9361_to_bladerf(value);
                    break;
                }
                saved[i] = (uint8_t)value;
            }
            if (status == 0) {
                int adi_status = ad9361_get_rx_tracking_config(
                    phy, &saved_bbdc, &saved_rfdc, &qec_mask);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    bbdc = saved_bbdc != 0;
                    rfdc = saved_rfdc != 0;
                }
            }
            if (status == 0) {
                int value = ad9361_spi_read(phy->spi, REG_FORCE_BITS);
                if (value < 0) {
                    status = errno_ad9361_to_bladerf(value);
                } else {
                    saved_force = (uint8_t)value;
                    int adi_status = ad9361_get_rx_rf_port_input(
                        phy, &rx_input);
                    if (adi_status < 0) {
                        status = errno_ad9361_to_bladerf(adi_status);
                    } else {
                        low_band = rx_input != AD936X_A_BALANCED;
                    }
                }
            }
            if (status == 0) {
                changes_started = true;
                int adi_status = ad9361_set_rx_tracking_config(
                    phy, false, false, 0);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                /* Disable phase/gain correction application as well as the
                 * three tracking loops. Static BB-DC calibration words are
                 * readback-only and cannot be neutralized through SPI. */
                uint8_t cfg = saved[0] & (uint8_t)~0xc3;
                int adi_status = ad9361_spi_write(
                    phy->spi, REG_CALIBRATION_CONFIG_1, cfg);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    changes_started = true;
                }
            }
            for (i = 1; status == 0 && i < ARRAY_SIZE(correction_regs); i++) {
                uint16_t address = correction_regs[i];
                /* The RF-DC DAC table is only writable while its force bit
                 * is asserted; use the coherent per-channel helper below.
                 * 0x19a..0x1a1 are readback-only BB-DC calibration words. */
                if ((address >= AD936X_REG_RX1_INPUT_A_Q_OFFSET &&
                     address <= AD936X_REG_RX2_INPUT_A_I_OFFSET) ||
                    (address >= AD936X_REG_RX1_INPUT_BC_Q_OFFSET &&
                     address <= AD936X_REG_RX2_INPUT_BC_I_OFFSET) ||
                    (address >= REG_RX1_BB_DC_WORD_I_MSB &&
                     address <= REG_RX2_BB_DC_WORD_Q_LSB)) {
                    continue;
                }
                int adi_status = ad9361_spi_write(
                    phy->spi, address, 0);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                status = bladerf2_set_rx_dcoff_correction(
                    dev, BLADERF_CHANNEL_RX(0), BLADERF_CORR_DCOFF_I,
                    0, low_band);
                if (status == 0) status = bladerf2_set_rx_dcoff_correction(
                    dev, BLADERF_CHANNEL_RX(0), BLADERF_CORR_DCOFF_Q,
                    0, low_band);
                if (status == 0) status = bladerf2_set_rx_dcoff_correction(
                    dev, BLADERF_CHANNEL_RX(1), BLADERF_CORR_DCOFF_I,
                    0, low_band);
                if (status == 0) status = bladerf2_set_rx_dcoff_correction(
                    dev, BLADERF_CHANNEL_RX(1), BLADERF_CORR_DCOFF_Q,
                    0, low_band);
                if (status != 0) {
                    status = status < 0 ? status :
                             errno_ad9361_to_bladerf(status);
                }
            }
            if (status == 0) {
                int adi_status = ad9361_set_rx_correction_application_bypass(
                    phy, true);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                memcpy(board_data->rx_corrections_saved_regs, saved,
                       sizeof(saved));
                board_data->rx_corrections_saved_bbdc = bbdc;
                board_data->rx_corrections_saved_rfdc = rfdc;
                board_data->rx_corrections_saved_qec_mask = qec_mask;
                board_data->rx_corrections_saved_force_bits = saved_force;
                board_data->rx_corrections_bypass_saved = true;
            }
        } else {
            memcpy(saved, board_data->rx_corrections_saved_regs,
                   sizeof(saved));
            /* Release forced RF-DC words, restore the saved packed tables,
             * then put the original force state back. */
            int current_force = ad9361_spi_read(phy->spi, REG_FORCE_BITS);
            if (current_force < 0) {
                status = errno_ad9361_to_bladerf(current_force);
            } else {
                int adi_status = ad9361_spi_write(
                    phy->spi, REG_FORCE_BITS,
                    (uint8_t)current_force & (uint8_t)~0xcc);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            for (i = 0; status == 0 && i < ARRAY_SIZE(correction_regs); i++) {
                uint16_t address = correction_regs[i];
                if ((address >= REG_RX1_BB_DC_WORD_I_MSB &&
                     address <= REG_RX2_BB_DC_WORD_Q_LSB) ||
                    address == REG_CALIBRATION_CONFIG_1) {
                    continue;
                }
                int adi_status = ad9361_spi_write(phy->spi, address, saved[i]);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                int adi_status = ad9361_spi_write(
                    phy->spi, REG_FORCE_BITS,
                    board_data->rx_corrections_saved_force_bits);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                int adi_status = ad9361_spi_write(
                    phy->spi, REG_CALIBRATION_CONFIG_1, saved[0]);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                int adi_status = ad9361_set_rx_correction_application_bypass(
                    phy, false);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                }
            }
            if (status == 0) {
                int adi_status = ad9361_set_rx_tracking_config(
                    phy, board_data->rx_corrections_saved_bbdc,
                    board_data->rx_corrections_saved_rfdc,
                    board_data->rx_corrections_saved_qec_mask);
                if (adi_status < 0) {
                    status = errno_ad9361_to_bladerf(adi_status);
                } else {
                    board_data->rx_corrections_bypass_saved = false;
                }
            }
        }

        if (status < 0 && bypass && changes_started) {
            int rollback_status = 0;
            int force = ad9361_spi_read(phy->spi, REG_FORCE_BITS);
            if (force < 0) {
                rollback_status = force;
            } else {
                int rollback = ad9361_spi_write(
                    phy->spi, REG_FORCE_BITS,
                    (uint8_t)force & (uint8_t)~0xcc);
                if (rollback < 0) rollback_status = rollback;
            }
            for (i = 0; i < ARRAY_SIZE(correction_regs); i++) {
                uint16_t address = correction_regs[i];
                if (address == REG_CALIBRATION_CONFIG_1 ||
                    (address >= REG_RX1_BB_DC_WORD_I_MSB &&
                     address <= REG_RX2_BB_DC_WORD_Q_LSB)) {
                    continue;
                }
                int rollback = ad9361_spi_write(phy->spi, address, saved[i]);
                if (rollback < 0 && rollback_status == 0) {
                    rollback_status = rollback;
                }
            }
            int force_restore = ad9361_spi_write(
                phy->spi, REG_FORCE_BITS, saved_force);
            if (force_restore < 0 && rollback_status == 0) {
                rollback_status = force_restore;
            }
            int cfg_restore = ad9361_spi_write(
                phy->spi, REG_CALIBRATION_CONFIG_1, saved[0]);
            if (cfg_restore < 0 && rollback_status == 0) {
                rollback_status = cfg_restore;
            }
            int bypass_restore = ad9361_set_rx_correction_application_bypass(
                phy, true);
            if (bypass_restore < 0 && rollback_status == 0) {
                rollback_status = bypass_restore;
            }
            int rollback = ad9361_set_rx_tracking_config(
                phy, bbdc, rfdc, qec_mask);
            if (rollback < 0 && rollback_status == 0) {
                rollback_status = rollback;
            }
            if (rollback_status < 0) {
                ad9361_mark_calibration_state_unknown(phy);
                status = errno_ad9361_to_bladerf(rollback_status);
            }
        } else if (status < 0 && !bypass && board_data->rx_corrections_bypass_saved) {
            int rollback_status = ad9361_set_rx_tracking_config(phy, 0, 0, 0);
            int force = ad9361_spi_read(phy->spi, REG_FORCE_BITS);
            if (force >= 0) {
                int force_status = ad9361_spi_write(
                    phy->spi, REG_FORCE_BITS,
                    (uint8_t)force & (uint8_t)~0xcc);
                if (force_status < 0 && rollback_status == 0) {
                    rollback_status = force_status;
                }
            } else if (rollback_status == 0) {
                rollback_status = force;
            }
            for (i = 0; i < ARRAY_SIZE(correction_regs); i++) {
                uint16_t address = correction_regs[i];
                if (address == REG_CALIBRATION_CONFIG_1 ||
                    (address >= REG_RX1_BB_DC_WORD_I_MSB &&
                     address <= REG_RX2_BB_DC_WORD_Q_LSB)) {
                    continue;
                }
                int rollback = ad9361_spi_write(phy->spi, address, 0);
                if (rollback < 0 && rollback_status == 0) {
                    rollback_status = rollback;
                }
            }
            for (unsigned int ch = 0; ch < 2 && rollback_status == 0; ch++) {
                rollback_status = bladerf2_set_rx_dcoff_correction(
                    dev, BLADERF_CHANNEL_RX(ch), BLADERF_CORR_DCOFF_I,
                    0, low_band);
                if (rollback_status == 0) rollback_status =
                    bladerf2_set_rx_dcoff_correction(
                        dev, BLADERF_CHANNEL_RX(ch), BLADERF_CORR_DCOFF_Q,
                        0, low_band);
            }
            if (rollback_status < 0) {
                ad9361_mark_calibration_state_unknown(phy);
                status = errno_ad9361_to_bladerf(rollback_status);
            }
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    if (status == 0 && bypass) {
        log_warning("RX correction bypass is enabled, including BB-DC "
                    "tracking. RX IQ may retain a lane-dependent DC component; "
                    "raw RMS/level measurements and DC-sensitive acquisition "
                    "may be misleading.\n");
    }
    return status;
}

int bladerf_get_rfic_temperature(struct bladerf *dev, float *val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy;
    int32_t temperature;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED ||
            board_data->phy == NULL) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        if (board_data->rfic->command_mode == RFIC_COMMAND_FPGA) {
            log_debug("%s: FPGA command mode not supported\n", __FUNCTION__);
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_UNSUPPORTED;
        }
        phy = board_data->phy;
        temperature = ad9361_get_temp(phy);
    });
    CHECK_AD936X(temperature);
    *val = temperature / 1000.0F;

    return 0;
}

int bladerf_get_rfic_rssi(struct bladerf *dev,
                          bladerf_channel ch,
                          int *pre_rssi,
                          int *sym_rssi)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(pre_rssi);
    NULL_CHECK(sym_rssi);

    if (!bladerf2_rssi_channel_known(ch)) {
        return BLADERF_ERR_INVAL;
    }
    if (!bladerf2_rssi_channel_supported(ch)) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    struct bladerf2_board_data *board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_INITIALIZED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        struct controller_fns const *rfic = board_data->rfic;
        CHECK_STATUS_LOCKED(rfic->get_rssi(dev, ch, pre_rssi, sym_rssi));
    });

    return 0;
}

int bladerf_get_rfic_ctrl_out(struct bladerf *dev, uint8_t *ctrl_out)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(ctrl_out);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t reg;

        /* Read RFFE control register */
        CHECK_STATUS_LOCKED(dev->backend->rffe_control_read(dev, &reg));

        *ctrl_out = (uint8_t)((reg >> RFFE_CONTROL_CTRL_OUT) & 0xFF);
    });

    return 0;
}

int bladerf_get_rfic_rx_fir(struct bladerf *dev, bladerf_rfic_rxfir *rxfir)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(rxfir);

    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_channel const ch               = BLADERF_CHANNEL_RX(0);

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_INITIALIZED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        struct controller_fns const *rfic = board_data->rfic;
        CHECK_STATUS_LOCKED(rfic->get_filter(dev, ch, rxfir, NULL));
    });

    return 0;
}

int bladerf_set_rfic_rx_fir(struct bladerf *dev, bladerf_rfic_rxfir rxfir)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    switch (rxfir) {
        case BLADERF_RFIC_RXFIR_BYPASS:
        case BLADERF_RFIC_RXFIR_CUSTOM:
        case BLADERF_RFIC_RXFIR_DEC1:
        case BLADERF_RFIC_RXFIR_DEC2:
        case BLADERF_RFIC_RXFIR_DEC4:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    struct controller_fns const *rfic      = board_data->rfic;
    struct bladerf_range const sr_range    = bladerf2_sample_rate_range_4x;
    /* AD9361 rate: the board getter doubles it under OVERSAMPLE. */
    bladerf_channel const ch               = BLADERF_CHANNEL_RX(0);
    int status = 0;

    if (rxfir != BLADERF_RFIC_RXFIR_DEC4) {
        bladerf_sample_rate sr;

        WITH_MUTEX(&dev->lock, {
            status = rfic->get_sample_rate(dev, ch, &sr);
        });
        if (status != 0) {
            return status;
        }
        if (is_within_range(&sr_range, sr)) {
            return BLADERF_ERR_INVAL;
        }
    }

    status = bladerf2_rx_data_invalidate(
        dev, ch, BLADERF_RF_INVALIDATE_RX_FIR);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        /* Verify that sample rate is not too low */
        if (rxfir != BLADERF_RFIC_RXFIR_DEC4) {
            bladerf_sample_rate sr;

            status = rfic->get_sample_rate(dev, ch, &sr);
            if (status == 0 && is_within_range(&sr_range, sr)) {
                log_error("%s: sample rate too low for filter (%d < %d)\n",
                          __FUNCTION__, sr, sr_range.min);
                status = BLADERF_ERR_INVAL;
            }
        }

        if (status == 0) {
            /* RX FIR programming can recalculate shared RFIC datapath state;
             * keep an active TX epoch fenced until it is retuned/revalidated. */
            status = bladerf2_tx_rf_config_change_begin(
                dev, board_data);
        }

        if (status == 0) {
            status = rfic->set_filter(dev, ch, rxfir, 0);
        }
    });

    bladerf2_rx_reconfigure_complete(dev, ch);

    return status;
}

int bladerf_get_rfic_tx_fir(struct bladerf *dev, bladerf_rfic_txfir *txfir)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(txfir);

    struct bladerf2_board_data *board_data = dev->board_data;
    bladerf_channel const ch               = BLADERF_CHANNEL_TX(0);

    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_INITIALIZED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        struct controller_fns const *rfic = board_data->rfic;
        CHECK_STATUS_LOCKED(rfic->get_filter(dev, ch, NULL, txfir));
    });

    return 0;
}

int bladerf_set_rfic_tx_fir(struct bladerf *dev, bladerf_rfic_txfir txfir)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    switch (txfir) {
        case BLADERF_RFIC_TXFIR_BYPASS:
        case BLADERF_RFIC_TXFIR_CUSTOM:
        case BLADERF_RFIC_TXFIR_INT1:
        case BLADERF_RFIC_TXFIR_INT2:
        case BLADERF_RFIC_TXFIR_INT4:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    struct controller_fns const *rfic      = board_data->rfic;
    struct bladerf_range const sr_range    = bladerf2_sample_rate_range_4x;
    bladerf_channel const ch               = BLADERF_CHANNEL_TX(0);
    int status = 0;

    if (txfir != BLADERF_RFIC_TXFIR_INT4) {
        bladerf_sample_rate sr;

        WITH_MUTEX(&dev->lock, {
            status = rfic->get_sample_rate(dev, ch, &sr);
        });
        if (status != 0) {
            return status;
        }
        if (is_within_range(&sr_range, sr)) {
            return BLADERF_ERR_INVAL;
        }
    }

    /* ADI documents FIR configuration as potentially data-path changing.
     * TX FIR programming recalculates shared RFIC clock/datapath state, so
     * RX IQ must be revoked before the first register write as well. */
    status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_TX_FIR);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        /* Verify that sample rate is not too low */
        if (txfir != BLADERF_RFIC_TXFIR_INT4) {
            bladerf_sample_rate sr;

            status = rfic->get_sample_rate(dev, ch, &sr);
            if (status == 0 && is_within_range(&sr_range, sr)) {
                log_error("%s: sample rate too low for filter (%d < %d)\n",
                          __FUNCTION__, sr, sr_range.min);
                status = BLADERF_ERR_INVAL;
            }
        }

        if (status == 0) {
            status = bladerf2_tx_rf_config_change_begin(
                dev, board_data);
        }

        if (status == 0) {
            status = rfic->set_filter(dev, ch, 0, txfir);
        }
    });

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}


/******************************************************************************/
/* Low level PLL Accessors */
/******************************************************************************/

/* Internal raw helpers are used only while an enclosing public clock setter
 * owns the RX invalidation reservation. Public setters below always acquire
 * their own reservation and cannot mistake another thread's active setter
 * for a nested call. */
static int bladerf2_set_pll_enable_hw(struct bladerf *dev, bool enable)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0;

    WITH_MUTEX(&dev->lock, {
        uint32_t data;

        if (enable) {
            status = _bladerf2_set_trim_dac_enable(dev, false);
        }
        if (status == 0) {
            status = dev->backend->config_gpio_read(dev, &data);
        }
        if (status == 0) {
            data &= ~(1 << CFG_GPIO_PLL_EN);
            data |= ((enable ? 1 : 0) << CFG_GPIO_PLL_EN);
            status = dev->backend->config_gpio_write(dev, data);
        }
        if (status == 0) {
            board_data->trim_source = enable ? TRIM_SOURCE_PLL : TRIM_SOURCE_NONE;
        }
        if (status == 0 && !enable) {
            status = _bladerf2_set_trim_dac_enable(dev, true);
        }
    });

    return status;
}

static int bladerf2_write_pll_register_hw(struct bladerf *dev,
                                          uint8_t address, uint32_t val)
{
    int status;

    WITH_MUTEX(&dev->lock, {
        address &= 0x03;
        status = dev->backend->adf400x_write(dev, address, val);
    });

    return status;
}

/* These locked status reads are shared by public getters and by the internal
 * clock initialization transaction. Public getters add the lifecycle fence;
 * internal callers already own that transaction and must remain usable while
 * FPGA reload is rebuilding the board. */
static int bladerf2_get_pll_enable_locked(struct bladerf *dev, bool *enabled)
{
    uint32_t data;
    int status = dev->backend->config_gpio_read(dev, &data);

    if (status == 0) {
        *enabled = (data >> CFG_GPIO_PLL_EN) & 0x01;
    }
    return status;
}

static int bladerf2_get_pll_lock_state_locked(struct bladerf *dev,
                                               bool *locked)
{
    uint32_t reg;
    int status = dev->backend->rffe_control_read(dev, &reg);

    if (status == 0) {
        *locked = (reg >> RFFE_CONTROL_ADF_MUXOUT) & 0x1;
    }
    return status;
}

static int bladerf2_get_clock_select_locked(struct bladerf *dev,
                                             bladerf_clock_select *sel)
{
    uint32_t gpio;
    int status = dev->backend->config_gpio_read(dev, &gpio);

    if (status == 0) {
        *sel = (gpio & (1u << CFG_GPIO_CLOCK_SELECT)) == 0
                   ? CLOCK_SELECT_ONBOARD : CLOCK_SELECT_EXTERNAL;
    }
    return status;
}

static int bladerf2_get_pll_enable_internal(struct bladerf *dev,
                                             bool *enabled)
{
    int status;
    WITH_MUTEX(&dev->lock, {
        status = bladerf2_get_pll_enable_locked(dev, enabled);
    });
    return status;
}

static int bladerf2_get_pll_lock_state_internal(struct bladerf *dev,
                                                 bool *locked)
{
    int status;
    WITH_MUTEX(&dev->lock, {
        status = bladerf2_get_pll_lock_state_locked(dev, locked);
    });
    return status;
}

static int bladerf2_get_clock_select_internal(
    struct bladerf *dev, bladerf_clock_select *sel)
{
    int status;
    WITH_MUTEX(&dev->lock, {
        status = bladerf2_get_clock_select_locked(dev, sel);
    });
    return status;
}

static int bladerf_pll_configure_latches(struct bladerf *dev, uint16_t R,
                                         uint16_t N);

static int bladerf_pll_configure(struct bladerf *dev, uint16_t R, uint16_t N)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0;

    WITH_MUTEX(&dev->lock, {
        if (board_data->pll_refclk_write_active) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            board_data->pll_refclk_write_active = true;
        }
    });
    if (status != 0) {
        return status;
    }

    status = bladerf_pll_configure_latches(dev, R, N);

    WITH_MUTEX(&dev->lock, {
        board_data->pll_refclk_write_active = false;
    });
    return status;
}

static int bladerf_pll_configure_latches(struct bladerf *dev, uint16_t R,
                                         uint16_t N)
{
    uint32_t init_array[3];
    bool is_enabled = false;
    uint8_t i;

    if (R < 1 || R > 16383) {
        RETURN_INVAL("R", "outside range [1,16383]");
    }

    if (N < 1 || N > 8191) {
        RETURN_INVAL("N", "outside range [1,8191]");
    }

    /* Get the present state... */
    CHECK_STATUS(bladerf2_get_pll_enable_internal(dev, &is_enabled));

    /* Enable the chip if applicable */
    if (!is_enabled) {
        CHECK_STATUS(bladerf2_set_pll_enable_hw(dev, true));
    }

    /* Register 0: Reference Counter Latch */
    init_array[0] = 0;
    /* R Counter: */
    init_array[0] |= (R & ((1 << 14) - 1)) << 2;
    /* Hardcoded values: */
    /* Anti-backlash: 00 (2.9 ns) */
    /* Lock detect precision: 0 (three cycles) */

    /* Register 1: N Counter Latch */
    init_array[1] = 1;
    /* N Counter: */
    init_array[1] |= (N & ((1 << 13) - 1)) << 8;
    /* Hardcoded values: */
    /* CP Gain: 0 (Setting 1) */

    /* Register 2: Function Latch */
    init_array[2] = 2;
    /* Hardcoded values: */
    /* Counter operation: 0 (Normal) */
    /* Power down control: 00 (Normal) */
    /* Muxout control: 0x1 (digital lock detect) */
    init_array[2] |= (1 & ((1 << 3) - 1)) << 4;
    /* PD Polarity: 1 (positive) */
    init_array[2] |= 1 << 7;
    /* CP three-state: 0 (normal) */
    /* Fastlock Mode: 00 (disabled) */
    /* Timer Counter Control: 0000 (3 PFD cycles) */
    /* Current Setting 1: 111 (5 mA) */
    init_array[2] |= 0x7 << 15;
    /* Current Setting 2: 111 (5 mA) */
    init_array[2] |= 0x7 << 18;

    /* Write the values to the chip */
    for (i = 0; i < ARRAY_SIZE(init_array); ++i) {
        CHECK_STATUS(bladerf2_write_pll_register_hw(dev, i, init_array[i]));
    }

    /* Re-disable the chip if applicable */
    if (!is_enabled) {
        CHECK_STATUS(bladerf2_set_pll_enable_hw(dev, false));
    }

    return 0;
}

static int bladerf_pll_calculate_ratio(bladerf_frequency ref_freq,
                                       bladerf_frequency clock_freq,
                                       uint16_t *R,
                                       uint16_t *N)
{
    NULL_CHECK(R);
    NULL_CHECK(N);

    size_t const Rmax = 16383;
    double const tol  = 0.00001;
    double target;
    uint16_t R_try, N_try;

    struct bladerf_range const clock_frequency_range = {
        FIELD_INIT(.min, 5000000),
        FIELD_INIT(.max, 400000000),
        FIELD_INIT(.step, 1),
        FIELD_INIT(.scale, 1),
    };

    if (!is_within_range(&bladerf2_pll_refclk_range, ref_freq)) {
        return BLADERF_ERR_RANGE;
    }

    if (!is_within_range(&clock_frequency_range, clock_freq)) {
        return BLADERF_ERR_RANGE;
    }

    target = (double)clock_freq / (double)ref_freq;

    for (R_try = 1; R_try < Rmax; ++R_try) {
        double ratio, delta;

        N_try = (uint16_t)(target * R_try + 0.5);

        if (N_try > 8191) {
            continue;
        }

        ratio = (double)N_try / (double)R_try;
        delta = (ratio > target) ? (ratio - target) : (target - ratio);

        if (delta < tol) {
            *R = R_try;
            *N = N_try;

            return 0;
        }
    }

    RETURN_INVAL("requested ratio", "not achievable");
}

static int bladerf2_wait_for_pll_lock(struct bladerf *dev)
{
    const uint64_t timeout_ns = 500000000ULL;
    uint64_t now_ns;
    uint64_t deadline_ns;

    if (bladerf_monotonic_now_ns(&now_ns) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }
    deadline_ns = now_ns + timeout_ns;

    for (;;) {
        bool locked = false;
        CHECK_STATUS(bladerf2_get_pll_lock_state_internal(dev, &locked));
        if (locked) {
            return 0;
        }

        if (bladerf_monotonic_now_ns(&now_ns) != 0) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (now_ns >= deadline_ns) {
            return BLADERF_ERR_TIMEOUT;
        }
        usleep(1000);
    }
}

int bladerf_get_pll_lock_state(struct bladerf *dev, bool *locked)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(locked);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(
            bladerf2_get_pll_lock_state_locked(dev, locked));
    });

    return 0;
}

int bladerf_get_pll_enable(struct bladerf *dev, bool *enabled)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(enabled);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(
            bladerf2_get_pll_enable_locked(dev, enabled));
    });

    return 0;
}

int bladerf_set_pll_enable(struct bladerf *dev, bool enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
    bool wait_for_pll_lock = false;
    if (status != 0) {
        return status;
    }
    status = bladerf2_tx_rf_config_operation_begin(dev);
    if (status == 0) {
        MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
        ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = false;
        MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
        status = bladerf2_set_pll_enable_hw(dev, enable);
        if (status == 0) {
            bladerf_clock_select clock_select;
            status = bladerf2_get_clock_select_internal(dev,
                                                         &clock_select);
            if (status == 0 &&
                (!enable || clock_select == CLOCK_SELECT_EXTERNAL)) {
                MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
                ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
                MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            } else if (status == 0 &&
                       bladerf2_reference_clock_requires_pll_lock(
                           clock_select, enable)) {
                wait_for_pll_lock = true;
            }
        }
        if (status == 0 && wait_for_pll_lock) {
            status = bladerf2_wait_for_pll_lock(dev);
            if (status == 0) {
                MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
                ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
                MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            }
        }
        bladerf2_tx_rf_config_operation_complete(dev);
    }
    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}

int bladerf_get_pll_refclk_range(struct bladerf *dev,
                                 const struct bladerf_range **range)
{
    NULL_CHECK(range);

    *range = &bladerf2_pll_refclk_range;

    return 0;
}

int bladerf_get_pll_refclk(struct bladerf *dev, bladerf_frequency *frequency)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(frequency);

    uint8_t const R_LATCH_REG   = 0;
    size_t const R_LATCH_SHIFT  = 2;
    uint32_t const R_LATCH_MASK = 0x3fff;
    uint8_t const N_LATCH_REG   = 1;
    size_t const N_LATCH_SHIFT  = 8;
    uint32_t const N_LATCH_MASK = 0x1fff;
    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t r_reg = 0;
    uint32_t n_reg = 0;
    uint16_t R, N;
    int status;

    /* R and N must come from one divider configuration: read both under a
     * single dev->lock hold, and refuse while bladerf_pll_configure() is
     * between its unlocked per-latch writes. */
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED ||
            board_data->pll_refclk_write_active) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            status = dev->backend->adf400x_read(dev, R_LATCH_REG, &r_reg);
            if (status == 0) {
                status = dev->backend->adf400x_read(dev, N_LATCH_REG,
                                                    &n_reg);
            }
        }
    });
    if (status != 0) {
        return status;
    }

    // R value (latch 0, bits 2-15), N value (latch 1, bits 8-20)
    R = (r_reg >> R_LATCH_SHIFT) & R_LATCH_MASK;
    N = (n_reg >> N_LATCH_SHIFT) & N_LATCH_MASK;

    if (R == 0 || N == 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    // We assume the system clock frequency is
    // BLADERF_VCTCXO_FREQUENCY. If it isn't, do your
    // own math
    *frequency = R * BLADERF_VCTCXO_FREQUENCY / N;

    return 0;
}

static int bladerf2_set_pll_refclk_internal(
    struct bladerf *dev, bladerf_frequency frequency,
    bool rx_reconfiguration_reserved)
{
    uint16_t R, N;
    int status;
    bool tx_config_reserved = false;

    // We assume the system clock frequency is
    // BLADERF_VCTCXO_FREQUENCY. If it isn't, do your
    // own math
    status = bladerf_pll_calculate_ratio(
        frequency, BLADERF_VCTCXO_FREQUENCY, &R, &N);
    if (status != 0) {
        return status;
    }

    if (!rx_reconfiguration_reserved) {
        status = bladerf2_rx_data_invalidate(
            dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
        if (status != 0) {
            return status;
        }

        status = bladerf2_tx_rf_config_operation_begin(dev);
        if (status != 0) {
            bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
            return status;
        }
        tx_config_reserved = true;
    }

    MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
    ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = false;
    MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);

    status = bladerf_pll_configure(dev, R, N);
    if (status == 0) {
        bladerf_clock_select clock_select;
        status = bladerf2_get_clock_select_internal(dev, &clock_select);
        if (status == 0 && clock_select == CLOCK_SELECT_EXTERNAL) {
            /* CLKIN is the specified 38.4 MHz direct RFIC reference; the
             * ADF400x lock detector only describes the onboard VCTCXO path. */
            MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
            ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
            MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
        } else if (status == 0) {
            bool pll_enabled = false;
            status = bladerf2_get_pll_enable_internal(dev, &pll_enabled);
            if (status == 0 && !pll_enabled) {
                /* With the disciplining PLL disabled, the selected onboard
                 * VCTCXO still supplies the nominal 38.4 MHz reference. */
                MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
                ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
                MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            } else if (status == 0) {
                status = bladerf2_wait_for_pll_lock(dev);
                if (status == 0) {
                    MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                    ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
                    ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
                    MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                }
            }
        }
    }
    if (tx_config_reserved) {
        bladerf2_tx_rf_config_operation_complete(dev);
    }
    if (!rx_reconfiguration_reserved) {
        bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    }

    return status;
}

int bladerf_set_pll_refclk(struct bladerf *dev, bladerf_frequency frequency)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    return bladerf2_set_pll_refclk_internal(dev, frequency, false);
}

int bladerf_get_pll_register(struct bladerf *dev,
                             uint8_t address,
                             uint32_t *val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);
    if (address > 0x03) {
        return BLADERF_ERR_INVAL;
    }

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t data;

        CHECK_STATUS_LOCKED(dev->backend->adf400x_read(dev, address, &data));

        *val = data;
    });

    return 0;
}

int bladerf_set_pll_register(struct bladerf *dev, uint8_t address, uint32_t val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (address > 0x03 || val > 0x00ffffffu) {
        return BLADERF_ERR_INVAL;
    }

    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
    if (status != 0) {
        return status;
    }

    WITH_MUTEX(&dev->lock, {
        status = bladerf2_tx_rf_config_change_begin(
            dev, dev->board_data);
        if (status == 0) {
            /* Arbitrary ADF400x latch writes can change the VCTCXO control
             * ratio. Divider-based AD9361 LO readback is no longer in hertz
             * until the caller re-establishes a known reference frequency. */
            MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = false;
            MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            status = dev->backend->adf400x_write(dev, address, val);
        }
    });
    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}


/******************************************************************************/
/* Low level Power Source Accessors */
/******************************************************************************/

int bladerf_get_power_source(struct bladerf *dev, bladerf_power_sources *src)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(src);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t data;

        CHECK_STATUS_LOCKED(dev->backend->config_gpio_read(dev, &data));

        if ((data >> CFG_GPIO_POWERSOURCE) & 0x01) {
            *src = BLADERF_PS_USB_VBUS;
        } else {
            *src = BLADERF_PS_DC;
        }
    });

    return 0;
}


/******************************************************************************/
/* Low level clock source selection accessors */
/******************************************************************************/

int bladerf_get_clock_select(struct bladerf *dev, bladerf_clock_select *sel)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(sel);

    struct bladerf2_board_data *board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        CHECK_STATUS_LOCKED(
            bladerf2_get_clock_select_locked(dev, sel));
    });

    return 0;
}

int bladerf_set_clock_select(struct bladerf *dev, bladerf_clock_select sel)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    if (!bladerf2_clock_select_valid(sel)) {
        return BLADERF_ERR_INVAL;
    }

    int status = bladerf2_rx_data_invalidate(
        dev, BLADERF_CHANNEL_RX(0), BLADERF_RF_INVALIDATE_CLOCK);
    bool wait_for_pll_lock = false;
    if (status != 0) {
        return status;
    }

    if (bladerf_device_speed(dev) == BLADERF_DEVICE_SPEED_HIGH) {
        log_warning("USB 3.0 recommended for reliable clock select assignment.\n");
    }

    WITH_MUTEX(&dev->lock, {
        uint32_t gpio;

        status = bladerf2_tx_rf_config_change_begin(
            dev, dev->board_data);
        if (status == 0) {
            status = dev->backend->config_gpio_read(dev, &gpio);
        }

        // Set the clock select bit(s) accordingly
        if (status == 0) {
            switch (sel) {
                case CLOCK_SELECT_ONBOARD:
                    gpio &= ~(1 << CFG_GPIO_CLOCK_SELECT);
                    break;
                case CLOCK_SELECT_EXTERNAL:
                    gpio |= (1 << CFG_GPIO_CLOCK_SELECT);
                    break;
                default:
                    break;
            }

            // A failed GPIO write can still be ambiguous at the USB boundary.
            // Invalidate the reference model before issuing it.
            MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = false;
            MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            status = dev->backend->config_gpio_write(dev, gpio);
            if (status == 0) {
                uint32_t gpio_readback;
                status = dev->backend->config_gpio_read(
                    dev, &gpio_readback);
                if (status == 0) {
                    bool selected_external =
                        (gpio_readback &
                         (1u << CFG_GPIO_CLOCK_SELECT)) != 0;
                    bool pll_enabled =
                        (gpio_readback & (1u << CFG_GPIO_PLL_EN)) != 0;
                    if (selected_external !=
                        (sel == CLOCK_SELECT_EXTERNAL)) {
                        status = BLADERF_ERR_UNEXPECTED;
                    } else if (!bladerf2_reference_clock_requires_pll_lock(
                                   sel, pll_enabled)) {
                        /* External CLKIN is specified at 38.4 MHz; with the
                         * onboard source, the free-running VCTCXO remains a
                         * nominal reference when its disciplining PLL is off. */
                        MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                        ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
                        ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
                        MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
                    } else {
                        wait_for_pll_lock = true;
                    }
                }
            }
        }
    });

    /* Poll outside dev->lock: the lock-state accessor acquires that mutex. */
    if (status == 0 && wait_for_pll_lock) {
        status = bladerf2_wait_for_pll_lock(dev);
        if (status == 0) {
            MUTEX_LOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
            ((struct bladerf2_board_data *)dev->board_data)->rfic_reference_clock_known = true;
            ((struct bladerf2_board_data *)dev->board_data)->tx_rf_configuration_invalid_reported = false;
            MUTEX_UNLOCK(&((struct bladerf2_board_data *)dev->board_data)->rx_async_epoch_lock);
        }
    }

    bladerf2_rx_reconfigure_complete(dev, BLADERF_CHANNEL_RX(0));
    return status;
}


/******************************************************************************/
/* Low level clock buffer output accessors */
/******************************************************************************/

int bladerf_get_clock_output(struct bladerf *dev, bool *state)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(state);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t gpio;

        CHECK_STATUS_LOCKED(dev->backend->config_gpio_read(dev, &gpio));

        *state = ((gpio & (1 << CFG_GPIO_CLOCK_OUTPUT)) != 0x0);
    });

    return 0;
}

int bladerf_set_clock_output(struct bladerf *dev, bool enable)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_FPGA_LOADED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        uint32_t gpio;

        CHECK_STATUS_LOCKED(dev->backend->config_gpio_read(dev, &gpio));

        // Set or clear the clock output enable bit
        gpio &= ~(1 << CFG_GPIO_CLOCK_OUTPUT);
        gpio |= ((enable ? 1 : 0) << CFG_GPIO_CLOCK_OUTPUT);

        // Write back the config GPIO
        CHECK_STATUS_LOCKED(dev->backend->config_gpio_write(dev, gpio));
    });

    return 0;
}


/******************************************************************************/
/* Low level INA219 Accessors */
/******************************************************************************/

int bladerf_get_pmic_register(struct bladerf *dev,
                              bladerf_pmic_register reg,
                              void *val)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(val);

    int rv;

    WITH_MUTEX(&dev->lock, {
        switch (reg) {
            case BLADERF_PMIC_CONFIGURATION:
            case BLADERF_PMIC_CALIBRATION:
            default:
                rv = BLADERF_ERR_UNSUPPORTED;
                break;

            case BLADERF_PMIC_VOLTAGE_SHUNT:
                rv = ina219_read_shunt_voltage(dev, (float *)val);
                break;

            case BLADERF_PMIC_VOLTAGE_BUS:
                rv = ina219_read_bus_voltage(dev, (float *)val);
                break;

            case BLADERF_PMIC_POWER:
                rv = ina219_read_power(dev, (float *)val);
                break;

            case BLADERF_PMIC_CURRENT:
                rv = ina219_read_current(dev, (float *)val);
                break;
        }
    });

    return rv;
}


/******************************************************************************/
/* Low level RF Switch Accessors */
/******************************************************************************/

int bladerf_get_rf_switch_config(struct bladerf *dev,
                                 bladerf_rf_switch_config *config)
{
    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(config);

    WITH_MUTEX(&dev->lock, {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (board_data->rfic_lifecycle_active ||
            board_data->state < STATE_INITIALIZED) {
            MUTEX_UNLOCK(__lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        struct ad9361_rf_phy *phy = board_data->phy;
        struct controller_fns const *rfic      = board_data->rfic;
        uint32_t val;
        uint32_t reg;

        /* Get AD9361 status */
        if (RFIC_COMMAND_HOST == rfic->command_mode) {
            CHECK_AD936X_LOCKED(ad9361_get_tx_rf_port_output(phy, &val));
        } else {
            val = 0xFF;
        }

        config->tx1_rfic_port = val;
        config->tx2_rfic_port = val;

        if (RFIC_COMMAND_HOST == rfic->command_mode) {
            CHECK_AD936X_LOCKED(ad9361_get_rx_rf_port_input(phy, &val));
        } else {
            val = 0xFF;
        }

        config->rx1_rfic_port = val;
        config->rx2_rfic_port = val;

        /* Read RFFE control register */
        CHECK_STATUS_LOCKED(dev->backend->rffe_control_read(dev, &reg));

        config->rx1_spdt_port =
            (reg >> RFFE_CONTROL_RX_SPDT_1) & RFFE_CONTROL_SPDT_MASK;
        config->rx2_spdt_port =
            (reg >> RFFE_CONTROL_RX_SPDT_2) & RFFE_CONTROL_SPDT_MASK;
        config->tx1_spdt_port =
            (reg >> RFFE_CONTROL_TX_SPDT_1) & RFFE_CONTROL_SPDT_MASK;
        config->tx2_spdt_port =
            (reg >> RFFE_CONTROL_TX_SPDT_2) & RFFE_CONTROL_SPDT_MASK;
    });

    return 0;
}
