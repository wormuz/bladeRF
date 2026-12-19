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

#include "host_config.h"
#include <stdlib.h>
#include <string.h>
#include "thread.h"
#include <errno.h>
#include <libusb.h>
#if 1 == BLADERF_OS_FREEBSD  
#include <limits.h>
#endif // BLADERF_OS_FREEBSD

#include "log.h"

#include "devinfo.h"
#include "backend/backend.h"
#include "backend/usb/usb.h"
#include "backend/usb/libusb_transfer_policy.h"
#include "streaming/async.h"
#include "helpers/timeout.h"
#include "helpers/wallclock.h"

#include "bladeRF.h"

#include "host_config.h"

#ifndef LIBUSB_HANDLE_EVENTS_TIMEOUT_NSEC
#   define LIBUSB_HANDLE_EVENTS_TIMEOUT_NSEC    (15 * 1000)
#endif

/* No short polling timeout on TX transfers, deliberately.
 *
 * Retiring an in-flight TX transfer cuts it wherever it happens to be, and a
 * cut that is not a multiple of the FX3's 8192-byte buffer leaves the DMA
 * channel holding an unfinished buffer that nothing can complete - the wedge
 * documented and fixed in "libusb: do not cut a TX transfer in the middle of
 * a buffer". A transfer waiting on a scheduled timestamp must be left alone
 * until it finishes; capacity control belongs at submission, not in the
 * transfer timeout. */

struct bladerf_lusb {
    libusb_device           *dev;
    libusb_device_handle    *handle;
    libusb_context          *context;
    bool                     session_lease;
    char                     session_serial[BLADERF_SERIAL_LENGTH];
    uint8_t                  session_bus;
#if 1 == BLADERF_OS_WINDOWS
    HANDLE                  mutex;
#endif // BLADERF_OS_WINDOWS
};

#ifdef USE_PTHREADS
struct lusb_session_lease {
    char serial[BLADERF_SERIAL_LENGTH];
    uint8_t bus;
    struct lusb_session_lease *next;
};

/* Claim before the optional USB reset in lusb_open. This makes duplicate-open
 * rejection happen before reset can disrupt an already active handle. */
static MUTEX lusb_session_lease_lock = PTHREAD_MUTEX_INITIALIZER;
static struct lusb_session_lease *lusb_session_leases;

static int lusb_session_lease_acquire(const struct bladerf_devinfo *ident)
{
    struct lusb_session_lease *lease;
    const char *serial;

    if (ident == NULL || ident->usb_bus == DEVINFO_BUS_ANY) {
        return BLADERF_ERR_NODEV;
    }
    serial = ident->serial;

    MUTEX_LOCK(&lusb_session_lease_lock);
    for (lease = lusb_session_leases; lease != NULL; lease = lease->next) {
        if ((serial[0] != '\0' && strcmp(lease->serial, serial) == 0) ||
            (serial[0] == '\0' && lease->serial[0] == '\0' &&
             lease->bus == ident->usb_bus)) {
            MUTEX_UNLOCK(&lusb_session_lease_lock);
            return BLADERF_ERR_NODEV;
        }
    }

    lease = calloc(1, sizeof(*lease));
    if (lease == NULL) {
        MUTEX_UNLOCK(&lusb_session_lease_lock);
        return BLADERF_ERR_MEM;
    }
    memcpy(lease->serial, serial, sizeof(lease->serial));
    lease->bus = ident->usb_bus;
    lease->next = lusb_session_leases;
    lusb_session_leases = lease;
    MUTEX_UNLOCK(&lusb_session_lease_lock);
    return 0;
}

static void lusb_session_lease_release(const char *serial, uint8_t bus)
{
    struct lusb_session_lease **link;

    MUTEX_LOCK(&lusb_session_lease_lock);
    for (link = &lusb_session_leases; *link != NULL;
         link = &(*link)->next) {
        if ((serial[0] != '\0' && strcmp((*link)->serial, serial) == 0) ||
            (serial[0] == '\0' && (*link)->serial[0] == '\0' &&
             (*link)->bus == bus)) {
            struct lusb_session_lease *lease = *link;
            *link = lease->next;
            free(lease);
            break;
        }
    }
    MUTEX_UNLOCK(&lusb_session_lease_lock);
}
#endif

typedef enum {
    TRANSFER_UNINITIALIZED = 0,
    TRANSFER_AVAIL,
    TRANSFER_IN_FLIGHT,
    TRANSFER_CANCEL_PENDING
} transfer_status;

struct lusb_stream_data {
    size_t num_transfers;               /* Total # of allocated transfers */
    size_t num_avail;                   /* # of currently available transfers */
    size_t cb_active;                   /* TX completion callbacks that have freed a transfer and still intend to reuse it */
    size_t i;                           /* Index to next transfer */
    struct libusb_transfer **transfers; /* Array of transfer metadata */
    transfer_status *transfer_status;   /* Status of each transfer */
    uint64_t *tx_generation;             /* TX admission generation per slot */
    bool *tx_lease_active;               /* Host TX lease until callback retires */

    /* RX zero-copy transport. Each transfer slot owns one usbfs-mmap buffer
     * (libusb_dev_mem_alloc), so the kernel neither allocates, zeroes nor
     * copies_to_user a URB buffer per completion. The ring buffer a slot was
     * submitted for is kept in dest[] and filled by one memcpy in the
     * completion callback. A slot whose dev_mem allocation failed (usbfs
     * budget, unsupported backend) has bounce[i] == NULL and submits the ring
     * buffer directly, exactly as before. */
    unsigned char **bounce;              /* dev_mem buffer per slot, or NULL */
    void **dest;                         /* ring buffer of the in-flight slot, or NULL */
    size_t bounce_len;                   /* bytes of each bounce buffer */
    bool bounce_tried;                   /* dev_mem allocation attempted for this stream */

   /* Warn the first time we get a transfer callback out of order.
    * This shouldn't happen normally, but we've seen it intermittently on
    * libusb 1.0.19 for Windows. Further investigation required...
    */
    bool out_of_order_event;

    /* Full transfers completed on this stream, so a stall can report how far
     * the feed got before it stopped. */
    size_t num_complete;

    /* When an in-flight TX transfer may no longer be given time to finish
     * on its own. Zero until a shutdown starts. */
    uint64_t cancel_deadline_ns;

    /* Report a stalled feed once per stream, not once per transfer. */
    bool timeout_reported;
    /* A terminal RX transfer failure shuts the whole stream down. Other
     * in-flight transfers can then report the same failure during teardown. */
    bool rx_terminal_failure_reported;

#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
    bool rx_status_fault_injected;
    bool rx_event_error_injected;
    bool rx_submit_error_injected;
    bool rx_api_submit_error_injected;
#endif


    /* Completion flag for libusb_handle_events_timeout_completed(). libusb
     * re-checks it under its own event lock, which is what makes the wait
     * safe when RX and TX both handle events on one context. Set wherever
     * the stream reaches STREAM_DONE. */
    int done_flag;
};

/* Finish a stream and wake anyone waiting on libusb events for it.
 *
 * The state and the completion flag have to move together: a waiter inside
 * libusb only re-checks the flag, so setting the state alone leaves it
 * sleeping until its timeout expires.
 */
static inline void mark_stream_done(struct bladerf_stream *stream)
{
    struct lusb_stream_data *stream_data = stream->backend_data;

    stream->state = STREAM_DONE;
    COND_BROADCAST(&stream->can_submit_buffer);
    if (stream_data != NULL) {
        stream_data->done_flag = 1;
    }
}

static inline struct bladerf_lusb * lusb_backend(struct bladerf *dev)
{
    struct bladerf_usb *usb;

    assert(dev && dev->backend_data);
    usb = (struct bladerf_usb *) dev->backend_data;

    assert(usb->driver);
    return (struct bladerf_lusb *) usb->driver;
}

/* Convert libusb error codes to libbladeRF error codes */
static int error_conv(int error)
{
    int ret;

    switch (error) {
        case 0:
            ret = 0;
            break;

        case LIBUSB_ERROR_IO:
            ret = BLADERF_ERR_IO;
            break;

        case LIBUSB_ERROR_INVALID_PARAM:
            ret = BLADERF_ERR_INVAL;
            break;

        case LIBUSB_ERROR_BUSY:
        case LIBUSB_ERROR_NO_DEVICE:
            ret = BLADERF_ERR_NODEV;
            break;

        case LIBUSB_ERROR_TIMEOUT:
            ret = BLADERF_ERR_TIMEOUT;
            break;

        case LIBUSB_ERROR_NO_MEM:
            ret = BLADERF_ERR_MEM;
            break;

        case LIBUSB_ERROR_NOT_SUPPORTED:
            ret = BLADERF_ERR_UNSUPPORTED;
            break;

        case LIBUSB_ERROR_ACCESS:
            ret = BLADERF_ERR_PERMISSION;
            break;

        case LIBUSB_ERROR_OVERFLOW:
        case LIBUSB_ERROR_PIPE:
        case LIBUSB_ERROR_INTERRUPTED:
        case LIBUSB_ERROR_NOT_FOUND:
        default:
            ret = BLADERF_ERR_UNEXPECTED;
    }

    return ret;
}

/* Returns libusb error codes */
static int get_devinfo(libusb_device *dev, struct bladerf_devinfo *info)
{
    int status = 0;
    libusb_device_handle *handle;
    struct libusb_device_descriptor desc;

    /* Populate device info */
    bladerf_init_devinfo(info);
    info->backend  = BLADERF_BACKEND_LIBUSB;
    info->usb_bus  = libusb_get_bus_number(dev);
    info->usb_addr = libusb_get_device_address(dev);

    status = libusb_open(dev, &handle);

    if (status == 0) {
        status = libusb_get_device_descriptor(dev, &desc);
        if (status != 0) {
            memset(info->serial, 0, BLADERF_SERIAL_LENGTH);
        } else {
            status = libusb_get_string_descriptor_ascii(
                handle, desc.iSerialNumber, (unsigned char *)&info->serial,
                BLADERF_SERIAL_LENGTH);

            /* Consider this to be non-fatal, otherwise firmware <= 1.1
             * wouldn't be able to get far enough to upgrade */
            if (status < 0) {
                log_debug("Failed to retrieve serial number\n");
                memset(info->serial, 0, BLADERF_SERIAL_LENGTH);
            }

            status = libusb_get_string_descriptor_ascii(
                handle, desc.iManufacturer,
                (unsigned char *)&info->manufacturer,
                BLADERF_DESCRIPTION_LENGTH);

            if (status < 0) {
                log_debug("Failed to retrieve manufacturer string\n");
                memset(info->manufacturer, 0, BLADERF_DESCRIPTION_LENGTH);
            }

            status = libusb_get_string_descriptor_ascii(
                handle, desc.iProduct, (unsigned char *)&info->product,
                BLADERF_DESCRIPTION_LENGTH);

            if (status < 0) {
                log_debug("Failed to retrieve product string\n");
                memset(info->product, 0, BLADERF_DESCRIPTION_LENGTH);
            }

            log_debug("Bus %03d Device %03d: %s %s, serial %s\n", info->usb_bus,
                      info->usb_addr, info->manufacturer, info->product,
                      info->serial);

            if (status > 0) {
                status = 0;
            }
        }

        libusb_close(handle);
    }

    return status;
}

static bool device_has_vid_pid(libusb_device *dev, uint16_t vid, uint16_t pid)
{
    int status;
    struct libusb_device_descriptor desc;
    bool match = false;

    status = libusb_get_device_descriptor(dev, &desc);
    if (status != 0) {
        log_debug("Couldn't get device descriptor: %s\n",
                  libusb_error_name(status));
    } else {
        match = (desc.idVendor == vid) && (desc.idProduct == pid);
    }

    return match;
}

static bool device_is_fx3_bootloader(libusb_device *dev)
{
    return device_has_vid_pid(dev, USB_CYPRESS_VENDOR_ID, USB_FX3_PRODUCT_ID) ||
           device_has_vid_pid(dev, USB_NUAND_VENDOR_ID, USB_NUAND_BLADERF_BOOT_PRODUCT_ID) ||
           device_has_vid_pid(dev, USB_NUAND_LEGACY_VENDOR_ID, USB_NUAND_BLADERF_LEGACY_BOOT_PRODUCT_ID);
}

static inline bool device_has_bladeRF_ids(libusb_device *dev)
{
    return device_has_vid_pid(dev, USB_NUAND_VENDOR_ID, USB_NUAND_BLADERF_PRODUCT_ID) ||
           device_has_vid_pid(dev, USB_NUAND_VENDOR_ID, USB_NUAND_BLADERF2_PRODUCT_ID) ||
           device_has_vid_pid(dev, USB_NUAND_LEGACY_VENDOR_ID, USB_NUAND_BLADERF_LEGACY_PRODUCT_ID);

}

static bool device_is_bladerf(libusb_device *dev)
{
    struct libusb_config_descriptor *cfg;
    int status;
    bool ret;

    if (!device_has_bladeRF_ids(dev)) {
        return false;
    }

    status = libusb_get_config_descriptor(dev, 0, &cfg);
    if (status != 0) {
        log_debug("Failed to get configuration descriptor: %s\n",
                  libusb_error_name(status));
        return false;
    }

    /* As of firmware v0.4, we expect there to be 4 altsettings on the
     * first interface. */
    if (cfg->interface->num_altsetting != 4) {
        const uint8_t bus = libusb_get_bus_number(dev);
        const uint8_t addr = libusb_get_device_address(dev);

        log_warning("A bladeRF running incompatible firmware appears to be "
                    "present on bus=%u, addr=%u. If this is true, a firmware "
                    "update via the device's bootloader is required.\n\n",
                    bus, addr);

        ret = false;
    } else {
        ret = true;
    }

    libusb_free_config_descriptor(cfg);
    return ret;
}

static bool device_is_probe_target(backend_probe_target probe_target,
                                   libusb_device *dev)
{
    bool is_probe_target = false;

    switch (probe_target) {
        case BACKEND_PROBE_BLADERF:
            is_probe_target = device_is_bladerf(dev);
            if (is_probe_target) {
                log_verbose("Found a bladeRF\n");
            }
            break;

        case BACKEND_PROBE_FX3_BOOTLOADER:
            is_probe_target = device_is_fx3_bootloader(dev);
            if (is_probe_target) {
                log_verbose("Found an FX3 bootloader.\n");
            }
            break;

        default:
            assert(!"Invalid probe target");
    }

    return is_probe_target;
}

static int lusb_probe(backend_probe_target probe_target,
                      struct bladerf_devinfo_list *info_list)
{
    int status, i, n;
    ssize_t count;
    libusb_device **list;
    struct bladerf_devinfo info;
    bool printed_access_warning = false;

    libusb_context *context;

    /* Initialize libusb for device tree walking */
    status = libusb_init(&context);
    if (status) {
        log_error("Could not initialize libusb: %s\n",
                  libusb_error_name(status));
        goto lusb_probe_done;
    }

    count = libusb_get_device_list(context, &list);
    /* Iterate through all the USB devices */
    for (i = 0, n = 0; i < count && status == 0; i++) {
        if (device_is_probe_target(probe_target, list[i])) {
            bool do_add = true;

            /* Open the USB device and get some information */
            status = get_devinfo(list[i], &info);
            if (status) {
                /* We may not be able to open the device if another driver
                 * (e.g., CyUSB3) is associated with it. Therefore, just log to
                 * the debug level and carry on. */
                log_debug("Could not open device: %s\n",
                          libusb_error_name(status));

                if (status == LIBUSB_ERROR_ACCESS) {
                    /* If it's an access error, odds are good this is happening
                     * because we've already got the device open. Pass the info
                     * we have back to the caller. */
                    do_add = true;

                    if (!printed_access_warning) {
                        printed_access_warning = true;
                        log_warning(
                            "Found a bladeRF via VID/PID, but could not open "
                            "it due to insufficient permissions, or because "
                            "the device is already open.\n");
                    }
                } else {
                    do_add = false;
                }

                /* Don't stop probing because one device was "problematic" */
                status = 0;
            }

            if (do_add) {
                info.instance = n++;

                status = bladerf_devinfo_list_add(info_list, &info);
                if (status) {
                    log_error("Could not add device to list: %s\n",
                              bladerf_strerror(status));
                } else {
                    log_verbose("Added instance %d to device list\n",
                                info.instance);
                }
            }
        }
    }

    libusb_free_device_list(list, 1);
    libusb_exit(context);

lusb_probe_done:
    return status;
}

#ifdef HAVE_LIBUSB_GET_VERSION
static inline void get_libusb_version(char *buf, size_t buf_len)
{
    const struct libusb_version *version;
    version = libusb_get_version();

    snprintf(buf, buf_len, "%d.%d.%d.%d%s", version->major, version->minor,
             version->micro, version->nano, version->rc);
}
#else
static void get_libusb_version(char *buf, size_t buf_len)
{
    snprintf(buf, buf_len, "<= 1.0.9");
}
#endif

static int create_device_mutex(const struct bladerf_devinfo *info,
                               struct bladerf_lusb *dev)
{
    int status = 0;

#if 1 == BLADERF_OS_WINDOWS
    const char prefix[] = "Global\\bladeRF-";
    const size_t mutex_name_len = strlen(prefix) + BLADERF_SERIAL_LENGTH;
    char *mutex_name = (char *)calloc(mutex_name_len, 1);
    DWORD last_error;

    if (NULL == mutex_name) {
        return BLADERF_ERR_MEM;
    }

    snprintf(mutex_name, mutex_name_len, "%s%s", prefix, info->serial);
    log_verbose("Mutex name: %s\n", mutex_name);

    SetLastError(0);
    dev->mutex = CreateMutex(NULL, true, mutex_name);
    last_error = GetLastError();
    if (NULL == dev->mutex || last_error != 0) {
        log_debug("Unable to create device mutex: mutex=%p, last_error=%ld\n",
                  dev->mutex, last_error);
        status = BLADERF_ERR_NODEV;
        ReleaseMutex(dev->mutex);
        CloseHandle(dev->mutex);
    }

    free(mutex_name);
#endif // BLADERF_OS_WINDOWS

    return status;
}

static int open_device(const struct bladerf_devinfo *info,
                       libusb_context *context,
                       libusb_device *libusb_dev_in,
                       struct bladerf_lusb **dev_out)
{
    int status;
    struct bladerf_lusb *dev;

    *dev_out = NULL;

    dev = (struct bladerf_lusb *) calloc(1, sizeof(dev[0]));
    if (dev == NULL) {
        log_debug("Failed to allocate handle for instance %d.\n",
                  info->instance);

        /* Report "no device" so we could try again with
         * another matching device */
        return BLADERF_ERR_NODEV;
    }

    dev->context = context;
    dev->dev = libusb_dev_in;

    status = libusb_open(libusb_dev_in, &dev->handle);
    if (status < 0) {
        log_debug("Failed to open device instance %d: %s\n",
                  info->instance, libusb_error_name(status));

        status = error_conv(status);
        goto out;
    }

    status = libusb_claim_interface(dev->handle, 0);
    if (status < 0) {
        log_debug("Failed to claim interface 0 for instance %d: %s\n",
                  info->instance, libusb_error_name(status));

        status = error_conv(status);
        goto out;
    }

    status = create_device_mutex(info, dev);
    if (status < 0) {
        log_debug("Failed to get device mutex for instance %d: %s\n",
                  info->instance, bladerf_strerror(status));

        status = error_conv(status);
        goto out;
    }

out:
    if (status != 0) {
        if (dev->handle != NULL) {
            libusb_close(dev->handle);
        }

        free(dev);
    } else {
        *dev_out = dev;
    }

    return status;
}

static int find_and_open_device(libusb_context *context,
                                const struct bladerf_devinfo *info_in,
                                struct bladerf_lusb **dev_out,
                                struct bladerf_devinfo *info_out,
                                const char *reserved_serial,
                                uint8_t reserved_bus)
{
    int status = BLADERF_ERR_NODEV;
    int i, n;
    ssize_t count;
    struct libusb_device **list;
    struct bladerf_devinfo curr_info;
    bool printed_access_warning = false;

#ifndef USE_PTHREADS
    (void)reserved_serial;
    (void)reserved_bus;
#endif
    *dev_out = NULL;

    count = libusb_get_device_list(context, &list);
    if (count < 0) {
        if (count < INT_MIN) {
            /* Ensure we don't have a situation where we accidentally return 0
             * due to a narrowing conversion */
            return BLADERF_ERR_UNEXPECTED;
        } else {
            return error_conv((int) count);
        }
    }

    for (i = 0, n = 0; (i < count) && (*dev_out == NULL); i++) {
        if (device_is_bladerf(list[i])) {
            log_verbose("Found a bladeRF (idx=%d)\n", i);

            /* Open the USB device and get some information */
            status = get_devinfo(list[i], &curr_info);
            if (status < 0) {

                /* Give the user a helpful hint in case the have forgotten
                 * to update their udev rules */
                if (status == LIBUSB_ERROR_ACCESS && !printed_access_warning) {
                    printed_access_warning = true;
                    log_warning("Found a bladeRF via VID/PID, but could not "
                                "open it due to insufficient permissions.\n");
                } else {
                    log_debug("Could not open bladeRF device: %s\n",
                               libusb_error_name(status) );
                }

                status = BLADERF_ERR_NODEV;
                continue; /* Continue trying the next devices */
            } else {
                curr_info.instance = n++;
            }

            /* Check to see if this matches the info struct */
            if (bladerf_devinfo_matches(&curr_info, info_in)) {
#ifdef USE_PTHREADS
                bool acquired_here = reserved_serial == NULL;
                if (acquired_here) {
                    status = lusb_session_lease_acquire(&curr_info);
                    if (status != 0) {
                        continue;
                    }
                    reserved_serial = curr_info.serial;
                    reserved_bus = curr_info.usb_bus;
                }
#endif
                status = open_device(&curr_info, context, list[i], dev_out);
                if (status < 0) {
#ifdef USE_PTHREADS
                    if (acquired_here) {
                        lusb_session_lease_release(reserved_serial,
                                                   reserved_bus);
                        reserved_serial = NULL;
                    }
#endif
                    status = BLADERF_ERR_NODEV;
                    continue; /* Continue trying the next matching device */
                } else {
                    memcpy(info_out, &curr_info, sizeof(info_out[0]));
#ifdef USE_PTHREADS
                    (*dev_out)->session_lease = true;
                    memcpy((*dev_out)->session_serial, reserved_serial,
                           sizeof((*dev_out)->session_serial));
                    (*dev_out)->session_bus = reserved_bus;
#endif
                }
            } else {
                status = BLADERF_ERR_NODEV;

                log_verbose("Devinfo doesn't match - skipping"
                        "(instance=%d, serial=%d, bus/addr=%d\n",
                        bladerf_instance_matches(&curr_info, info_in),
                        bladerf_serial_matches(&curr_info, info_in),
                        bladerf_bus_addr_matches(&curr_info, info_in));
            }
        }
    }

    if (status == 0) {
        /* Returning 0 indicates this function is providing a device */
        assert(*dev_out != NULL);
    }

    libusb_free_device_list(list, 1);
    return status;
}

#if ENABLE_USB_DEV_RESET_ON_OPEN
static int reset_and_reopen(libusb_context *context,
                            struct bladerf_lusb **dev,
                            struct bladerf_devinfo *info)
{
    int status;
    bool session_lease;
    char session_serial[BLADERF_SERIAL_LENGTH];
    uint8_t session_bus;

    status = libusb_reset_device((*dev)->handle);
    if (status == 0) {
        log_verbose("USB port reset succeeded for bladeRF %s\n", info->serial);
        return 0;
    } else if (status == LIBUSB_ERROR_NO_DEVICE) {
        struct bladerf_devinfo new_info;

        session_lease = (*dev)->session_lease;
        memcpy(session_serial, (*dev)->session_serial,
               sizeof(session_serial));
        session_bus = (*dev)->session_bus;

        /* The reset has caused the device to drop out and re-enumerate.
         *
         * We'll find it again via the info we gathered about it via its
         * serial number, which is now stored in the devinfo
         */
        log_verbose("Re-scan required after port reset for bladeRF %s\n",
                    info->serial);


        libusb_release_interface((*dev)->handle, 0);
        libusb_close((*dev)->handle);
#if 1 == BLADERF_OS_WINDOWS
        ReleaseMutex((*dev)->mutex);
        CloseHandle((*dev)->mutex);
#endif // BLADERF_OS_WINDOWS

        *dev = NULL;

        memcpy(&new_info, info, sizeof(new_info));
        new_info.usb_bus  = DEVINFO_BUS_ANY;
        new_info.usb_addr = DEVINFO_ADDR_ANY;

        status = find_and_open_device(context, &new_info, dev, info,
                                      session_serial, session_bus);
#ifdef USE_PTHREADS
        if (status != 0 && session_lease) {
            lusb_session_lease_release(session_serial, session_bus);
        }
#else
        (void)session_lease;
#endif

    } else {
        status = BLADERF_ERR_IO;
        log_verbose("Port reset failed for bladerf %s: %s\n",
                    info->serial, libusb_error_name(status));
    }

    return status;
}
#endif

static void lusb_close(void *driver);

static int lusb_open(void **driver,
                     struct bladerf_devinfo *info_in,
                     struct bladerf_devinfo *info_out)
{
    int status;
    struct bladerf_lusb *lusb = NULL;
    libusb_context *context;

    /* Initialize libusb for device tree walking */
    status = libusb_init(&context);
    if (status) {
        log_error("Could not initialize libusb: %s\n",
                  libusb_error_name(status));
        return error_conv(status);
    }

    /* We can only print this out when log output is enabled, or else we'll
     * get snagged by -Werror=unused-but-set-variable */
#   ifdef LOGGING_ENABLED
    {
        char buf[64];
        get_libusb_version(buf, sizeof(buf));
        log_verbose("Using libusb version: %s\n", buf);
    }
#   endif

    status = find_and_open_device(context, info_in, &lusb, info_out, NULL,
                                  DEVINFO_BUS_ANY);
    if (status != 0) {
        libusb_exit(context);

        if (status == BLADERF_ERR_NODEV) {
            log_debug("No devices available on the libusb backend.\n");
        } else {
            log_debug("Failed to open bladeRF on libusb backend: %s\n",
                    bladerf_strerror(status));
        }
    } else {
        assert(lusb != NULL);

        /* Cosmin and Marian from Null Team (null.ro) and YateBTS(.com) found
         * that it is possible to recover from "Issue #95: Not enough bandwidth
         * for altsetting" by performing a USB port reset prior to actually
         * trying to use the device.
         */
#       if ENABLE_USB_DEV_RESET_ON_OPEN
        if (status == 0 && bladerf_usb_reset_device_on_open) {
            status = reset_and_reopen(context, &lusb, info_out);
        }
#       endif

        if (status == 0) {
            *driver = (void *) lusb;
        } else {
            if (lusb != NULL) {
                lusb_close(lusb);
            } else {
                libusb_exit(context);
            }
        }
    }

    return status;
}

static int lusb_change_setting(void *driver, uint8_t setting)
{
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    int status = libusb_set_interface_alt_setting(lusb->handle, 0, setting);

    return error_conv(status);
}

static int lusb_clear_halt(void *driver, uint8_t endpoint)
{
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    return error_conv(libusb_clear_halt(lusb->handle, endpoint));
}

static void lusb_close(void *driver)
{
    int status;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    status = libusb_release_interface(lusb->handle, 0);
    if (status < 0) {
        log_error("Failed to release interface: %s\n",
                  libusb_error_name(status));
    }

    libusb_close(lusb->handle);
    libusb_exit(lusb->context);
#ifdef USE_PTHREADS
    if (lusb->session_lease) {
        lusb_session_lease_release(lusb->session_serial, lusb->session_bus);
    }
#endif
#if 1 == BLADERF_OS_WINDOWS
    ReleaseMutex(lusb->mutex);
    CloseHandle(lusb->mutex);
#endif // BLADERF_OS_WINDOWS
    free(lusb);
}

static void lusb_close_bootloader(void *driver)
{
    int status;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    if (lusb != NULL) {
        if (lusb->handle != NULL) {
            status = libusb_release_interface(lusb->handle, 0);
            if (status < 0) {
                log_debug("Failed to release interface: %s\n",
                           libusb_error_name(status));
            }

            libusb_close(lusb->handle);
        }

        if (lusb->context != NULL) {
            libusb_exit(lusb->context);
        }

#if 1 == BLADERF_OS_WINDOWS
        ReleaseMutex(lusb->mutex);
        CloseHandle(lusb->mutex);
#endif // BLADERF_OS_WINDOWS

        free(lusb);
    }
}

static inline bool bus_matches(uint8_t bus, struct libusb_device *d)
{
    return (bus == DEVINFO_BUS_ANY) ||
           (bus == libusb_get_bus_number(d));
}

static inline bool addr_matches(uint8_t addr, struct libusb_device *d)
{
    return (addr == DEVINFO_BUS_ANY) ||
           (addr == libusb_get_device_address(d));
}

static int lusb_open_bootloader(void **driver, uint8_t bus, uint8_t addr)
{
    int status;
    struct libusb_device **dev_list = NULL;
    ssize_t dev_list_size, i;
    struct bladerf_lusb *lusb;

    *driver = NULL;

    lusb = calloc(1, sizeof(lusb[0]));
    if (lusb == NULL) {
        return BLADERF_ERR_MEM;
    }

    status = libusb_init(&lusb->context);
    if (status != 0) {
        log_debug("Failed to initialize libusb context: %s\n",
                  libusb_error_name(status));
        goto error;
    }

    dev_list_size = libusb_get_device_list(lusb->context, &dev_list);
    if (dev_list_size < 0) {
        log_debug("Failed to get device list: %s\n", libusb_error_name(status));
        status = (int) dev_list_size;
        goto error;
    }

    for (i = 0; i < dev_list_size; i++) {
        if (device_is_fx3_bootloader(dev_list[i]) &&
            bus_matches(bus, dev_list[i]) &&
            addr_matches(addr, dev_list[i])) {


            status = libusb_open(dev_list[i], &lusb->handle);
            if (status != 0) {
                log_debug("Failed to open device: %s\n",
                          libusb_error_name(status));
                goto error;
            } else {
                status = libusb_claim_interface(lusb->handle, 0);
                if (status < 0) {
                    log_debug("Failed to claim interface: %s\n",
                              libusb_error_name(status));

                    goto error;
                } else {
                    log_verbose("Opened bootloader at %u:%u\n",
                                libusb_get_bus_number(dev_list[i]),
                                libusb_get_device_address(dev_list[i]));
                    *driver = lusb;
                }
                break;
            }
        }
    }

error:
    if (dev_list != NULL) {
        libusb_free_device_list(dev_list, 1);
    }

    if (status != 0) {
        status = error_conv(status);
        lusb_close_bootloader(lusb);
    } else if (*driver == NULL) {
        status = BLADERF_ERR_NODEV;
        lusb_close_bootloader(lusb);
    }

    return status;
}

static int lusb_get_vid_pid(void *driver, uint16_t *vid,
                            uint16_t *pid)
{
    struct bladerf_lusb *lusb = (struct bladerf_lusb *)driver;
    struct libusb_device_descriptor desc;
    int status;

    status = libusb_get_device_descriptor(lusb->dev, &desc);
    if (status != 0) {
        log_debug("Couldn't get device descriptor: %s\n",
                  libusb_error_name(status));
         return BLADERF_ERR_IO;
    }

    *vid = desc.idVendor;
    *pid = desc.idProduct;

    return 0;
}

static int lusb_get_handle(void *driver, void **handle)
{
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;
    *handle = lusb->handle;

    return 0;
}
static int lusb_get_speed(void *driver,
                          bladerf_dev_speed *device_speed)
{
    int speed;
    int status = 0;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    speed = libusb_get_device_speed(lusb->dev);
    if (speed == LIBUSB_SPEED_SUPER) {
        *device_speed = BLADERF_DEVICE_SPEED_SUPER;
    } else if (speed == LIBUSB_SPEED_HIGH) {
        *device_speed = BLADERF_DEVICE_SPEED_HIGH;
    } else {
        *device_speed = BLADERF_DEVICE_SPEED_UNKNOWN;

        if (speed == LIBUSB_SPEED_FULL) {
            log_warning("Full speed connection is not suppored.\n");
            status = BLADERF_ERR_UNSUPPORTED;
        } else if (speed == LIBUSB_SPEED_LOW) {
            log_warning("Low speed connection is not supported.\n");
            status = BLADERF_ERR_UNSUPPORTED;
        } else {
            log_debug("Unknown/unexpected device speed (%d)\n", speed);
            status = BLADERF_ERR_UNEXPECTED;
        }
    }

    return status;
}

static inline uint8_t bm_request_type(usb_target target_type,
                                      usb_request req_type,
                                      usb_direction direction)
{
    uint8_t ret = 0;

    switch (target_type) {
        case USB_TARGET_DEVICE:
            ret |= LIBUSB_RECIPIENT_DEVICE;
            break;

        case USB_TARGET_INTERFACE:
            ret |= LIBUSB_RECIPIENT_INTERFACE;
            break;

        case USB_TARGET_ENDPOINT:
            ret |= LIBUSB_RECIPIENT_ENDPOINT;
            break;

        default:
            ret |= LIBUSB_RECIPIENT_OTHER;

    }

    switch (req_type) {
        case USB_REQUEST_STANDARD:
            ret |= LIBUSB_REQUEST_TYPE_STANDARD;
            break;

        case USB_REQUEST_CLASS:
            ret |= LIBUSB_REQUEST_TYPE_CLASS;
            break;

        case USB_REQUEST_VENDOR:
            ret |= LIBUSB_REQUEST_TYPE_VENDOR;
            break;
    }

    switch (direction) {
        case USB_DIR_HOST_TO_DEVICE:
            ret |= LIBUSB_ENDPOINT_OUT;
            break;

        case USB_DIR_DEVICE_TO_HOST:
            ret |= LIBUSB_ENDPOINT_IN;
            break;
    }

    return ret;
}

static int lusb_control_transfer(void *driver,
                                 usb_target target_type, usb_request req_type,
                                 usb_direction dir, uint8_t request,
                                 uint16_t wvalue, uint16_t windex,
                                 void *buffer, uint32_t buffer_len,
                                 uint32_t timeout_ms)
{

    int status;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;
    const uint8_t bm_req_type = bm_request_type(target_type, req_type, dir);

    status = libusb_control_transfer(lusb->handle,
                                     bm_req_type, request,
                                     wvalue, windex,
                                     buffer, buffer_len,
                                     timeout_ms);

    if (status >= 0 && (uint32_t)status == buffer_len) {
        status = 0;
    } else {
        log_warning("%s failed: status = %d\n", __FUNCTION__, status);
    }

    return error_conv(status);
}

static int lusb_bulk_transfer(void *driver, uint8_t endpoint, void *buffer,
                              uint32_t buffer_len, uint32_t timeout_ms,
                              uint32_t *transferred,
                              bool *transferred_valid)
{
    int status;
    int n_transferred = 0;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    status = libusb_bulk_transfer(lusb->handle, endpoint, buffer, buffer_len,
                                  &n_transferred, timeout_ms);

    if (status != 0) {
        log_debug("libusb bulk transfer failed: endpoint=0x%02x requested=%u "
                  "transferred=%d timeout=%u ms error=%d (%s)\n",
                  endpoint, buffer_len, n_transferred, timeout_ms, status,
                  libusb_error_name(status));
    }

    if (transferred != NULL) {
        *transferred = n_transferred < 0 ? 0u : (uint32_t)n_transferred;
    }
    if (transferred_valid != NULL) {
        *transferred_valid = n_transferred >= 0;
    }

    status = error_conv(status);
    if (status == 0 && ((uint32_t)n_transferred != buffer_len) &&
        transferred == NULL) {
        log_debug("Short bulk transfer: requested=%u, transferred=%u\n",
                  buffer_len, n_transferred);
        status = BLADERF_ERR_IO;
    }

    return status;
}

static int lusb_get_string_descriptor(void *driver, uint8_t index,
                                      void *buffer, uint32_t buffer_len)
{
    int status;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;

    status = libusb_get_string_descriptor_ascii(lusb->handle, index,
                                                (unsigned char*)buffer,
                                                buffer_len);

    if (status > 0 && (uint32_t)status < buffer_len)  {
        status = 0;
    } else {
        status = BLADERF_ERR_UNEXPECTED;
    }

    return status;
}

/* At the risk of being a little inefficient, just keep attempting to cancel
 * everything. If a transfer's no longer active, we'll just get a NOT_FOUND
 * error -- no big deal.  Just accepting that alleviates the need to track
 * the status of each transfer...
 */
static inline void cancel_all_transfers(struct bladerf_stream *stream)
{
    size_t i;
    int status;
    struct lusb_stream_data *stream_data = stream->backend_data;

    /* Cancelling a TX transfer that is already moving cuts the stream in the
     * middle of a buffer, and the device cannot use a partial one.
     *
     * Measured on the wire: cancelled OUT transfers come back with 1024,
     * 3072, 5120, 6144, 8192, 13312 and 27648 bytes done - all multiples of
     * the 1024-byte SuperSpeed packet, none a multiple of the 32768-byte
     * buffer. The FX3 TX channel is CY_U3P_DMA_TYPE_AUTO over 8192-byte
     * buffers, so it assembles whole buffers; a cut leaves it holding an
     * unfinished one, and later submissions have nowhere to complete. What
     * follows is eight submissions sitting for a full stream timeout while
     * the RX endpoint keeps completing normally.
     *
     * So let an in-flight TX transfer finish on its own. The event loop calls
     * this on every iteration while shutting down, so returning here means
     * trying again in 15 ms; each transfer already carries its own timeout,
     * which bounds the wait. Cancel only once that deadline has passed, since
     * by then the transfer is not going to complete anyway.
     *
     * Transfers that never started are unaffected: they complete immediately
     * either way.
     */
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
        stream->transfer_timeout != 0) {
        const uint64_t now = wallclock_get_current_nsec();

        if (stream_data->cancel_deadline_ns == 0) {
            stream_data->cancel_deadline_ns =
                now + (uint64_t)stream->transfer_timeout * 1000000u;
        }
        if (now < stream_data->cancel_deadline_ns) {
            return;
        }
    }

    for (i = 0; i < stream_data->num_transfers; i++) {
        if (stream_data->transfer_status[i] == TRANSFER_IN_FLIGHT) {
            status = libusb_cancel_transfer(stream_data->transfers[i]);
            if (status < 0 && status != LIBUSB_ERROR_NOT_FOUND &&
                status != LIBUSB_ERROR_NO_DEVICE) {
                log_error("Error canceling transfer (%d): %s\n",
                        status, libusb_error_name(status));
            } else {
                /* LIBUSB_ERROR_NO_DEVICE is expected when the device has
                 * been unplugged or reset: the transfer cannot be cancelled
                 * because the device is gone. libusb still delivers the
                 * completion callback, so mark it pending like any other
                 * cancellation instead of logging an error per transfer.
                 */
                stream_data->transfer_status[i] = TRANSFER_CANCEL_PENDING;
            }
        }
    }
}

/* Called with stream->lock held. The event loop notices SHUTTING_DOWN and
 * drives cancellation completions to STREAM_DONE before its owner frees the
 * transfer objects. */
static int lusb_shutdown_stream(void *driver, struct bladerf_stream *stream)
{
    struct lusb_stream_data *stream_data = stream->backend_data;
    (void)driver;

    if (stream_data == NULL) {
        mark_stream_done(stream);
        return 0;
    }

    stream->state = STREAM_SHUTTING_DOWN;
    COND_BROADCAST(&stream->can_submit_buffer);
    if (stream_data->num_avail == stream_data->num_transfers) {
        mark_stream_done(stream);
    } else {
        cancel_all_transfers(stream);
    }
    return 0;
}

static inline size_t transfer_idx(struct lusb_stream_data *stream_data,
                                  struct libusb_transfer *transfer)
{
    size_t i;
    for (i = 0; i < stream_data->num_transfers; i++) {
        if (stream_data->transfers[i] == transfer) {
            return i;
        }
    }

    return UINT_MAX;
}

static int submit_transfer(struct bladerf_stream *stream, void *buffer,
                          size_t len, uint64_t tx_generation);

static void notify_rx_terminal_failure_once(
    struct bladerf_stream *stream, struct lusb_stream_data *stream_data,
    uint32_t reason)
{
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        !stream_data->rx_terminal_failure_reported) {
        stream_data->rx_terminal_failure_reported = true;
        async_notify_rx_transport_failure(stream, reason);
    }
}

static void fail_rx_stream(struct bladerf_stream *stream,
                           struct lusb_stream_data *stream_data,
                           int status, uint32_t reason)
{
    if ((stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return;
    }

    if (stream->error_code == 0) {
        stream->error_code = status;
    }
    if (status == BLADERF_ERR_NODEV) {
        reason = BLADERF_RF_WITHHELD_DEVICE_LOST;
    } else if (status == BLADERF_ERR_TIMEOUT) {
        reason = BLADERF_RF_WITHHELD_USB_TIMEOUT;
    }
    notify_rx_terminal_failure_once(stream, stream_data, reason);
    stream->state = STREAM_SHUTTING_DOWN;
}

#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
static int test_libusb_error_from_env(const char *name)
{
    const char *fault = getenv(name);

    if (fault == NULL) {
        return 0;
    } else if (strcmp(fault, "TIMEOUT") == 0) {
        return LIBUSB_ERROR_TIMEOUT;
    } else if (strcmp(fault, "NO_DEVICE") == 0) {
        return LIBUSB_ERROR_NO_DEVICE;
    }
    return LIBUSB_ERROR_IO;
}
#endif

/* Counterpart of the cb_active increment at the top of lusb_stream_cb(): the
 * callback no longer holds a freed transfer in reserve, so wake any submitter
 * that was kept waiting for it. Caller holds stream->lock. */
static inline void lusb_cb_release(struct bladerf_stream *stream,
                                   struct lusb_stream_data *stream_data)
{
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        if (stream_data->cb_active != 0) {
            stream_data->cb_active--;
        }
        COND_BROADCAST(&stream->can_submit_buffer);
    }
}

/* Transfers a submitter may take: those not reserved by running TX callbacks. */
static inline size_t lusb_submittable(const struct lusb_stream_data *stream_data)
{
    return stream_data->num_avail > stream_data->cb_active
               ? stream_data->num_avail - stream_data->cb_active
               : 0;
}

static void LIBUSB_CALL lusb_stream_cb(struct libusb_transfer *transfer)
{
    struct bladerf_stream *stream = transfer->user_data;
    void *next_buffer             = NULL;
    struct bladerf_metadata metadata;
    struct lusb_stream_data *stream_data = stream->backend_data;
    size_t transfer_i;
    bool unexpected_cancel;
    bool stale_tx_generation = false;
    bool retire_tx_lease = false;

    /* Currently unused - zero out for out own debugging sanity... */
    memset(&metadata, 0, sizeof(metadata));

    MUTEX_LOCK(&stream->lock);
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        /* This completion is about to free a transfer it intends to reuse.
         * Several helpers below drop stream->lock (TX timestamp validation,
         * the NIOS loss sampling), and a sync_tx submitter waiting for a free
         * transfer could otherwise take the one freed here, leaving the
         * callback with none (observed: all 32 transfers in flight and
         * submit_transfer() aborting). Count the callback so submitters see
         * only the transfers beyond those reserved for running callbacks. */
        stream_data->cb_active++;
    }

    transfer_i = transfer_idx(stream_data, transfer);
    if (!libusb_transfer_index_valid(transfer_i,
                                     stream_data->num_transfers)) {
        log_error("Completion callback returned an unknown transfer\n");
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
            fail_rx_stream(stream, stream_data, BLADERF_ERR_UNEXPECTED,
                           BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
        } else {
            stream->error_code = BLADERF_ERR_UNEXPECTED;
            stream->state = STREAM_SHUTTING_DOWN;
        }

        if (stream_data->num_avail == stream_data->num_transfers) {
            mark_stream_done(stream);
        } else {
            cancel_all_transfers(stream);
        }
        lusb_cb_release(stream, stream_data);
        MUTEX_UNLOCK(&stream->lock);
        return;
    }

    assert(stream_data->transfer_status[transfer_i] == TRANSFER_IN_FLIGHT ||
           stream_data->transfer_status[transfer_i] == TRANSFER_CANCEL_PENDING);
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
        stream_data->tx_lease_active[transfer_i]) {
        /* Keep the ownership lease through all callback work, including any
         * attempted replacement submission. A replacement acquires its own
         * lease before USB submission. */
        stream_data->tx_lease_active[transfer_i] = false;
        retire_tx_lease = true;
    }

#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
    /* Exercise the real libusb completion callback and terminal-error path on
     * hardware without depending on a physical bus fault. Never compiled in
     * production builds. The harness arms this only immediately before RX. */
    if (!stream_data->rx_status_fault_injected &&
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        transfer->status == LIBUSB_TRANSFER_COMPLETED) {
        const char *fault = getenv("BLADERF_TEST_LIBUSB_RX_STATUS");
        const char *after_text =
            getenv("BLADERF_TEST_LIBUSB_RX_STATUS_AFTER_COMPLETIONS");
        const unsigned after = after_text != NULL
                                   ? (unsigned)strtoul(after_text, NULL, 10)
                                   : 0;
        if (fault != NULL && stream_data->num_complete >= after) {
            if (strcmp(fault, "OVERFLOW") == 0) {
                transfer->status = LIBUSB_TRANSFER_OVERFLOW;
            } else if (strcmp(fault, "ERROR") == 0) {
                transfer->status = LIBUSB_TRANSFER_ERROR;
            } else if (strcmp(fault, "STALL") == 0) {
                transfer->status = LIBUSB_TRANSFER_STALL;
            } else if (strcmp(fault, "TIMEOUT") == 0) {
                transfer->status = LIBUSB_TRANSFER_TIMED_OUT;
            } else if (strcmp(fault, "NO_DEVICE") == 0) {
                transfer->status = LIBUSB_TRANSFER_NO_DEVICE;
            } else if (strcmp(fault, "CANCELLED") == 0) {
                transfer->status = LIBUSB_TRANSFER_CANCELLED;
            } else if (strcmp(fault, "UNKNOWN") == 0) {
                transfer->status = (enum libusb_transfer_status)99;
            } else if (strcmp(fault, "SHORT") == 0) {
                stream_data->rx_status_fault_injected = true;
                transfer->actual_length = transfer->length / 2;
            }
            if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
                stream_data->rx_status_fault_injected = true;
                transfer->actual_length = 0;
            }
        }
    }
#endif

    stream_data->transfer_status[transfer_i] = TRANSFER_AVAIL;
    stream_data->num_avail++;


    COND_SIGNAL(&stream->can_submit_buffer);

    /* A short or failed transfer says a lot about a stalled feed, and the
     * status alone is easy to guess wrong about: a stalled TX feed shows up as
     * TIMED_OUT, never as a zero-length COMPLETED. Log what actually came
     * back so the next person does not have to instrument this again. */
    if (transfer->status == LIBUSB_TRANSFER_COMPLETED &&
        transfer->actual_length == (int)transfer->length) {
        stream_data->num_complete++;
    } else if (transfer->status == LIBUSB_TRANSFER_TIMED_OUT &&
               !stream_data->timeout_reported) {
        /* Once per stream, at a level people actually run with: a feed that
         * stops does it after a fixed number of transfers, and that count is
         * the first thing worth knowing about it. */
        stream_data->timeout_reported = true;
        log_warning("%s: %s transfer timed out after %u full transfers\n",
                    __FUNCTION__,
                    (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX
                        ? "TX" : "RX",
                    (unsigned)stream_data->num_complete);
    } else {
        log_verbose("%s: %s transfer status %d, %d of %d bytes, after %u full "
                    "transfers\n", __FUNCTION__,
                    (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX
                        ? "TX" : "RX",
                    (int)transfer->status, transfer->actual_length,
                    (int)transfer->length,
                    (unsigned)stream_data->num_complete);
    }

    /* A TX transfer that timed out without moving a byte is backpressure,
     * not a fault.
     *
     * With SC16_Q11_META the FPGA pulls a block out of the FX3 only once its
     * timestamp comes due (fifo_reader.vhd: modulo timestamp delta is
     * non-negative). A burst scheduled into the future is therefore not
     * consumed at all until
     * its start time: the FX3 buffers fill, the endpoint stops accepting, and
     * the kernel retires the queued URBs with -ENOENT after their timeout.
     *
     * Confirmed with usbmon on a bladeRF 2.0 micro: 18 submissions, 18
     * completions, one with status 0 carrying the full buffer, the rest one
     * second later with status -2 and zero bytes - while the other endpoint
     * kept completing normally throughout. Nothing was lost and the link was
     * healthy; the device simply had nowhere to put the data yet.
     *
     * Tearing the stream down here turns that wait into a hard failure: the
     * worker exits, no thread services completions, and the remainder of the
     * burst is stranded. Instead, hand the transfer back to the pool and
     * leave the stream running. The buffer stays IN_FLIGHT and unsent, so
     * sync_tx() re-submits it through the reclaim path once the device is
     * ready - no samples are dropped and none are duplicated.
     *
     * Only a transfer that moved nothing is retried. Resuming a partially
     * accepted buffer from where it stopped was tried and does not help: the
     * device is full either way, so the remainder stalls exactly like the
     * whole did (measured: one resume of 8192 bytes, then 95 consecutive
     * zero-byte stalls). Retrying it also cannot be done by resending from
     * the start, which would put the accepted samples on the air twice. RX
     * is left alone - there a timeout does mean the feed stopped. */
    if (transfer->status == LIBUSB_TRANSFER_TIMED_OUT &&
        transfer->actual_length == 0 &&
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
        stream->state == STREAM_RUNNING) {
        int resubmit;

        if (!async_tx_buffer_generation_is_current(
                stream, stream_data->tx_generation[transfer_i])) {
            /* This buffer never reached USB, but it belongs to the old RF
             * configuration. Do not replay it after a retune/recovery. */
            stale_tx_generation = true;
            stream->tx_buffer_rejected = transfer->buffer;
            stream->error_code = BLADERF_ERR_WOULD_BLOCK;
            stream->state = STREAM_SHUTTING_DOWN;
        }

        if (!stale_tx_generation) {
            log_verbose("TX transfer %p timed out with nothing sent; device "
                        "not ready for scheduled samples yet. Requeueing.\n",
                        transfer->buffer);

            /* submit_transfer() takes a fresh transfer from the pool - this
             * one was returned to it a few lines above - so nothing is reused
             * from under libusb. Nothing reached the device, so retrying in
             * the same RF generation neither drops nor duplicates samples. */
            resubmit = submit_transfer(stream, transfer->buffer,
                                       async_stream_buf_bytes(stream),
                                       stream_data->tx_generation[transfer_i]);
            if (resubmit == 0) {
                if (retire_tx_lease) {
                    async_tx_submit_lease_release(stream);
                }
                lusb_cb_release(stream, stream_data);
                MUTEX_UNLOCK(&stream->lock);
                return;
            }

            log_debug("Could not requeue stalled TX transfer: %s\n",
                      bladerf_strerror(resubmit));
        }
    }

    /* A completed transfer is already committed to the USB/FX3 path. Its
     * callback must not snapshot the new admission generation and continue
     * producing buffers across an RF transition. Still deliver this
     * completion to the caller so it can reclaim the completed buffer, then
     * stop the stream and reject any replacement buffer. */
    if (transfer->status == LIBUSB_TRANSFER_COMPLETED &&
        libusb_tx_completion_generation_is_stale(
            (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX,
            true,
            async_tx_buffer_generation_is_current(
                stream, stream_data->tx_generation[transfer_i]))) {
        stale_tx_generation = true;
    }

    /* Check to see if the transfer has been cancelled or errored */
    if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
        /* Errored out for some reason .. */
        unexpected_cancel = transfer->status == LIBUSB_TRANSFER_CANCELLED &&
                            stream->state == STREAM_RUNNING;
        stream->state = STREAM_SHUTTING_DOWN;

        switch (transfer->status) {
            case LIBUSB_TRANSFER_CANCELLED:
                /* We expect this case when we begin tearing down the stream */
                if (unexpected_cancel) {
                    log_error("USB transfer was cancelled while stream was running\n");
                    stream->error_code = BLADERF_ERR_IO;
                    notify_rx_terminal_failure_once(
                        stream, stream_data,
                        BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                }
                break;

            case LIBUSB_TRANSFER_STALL:
                log_error("Hit stall for buffer %p\n\r", transfer->buffer);
                notify_rx_terminal_failure_once(
                    stream, stream_data,
                    BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                stream->error_code = BLADERF_ERR_IO;
                break;

            case LIBUSB_TRANSFER_ERROR:
                log_error("Got transfer error for buffer %p\n\r",
                          transfer->buffer);
                notify_rx_terminal_failure_once(
                    stream, stream_data,
                    BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                stream->error_code = BLADERF_ERR_IO;
                break;

            case LIBUSB_TRANSFER_OVERFLOW:
                log_error("Got transfer over for buffer %p, "
                          "transfer \"actual_length\" = %d\n\r",
                          transfer->buffer, transfer->actual_length);
                notify_rx_terminal_failure_once(
                    stream, stream_data, BLADERF_RF_WITHHELD_USB_OVERFLOW);
                stream->error_code = BLADERF_ERR_IO;
                break;

            case LIBUSB_TRANSFER_TIMED_OUT:
                if (stale_tx_generation) {
                    break;
                }
                if (stream->shutdown_requested) {
                    /* A concurrent timeout may be the wakeup caused by a
                     * requested shutdown. Do not turn normal teardown into
                     * a transport fault. */
                    break;
                }
                /* How much of the buffer arrived, and whether anything ever
                 * arrived on this stream, separates two very different
                 * faults that both surface as BLADERF_ERR_TIMEOUT: a device
                 * that never started producing, and one that stopped
                 * mid-stream. Without these numbers the caller only sees
                 * "timed out" and has to instrument the library to tell them
                 * apart. */
                log_error("Transfer timed out for %s buffer %p: %d of %d "
                          "bytes, %u transfer(s) completed on this stream\n\r",
                          (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX ? "TX" : "RX",
                          transfer->buffer, transfer->actual_length,
                          (int)transfer->length,
                          (unsigned)stream_data->num_complete);
                notify_rx_terminal_failure_once(
                    stream, stream_data, BLADERF_RF_WITHHELD_USB_TIMEOUT);
                stream->error_code = BLADERF_ERR_TIMEOUT;
                break;

            case LIBUSB_TRANSFER_NO_DEVICE:
                notify_rx_terminal_failure_once(
                    stream, stream_data, BLADERF_RF_WITHHELD_DEVICE_LOST);
                stream->error_code = BLADERF_ERR_NODEV;
                break;

            default:
                log_error("Unexpected transfer status: %d\n\r", transfer->status);
                stream->error_code = BLADERF_ERR_IO;
                notify_rx_terminal_failure_once(
                    stream, stream_data,
                    BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                break;
        }
    }

    if (stream->state == STREAM_RUNNING) {
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
            transfer->status == LIBUSB_TRANSFER_COMPLETED &&
            (transfer->actual_length < 0 ||
             transfer->actual_length != transfer->length)) {
            log_error("Short TX transfer: %d of %d bytes\n",
                      transfer->actual_length, transfer->length);
            stream->error_code = BLADERF_ERR_IO;
            stream->state = STREAM_SHUTTING_DOWN;
        }
    }

    if (stream->state == STREAM_RUNNING) {
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
            /* Preserve the generation carried by THIS submitted transfer.
             * Taking a fresh snapshot here would hide a stale completion. */
            stream->tx_admission_generation =
                stream_data->tx_generation[transfer_i];
        }
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
            void *rx_buf = transfer->buffer;

            if (stream_data->dest[transfer_i] != NULL) {
                /* The completed bytes sit in this slot's dev_mem buffer;
                 * deliver them in the ring buffer the transfer was submitted
                 * for. The slot is reused only after this copy. */
                rx_buf = stream_data->dest[transfer_i];
                if (transfer->actual_length > 0 &&
                    (size_t)transfer->actual_length <= stream_data->bounce_len) {
                    memcpy(rx_buf, transfer->buffer,
                           (size_t)transfer->actual_length);
                }
            }
            next_buffer = async_rx_process_buffer(
                stream, &metadata, rx_buf,
                (size_t)transfer->actual_length);
        } else if (stream->format == BLADERF_FORMAT_PACKET_META) {
            /* Call user callback requesting more data to transmit */
            next_buffer = stream->cb(
                stream->dev, stream, &metadata, transfer->buffer,
                bytes_to_samples(stream->format, transfer->actual_length), stream->user_data);
        } else {
            /* Sanity check for debugging purposes */
            if (transfer->length != transfer->actual_length) {
                log_warning("Received short transfer\n");
            }

            /* Call user callback requesting more data to transmit */
            next_buffer = stream->cb(
                stream->dev, stream, &metadata, transfer->buffer,
                bytes_to_samples(stream->format, transfer->actual_length), stream->user_data);
        }

        /* The generation may have changed while the application callback
         * was running. Recheck the generation captured by the completed USB
         * transfer, never the stream's newer snapshot. */
        if (transfer->status == LIBUSB_TRANSFER_COMPLETED &&
            libusb_tx_completion_generation_is_stale(
                (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX,
                true,
                async_tx_buffer_generation_is_current(
                    stream, stream_data->tx_generation[transfer_i]))) {
            stale_tx_generation = true;
        }

        if (stale_tx_generation && stream->state == STREAM_RUNNING) {
            if (next_buffer != NULL &&
                next_buffer != BLADERF_STREAM_SHUTDOWN &&
                next_buffer != BLADERF_STREAM_NO_DATA) {
                stream->tx_buffer_rejected = next_buffer;
            }
            stream->error_code = BLADERF_ERR_WOULD_BLOCK;
            async_tx_buffer_submission_cancelled(stream);
            stream->state = STREAM_SHUTTING_DOWN;
            next_buffer = BLADERF_STREAM_SHUTDOWN;
        }

        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
            next_buffer != BLADERF_STREAM_SHUTDOWN &&
            next_buffer != BLADERF_STREAM_NO_DATA) {
            const uint64_t submitted_generation =
                stream_data->tx_generation[transfer_i];
            int validation_status = async_tx_buffer_validate(
                stream, &metadata, next_buffer,
                async_stream_buf_bytes(stream));
            if (validation_status == 0 &&
                !async_tx_buffer_generation_is_current(
                    stream, submitted_generation)) {
                validation_status = BLADERF_ERR_WOULD_BLOCK;
            }
            if (validation_status != 0) {
                stream->error_code = validation_status != 0
                    ? validation_status : BLADERF_ERR_WOULD_BLOCK;
                stream->tx_buffer_rejected = next_buffer;
                next_buffer = BLADERF_STREAM_SHUTDOWN;
            } else {
                /* A callback replacement inherits the completed transfer's
                 * generation. Never let validation's internal current-state
                 * snapshot rebase this chain across a concurrent RF change. */
                stream->tx_admission_generation = submitted_generation;
            }
        }

        if (next_buffer == BLADERF_STREAM_SHUTDOWN) {
            async_tx_buffer_submission_cancelled(stream);
            stream->state = STREAM_SHUTTING_DOWN;
        } else if (next_buffer != BLADERF_STREAM_NO_DATA) {
            int status;
            if((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX
                  && stream->format == BLADERF_FORMAT_PACKET_META) {
               size_t packet_length;
               status = async_tx_packet_meta_transfer_length(
                   stream, &metadata, &packet_length);
               if (status == 0) {
                   status = submit_transfer(stream, next_buffer,
                                            packet_length,
                                            stream_data->tx_generation[transfer_i]);
               } else {
                   stream->error_code = status;
                   stream->state = STREAM_SHUTTING_DOWN;
               }
            } else {
               status = submit_transfer(stream, next_buffer,
                                        async_stream_buf_bytes(stream),
                                        stream_data->tx_generation[transfer_i]);
            }
            if (status != 0) {
                async_tx_buffer_submission_cancelled(stream);
                /* If this fails, we probably have a serious problem...so just
                 * shut it down. */
                fail_rx_stream(stream, stream_data, status,
                               BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
                    stream->state = STREAM_SHUTTING_DOWN;
                    stream->error_code = status;
                }
            }
        } else {
            async_tx_buffer_submission_cancelled(stream);
        }
    }


    /* Check to see if all the transfers have been cancelled,
     * and if so, clean up the stream */
    if (stream->state == STREAM_SHUTTING_DOWN) {
        /* We know we're done when all of our transfers have returned to their
         * "available" states */
        if (stream_data->num_avail == stream_data->num_transfers) {
            mark_stream_done(stream);
        } else {
            cancel_all_transfers(stream);
        }
    }

    if (retire_tx_lease) {
        async_tx_submit_lease_release(stream);
    }

    lusb_cb_release(stream, stream_data);
    MUTEX_UNLOCK(&stream->lock);
}

static inline struct libusb_transfer *
get_next_available_transfer(struct lusb_stream_data *stream_data)
{
    unsigned int n;
    size_t i = stream_data->i;

    for (n = 0; n < stream_data->num_transfers; n++) {
        if (stream_data->transfer_status[i] == TRANSFER_AVAIL) {

            if (stream_data->i != i &&
                stream_data->out_of_order_event == false) {

                log_warning("Transfer callback occurred out of order: "
                            "wanted %u, found %u, num_avail %u of %u. "
                            "(Warning only this time.)\n",
                            (unsigned)stream_data->i, (unsigned)i,
                            (unsigned)stream_data->num_avail,
                            (unsigned)stream_data->num_transfers);
                stream_data->out_of_order_event = true;
            }

            stream_data->i = i;
            return stream_data->transfers[i];
        }

        i = (i + 1) % stream_data->num_transfers;
    }

    return NULL;
}

/* Precondition: A transfer is available. */
static int submit_transfer(struct bladerf_stream *stream, void *buffer,
                           size_t len, uint64_t tx_generation)
{
    int status;
    bool stream_lock_held = false;
    struct bladerf_lusb *lusb = lusb_backend(stream->dev);
    struct lusb_stream_data *stream_data = stream->backend_data;
    struct libusb_transfer *transfer;
    const size_t bytes_per_buffer = async_stream_buf_bytes(stream);
    size_t prev_idx;
    const unsigned char ep =
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX ? SAMPLE_EP_OUT : SAMPLE_EP_IN;

    transfer = get_next_available_transfer(stream_data);
    if (transfer == NULL) {
        /* The precondition ("a transfer is available") is not guaranteed
         * when a completion callback resubmits while another submitter has
         * already taken the freed slot (observed live: TX callback at
         * lusb_stream_cb, process abort here). Fail closed with an error
         * every caller already handles by shutting the stream down, instead
         * of aborting the whole process. */
        {
            char states[96] = {0};
            size_t k, off = 0;

            for (k = 0; k < stream_data->num_transfers &&
                        off + 3 < sizeof(states); k++) {
                off += (size_t)snprintf(states + off, sizeof(states) - off,
                                        "%d", (int)stream_data->transfer_status[k]);
            }
            log_error("%s: no transfer available: %s, num_avail %u of %u, "
                      "next index %u, stream state %d, per-transfer status "
                      "[%s] (0 uninitialised, see enum)\n", __FUNCTION__,
                      (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX
                          ? "TX" : "RX",
                      (unsigned)stream_data->num_avail,
                      (unsigned)stream_data->num_transfers,
                      (unsigned)stream_data->i, (int)stream->state, states);
        }
        return BLADERF_ERR_WOULD_BLOCK;
    }

    assert(bytes_per_buffer <= INT_MAX);
    {
        const size_t slot = stream_data->i;
        void *wire = buffer;

        stream_data->dest[slot] = NULL;
        if (ep == SAMPLE_EP_IN && stream_data->bounce[slot] != NULL &&
            len <= stream_data->bounce_len) {
            stream_data->dest[slot] = buffer;
            wire = stream_data->bounce[slot];
        }
        libusb_fill_bulk_transfer(transfer,
                              lusb->handle,
                              ep,
                              wire,
                              (int)len,
                              lusb_stream_cb,
                              stream,
                              stream->transfer_timeout);
    }

    prev_idx = stream_data->i;
    stream_data->transfer_status[stream_data->i] = TRANSFER_IN_FLIGHT;
    stream_data->tx_generation[stream_data->i] = tx_generation;
    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        stream->tx_admission_generation = tx_generation;
    }
    stream_data->i = (stream_data->i + 1) % stream_data->num_transfers;
    assert(stream_data->num_avail != 0);
    stream_data->num_avail--;

    if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        status = async_tx_submit_lease_acquire(stream, tx_generation);
        if (status != 0) {
            stream_data->transfer_status[prev_idx] = TRANSFER_AVAIL;
            stream_data->num_avail++;
            stream_data->i = prev_idx;
            return status;
        }
        stream_data->tx_lease_active[prev_idx] = true;
    }

    /* FIXME We have an inherent issue here with lock ordering between
     *       stream->lock and libusb's underlying event lock, so we
     *       have to drop the stream->lock as a workaround.
     *
     *       This implies that a callback can potentially execute,
     *       including a callback for this transfer. Therefore, the transfer
     *       has been setup and its metadata logged.
     *
     *       Ultimately, we need to review our async scheme and associated
     *       lock schemes.
     */
    MUTEX_UNLOCK(&stream->lock);
#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
    {
        int injected_status = 0;

        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
            !stream_data->rx_api_submit_error_injected) {
            injected_status = test_libusb_error_from_env(
                "BLADERF_TEST_LIBUSB_RX_API_SUBMIT_ERROR");
            if (injected_status != 0) {
                stream_data->rx_api_submit_error_injected = true;
            }
        }
        if (injected_status == 0 &&
            (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
            !stream_data->rx_submit_error_injected) {
            injected_status = test_libusb_error_from_env(
                "BLADERF_TEST_LIBUSB_RX_SUBMIT_ERROR");
            if (injected_status != 0) {
                stream_data->rx_submit_error_injected = true;
            }
        }
        status = injected_status != 0 ? injected_status
                                     : libusb_submit_transfer(transfer);
    }
#else
    status = libusb_submit_transfer(transfer);
#endif
    if (status != 0) {
        MUTEX_LOCK(&stream->lock);
        log_error("Failed to submit transfer in %s: %s\n",
                  __FUNCTION__, libusb_error_name(status));

        /* We need to undo the metadata we updated prior to dropping
         * the lock and attempting to submit the transfer */
        assert(stream_data->transfer_status[prev_idx] == TRANSFER_IN_FLIGHT);
        stream_data->transfer_status[prev_idx] = TRANSFER_AVAIL;
        stream_data->num_avail++;

        /* Undo the index step. prev_idx is the slot we took, and
         * get_next_available_transfer() had already pointed stream_data->i at
         * it, so this restores exactly what we found. */
        stream_data->i = prev_idx;
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
            stream_data->tx_lease_active[prev_idx]) {
            stream_data->tx_lease_active[prev_idx] = false;
            async_tx_submit_lease_release(stream);
        }
        /* Keep the lock after rolling the failed submission back. The caller
         * must publish the RX terminal fault and move the stream to shutdown
         * before another in-flight completion can enter the data callback. */
        stream_lock_held = true;
    } else if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        /* This hook samples the NIOS loss counter over the peripheral USB
         * endpoint. Do not hold stream->lock across that synchronous control
         * transfer: the RX/TX libusb event loops share this context and their
         * completion callbacks need stream->lock to keep the endpoint/event
         * pump making progress while the NIOS response is in flight. */
        async_tx_buffer_submitted(stream, tx_generation);
    }

    /* The backend submit contract returns with stream->lock held, as required
     * by async_submit_stream_buffer(). The transfer metadata is already
     * committed before libusb_submit_transfer(), so it is safe for a callback
     * to run while the TX admission observation is read above. */
    if (!stream_lock_held) {
        MUTEX_LOCK(&stream->lock);
    }

    return error_conv(status);
}

static int lusb_init_stream(void *driver, struct bladerf_stream *stream,
                            size_t num_transfers)
{
    int status = 0;
    size_t i;
    struct lusb_stream_data *stream_data;

    /* Fill in backend stream information */
    stream_data = malloc(sizeof(struct lusb_stream_data));
    if (!stream_data) {
        return BLADERF_ERR_MEM;
    }

    /* Backend stream information */
    stream->backend_data = stream_data;
    stream_data->transfers = NULL;
    stream_data->transfer_status = NULL;
    stream_data->tx_generation = NULL;
    stream_data->tx_lease_active = NULL;
    stream_data->bounce = NULL;
    stream_data->dest = NULL;
    stream_data->bounce_len = 0;
    stream_data->bounce_tried = false;
    stream_data->num_transfers = num_transfers;
    stream_data->num_avail = 0;
    stream_data->i = 0;
    stream_data->out_of_order_event = false;
    stream_data->num_complete = 0;
    stream_data->timeout_reported = false;
    stream_data->rx_terminal_failure_reported = false;
#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
    stream_data->rx_status_fault_injected = false;
    stream_data->rx_event_error_injected = false;
    stream_data->rx_submit_error_injected = false;
    stream_data->rx_api_submit_error_injected = false;
#endif
    stream_data->cancel_deadline_ns = 0;
    stream_data->done_flag = 0;
    stream_data->cb_active = 0;

    stream_data->transfers =
        calloc(num_transfers, sizeof(struct libusb_transfer *));

    if (stream_data->transfers == NULL) {
        log_error("Failed to allocate libusb tranfers\n");
        status = BLADERF_ERR_MEM;
        goto error;
    }

    stream_data->transfer_status =
        calloc(num_transfers, sizeof(transfer_status));

    if (stream_data->transfer_status == NULL) {
        log_error("Failed to allocated libusb transfer status array\n");
        status = BLADERF_ERR_MEM;
        goto error;
    }

    stream_data->tx_generation = calloc(num_transfers, sizeof(uint64_t));
    if (stream_data->tx_generation == NULL) {
        log_error("Failed to allocate libusb TX generation array\n");
        status = BLADERF_ERR_MEM;
        goto error;
    }

    stream_data->tx_lease_active = calloc(num_transfers, sizeof(bool));
    if (stream_data->tx_lease_active == NULL) {
        log_error("Failed to allocate libusb TX lease array\n");
        status = BLADERF_ERR_MEM;
        goto error;
    }

    stream_data->bounce = calloc(num_transfers, sizeof(unsigned char *));
    stream_data->dest = calloc(num_transfers, sizeof(void *));
    if (stream_data->bounce == NULL || stream_data->dest == NULL) {
        log_error("Failed to allocate libusb RX bounce arrays\n");
        status = BLADERF_ERR_MEM;
        goto error;
    }

    /* Create the libusb transfers */
    for (i = 0; i < stream_data->num_transfers; i++) {
        stream_data->transfers[i] = libusb_alloc_transfer(0);

        /* Upon error, start tearing down anything we've started allocating
         * and report that the stream is in a bad state */
        if (stream_data->transfers[i] == NULL) {
            status = BLADERF_ERR_MEM;
            break;
        } else {
            stream_data->transfer_status[i] = TRANSFER_AVAIL;
            stream_data->num_avail++;
        }
    }

error:
    if (status != 0) {
        if (stream_data->transfers != NULL) {
            for (i = 0; i < num_transfers; ++i) {
                if (stream_data->transfers[i] != NULL) {
                    libusb_free_transfer(stream_data->transfers[i]);
                }
            }
        }
        free(stream_data->transfer_status);
        free(stream_data->tx_generation);
        free(stream_data->tx_lease_active);
        free(stream_data->bounce);
        free(stream_data->dest);
        free(stream_data->transfers);
        free(stream_data);
        stream->backend_data = NULL;
    }

    return status;
}

/* This thread is the only one that resubmits RX transfers. 24 x 512 KB in
 * flight cover ~51 ms at 61.44 Msps; past that the FPGA FIFO overflows and
 * drops samples. Under CPU load a SCHED_OTHER event thread was measured
 * preempted while runnable for 99 ms out of a 105 ms events-lock hold,
 * which dropped 13-28 ms of samples inside a transfer.
 * BLADERF_RX_EVENT_THREAD_RT_PRIO=<1..99> runs it SCHED_FIFO. Once asked
 * for, failing to get it is an error: running on without it means the
 * same silent drops. */
static int lusb_rx_event_thread_priority(void)
{
#if !defined(WIN32) && !defined(__APPLE__)
    const char *text = getenv("BLADERF_RX_EVENT_THREAD_RT_PRIO");
    char *end = NULL;
    long prio;
    struct sched_param param;
    int status;

    if (text == NULL || text[0] == '\0') {
        return 0;
    }
    prio = strtol(text, &end, 10);
    if (*end != '\0' || prio < sched_get_priority_min(SCHED_FIFO) ||
        prio > sched_get_priority_max(SCHED_FIFO)) {
        log_error("BLADERF_RX_EVENT_THREAD_RT_PRIO=%s is not a SCHED_FIFO "
                  "priority\n", text);
        return BLADERF_ERR_INVAL;
    }
    memset(&param, 0, sizeof(param));
    param.sched_priority = (int)prio;
    status = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (status != 0) {
        log_error("RX event thread SCHED_FIFO %ld refused: %s (raise "
                  "RLIMIT_RTPRIO)\n", prio, strerror(status));
        return BLADERF_ERR_PERMISSION;
    }
    return 0;
#else
    return 0;
#endif
}

static int lusb_stream(void *driver, struct bladerf_stream *stream,
                       bladerf_channel_layout layout)
{
    size_t i;
    int status = 0;
    void *buffer;
    struct bladerf_metadata metadata;
    struct bladerf *dev = stream->dev;
    struct bladerf_lusb *lusb = (struct bladerf_lusb *) driver;
    struct lusb_stream_data *stream_data = stream->backend_data;
    struct timeval tv = { 0, LIBUSB_HANDLE_EVENTS_TIMEOUT_NSEC };

    /* Currently unused, so zero it out for a sanity check when debugging */
    memset(&metadata, 0, sizeof(metadata));

    MUTEX_LOCK(&stream->lock);

    if (stream->state != STREAM_RUNNING) {
        /* Shutdown can win after async_run_stream() publishes RUNNING but
         * before this backend enters its event loop. Do not reset done_flag
         * or submit the initial transfer set after that shutdown. */
        mark_stream_done(stream);
        stream->initial_set_submitted = true;
        COND_BROADCAST(&stream->stream_started);
        MUTEX_UNLOCK(&stream->lock);
        return 0;
    }

    /* done_flag belongs to one invocation of this event loop. A previous
     * stream run sets it when all transfers have drained; sync RX can restart
     * the same backend stream after reporting that terminal error. If the old
     * completion value survives, libusb_handle_events_timeout_completed()
     * returns immediately on every iteration, so new cancel completions are
     * never reaped and shutdown can wait forever with transfers marked
     * CANCEL_PENDING. Reset before submitting this run's first transfer. */
    stream_data->done_flag = 0;
    stream_data->cb_active = 0;
    stream_data->num_complete = 0;
    stream_data->timeout_reported = false;
    stream_data->rx_terminal_failure_reported = false;
    stream_data->cancel_deadline_ns = 0;

    if ((layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
        status = lusb_rx_event_thread_priority();
        if (status != 0) {
            fail_rx_stream(stream, stream_data, status,
                           BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
            mark_stream_done(stream);
            MUTEX_UNLOCK(&stream->lock);
            return status;
        }

        /* One dev_mem buffer per transfer slot, once per stream object.
         * usbfs charges each mmap against usbfs_memory_mb, so only the
         * in-flight pool (num_transfers) is mapped, never the whole ring.
         * NULL (budget exhausted or backend without dev_mem) leaves that
         * slot on the direct ring-buffer path. */
        if (!stream_data->bounce_tried) {
            const size_t len = async_stream_buf_bytes(stream);
            size_t mapped = 0;

            stream_data->bounce_tried = true;
            stream_data->bounce_len = len;
            for (i = 0; i < stream_data->num_transfers; i++) {
                stream_data->bounce[i] =
                    libusb_dev_mem_alloc(lusb->handle, len);
                if (stream_data->bounce[i] == NULL) {
                    break;
                }
                mapped++;
            }
            log_info("RX usbfs zero-copy: %zu of %zu transfer buffers "
                      "mapped (%zu bytes each)\n", mapped,
                      stream_data->num_transfers, len);
        }
    }

    /* Set up initial set of buffers */
    for (i = 0; i < stream_data->num_transfers; i++) {
        if ((layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
            async_tx_buffer_generation_snapshot(stream);
            metadata.actual_count = 0;
            buffer = stream->cb(dev,
                                stream,
                                &metadata,
                                NULL,
                                stream->samples_per_buffer,
                                stream->user_data);

            if (buffer != BLADERF_STREAM_SHUTDOWN &&
                buffer != BLADERF_STREAM_NO_DATA) {
                int validation_status = async_tx_buffer_validate(
                    stream, &metadata, buffer,
                    async_stream_buf_bytes(stream));
                if (validation_status != 0 ||
                    !async_tx_buffer_generation_matches(stream)) {
                    async_tx_buffer_submission_cancelled(stream);
                    stream->error_code = validation_status != 0
                        ? validation_status : BLADERF_ERR_WOULD_BLOCK;
                    stream->tx_buffer_rejected = buffer;
                    if (stream_data->num_avail == stream_data->num_transfers) {
                        mark_stream_done(stream);
                    } else {
                        stream->state = STREAM_SHUTTING_DOWN;
                    }
                    break;
                }
            }

            if (buffer == BLADERF_STREAM_SHUTDOWN) {
                async_tx_buffer_submission_cancelled(stream);
                /* If we have transfers in flight and the user prematurely
                 * cancels the stream, we'll start shutting down */
                if (stream_data->num_avail != stream_data->num_transfers) {
                    stream->state = STREAM_SHUTTING_DOWN;
                } else {
                    /* No transfers have been shipped out yet so we can
                     * simply enter our "done" state */
                    mark_stream_done(stream);
                }

                /* In either of the above we don't want to attempt to
                 * get any more buffers from the user */
                break;
            }

            if (buffer == BLADERF_STREAM_NO_DATA) {
                async_tx_buffer_submission_cancelled(stream);
            }

            if (buffer != BLADERF_STREAM_NO_DATA &&
                (layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
                stream->format == BLADERF_FORMAT_PACKET_META) {
                size_t packet_length;
                status = async_tx_packet_meta_transfer_length(
                    stream, &metadata, &packet_length);
                if (status != 0) {
                    async_tx_buffer_submission_cancelled(stream);
                    stream->error_code = status;
                    stream->state = STREAM_SHUTTING_DOWN;
                    break;
                }
            }
        } else {
            buffer = stream->buffers[i];
        }

        if (buffer != BLADERF_STREAM_NO_DATA) {
            if((layout & BLADERF_DIRECTION_MASK) == BLADERF_TX
                  && stream->format == BLADERF_FORMAT_PACKET_META) {
               size_t packet_length;
               status = async_tx_packet_meta_transfer_length(
                   stream, &metadata, &packet_length);
               if (status == 0) {
                   status = submit_transfer(stream, buffer, packet_length,
                                            stream->tx_admission_generation);
               }
            } else {
               status = submit_transfer(stream, buffer,
                                        async_stream_buf_bytes(stream),
                                        stream->tx_admission_generation);
            }

            /* If we failed to submit any transfers, cancel everything in
             * flight.  We'll leave the stream in the running state so we can
             * have libusb fire off callbacks with the cancelled status*/
            if (status < 0) {
                async_tx_buffer_submission_cancelled(stream);
                stream->error_code = status;
                fail_rx_stream(stream, stream_data, status,
                               BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                cancel_all_transfers(stream);
                break;
            }
        }
    }
    /* The initial transfer set is with the kernel (or the run has failed):
     * only now can the device's first samples be drained. A caller that
     * must not start the device earlier waits for this in
     * async_wait_initial_submission(). */
    stream->initial_set_submitted = true;
    COND_BROADCAST(&stream->stream_started);
    MUTEX_UNLOCK(&stream->lock);

    /* This loop is required so libusb can do callbacks and whatnot.
     *
     * RX and TX each run this loop on the same libusb context, so two threads
     * compete for event handling. libusb allows that, but only one thread
     * actually handles events while the others wait, and a waiter that
     * decided to wait before the state it is waiting on changed will keep
     * waiting - the classic lost wakeup that libusb_handle_events_completed()
     * exists to close. Snapshot stream state under stream->lock to avoid a C
     * data race with stop/transfer paths; state can still become DONE after
     * that snapshot, so the completion flag is also required.
     *
     * libusb re-checks the completion flag under its event lock and returns
     * immediately if it was set between the state snapshot and the wait.
     */
    for (;;) {
        bool stream_done;

        MUTEX_LOCK(&stream->lock);
        stream_done = stream->state == STREAM_DONE;
        MUTEX_UNLOCK(&stream->lock);
        if (stream_done) {
            break;
        }

        status = libusb_handle_events_timeout_completed(
            lusb->context, &tv, &stream_data->done_flag);

#ifdef BLADERF_ENABLE_TEST_LIBUSB_RX_FAULT_INJECTION
        /* Exercise event-loop failure handling on hardware without altering
         * the system libusb or requiring a physical controller fault. */
        if (!stream_data->rx_event_error_injected &&
            (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
            (status = test_libusb_error_from_env(
                 "BLADERF_TEST_LIBUSB_RX_EVENT_ERROR")) != 0) {
            stream_data->rx_event_error_injected = true;
        }
#endif

        if (status < 0 && status != LIBUSB_ERROR_INTERRUPTED &&
            status != LIBUSB_ERROR_TIMEOUT) {
            log_warning("unexpected value from events processing: "
                        "%d: %s\n", status, libusb_error_name(status));
            status = error_conv(status);
            MUTEX_LOCK(&stream->lock);
            if (stream->state != STREAM_DONE &&
                stream->state != STREAM_SHUTTING_DOWN) {
                fail_rx_stream(stream, stream_data, status,
                               BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
                if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
                    stream->error_code = status;
                    stream->state = STREAM_SHUTTING_DOWN;
                }
            }
            MUTEX_UNLOCK(&stream->lock);
        }

        /* Finish a shutdown that has nothing left to complete.
         *
         * The SHUTTING_DOWN -> DONE transition normally happens in
         * lusb_stream_cb(), so it needs a transfer to come back. When a
         * shutdown is requested while nothing is in flight - a stopped TX
         * feed, for instance - no callback ever runs and this loop would spin
         * until the worker is cancelled. Cancel here and settle it once every
         * transfer is accounted for.
         */
        MUTEX_LOCK(&stream->lock);
        if (stream->state == STREAM_SHUTTING_DOWN) {
            if (stream_data->num_avail == stream_data->num_transfers) {
                mark_stream_done(stream);
            } else {
                cancel_all_transfers(stream);
            }
        }
        MUTEX_UNLOCK(&stream->lock);
    }

    return status;
}



/* The top-level code will have aquired the stream->lock for us */
int lusb_submit_stream_buffer(void *driver, struct bladerf_stream *stream,
                              void *buffer, size_t *length,
                              unsigned int timeout_ms, bool nonblock,
                              uint64_t tx_generation)
{
    int status = 0;
    struct lusb_stream_data *stream_data = stream->backend_data;

    if (buffer == BLADERF_STREAM_SHUTDOWN) {
        if (stream_data->num_avail == stream_data->num_transfers) {
            mark_stream_done(stream);
        } else {
            stream->state = STREAM_SHUTTING_DOWN;
            COND_BROADCAST(&stream->can_submit_buffer);
        }

        return 0;
    }

    /* Room means both a free transfer and space the device can actually take.
     *
     * Counting only transfers queues past what the hardware holds: with a
     * scheduled burst nothing is consumed until its start time, so the extra
     * submissions sit on a full endpoint and time out. Waiting here instead
     * keeps the feed matched to the device and lets a burst of any length go
     * out, a piece at a time, as room frees up. */
    /* A byte-level admission gate was tried here and measured worse: the only
     * cheap feedback is URB completion, which for a scheduled burst arrives
     * only after consumption begins, so the gate starved the feed during
     * playback and stalled configurations that work without it. Capacity
     * pressure is instead absorbed by requeueing zero-byte TX timeouts in
     * lusb_stream_cb, which keeps the stream alive while the device waits
     * for its timestamp. */
    if (lusb_submittable(stream_data) == 0) {
        if (nonblock) {
            log_debug("Non-blocking buffer submission requested, but no "
                      "transfers are currently available.\n");

            return BLADERF_ERR_WOULD_BLOCK;
        }

        if (timeout_ms != 0) {
            while (lusb_submittable(stream_data) == 0 && status == THREAD_SUCCESS) {
                status = COND_TIMED_WAIT(&stream->can_submit_buffer,
                        &stream->lock,
                        timeout_ms);
            }
        } else {
            while (lusb_submittable(stream_data) == 0 && status == THREAD_SUCCESS) {
                status = COND_WAIT(&stream->can_submit_buffer,
                        &stream->lock);
            }
        }
    }

    /* Cancellation may return a transfer slot and wake this waiter after
     * async_deinit_stream() has already moved the stream out of RUNNING.
     * Never refill the backend queue once shutdown has started. */
    if (stream->state != STREAM_RUNNING || stream->deinit_requested) {
        return BLADERF_ERR_ABORTED;
    }

    if (status == THREAD_TIMEOUT) {
        log_debug("%s: Timed out waiting for a transfer to become available.\n",
                  __FUNCTION__);
        return BLADERF_ERR_TIMEOUT;
    } else if (status != 0) {
        return BLADERF_ERR_UNEXPECTED;
    } else {
        /* The availability wait above may block while a board-level TX
         * configuration change revokes admission. Recheck after that wait,
         * immediately before handing the buffer to USB, rather than relying
         * only on async_submit_stream_buffer()'s pre-wait snapshot. */
        if ((stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
            if (nonblock) {
                if (!async_tx_buffer_valid_now(stream) ||
                    !async_tx_buffer_generation_is_current(
                        stream, tx_generation)) {
                    return BLADERF_ERR_WOULD_BLOCK;
                }
            } else {
                const int validation_status = async_tx_buffer_validate(
                    stream, NULL, buffer, *length);
                if (validation_status != 0) {
                    return validation_status;
                }
                if (!async_tx_buffer_generation_is_current(
                        stream, tx_generation)) {
                    return BLADERF_ERR_WOULD_BLOCK;
                }
            }
        }

        status = submit_transfer(stream, buffer, *length, tx_generation);
        if (status != 0 &&
            (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
            fail_rx_stream(stream, stream_data, status,
                           BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR);
            cancel_all_transfers(stream);
        }
        return status;
    }
}

static int lusb_deinit_stream(void *driver, struct bladerf_stream *stream)
{
    size_t i;
    struct lusb_stream_data *stream_data = stream->backend_data;

    if (stream_data == NULL) {
        return 0;
    }

    for (i = 0; i < stream_data->num_transfers; i++) {
        if (stream_data->transfer_status[i] != TRANSFER_AVAIL &&
            stream_data->transfer_status[i] != TRANSFER_UNINITIALIZED) {
            log_warning("deinit_stream: transfer %u still %d, num_avail %u of "
                        "%u\n", (unsigned)i,
                        (int)stream_data->transfer_status[i],
                        (unsigned)stream_data->num_avail,
                        (unsigned)stream_data->num_transfers);
        }
        libusb_free_transfer(stream_data->transfers[i]);
        stream_data->transfers[i] = NULL;
        /* Unmap while the device handle is still open. A slot that is not
         * back in the pool may still be owned by the kernel: leave its
         * mapping to be released with the handle rather than pull it out
         * from under an URB. */
        if (stream_data->bounce[i] != NULL &&
            (stream_data->transfer_status[i] == TRANSFER_AVAIL ||
             stream_data->transfer_status[i] == TRANSFER_UNINITIALIZED)) {
            (void)libusb_dev_mem_free(lusb_backend(stream->dev)->handle,
                                      stream_data->bounce[i],
                                      stream_data->bounce_len);
        }
        stream_data->bounce[i] = NULL;
        stream_data->transfer_status[i] = TRANSFER_UNINITIALIZED;
    }

    free(stream_data->bounce);
    free(stream_data->dest);
    free(stream_data->transfers);
    free(stream_data->transfer_status);
    free(stream_data->tx_generation);
    free(stream_data->tx_lease_active);
    free(stream->backend_data);

    stream->backend_data = NULL;
    return 0;
}

static const struct usb_fns libusb_fns = {
    FIELD_INIT(.probe, lusb_probe),
    FIELD_INIT(.open, lusb_open),
    FIELD_INIT(.close, lusb_close),
    FIELD_INIT(.get_vid_pid, lusb_get_vid_pid),
    FIELD_INIT(.get_flash_id, NULL),
    FIELD_INIT(.get_handle, lusb_get_handle),
    FIELD_INIT(.get_speed, lusb_get_speed),
    FIELD_INIT(.change_setting, lusb_change_setting),
    FIELD_INIT(.control_transfer, lusb_control_transfer),
    FIELD_INIT(.bulk_transfer, lusb_bulk_transfer),
    FIELD_INIT(.get_string_descriptor, lusb_get_string_descriptor),
    FIELD_INIT(.init_stream, lusb_init_stream),
    FIELD_INIT(.stream, lusb_stream),
    FIELD_INIT(.shutdown_stream, lusb_shutdown_stream),
    FIELD_INIT(.submit_stream_buffer, lusb_submit_stream_buffer),
    FIELD_INIT(.deinit_stream, lusb_deinit_stream),
    FIELD_INIT(.clear_halt, lusb_clear_halt),
    FIELD_INIT(.open_bootloader, lusb_open_bootloader),
    FIELD_INIT(.close_bootloader, lusb_close_bootloader),
};

const struct usb_driver usb_driver_libusb = {
    FIELD_INIT(.fn, &libusb_fns),
    FIELD_INIT(.id, BLADERF_BACKEND_LIBUSB),
};
