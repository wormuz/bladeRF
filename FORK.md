# wormuz/bladeRF fork

Fork of Nuand bladeRF used by an SDR scanner on bladeRF 2.0 xA4. `master` is the superset build branch: fixes are merged into it. Branches marked `*` have a commit whose patch id is not found in `master` (`git cherry`): either a rebased duplicate or not merged yet. Per-fix branches stay separate so each one can be offered upstream on its own.

## Fix and feature branches

- `feature/adi-no-os-current`: libad936x: build against the current ADI no-OS driver
- `fix/close-disables-each-direction`: libbladeRF: disable each direction in bladerf2_close
- `fix/cond-timedwait-return`: libbladeRF: document the usbfs memory limit on num_transfers
- `fix/fastlock-state-leak-after-nios-recall`: bladerf2: leave AD9361 fastlock after an immediate quick tune
- `fix/fifo-reader-stale-meta-now`: fifo_reader: don't let a stale meta header read as META_NOW
- `fix/findlibusb-mingw-arch`: cmake: FindLibUSB picked MinGW32 for 64-bit builds
- `fix/gain-table-after-sweep-end`: rf: restore RX gain table and adopt chip LO after sweep end; log set_rx_gain EIO branch
- `fix/gaincal-overflow`: libbladeRF: fix buffer overflows and a missing NULL check in gain calibration
- `fix/libusb-event-lock-protocol` *: libusb: wait for events the way libusb requires when two streams share a context
- `fix/mutex-leak-8bit`: libbladeRF: unlock the device mutex on the 8-bit format error path
- `fix/nios-unbounded-hardware-waits` *: nios: bound the waits on the SPI arbiter and the I2C controller
- `fix/preload-selected-rffe`: nios: keep the selected RFFE fastlock slot out of background preload
- `fix/quick-tune-profile-exhaustion` *: bladerf2: add bladerf_reset_quick_tunes() instead of wrapping profile indices
- `fix/report-transfer-failure-detail`: libusb: say how much arrived when a transfer times out
- `fix/retune2-now-path`: test: NOW into the selected RFFE slot stays inside its pending window (NIOS-PATHS-001)
- `fix/rffe-all-write-paths`: nios: reserve the RFFE slot at recall start and refuse a head upload into it
- `fix/rfic-wqsuccess-ignored` *: libbladeRF: read the WQSUCCESS bit the firmware reports
- `fix/rx-overrun-reporting`: no-OS: an SPI error is no longer reported as a calibration timeout
- `fix/rx-port-preserved-on-disable`: Keep the RFIC port when a direction is disabled
- `fix/set-gain-preserves-gain-mode`: libbladeRF: keep the caller's gain mode across bladerf_set_gain
- `fix/set-sample-rate-up-fir4x`: libbladeRF: fix set_sample_rate failure when leaving the 4x filter range
- `fix/sync-deinit-retire-handle`: sync_deinit: retire the handle before destroying its mutexes
- `fix/sync-x2-ts-remaining`: libbladeRF: fix unit mix-up in ts_remaining() for X2 layouts
- `fix/tuning-mode-switch-while-streaming` *: libbladeRF: refuse FPGA tuning mode while a module is streaming
- `fix/tx-cancel-mid-buffer` *: libusb: do not cut a TX transfer in the middle of a buffer
- `fix/tx-dead-after-enable-cycle`: sync: submission can be parked with the duty held by sync_tx too
- `fix/tx-submit-liveness` *: sync: submission can be parked with the duty held by sync_tx too
- `fix/tx-sync-config-wedge`: bladerf2: read the layout of the direction being enabled
- `fix/tx-worker-sees-stop`: streaming: let a TX worker see STOP when nothing is completing
- `fix/usbfs-budget`: libbladeRF: document the usbfs memory limit on num_transfers
- `fix/windows-ignore-macro`: libbladeRF: undo windows.h's IGNORE macro before it breaks the AD9361 enum
