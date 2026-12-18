/*
 * Copyright (c) 2013 Nuand LLC
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */
#include <cyu3error.h>
#include <cyu3gpif.h>
#include <cyu3gpio.h>
#include <cyu3usb.h>
#include <cyu3uart.h>
#include "gpif.h"
#include "rf.h"

#define THIS_FILE LOGGER_ID_RF_C

static CyU3PDmaChannel glChHandlebladeRFUtoUART;   /* DMA Channel for U2P transfers */
static CyU3PDmaChannel glChHandlebladeRFUARTtoU;   /* DMA Channel for U2P transfers */

static CyU3PDmaChannel glChHandleUtoP;
static CyU3PDmaChannel glChHandlePtoU;

static int loopback = 0;
static int loopback_when_created;
static volatile uint32_t tx_dma_pause_state = BLADE_TX_DMA_PAUSE_IDLE;

/* Tracks whether the sample-path resources (DMA channels, bulk endpoints,
 * GPIF, UART bridge) are currently live, so Start and Stop can each be
 * called more than once without acting on freed resources. */
static int link_started = 0;

static void NuandRFLinkStop(void);

static void NuandRFLinkDmaCallback(CyU3PDmaChannel *handle,
                                   CyU3PDmaCbType_t type,
                                   CyU3PDmaCBInput_t *input)
{
    (void)input;
    if (tx_dma_pause_state == BLADE_TX_DMA_PAUSE_PENDING &&
        handle == &glChHandleUtoP &&
        (type & CY_U3P_DMA_CB_CONS_SUSP) != 0) {
        tx_dma_pause_state = BLADE_TX_DMA_PAUSE_CONFIRMED;
    }
    if (tx_dma_pause_state == BLADE_TX_DMA_PAUSE_PENDING &&
        handle == &glChHandleUtoP &&
        (type & (CY_U3P_DMA_CB_ERROR | CY_U3P_DMA_CB_ABORTED)) != 0) {
        tx_dma_pause_state = BLADE_TX_DMA_PAUSE_FAILED;
    }
}

static void NuandRFCheckStatus(CyU3PReturnStatus_t status)
{
    if (status != CY_U3P_SUCCESS) {
        LOG_ERROR(status);
        CyFxAppErrorHandler(status);
    }
}

/* Put both RF directions into the known disabled state before resetting the
 * FPGA sample pipeline. Continue through both enable writes even if an
 * earlier GPIO operation fails, and return the first error to the caller. */
static CyU3PReturnStatus_t NuandRFDisableModules(CyBool_t release_reset)
{
    CyU3PReturnStatus_t status;
    CyU3PReturnStatus_t first_error = CY_U3P_SUCCESS;

    status = CyU3PGpioSetValue(GPIO_SYS_RST, CyTrue);
    if (status != CY_U3P_SUCCESS) {
        first_error = status;
    }

    status = CyU3PGpioSetValue(GPIO_RX_EN, CyFalse);
    if (first_error == CY_U3P_SUCCESS && status != CY_U3P_SUCCESS) {
        first_error = status;
    }

    status = CyU3PGpioSetValue(GPIO_TX_EN, CyFalse);
    if (first_error == CY_U3P_SUCCESS && status != CY_U3P_SUCCESS) {
        first_error = status;
    }

    if (release_reset) {
        status = CyU3PGpioSetValue(GPIO_SYS_RST, CyFalse);
        if (first_error == CY_U3P_SUCCESS && status != CY_U3P_SUCCESS) {
            first_error = status;
        }
    }

    return first_error;
}

void NuandRFLinkLoopBack(int lp) {
    loopback = lp;
}

int NuandRFLinkGetLoopBack() {
    return loopback;
}

static void UartBridgeStart(void)
{
    uint16_t size = 0;
    CyU3PEpConfig_t epCfg;
    CyU3PUSBSpeed_t usbSpeed = CyU3PUsbGetSpeed();

    CyU3PDmaChannelConfig_t dmaCfg;
    CyU3PUartConfig_t uartConfig;
    CyU3PReturnStatus_t apiRetStatus = CY_U3P_SUCCESS;


    /* Initialize the UART for printing debug messages */
    apiRetStatus = CyU3PUartInit();
    if (apiRetStatus != CY_U3P_SUCCESS) {
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Set UART configuration */
    CyU3PMemSet ((uint8_t *)&uartConfig, 0, sizeof (uartConfig));
    uartConfig.baudRate = CY_U3P_UART_BAUDRATE_4M; // CY_U3P_UART_BAUDRATE_115200;
    uartConfig.stopBit = CY_U3P_UART_ONE_STOP_BIT;
    uartConfig.parity = CY_U3P_UART_NO_PARITY;
    uartConfig.txEnable = CyTrue;
    uartConfig.rxEnable = CyTrue;
    uartConfig.flowCtrl = CyFalse;
    uartConfig.isDma = CyTrue;

    apiRetStatus = CyU3PUartSetConfig (&uartConfig, NULL);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Set UART Tx and Rx transfer Size to infinite */
    apiRetStatus = CyU3PUartTxSetBlockXfer(0xFFFFFFFF);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        CyFxAppErrorHandler(apiRetStatus);
    }

    apiRetStatus = CyU3PUartRxSetBlockXfer(0xFFFFFFFF);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        CyFxAppErrorHandler(apiRetStatus);
    }


    /* Determine max packet size based on USB speed */
    switch (usbSpeed)
    {
        case CY_U3P_FULL_SPEED:
            size = 64;
            break;

        case CY_U3P_HIGH_SPEED:
            size = 512;
            break;

        case CY_U3P_SUPER_SPEED:
            size = 1024;
            break;

        default:
            LOG_ERROR(usbSpeed);
            CyFxAppErrorHandler (CY_U3P_ERROR_FAILURE);
            break;
    }

    CyU3PMemSet ((uint8_t *)&epCfg, 0, sizeof (epCfg));
    epCfg.enable = CyTrue;
    epCfg.epType = CY_U3P_USB_EP_BULK;
    epCfg.burstLen = 1;
    epCfg.streams = 0;
    epCfg.pcktSize = size;

    /* Producer endpoint configuration */
    apiRetStatus = CyU3PSetEpConfig(BLADE_UART_EP_PRODUCER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    /* Consumer endpoint configuration */
    apiRetStatus = CyU3PSetEpConfig(BLADE_UART_EP_CONSUMER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    CyU3PMemSet((uint8_t *)&dmaCfg, 0, sizeof(dmaCfg));
    dmaCfg.size  = 16;
    dmaCfg.count = 10;
    dmaCfg.prodSckId = CY_U3P_UIB_SOCKET_PROD_2;
    dmaCfg.consSckId = CY_U3P_LPP_SOCKET_UART_CONS;
    dmaCfg.dmaMode = CY_U3P_DMA_MODE_BYTE;
    dmaCfg.notification = CY_U3P_DMA_CB_CONS_SUSP |
                          CY_U3P_DMA_CB_ERROR |
                          CY_U3P_DMA_CB_ABORTED;
    dmaCfg.cb = NuandRFLinkDmaCallback;
    dmaCfg.prodHeader = 0;
    dmaCfg.prodFooter = 0;
    dmaCfg.consHeader = 0;
    dmaCfg.prodAvailCount = 0;

    apiRetStatus = CyU3PDmaChannelCreate(&glChHandlebladeRFUtoUART,
            CY_U3P_DMA_TYPE_AUTO, &dmaCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    dmaCfg.prodSckId = CY_U3P_LPP_SOCKET_UART_PROD;
    dmaCfg.consSckId = CY_U3P_UIB_SOCKET_CONS_2;
    apiRetStatus = CyU3PDmaChannelCreate(&glChHandlebladeRFUARTtoU,
            CY_U3P_DMA_TYPE_AUTO, &dmaCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Flush the endpoint memory */
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_UART_EP_PRODUCER));
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_UART_EP_CONSUMER));

    /* Set DMA channel transfer size */
    apiRetStatus = CyU3PDmaChannelSetXfer(&glChHandlebladeRFUtoUART, BLADE_DMA_TX_SIZE);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    apiRetStatus = CyU3PDmaChannelSetXfer(&glChHandlebladeRFUARTtoU, BLADE_DMA_TX_SIZE);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

     /* Set UART Tx and Rx transfer Size to infinite */
     apiRetStatus = CyU3PUartTxSetBlockXfer(0xFFFFFFFF);
     if (apiRetStatus != CY_U3P_SUCCESS) {
         CyFxAppErrorHandler(apiRetStatus);
     }

     apiRetStatus = CyU3PUartRxSetBlockXfer(0xFFFFFFFF);
     if (apiRetStatus != CY_U3P_SUCCESS) {
         CyFxAppErrorHandler(apiRetStatus);
     }
}

static void UartBridgeStop(void)
{
    CyU3PEpConfig_t epCfg;
    CyU3PReturnStatus_t apiRetStatus = CY_U3P_SUCCESS;

    /* Flush the endpoint memory */
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_UART_EP_PRODUCER));
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_UART_EP_CONSUMER));

    /* Destroy the channel */
    NuandRFCheckStatus(CyU3PDmaChannelDestroy(&glChHandlebladeRFUARTtoU));
    NuandRFCheckStatus(CyU3PDmaChannelDestroy(&glChHandlebladeRFUtoUART));

    /* Disable endpoints. */
    CyU3PMemSet((uint8_t *)&epCfg, 0, sizeof (epCfg));
    epCfg.enable = CyFalse;

    /* Producer endpoint configuration. */
    apiRetStatus = CyU3PSetEpConfig(BLADE_UART_EP_PRODUCER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    apiRetStatus = CyU3PSetEpConfig(BLADE_UART_EP_CONSUMER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }
    NuandRFCheckStatus(CyU3PUartDeInit());
}


/* This function starts the RF data transport mechanism. This is the second
 * interface of the first and only descriptor. */
static void NuandRFLinkStart(void)
{
    uint16_t size = 0;
    CyU3PEpConfig_t epCfg;
    CyU3PDmaChannelConfig_t dmaCfg;
    CyU3PReturnStatus_t apiRetStatus = CY_U3P_SUCCESS;
    CyU3PUSBSpeed_t usbSpeed = CyU3PUsbGetSpeed();

    /* Never build a second set of channels on top of a live one: creating a
     * DMA channel over an existing handle leaks its buffers out of the 224 KB
     * heap and leaves the old sockets bound. If a previous link is still up,
     * tear it down first so Start is a hard restart from a known state. */
    if (link_started) {
        NuandRFLinkStop();
    }

    NuandAllowSuspend(CyFalse);
    NuandGPIOReconfigure(CyTrue, CyTrue);

    apiRetStatus = NuandRFDisableModules(CyTrue);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
        return;
    }

    apiRetStatus = NuandConfigureGpif(GPIF_CONFIG_RF_LINK);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Determine max packet size based on USB speed */
    switch (usbSpeed)
    {
        case CY_U3P_FULL_SPEED:
            size = 64;
            break;

        case CY_U3P_HIGH_SPEED:
            size = 512;
            break;

        case CY_U3P_SUPER_SPEED:
            size = 1024;
            break;

        default:
            LOG_ERROR(usbSpeed);
            CyFxAppErrorHandler (CY_U3P_ERROR_FAILURE);
            break;
    }

    CyU3PMemSet ((uint8_t *)&epCfg, 0, sizeof (epCfg));
    epCfg.enable = CyTrue;
    epCfg.epType = CY_U3P_USB_EP_BULK;
    epCfg.burstLen = (usbSpeed == CY_U3P_SUPER_SPEED ? 15 : 1);
    epCfg.streams = 0;
    epCfg.pcktSize = size;

    /* Producer endpoint configuration */
    apiRetStatus = CyU3PSetEpConfig(BLADE_RF_SAMPLE_EP_PRODUCER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    /* Consumer endpoint configuration */
    apiRetStatus = CyU3PSetEpConfig(BLADE_RF_SAMPLE_EP_CONSUMER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    CyU3PMemSet((uint8_t *)&dmaCfg, 0, sizeof(dmaCfg));
    dmaCfg.size  = size * 8;
    /* Ring depth. Buffer heap is 224 KB (cyfxtx.c 512 KB map: 0x40040000..
     * 0x40078000). The sample path creates two channels of this geometry
     * (U->P and P->U), so each buffer costs 2 x 8192 B of the heap.
     * count = 12 uses 192 KB and leaves 32 KB free for the UART channels
     * (2 x 10 x 16 B) and any other DMA buffer allocation. Deeper rings
     * absorb host-side USB scheduling jitter, which is the usual cause of
     * RX overruns at high sample rates; it does not change throughput.
     * Do not raise past 12 without re-checking the heap: 14 would consume
     * the entire 224 KB and leave nothing for CyU3PDmaBufferAlloc(). */
    dmaCfg.count = 12;
    dmaCfg.prodSckId = BLADE_RF_SAMPLE_EP_PRODUCER_USB_SOCKET;
    dmaCfg.consSckId = CY_U3P_PIB_SOCKET_3;
    dmaCfg.dmaMode = CY_U3P_DMA_MODE_BYTE;
    dmaCfg.notification = 0;
    dmaCfg.cb = 0;
    dmaCfg.prodHeader = 0;
    dmaCfg.prodFooter = 0;
    dmaCfg.consHeader = 0;
    dmaCfg.prodAvailCount = 0;

    loopback_when_created = loopback;
    tx_dma_pause_state = BLADE_TX_DMA_PAUSE_IDLE;

    if (loopback) {
        dmaCfg.prodSckId = BLADE_RF_SAMPLE_EP_PRODUCER_USB_SOCKET;
        dmaCfg.consSckId = BLADE_RF_SAMPLE_EP_CONSUMER_USB_SOCKET;
    }

    apiRetStatus = CyU3PDmaChannelCreate(&glChHandleUtoP, CY_U3P_DMA_TYPE_AUTO, &dmaCfg);

    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    if (!loopback) {
        dmaCfg.prodSckId = CY_U3P_PIB_SOCKET_0;
        dmaCfg.consSckId = BLADE_RF_SAMPLE_EP_CONSUMER_USB_SOCKET;
        apiRetStatus = CyU3PDmaChannelCreate(&glChHandlePtoU, CY_U3P_DMA_TYPE_AUTO, &dmaCfg);
        if (apiRetStatus != CY_U3P_SUCCESS) {
            LOG_ERROR(apiRetStatus);
            CyFxAppErrorHandler(apiRetStatus);
        }
    }

    /* Flush the Endpoint memory */
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_RF_SAMPLE_EP_PRODUCER));
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_RF_SAMPLE_EP_CONSUMER));

    /* Set DMA channel transfer size. */

    apiRetStatus = CyU3PDmaChannelSetXfer (&glChHandleUtoP, BLADE_DMA_TX_SIZE);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    if (!loopback) {
        apiRetStatus = CyU3PDmaChannelSetXfer (&glChHandlePtoU, BLADE_DMA_TX_SIZE);
        if (apiRetStatus != CY_U3P_SUCCESS) {
            LOG_ERROR(apiRetStatus);
            CyFxAppErrorHandler(apiRetStatus);
        }
    }

    UartBridgeStart();
    link_started = 1;
    glAppMode = MODE_RF_CONFIG;

}

/* This function stops the slave FIFO loop application. This shall be called
 * whenever a RESET or DISCONNECT event is received from the USB host. The
 * endpoints are disabled and the DMA pipe is destroyed by this function. */
static void NuandRFLinkStop (void)
{
    CyU3PEpConfig_t epCfg;
    CyU3PReturnStatus_t apiRetStatus = CY_U3P_SUCCESS;

    /* Stop must be idempotent. When the host process dies mid-stream the
     * firmware runs Stop once from the USB RESET/DISCONNECT event, and then
     * a second time when the next host process issues SET_INTERFACE to alt 0
     * (glUsbAltInterface still reads RF_LINK at that point). On that second
     * pass every teardown call below acts on already-freed resources and
     * returns an error; the original code fed those errors to
     * CyFxAppErrorHandler, which loops forever and hangs this thread. The
     * control endpoint keeps answering from its own thread, so the board
     * still responds to info/set_frequency while the sample DMA path is
     * never rebuilt - exactly the observed wedge. Guard on link_started so
     * the redundant pass is a no-op instead. */
    if (!link_started) {
        return;
    }
    link_started = 0;

    apiRetStatus = NuandRFDisableModules(CyFalse);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
        return;
    }

    /* Abort and clear the channels before tearing them down. The FPGA keeps
     * pushing samples into PIB socket 0 right up to the GPIF shutdown below,
     * so at this point the sample channels can hold committed buffers that
     * no consumer will ever drain. Destroying a channel in that state leaves
     * its sockets bound, and the next NuandRFLinkStart builds new channels on
     * top of them - the "buffer committed, consumer not draining" wedge.
     * NuandFpgaConfigStop has always reset before destroying (fpga.c); the
     * sample path was the asymmetric one. */

    /* SDK reference order for a GPIF-fed channel (basic_examples
     * cyfxgpiftousb CyFxApplnStop, cx3 uvc CyCx3AppStop): stop the GPIF state
     * machine first, then reset and destroy the channels. A running state
     * machine can keep PIB socket 0 in a transfer while CyU3PDmaChannelReset
     * waits, without a timeout, for the socket to report disabled.
     * NuandConfigureGpif(GPIF_CONFIG_DISABLED) below still releases the PIB
     * block after the channels are gone. */
    CyU3PGpifDisable(CyTrue);
    NuandRFCheckStatus(CyU3PDmaChannelReset(&glChHandleUtoP));
    if (!loopback_when_created) {
        NuandRFCheckStatus(CyU3PDmaChannelReset(&glChHandlePtoU));
    }

    /* Flush endpoint memory buffers */
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_RF_SAMPLE_EP_PRODUCER));
    NuandRFCheckStatus(CyU3PUsbFlushEp(BLADE_RF_SAMPLE_EP_CONSUMER));

    /* Destroy the channels */
    NuandRFCheckStatus(CyU3PDmaChannelDestroy(&glChHandleUtoP));
    if (!loopback_when_created) {
        NuandRFCheckStatus(CyU3PDmaChannelDestroy(&glChHandlePtoU));
    }

    /* Disable endpoints. */
    CyU3PMemSet ((uint8_t *)&epCfg, 0, sizeof (epCfg));
    epCfg.enable = CyFalse;

    /* Disable producer endpoint */
    apiRetStatus = CyU3PSetEpConfig(BLADE_RF_SAMPLE_EP_PRODUCER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Disable consumer endpoint */
    apiRetStatus = CyU3PSetEpConfig(BLADE_RF_SAMPLE_EP_CONSUMER, &epCfg);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Reset the GPIF */
    apiRetStatus = NuandConfigureGpif(GPIF_CONFIG_DISABLED);
    if (apiRetStatus != CY_U3P_SUCCESS) {
        LOG_ERROR(apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    UartBridgeStop();
    NuandAllowSuspend(CyTrue);
    glAppMode = MODE_NO_CONFIG;
}

CyU3PReturnStatus_t NuandRFLinkPauseTxDma(void)
{
    CyU3PReturnStatus_t status;

    if (!link_started || loopback_when_created) {
        return CY_U3P_ERROR_NOT_SUPPORTED;
    }
    if (tx_dma_pause_state == BLADE_TX_DMA_PAUSE_PENDING ||
        tx_dma_pause_state == BLADE_TX_DMA_PAUSE_CONFIRMED) {
        return CY_U3P_SUCCESS;
    }
    if (tx_dma_pause_state == BLADE_TX_DMA_PAUSE_FAILED) {
        return CY_U3P_ERROR_FAILURE;
    }

    tx_dma_pause_state = BLADE_TX_DMA_PAUSE_PENDING;
    status = CyU3PDmaChannelSetSuspend(
        &glChHandleUtoP, CY_U3P_DMA_SCK_SUSP_NONE,
        CY_U3P_DMA_SCK_SUSP_CUR_BUF);
    if (status != CY_U3P_SUCCESS) {
        tx_dma_pause_state = BLADE_TX_DMA_PAUSE_FAILED;
    }
    return status;
}

uint32_t NuandRFLinkTxDmaPauseStatus(void)
{
    return tx_dma_pause_state;
}

static uint8_t RF_status_bits[] = {
    [BLADE_RF_SAMPLE_EP_PRODUCER] = 0,
    [BLADE_RF_SAMPLE_EP_CONSUMER] = 0,
    [BLADE_UART_EP_PRODUCER] = 0,
    [BLADE_UART_EP_CONSUMER] = 0,
};

CyU3PReturnStatus_t NuandRFLinkResetEndpoint(uint8_t endpoint)
{
    CyU3PReturnStatus_t status = CY_U3P_ERROR_BAD_ARGUMENT;

    switch(endpoint) {
        case BLADE_RF_SAMPLE_EP_PRODUCER:
            /* A successful endpoint reset is the recovery/rearm boundary for
             * the host-to-FPGA TX channel. Ignore any delayed abort callback
             * from the channel being reset after this state is cleared. */
            tx_dma_pause_state = BLADE_TX_DMA_PAUSE_IDLE;
            status = ClearDMAChannel(endpoint, &glChHandleUtoP,
                                     BLADE_DMA_TX_SIZE);
            break;

        case BLADE_RF_SAMPLE_EP_CONSUMER:
            if (!loopback_when_created) {
                status = ClearDMAChannel(endpoint, &glChHandlePtoU,
                                         BLADE_DMA_TX_SIZE);
            } else {
                status = CY_U3P_SUCCESS;
            }
            break;

        case BLADE_UART_EP_PRODUCER:
            status = ClearDMAChannel(endpoint, &glChHandlebladeRFUtoUART,
                                     BLADE_DMA_TX_SIZE);
            break;

        case BLADE_UART_EP_CONSUMER:
            status = ClearDMAChannel(endpoint, &glChHandlebladeRFUARTtoU,
                                     BLADE_DMA_TX_SIZE);
            break;
    }

    return status;
}

CyBool_t NuandRFLinkHaltEndpoint(CyBool_t set, uint16_t endpoint)
{
    CyBool_t isHandled = CyFalse;
    CyU3PReturnStatus_t status = CY_U3P_ERROR_BAD_ARGUMENT;

    switch(endpoint) {
    case BLADE_RF_SAMPLE_EP_PRODUCER:
    case BLADE_RF_SAMPLE_EP_CONSUMER:
    case BLADE_UART_EP_PRODUCER:
    case BLADE_UART_EP_CONSUMER:
        isHandled = !set;
        RF_status_bits[endpoint] = set;
        status = NuandRFLinkResetEndpoint(endpoint);
        break;
    }

    if (status == CY_U3P_SUCCESS) {
        CyU3PUsbStall (endpoint, CyFalse, CyTrue);
        if(!set) {
            CyU3PUsbAckSetup ();
        }
    }

    return isHandled && status == CY_U3P_SUCCESS;
}

CyBool_t NuandRFLinkHalted(uint16_t endpoint, uint8_t * data)
{
    CyBool_t isHandled = CyFalse;

    switch(endpoint) {
    case BLADE_RF_SAMPLE_EP_PRODUCER:
    case BLADE_RF_SAMPLE_EP_CONSUMER:
    case BLADE_UART_EP_PRODUCER:
    case BLADE_UART_EP_CONSUMER:
        *data = RF_status_bits[endpoint];
        isHandled = CyTrue;
        break;
    }

    return isHandled;
}

const struct NuandApplication NuandRFLink = {
    .start = NuandRFLinkStart,
    .stop = NuandRFLinkStop,
    .halt_endpoint = NuandRFLinkHaltEndpoint,
    .halted = NuandRFLinkHalted,
    .reset_endpoint = NuandRFLinkResetEndpoint,
};
