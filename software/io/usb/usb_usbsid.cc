#include <string.h>
#include <stdio.h>
#include "usb_usbsid.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "endianness.h"
#include "menu.h"
#include "subsys.h"
#include "userinterface.h"
#include "init_function.h"

#if DATACACHE
#define BIT31 0x80000000
#else
#define BIT31 0
#endif

// SET_CONTROL_LINE_STATE (DTR) on interface 4; without it the board ignores vendor data
static uint8_t c_usbsid_line_state[] = { 0x21, 0x22, 0x01, 0x00, USBSID_INTERFACE, 0x00, 0x00, 0x00 };

// Active board, NULL when absent. Written under usbsid_mutex, except the
// clear in disable(), which only makes callers see absent. On U64 the board
// sits behind the onboard hub: install/disable/deinstall run in the USB task.
static UsbSidDriver * volatile usbsid_active = NULL;
static SemaphoreHandle_t usbsid_mutex = NULL;

// Transmit buffer, uncached like the AX88772 tx buffer when the data cache is on
static uint8_t usbsid_tx_block[USBSID_MAX_PACKET] __attribute__((aligned(4)));
#define USBSID_TX ((uint8_t *)(((uint32_t)usbsid_tx_block) | BIT31))

// Mutex outlives every driver instance; created once on first use
static SemaphoreHandle_t usbsid_lock(void)
{
    if (!usbsid_mutex) {
        vTaskSuspendAll();
        if (!usbsid_mutex) {
            usbsid_mutex = xSemaphoreCreateMutex();
        }
        xTaskResumeAll();
    }
    return usbsid_mutex;
}

// Wait for a send in flight; bulk_out has its own timeouts
// bulk_out timeout: hardware timeout (8 kHz units, 0.5 s) and semaphore wait (ticks)
#define USBSID_BULK_TIMEOUT 4000
#define USBSID_LOCK_TICKS (5 * configTICK_RATE_HZ)

/*********************************************************************
/ Driver
/*********************************************************************/
FactoryRegistrator<UsbInterface *, UsbDriver *> usbsid_tester(UsbInterface :: getUsbDriverFactory(), UsbSidDriver :: test_driver);

UsbSidDriver :: UsbSidDriver(UsbInterface *intf) : UsbDriver(intf)
{
    host = NULL;
    device = NULL;
    interface = NULL;
    registered = false;
}

UsbSidDriver :: ~UsbSidDriver()
{
}

UsbDriver * UsbSidDriver :: test_driver(UsbInterface *intf)
{
    UsbDevice *dev = intf->getParentDevice();
    if (le16_to_cpu(dev->device_descr.vendor) != USBSID_VID) {
        return 0;
    }
    if (le16_to_cpu(dev->device_descr.product) != USBSID_PID) {
        return 0;
    }
    // Other interfaces of the board (CDC, MIDI, ...) stay without driver
    if (intf->getNumber() != USBSID_INTERFACE) {
        return 0;
    }
    if (intf->getInterfaceDescriptor()->interface_class != 0xFF) {
        return 0;
    }
    printf("** USBSID-Pico found (interface %d) **\n", USBSID_INTERFACE);
    return new UsbSidDriver(intf);
}

void UsbSidDriver :: install(UsbInterface *intf)
{
    UsbDevice *dev = intf->getParentDevice();
    printf("Installing '%s %s'\n", dev->manufacturer, dev->product);
    host = dev->host;
    interface = intf;
    device = dev;

    if (usbsid_active) {
        printf("USBSID-Pico: second board ignored, one board supported.\n");
        return;
    }

    dev->set_configuration(dev->get_device_config()->config_value);

    int res = host->control_exchange(&device->control_pipe,
                                     c_usbsid_line_state, 8,
                                     temp_buffer, 0);
    if (res < 0) {
        printf("USBSID-Pico: SET_CONTROL_LINE_STATE failed: %d\n", res);
        return;
    }

    // find_endpoint() takes (attributes & 3) | direction: 0x02 = bulk OUT, 0x82 = bulk IN
    struct t_endpoint_descriptor *bout = interface->find_endpoint(0x02);
    struct t_endpoint_descriptor *bin  = interface->find_endpoint(0x82);
    if (!bout || !bin) {
        printf("USBSID-Pico: bulk endpoints missing.\n");
        return;
    }
    if ((bout->endpoint_address != USBSID_EP_OUT) || (bin->endpoint_address != USBSID_EP_IN)) {
        printf("USBSID-Pico: unexpected endpoints %02x/%02x.\n", bout->endpoint_address, bin->endpoint_address);
        return;
    }
    host->initialize_pipe(&bulk_out_pipe, device, bout);
    host->initialize_pipe(&bulk_in_pipe, device, bin);

    SemaphoreHandle_t lock = usbsid_lock();
    if (!lock || !xSemaphoreTake(lock, USBSID_LOCK_TICKS)) {
        printf("USBSID-Pico: lock unavailable.\n");
        return;
    }
    // Init sequence: UNMUTE, clock PAL (CONFIG 0x50, idx 1, no suspend)
    const uint8_t unmute[3] = { (USBSID_TYPE_COMMAND << 6) | USBSID_CMD_UNMUTE, 0, 0 };
    const uint8_t clock[6]  = { (USBSID_TYPE_COMMAND << 6) | USBSID_CMD_CONFIG, 0x50, 1, 0, 0, 0 };
    int r1 = sendPacket(unmute, sizeof(unmute));
    int r2 = sendPacket(clock, sizeof(clock));
    if ((r1 != (int)sizeof(unmute)) || (r2 != (int)sizeof(clock))) {
        printf("USBSID-Pico: init sequence failed (%d, %d).\n", r1, r2);
        xSemaphoreGive(lock);
        return;
    }
    registered = true;
    usbsid_active = this;
    xSemaphoreGive(lock);
    printf("USBSID-Pico ready\n");
}

void UsbSidDriver :: disable()
{
    // USB task (hub port change). No blocking: callers see absent from here on,
    // a send in flight ends on its own bulk_out error or timeout
    if (usbsid_active == this) {
        usbsid_active = NULL;
    }
    printf("USBSID-Pico disabled.\n");
}

void UsbSidDriver :: deinstall(UsbInterface *intf)
{
    // Wait for a send in flight before the instance is deleted
    if (registered && usbsid_mutex) {
        xSemaphoreTake(usbsid_mutex, portMAX_DELAY);
        if (usbsid_active == this) {
            usbsid_active = NULL;
        }
        registered = false;
        xSemaphoreGive(usbsid_mutex);
    }
    printf("USBSID-Pico deinstalled.\n");
}

int UsbSidDriver :: sendPacket(const uint8_t *pkt, int len)
{
    memcpy(USBSID_TX, pkt, len);
    return host->bulk_out(&bulk_out_pipe, USBSID_TX, len, USBSID_BULK_TIMEOUT);
}

/*********************************************************************
/ Public API
/*********************************************************************/
bool usbsid_present()
{
    return usbsid_active != NULL;
}

int usbsid_send(const uint8_t *pkt, int len)
{
    if ((len <= 0) || (len > USBSID_MAX_PACKET) || !usbsid_active) {
        return -1;
    }
    SemaphoreHandle_t lock = usbsid_lock();
    if (!lock || !xSemaphoreTake(lock, USBSID_LOCK_TICKS)) {
        return -1;
    }
    int res = -1;
    UsbSidDriver *drv = usbsid_active;
    if (drv) {
        res = drv->sendPacket(pkt, len);
    }
    xSemaphoreGive(lock);
    return res;
}

void usbsid_write(uint8_t reg, uint8_t val)
{
    // Byte count 0 = single write, as driver-repo USBSID_Write(reg, val)
    const uint8_t pkt[3] = { (USBSID_TYPE_WRITE << 6), reg, val };
    usbsid_send(pkt, sizeof(pkt));
}

void usbsid_command(uint8_t cmd)
{
    const uint8_t pkt[3] = { (uint8_t)((USBSID_TYPE_COMMAND << 6) | (cmd & 0x1F)), 0, 0 };
    usbsid_send(pkt, sizeof(pkt));
}

void usbsid_set_clock(bool ntsc)
{
    // CONFIG 0x50: clock index 1 = PAL, 2 = NTSC; byte 3 = suspend SIDs (0)
    const uint8_t pkt[6] = { (USBSID_TYPE_COMMAND << 6) | USBSID_CMD_CONFIG, 0x50,
                             (uint8_t)(ntsc ? 2 : 1), 0, 0, 0 };
    usbsid_send(pkt, sizeof(pkt));
}

/*********************************************************************
/ Packer for cycled writes
/*********************************************************************/
UsbSidPacker :: UsbSidPacker()
{
    groups = 0;
    packet_count = 0;
    write_count = 0;
    error_count = 0;
}

void UsbSidPacker :: add(uint8_t reg, uint8_t val, uint16_t cycles)
{
    uint8_t *g = &pkt[1 + 4 * groups];
    g[0] = reg;
    g[1] = val;
    g[2] = (uint8_t)(cycles >> 8);
    g[3] = (uint8_t)(cycles & 0xFF);
    groups++;
    write_count++;
    if (groups >= USBSID_MAX_CYCLED) {
        flush();
    }
}

void UsbSidPacker :: flush(void)
{
    if (!groups) {
        return;
    }
    int len = 1 + 4 * groups;
    // Low 6 bits = bytes after the header (len - 1)
    pkt[0] = (uint8_t)((USBSID_TYPE_CYCLED << 6) | (len - 1));
    if (usbsid_send(pkt, len) != len) {
        error_count++; // dropped
    }
    packet_count++;
    groups = 0;
}

/*********************************************************************
/ Developer menu test actions
/*********************************************************************/
static void usbsid_popup(SubsysCommand *cmd, const char *msg)
{
    if (cmd->user_interface) {
        cmd->user_interface->popup(msg, BUTTON_OK);
    } else {
        printf("%s\n", msg);
    }
}

// 3-byte packet for the test tone: COMMAND (b1 = cmd) or single WRITE (b1 = reg, b2 = val).
// A send that is not fully accepted counts as failed.
static void usbsid_tone_send(uint8_t type, uint8_t b1, uint8_t b2, int *fails)
{
    uint8_t pkt[3];
    if (type == USBSID_TYPE_COMMAND) {
        pkt[0] = (uint8_t)((USBSID_TYPE_COMMAND << 6) | (b1 & 0x1F));
        pkt[1] = 0;
        pkt[2] = 0;
    } else {
        pkt[0] = (USBSID_TYPE_WRITE << 6);
        pkt[1] = b1;
        pkt[2] = b2;
    }
    if (usbsid_send(pkt, 3) != 3) {
        (*fails)++;
    }
}

// SID 0 voice 1 setup for the arpeggio: freq = first note (no A4 blip), release 4
static void usbsid_voice_setup(UsbSidPacker *p)
{
    p->add(0x18, 0x0F, 8);
    p->add(0x00, 0x67, 8); // $1167, C4 PAL
    p->add(0x01, 0x11, 8);
    p->add(0x05, 0x09, 8);
    p->add(0x06, 0xF4, 8);
    p->add(0x04, 0x11, 8);
}

// C major arpeggio, PAL frequency values (C4 E4 G4 C5 E5 G5 C6)
static const uint16_t usbsid_arp_notes[16] = {
    0x1167, 0x15ED, 0x1A13, 0x22CE, 0x2BDA, 0x3426, 0x459C, 0x3426,
    0x2BDA, 0x22CE, 0x1A13, 0x15ED, 0x1167, 0x15ED, 0x1A13, 0x22CE };

#define USBSID_NOTE_CYCLES 19705
#define USBSID_FADE_CYCLES 60000 // fits uint16_t

class UsbSidTests : public ObjectWithMenu
{
    struct {
        Action *tone;
        Action *arpeggio;
        Action *mute;
    } myActions;
public:
    UsbSidTests() { }

    static SubsysResultCode_e S_tone(SubsysCommand *cmd);
    static SubsysResultCode_e S_arpeggio(SubsysCommand *cmd);
    static SubsysResultCode_e S_mute(SubsysCommand *cmd);

    // from ObjectWithMenu
    void create_task_items(void);
};

void UsbSidTests :: create_task_items(void)
{
    TaskCategory *dev = TasksCollection :: getCategory("Developer", 999);

    myActions.tone     = new Action("USBSID: Test tone", UsbSidTests :: S_tone, (int)this, 0);
    myActions.arpeggio = new Action("USBSID: Cycled arpeggio", UsbSidTests :: S_arpeggio, (int)this, 0);
    myActions.mute     = new Action("USBSID: Mute", UsbSidTests :: S_mute, (int)this, 0);

    dev->append(myActions.tone);
    dev->append(myActions.arpeggio);
    dev->append(myActions.mute);
}

SubsysResultCode_e UsbSidTests :: S_tone(SubsysCommand *cmd)
{
    if (!usbsid_present()) {
        usbsid_popup(cmd, "No USBSID-Pico");
        return SSRET_OK;
    }
    int fails = 0;
    usbsid_tone_send(USBSID_TYPE_COMMAND, USBSID_CMD_UNMUTE, 0, &fails);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x18, 0x0F, &fails);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x00, 0x45, &fails); // $1D45, 440 Hz PAL
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x01, 0x1D, &fails);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x05, 0x09, &fails);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x06, 0xF0, &fails);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x04, 0x11, &fails); // triangle, gate on
    vTaskDelay(configTICK_RATE_HZ);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x04, 0x10, &fails); // gate off
    vTaskDelay(configTICK_RATE_HZ / 2);
    usbsid_tone_send(USBSID_TYPE_WRITE, 0x18, 0x00, &fails);

    char msg[48];
    if (fails) {
        sprintf(msg, "Played, %d of 10 sends failed", fails);
    } else {
        strcpy(msg, "Played");
    }
    usbsid_popup(cmd, msg);
    return SSRET_OK;
}

SubsysResultCode_e UsbSidTests :: S_arpeggio(SubsysCommand *cmd)
{
    if (!usbsid_present()) {
        usbsid_popup(cmd, "No USBSID-Pico");
        return SSRET_OK;
    }
    usbsid_command(USBSID_CMD_UNMUTE);
    UsbSidPacker p;
    usbsid_voice_setup(&p);
    for (int i = 0; i < 16; i++) {
        p.add(0x00, (uint8_t)(usbsid_arp_notes[i] & 0xFF), USBSID_NOTE_CYCLES);
        p.add(0x01, (uint8_t)(usbsid_arp_notes[i] >> 8), 8);
    }
    p.add(0x04, 0x10, USBSID_NOTE_CYCLES); // gate off
    p.add(0x18, 0x0F, USBSID_FADE_CYCLES); // unchanged volume, pads the release
    p.add(0x18, 0x00, USBSID_FADE_CYCLES); // volume off after release
    p.flush();

    char msg[64];
    sprintf(msg, "Sent %d writes in %d packets, %d errors", p.writes(), p.packets(), p.errors());
    usbsid_popup(cmd, msg);
    return SSRET_OK;
}

SubsysResultCode_e UsbSidTests :: S_mute(SubsysCommand *cmd)
{
    if (!usbsid_present()) {
        usbsid_popup(cmd, "No USBSID-Pico");
        return SSRET_OK;
    }
    usbsid_command(USBSID_CMD_MUTE);
    return SSRET_OK;
}

static UsbSidTests *usbsidTests;
static void usbsid_tests_init(void *_a, void *_b)
{
    usbsid_lock();
    usbsidTests = new UsbSidTests();
}
InitFunction usbsid_tests_init_func("USBSID Tests", usbsid_tests_init, NULL, NULL, 72);
