#ifndef USB_USBSID_H
#define USB_USBSID_H

#include "usb_base.h"
#include "usb_device.h"

// USBSID-Pico vendor interface (CDC-like data path on interface 4)
#define USBSID_VID           0xCAFE
#define USBSID_PID           0x4011
#define USBSID_INTERFACE     4
#define USBSID_EP_OUT        0x04
#define USBSID_EP_IN         0x84
#define USBSID_MAX_PACKET    64

// Byte 0 of every packet: (type << 6) | low 6 bits
#define USBSID_TYPE_WRITE    0
#define USBSID_TYPE_CYCLED   2
#define USBSID_TYPE_COMMAND  3

// Commands, low 5 bits of byte 0 when type is COMMAND
#define USBSID_CMD_MUTE      12
#define USBSID_CMD_UNMUTE    13
#define USBSID_CMD_RESET_SID 14
#define USBSID_CMD_CONFIG    18

// Cycled writes per packet: 1 header byte + 15 groups of 4 bytes = 61 bytes
#define USBSID_MAX_CYCLED    15

class UsbSidDriver : public UsbDriver
{
    uint8_t temp_buffer[16];

    UsbBase   *host;
    UsbDevice *device;
    UsbInterface *interface;

    struct t_pipe bulk_out_pipe;
    struct t_pipe bulk_in_pipe;

    bool registered; // true when this instance is the active board
public:
    static UsbDriver *test_driver(UsbInterface *intf);

    UsbSidDriver(UsbInterface *intf);
    ~UsbSidDriver();

    void install(UsbInterface *intf);
    void deinstall(UsbInterface *intf);
    void disable(void);

    // One bulk OUT transfer; caller holds the USBSID mutex
    int sendPacket(const uint8_t *pkt, int len);
};

// True while a USBSID-Pico is installed
bool usbsid_present();

// One bulk OUT packet (max 64 bytes). Returns the bulk_out result
// (bytes sent), or -1 when no board is present or the lock times out.
int  usbsid_send(const uint8_t *pkt, int len);

// Single plain write; reg = (sid << 5) | r
void usbsid_write(uint8_t reg, uint8_t val);

// COMMAND packet with 2 zero bytes, e.g. USBSID_CMD_MUTE
void usbsid_command(uint8_t cmd);

// CONFIG clock: PAL or NTSC, SIDs not suspended
void usbsid_set_clock(bool ntsc);

// Collects cycled writes into packets of up to 15 groups
class UsbSidPacker
{
    uint8_t pkt[USBSID_MAX_PACKET];
    int groups;
    int packet_count;
    int write_count;
    int error_count;
public:
    UsbSidPacker();

    // Appends reg, val, cycles (delay before this write); sends at 15 groups
    void add(uint8_t reg, uint8_t val, uint16_t cycles);
    // Sends the partial packet, if any
    void flush(void);

    int packets(void) { return packet_count; }
    int writes(void)  { return write_count; }
    int errors(void)  { return error_count; }
};

#endif
