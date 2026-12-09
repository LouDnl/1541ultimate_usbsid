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
#define USBSID_OUT_PACKETS   8                                    // packets per cycled OUT transfer
#define USBSID_MAX_OUT       (USBSID_OUT_PACKETS * USBSID_MAX_PACKET)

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
    // Bulk IN of exactly len bytes (max 64), timeout in 8 kHz units; caller holds USBSID mutex
    int recvPacket(uint8_t *buf, int len, int timeout, int retries);
};

// True while a USBSID-Pico is installed
bool usbsid_present();

// One bulk OUT transfer (max USBSID_MAX_OUT bytes). Returns the bulk_out result
// (bytes sent), or -1 when no board is present or the lock times out.
int  usbsid_send(const uint8_t *pkt, int len);

// usbsid_transfer() errors
#define USBSID_ERR_NO_DEVICE -1 // no board
#define USBSID_ERR_OUT       -2 // lock timeout, bulk OUT failed or short
#define USBSID_ERR_IN        -3 // reply missing, short or IN error
#define USBSID_ERR_LENGTH    -4 // out_len or in_len outside range

// Bulk OUT of out (1-64 bytes) as own transfer, then bulk IN of exactly
// in_len bytes (1-64) unless in is NULL or in_len is 0. Holds USBSID lock
// over both: no other packet gets between them. Drains ZLP after
// 64 byte reply; after send only or failed read, drains late data before
// OUT. timeout_ms per IN attempt (1-8191), one retry after failed attempt.
// out_len 0: read only (in_len 1-64), no drain before, no retry; failed
// read leaves late reply readable, full read clears late data mark.
// Returns bytes read (0 when send only) or USBSID_ERR_*.
// Does not flush UsbSidPacker: its owner flushes pending writes first.
int  usbsid_transfer(const uint8_t *out, int out_len, uint8_t *in, int in_len, int timeout_ms);

// Single plain write; reg = (sid << 5) | r
void usbsid_write(uint8_t reg, uint8_t val);

// COMMAND packet with 2 zero bytes, e.g. USBSID_CMD_MUTE
void usbsid_command(uint8_t cmd);

// CONFIG clock: PAL or NTSC, SIDs not suspended
void usbsid_set_clock(bool ntsc);

// Collects cycled writes into packets of up to 15 groups
class UsbSidPacker
{
    uint8_t pkt[USBSID_MAX_OUT]; // full packets of 64 bytes, then the open one
    int npk;                     // closed full packets in pkt
    int groups;
    int packet_count;
    int write_count;
    int error_count;
public:
    UsbSidPacker();

    // Appends reg, val, cycles (delay before this write); sends at 15 groups
    // per packet, up to USBSID_OUT_PACKETS packets per transfer
    void add(uint8_t reg, uint8_t val, uint16_t cycles);
    // Sends everything queued, last packet may be partial
    void flush(void);

    int packets(void) { return packet_count; }
    int writes(void)  { return write_count; }
    int errors(void)  { return error_count; }
};

#endif
