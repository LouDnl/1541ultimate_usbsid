#ifndef USBSID_TARGET_H
#define USBSID_TARGET_H

#include <stdint.h>
#include "command_intf.h"

// UCI target for USBSID-Pico config packets; packets pass through as is
#define USBSID_TARGET_ID        0x07

#define USBSID_TCMD_IDENTIFY    0x01
#define USBSID_TCMD_PRESENT     0x02
#define USBSID_TCMD_SEND        0x10 // packet (1-64 bytes)
#define USBSID_TCMD_XFER        0x11 // reply length n (1-64), packet (1-64 bytes)
#define USBSID_TCMD_RECV        0x12 // reply length n (1-64), wait t (1-255) x 10 ms

// Wait per IN attempt for XFER reply
#define USBSID_TARGET_TIMEOUT_MS 250
// RECV wait unit
#define USBSID_TARGET_RECV_UNIT_MS 10

class UsbSidTarget : CommandTarget
{
    Message data_message;
    void cmd_send(Message *command, Message **status);
    void cmd_xfer(Message *command, Message **reply, Message **status);
    void cmd_recv(Message *command, Message **reply, Message **status);
public:
    UsbSidTarget(int id);
    ~UsbSidTarget();

    void parse_command(Message *command, Message **reply, Message **status);
};

#endif
