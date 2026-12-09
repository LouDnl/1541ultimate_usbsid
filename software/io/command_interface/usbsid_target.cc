#include "usbsid_target.h"
#include "usb_usbsid.h"
#include <string.h>

// Create and register; link after command_intf.cc, its constructor clears all targets
UsbSidTarget usbsid_target(USBSID_TARGET_ID);

static Message c_message_usbsid_identification = { 18, true, (uint8_t *)"USBSID TARGET V1.0" };
static Message c_status_usbsid_no_device       = { 12, true, (uint8_t *)"81,NO DEVICE" };
static Message c_status_usbsid_bad_length      = { 13, true, (uint8_t *)"82,BAD LENGTH" };
static Message c_status_usbsid_usb_error       = { 12, true, (uint8_t *)"83,USB ERROR" };
static Message c_status_usbsid_timeout         = { 10, true, (uint8_t *)"84,TIMEOUT" };

UsbSidTarget :: UsbSidTarget(int id)
{
    command_targets[id] = this;
    data_message.length = 0;
    data_message.last_part = true;
    data_message.message = new uint8_t[USBSID_MAX_PACKET];
}

UsbSidTarget :: ~UsbSidTarget()
{
    delete[] data_message.message;
}

// Maps usbsid_transfer() error to status text
static Message *usbsid_error_status(int res)
{
    switch (res) {
        case USBSID_ERR_NO_DEVICE:
            return &c_status_usbsid_no_device;
        case USBSID_ERR_LENGTH:
            return &c_status_usbsid_bad_length;
        case USBSID_ERR_IN:
            return &c_status_usbsid_timeout;
        default:
            return &c_status_usbsid_usb_error; // lock timeout counts as failed OUT
    }
}

void UsbSidTarget :: cmd_send(Message *command, Message **status)
{
    // Bytes 0-1: target, command; packet follows
    int len = command->length - 2;
    if ((len < 1) || (len > USBSID_MAX_PACKET)) {
        *status = &c_status_usbsid_bad_length;
        return;
    }
    int res = usbsid_transfer(command->message + 2, len, NULL, 0, 0);
    *status = (res < 0) ? usbsid_error_status(res) : &c_status_ok;
}

void UsbSidTarget :: cmd_xfer(Message *command, Message **reply, Message **status)
{
    // Bytes 0-2: target, command, reply length; packet follows
    int len = command->length - 3;
    int n = (command->length >= 3) ? command->message[2] : 0;
    if ((len < 1) || (len > USBSID_MAX_PACKET) || (n < 1) || (n > USBSID_MAX_PACKET)) {
        *status = &c_status_usbsid_bad_length;
        return;
    }
    int res = usbsid_transfer(command->message + 3, len, data_message.message, n, USBSID_TARGET_TIMEOUT_MS);
    if (res < 0) {
        *status = usbsid_error_status(res);
        return;
    }
    data_message.length = res;
    data_message.last_part = true;
    *reply  = &data_message;
    *status = &c_status_ok;
}

void UsbSidTarget :: cmd_recv(Message *command, Message **reply, Message **status)
{
    // Bytes 0-3: target, command, reply length, wait; no packet
    if (command->length != 4) {
        *status = &c_status_usbsid_bad_length;
        return;
    }
    int n = command->message[2];
    int t = command->message[3];
    if ((n < 1) || (n > USBSID_MAX_PACKET) || (t < 1)) {
        *status = &c_status_usbsid_bad_length;
        return;
    }
    int res = usbsid_transfer(NULL, 0, data_message.message, n, t * USBSID_TARGET_RECV_UNIT_MS);
    if (res < 0) {
        *status = usbsid_error_status(res);
        return;
    }
    data_message.length = res;
    data_message.last_part = true;
    *reply  = &data_message;
    *status = &c_status_ok;
}

void UsbSidTarget :: parse_command(Message *command, Message **reply, Message **status)
{
    *reply  = &c_message_empty;
    *status = &c_status_unknown_command;

    // Command under 2 bytes: message[1] is stale FIFO content
    if (command->length < 2) {
        return;
    }

    switch (command->message[1]) {
        case USBSID_TCMD_IDENTIFY:
            *reply  = &c_message_usbsid_identification;
            *status = &c_status_ok;
            break;
        case USBSID_TCMD_PRESENT:
            data_message.message[0] = usbsid_present() ? 1 : 0;
            data_message.length = 1;
            data_message.last_part = true;
            *reply  = &data_message;
            *status = &c_status_ok;
            break;
        case USBSID_TCMD_SEND:
            cmd_send(command, status);
            break;
        case USBSID_TCMD_XFER:
            cmd_xfer(command, reply, status);
            break;
        case USBSID_TCMD_RECV:
            cmd_recv(command, reply, status);
            break;
        default:
            break;
    }
}
