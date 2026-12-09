// SID trace probe: dumps raw SID trace records to UDP and/or a file.
// Records are not interpreted here, the PC harness decodes them.
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#include "u64.h"
#include "network_interface.h"
#include "socket.h"
#include "netdb.h"
#include "config.h"
#include "filemanager.h"
#include "init_function.h"
#include "itu.h"
#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "task.h"
#include "usb_usbsid.h"

#define CFG_STRP_OUTPUT  0x01
#define CFG_STRP_DEST    0x02
#define CFG_STRP_PATH    0x03
#define CFG_STRP_ENABLE  0x04
#define CFG_STRP_PPRIO   0x05
#define CFG_STRP_PMODE   0x06
#define CFG_STRP_MAP     0x07
#define CFG_STRP_LAT     0x08

#define STRP_OUT_OFF   0
#define STRP_OUT_UDP   1
#define STRP_OUT_FILE  2
#define STRP_OUT_BOTH  3
#define STRP_OUT_USB   4
#define STRP_OUT_USB_UDP 5

#define STRP_PKT_HELLO 1
#define STRP_PKT_DATA  2
#define STRP_PKT_END   3
#define STRP_PKT_STATS 4
#define STRP_PKT_INFO  5

#define STRP_PRIO_NORMAL    0
#define STRP_PRIO_REALTIME  1
#define STRP_PMODE_TICK     0
#define STRP_PMODE_YIELD    1

#define STRP_RING_RECORDS   65536
#define STRP_RING_MASK      (STRP_RING_RECORDS - 1)
#define STRP_BUSY_POPS      32
#define STRP_BUSY_LOOPS     200
#define STRP_HIST_BUCKETS   17
#define STRP_OVF_MAX        64
#define STRP_STATS_VERSION  4
#define STRP_STATS_FIXED    (4 * (4 + STRP_HIST_BUCKETS + 5))
#define STRP_STATS_USB      (4 * 6)
#define STRP_STATS_MAX      (STRP_STATS_FIXED + 8 * STRP_OVF_MAX + STRP_STATS_USB)

#define STRP_BATCH_MAX    240
#define STRP_BATCH_LOOPS  4
#define STRP_LOG_RECORDS  (1024 * 1024)
#define STRP_HDR_SIZE     16
#define STRP_FPGA_XC7A50T 2
#define STRP_MAX_POPS     2048
#define STRP_FILE_CHUNK   4096
#define STRP_INFO_SIZE    24
#define STRP_INFO_MS      1000
#define STRP_USB_MAXDELAY 0xFFFF
#define STRP_USB_FILLER   0x1E
#define STRP_USB_WAIT     2000  // ticks for the final USB drain at stop
#define STRP_USB_ABORT    1000  // ticks after the abort request

static const char *strp_outputs[] = { "Off", "UDP", "File", "UDP + File", "USBSID", "USBSID + UDP" };
static const char *strp_pprios[] = { "Normal", "Realtime" };
static const char *strp_pmodes[] = { "Tick", "Yield when busy" };

static struct t_cfg_definition strp_cfg[] = {
    { CFG_STRP_OUTPUT, CFG_TYPE_ENUM,   "Output",       "%s", strp_outputs, 0, 5,   0 },
    { CFG_STRP_DEST,   CFG_TYPE_STRING, "Send to",      "%s", NULL,         0, 36, (int)"192.168.0.50:11010" },
    { CFG_STRP_PATH,   CFG_TYPE_STRING, "File path",    "%s", NULL,         0, 36, (int)"/Usb0/sidtrace.bin" },
    { CFG_STRP_ENABLE, CFG_TYPE_VALUE,  "Enable value", "%d", NULL,         0, 255, 1 },
    { CFG_STRP_PPRIO,  CFG_TYPE_ENUM,   "Poll priority", "%s", strp_pprios, 0, 1,  STRP_PRIO_REALTIME },
    { CFG_STRP_PMODE,  CFG_TYPE_ENUM,   "Poll mode",    "%s", strp_pmodes,  0, 1,  STRP_PMODE_YIELD },
    { CFG_STRP_MAP,    CFG_TYPE_STRING, "USBSID SID map", "%s", NULL,       0, 8,  (int)"0123" },
    { CFG_STRP_LAT,    CFG_TYPE_VALUE,  "USBSID latency (cycles)", "%d", NULL, 1000, 1000000, 5000 },
    { CFG_TYPE_END,    CFG_TYPE_END,    "",             "",   NULL,         0, 0,   0 } };

class SidTraceProbe
{
    ConfigStore *cfg;
    TaskHandle_t task_handle;

    bool running;
    bool use_udp;
    bool use_file;
    int sock;
    struct sockaddr_in dest;
    char path[40];
    int active_mode;
    char active_dest[40];
    char active_path[40];

    uint32_t seq;
    uint32_t *batch;
    int batch_n;
    int batch_loops;

    uint32_t *log;
    uint32_t log_n;
    uint8_t hello[8];

    uint32_t total_records;
    uint32_t overflow_events;
    uint32_t full_loops;
    uint32_t max_count;
    uint32_t udp_send_errors;
    uint32_t log_dropped;

    // Ring: producer = poll task, consumer = sender task.
    uint32_t *ring;
    volatile uint32_t ring_head;
    volatile uint32_t ring_tail;
    TaskHandle_t poll_handle;
    volatile bool poll_stop;
    volatile bool poll_done;
    int active_pprio;
    int active_pmode;

    // Poll task statistics, written by the poll task only.
    uint16_t last_ms;
    uint32_t passes;
    uint32_t hist[STRP_HIST_BUCKETS];
    uint32_t max_popped;
    uint32_t max_ring_fill;
    uint32_t ring_dropped;
    uint32_t full_passes;
    uint32_t n_ovf;
    uint16_t ovf[STRP_OVF_MAX][4];

    // USBSID output: second ring consumer, own task
    bool use_usb;
    char active_map[9];
    uint8_t usb_map[4];
    uint32_t usb_lat; // latency D in cycles: board buffer depth
    volatile uint32_t ring_tail_usb;
    TaskHandle_t usb_handle;
    volatile bool usb_stop;
    volatile bool usb_reset_req; // C64 reset seen: reset the board's SIDs behind queued writes
    volatile bool usb_abort;
    volatile bool usb_done;
    UsbSidPacker *packer;
    uint32_t usb_pending;
    bool usb_first;
    bool usb_dead;
    volatile uint32_t usb_writes;
    volatile uint32_t usb_packets;
    volatile uint32_t usb_errors;
    volatile uint32_t usb_filler;
    volatile uint32_t usb_max_send_ms;
    volatile uint32_t usb_max_send_ms_sec;
    uint32_t ring_max_fill_usb;
    uint16_t info_last_ms;
    uint32_t info_ms;
    uint32_t info_acc_ms;

    static void S_task(void *context);
    static void S_poll_task(void *context);
    static void S_usb_task(void *context);
    void task();
    void pollTask();
    void usbTask();
    bool usbDrain();
    void usbConvert(uint32_t rec);
    void usbAdd(uint8_t reg, uint8_t val, uint16_t cycles);
    void usbFlush();
    void usbAfterSend(uint16_t t0);
    void parseMap(const char *m);
    uint32_t oldestTail(uint32_t head);
    void sendInfo();
    void start();
    void stop();
    uint32_t pass();
    void consume();
    int buildStats(uint8_t *out);
    bool openSocket(const char *dest_str);
    void fillHeader(uint8_t *h, uint8_t type, uint8_t status, uint16_t nrec);
    void sendPacket(uint8_t type, uint8_t status, const void *body, int body_len, int nrec);
    void flushBatch(uint8_t status);
    void writeLog(const uint8_t *end_body, const uint8_t *stats_body, int stats_len);
public:
    void requestUsbReset() { if (running && use_usb) usb_reset_req = true; }
    SidTraceProbe();
    ~SidTraceProbe() {}
};

SidTraceProbe :: SidTraceProbe()
{
    task_handle = NULL;
    running = false;
    use_udp = false;
    use_file = false;
    sock = -1;
    active_mode = STRP_OUT_OFF;
    ring = NULL;
    ring_head = ring_tail = 0;
    poll_handle = NULL;
    poll_stop = false;
    poll_done = true;
    active_pprio = active_pmode = 0;
    last_ms = 0;
    passes = max_popped = max_ring_fill = ring_dropped = full_passes = n_ovf = 0;
    memset(hist, 0, sizeof(hist));
    memset(ovf, 0, sizeof(ovf));
    use_usb = false;
    active_map[0] = 0;
    parseMap(NULL);
    usb_lat = 5000;
    ring_tail_usb = 0;
    usb_handle = NULL;
    usb_stop = false;
    usb_abort = false;
    usb_done = true;
    packer = NULL;
    usb_pending = 0;
    usb_first = true;
    usb_dead = false;
    usb_writes = usb_packets = usb_errors = usb_filler = 0;
    usb_max_send_ms = usb_max_send_ms_sec = ring_max_fill_usb = 0;
    info_last_ms = 0;
    info_ms = info_acc_ms = 0;
    active_dest[0] = 0;
    active_path[0] = 0;
    memset(&dest, 0, sizeof(dest));
    path[0] = 0;
    seq = 0;
    batch = NULL;
    batch_n = 0;
    batch_loops = 0;
    log = NULL;
    log_n = 0;
    memset(hello, 0, sizeof(hello));
    total_records = overflow_events = full_loops = 0;
    max_count = udp_send_errors = log_dropped = 0;

    cfg = ConfigManager :: getConfigManager()->register_store(0x53545250, "SID Trace Probe", strp_cfg, NULL);
    cfg->effectuate();

    if (xTaskCreate(SidTraceProbe :: S_task, "SID Trace Probe", configMINIMAL_STACK_SIZE * 4,
                    this, PRIO_NETSERVICE, &task_handle) != pdPASS) {
        task_handle = NULL;
        puts("Could not create SID trace probe task");
    }
}

static SidTraceProbe *sidTraceProbe;

// Called by C64::reset: resets the board's SIDs, as a C64 reset resets a real SID.
void sid_trace_probe_c64_reset(void)
{
    if (sidTraceProbe) {
        sidTraceProbe->requestUsbReset();
    }
}

static void init(void *_a, void *_b)
{
    sidTraceProbe = new SidTraceProbe();
}
InitFunction sid_trace_probe_init_func("SID Trace Probe", init, NULL, NULL, 71);

void SidTraceProbe :: S_task(void *context)
{
    ((SidTraceProbe *)context)->task();
}

void SidTraceProbe :: task()
{
    // Seeded from config: UDP and file outputs never autostart. A saved USB
    // output starts once the board is enumerated.
    int boot_mode = cfg->get_value(CFG_STRP_OUTPUT);
    bool prev_wanted = boot_mode != STRP_OUT_OFF;
    bool boot_pending = (boot_mode == STRP_OUT_USB) || (boot_mode == STRP_OUT_USB_UDP);
    uint16_t boot_seen = 0; // ms timer when the board was first seen
    bool retry = false; // start refused while the previous USB or poll task ran
    while (1) {
        vTaskDelay(1);
        int mode = cfg->get_value(CFG_STRP_OUTPUT);
        bool wanted = mode != STRP_OUT_OFF;
        if (running) {
            const char *d = cfg->get_string(CFG_STRP_DEST);
            const char *p = cfg->get_string(CFG_STRP_PATH);
            const char *m = cfg->get_string(CFG_STRP_MAP);
            bool changed = (mode != active_mode) ||
                           strncmp(d ? d : "", active_dest, 36) ||
                           strncmp(p ? p : "", active_path, 36) ||
                           strncmp(m ? m : "", active_map, 8) ||
                           (cfg->get_value(CFG_STRP_PPRIO) != active_pprio) ||
                           (cfg->get_value(CFG_STRP_PMODE) != active_pmode) ||
                           ((uint32_t)cfg->get_value(CFG_STRP_LAT) != usb_lat);
            if (!wanted || changed) {
                stop();
                if (wanted) {
                    start();
                    retry = !running && (!usb_done || !poll_done);
                }
            }
        } else if (wanted && boot_pending && usbsid_present()) {
            // Let the board finish enumerating before the first start
            if (!boot_seen) {
                boot_seen = getMsTimer() | 1;
            } else if ((uint16_t)(getMsTimer() - boot_seen) > 1500) {
                boot_pending = false;
                start();
                retry = !running && (!usb_done || !poll_done);
            }
        } else if (wanted && (!prev_wanted || (retry && usb_done && poll_done))) {
            boot_pending = false;
            start();
            retry = !running && (!usb_done || !poll_done);
        }
        if (!wanted) {
            retry = false;
            boot_pending = false;
        }
        prev_wanted = wanted;
        if (running) {
            consume();
        }
    }
}

bool SidTraceProbe :: openSocket(const char *dest_str)
{
    char host[40] = {0};
    strncpy(host, dest_str, 36);
    int port = 11010;
    for (int i = 0; host[i]; i++) {
        if (host[i] == ':') {
            host[i] = 0;
            sscanf(host + i + 1, "%d", &port);
            break;
        }
    }
    if (!host[0] || (port <= 0) || (port > 65535)) {
        printf("STRP: bad destination '%s'\n", dest_str);
        return false;
    }

    int error;
    struct hostent my_host, *ret_host;
    char buffer[128];
    gethostbyname_r(host, &my_host, buffer, 128, &ret_host, &error);
    if (!ret_host) {
        printf("STRP: host '%s' could not be resolved\n", host);
        return false;
    }
    uint32_t *addrs = (uint32_t *)*(ret_host->h_addr_list);

    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        sock = -1;
        printf("STRP: error opening socket\n");
        return false;
    }
    NetworkInterface *intf = NetworkInterface :: getInterface(0);
    if (intf && intf->is_link_up() && !intf->bindSocket(sock)) {
        printf("STRP: could not bind socket to wired interface\n");
    }
    memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_addr.s_addr = addrs[0];
    dest.sin_port = htons(port);
    return true;
}

void SidTraceProbe :: fillHeader(uint8_t *h, uint8_t type, uint8_t status, uint16_t nrec)
{
    uint32_t ticks = (uint32_t)xTaskGetTickCount();
    h[0] = 'S'; h[1] = 'T'; h[2] = 'R'; h[3] = 'P';
    h[4] = type;
    h[5] = status;
    h[6] = nrec & 0xFF;
    h[7] = nrec >> 8;
    h[8] = seq & 0xFF;
    h[9] = (seq >> 8) & 0xFF;
    h[10] = (seq >> 16) & 0xFF;
    h[11] = (seq >> 24) & 0xFF;
    h[12] = ticks & 0xFF;
    h[13] = (ticks >> 8) & 0xFF;
    h[14] = (ticks >> 16) & 0xFF;
    h[15] = (ticks >> 24) & 0xFF;
}

// Sends header + body in one datagram. Errors only counted, never retried.
void SidTraceProbe :: sendPacket(uint8_t type, uint8_t status, const void *body, int body_len, int nrec)
{
    if (!use_udp || (sock < 0)) {
        return;
    }
    uint8_t pkt[STRP_HDR_SIZE + 4 * STRP_BATCH_MAX + 32];
    if (body_len > (int)(sizeof(pkt) - STRP_HDR_SIZE)) {
        return;
    }
    fillHeader(pkt, type, status, nrec);
    memcpy(pkt + STRP_HDR_SIZE, body, body_len);
    seq++;
    if (sendto(sock, pkt, STRP_HDR_SIZE + body_len, 0, (const struct sockaddr *)&dest, sizeof(dest)) < 0) {
        udp_send_errors++;
    }
}

void SidTraceProbe :: flushBatch(uint8_t status)
{
    if (batch_n > 0) {
        sendPacket(STRP_PKT_DATA, status, batch, batch_n * 4, batch_n);
    }
    batch_n = 0;
    batch_loops = 0;
}

void SidTraceProbe :: start()
{
    if (getFpgaType() != STRP_FPGA_XC7A50T) {
        printf("STRP: trace needs XC7A50T bitstream\n");
        return;
    }
    if (!usb_done) {
        printf("STRP: previous USB task still running, not started\n");
        return;
    }
    if (!poll_done) {
        printf("STRP: previous poll task still running, not started\n");
        return;
    }
    int mode = cfg->get_value(CFG_STRP_OUTPUT);
    use_udp = (mode == STRP_OUT_UDP) || (mode == STRP_OUT_BOTH) || (mode == STRP_OUT_USB_UDP);
    use_file = (mode == STRP_OUT_FILE) || (mode == STRP_OUT_BOTH);
    use_usb = (mode == STRP_OUT_USB) || (mode == STRP_OUT_USB_UDP);
    uint8_t enable_value = (uint8_t)cfg->get_value(CFG_STRP_ENABLE);
    const char *d = cfg->get_string(CFG_STRP_DEST);
    const char *p = cfg->get_string(CFG_STRP_PATH);

    active_mode = mode;
    active_pprio = cfg->get_value(CFG_STRP_PPRIO);
    active_pmode = cfg->get_value(CFG_STRP_PMODE);
    strncpy(active_dest, d ? d : "", 36);
    active_dest[36] = 0;
    strncpy(active_path, p ? p : "", 36);
    active_path[36] = 0;
    const char *m = cfg->get_string(CFG_STRP_MAP);
    strncpy(active_map, m ? m : "", 8);
    active_map[8] = 0;
    parseMap(active_map);
    usb_lat = (uint32_t)cfg->get_value(CFG_STRP_LAT);

    seq = 0;
    batch_n = 0;
    batch_loops = 0;
    log_n = 0;
    total_records = overflow_events = full_loops = 0;
    max_count = udp_send_errors = log_dropped = 0;
    ring_head = ring_tail = ring_tail_usb = 0;
    usb_pending = 0;
    usb_first = true;
    usb_dead = false;
    usb_stop = usb_abort = false;
    usb_reset_req = false;
    usb_writes = usb_packets = usb_errors = usb_filler = 0;
    usb_max_send_ms = usb_max_send_ms_sec = ring_max_fill_usb = 0;
    info_ms = info_acc_ms = 0;
    info_last_ms = getMsTimer();
    passes = max_popped = max_ring_fill = ring_dropped = full_passes = n_ovf = 0;
    memset(hist, 0, sizeof(hist));
    memset(ovf, 0, sizeof(ovf));

    // Left over when a USB task outlived the previous stop
    if (packer) {
        delete packer;
        packer = NULL;
    }
    if (ring) {
        free(ring);
        ring = NULL;
    }
    ring = (uint32_t *)malloc(STRP_RING_RECORDS * 4);
    if (!ring) {
        printf("STRP: ring malloc failed, not started\n");
        return;
    }

    // Snapshot before anything is written.
    uint16_t count_before = C64_SIDTRACE_COUNT;
    uint8_t status_before = C64_SIDTRACE_STATUS;
    uint8_t enable_before = C64_SIDTRACE_ENABLE;

    // Resolve and open before the trace is enabled.
    if (use_udp) {
        if (!openSocket(active_dest)) {
            use_udp = false;
        }
    }
    if (use_udp) {
        batch = (uint32_t *)malloc(STRP_BATCH_MAX * 4);
        if (!batch) {
            printf("STRP: batch malloc failed, UDP off\n");
            use_udp = false;
        }
    }
    if (use_file) {
        strncpy(path, active_path, 36);
        path[36] = 0;
        log = path[0] ? (uint32_t *)malloc(STRP_LOG_RECORDS * 4) : NULL;
        if (!log) {
            printf("STRP: file log disabled (malloc or path)\n");
            use_file = false;
        }
    }
    if (use_usb && !usbsid_present()) {
        printf("STRP: no USBSID-Pico\n");
        use_usb = false;
    }
    if (use_usb) {
        packer = new UsbSidPacker();
    }
    if (!use_udp && !use_file && !use_usb) {
        printf("STRP: no usable output, not started\n");
        free(ring);
        ring = NULL;
        if (batch) {
            free(batch);
            batch = NULL;
        }
        if (log) {
            free(log);
            log = NULL;
        }
        if (sock >= 0) {
            lwip_close(sock);
            sock = -1;
        }
        return;
    }

    if (use_usb) {
        usbsid_command(USBSID_CMD_RESET_SID); // clears SIDs a previous run left sounding
        usbsid_command(USBSID_CMD_UNMUTE);
        usbsid_set_clock((C64_VIDEOFORMAT & 0x08) != 0); // bit 3: NTSC clock ref
    }

    C64_SIDTRACE_ENABLE = enable_value;
    C64_SIDTRACE_STATUS = SIDTRACE_STAT_OVERFLOW;

    uint16_t count_after = C64_SIDTRACE_COUNT;
    uint8_t status_after = C64_SIDTRACE_STATUS;
    uint8_t enable_after = C64_SIDTRACE_ENABLE;

    hello[0] = (count_before > 255) ? 255 : (uint8_t)count_before;
    hello[1] = status_before;
    hello[2] = enable_before;
    hello[3] = enable_value;
    hello[4] = (count_after > 255) ? 255 : (uint8_t)count_after;
    hello[5] = status_after;
    hello[6] = enable_after;
    hello[7] = C64_CORE_VERSION;
    sendPacket(STRP_PKT_HELLO, status_after, hello, 8, 0);

    running = true;
    poll_stop = false;
    poll_done = false;
    last_ms = getMsTimer();
    if (xTaskCreate(SidTraceProbe :: S_poll_task, "SID Trace Poll", configMINIMAL_STACK_SIZE, this,
                    (active_pprio == STRP_PRIO_REALTIME) ? PRIO_REALTIME : PRIO_POLL, &poll_handle) != pdPASS) {
        printf("STRP: could not create poll task\n");
        poll_handle = NULL;
        poll_done = true;
        stop();
        return;
    }
    if (use_usb) {
        usb_done = false;
        if (xTaskCreate(SidTraceProbe :: S_usb_task, "SID Trace USB", configMINIMAL_STACK_SIZE * 4, this,
                        PRIO_NETSERVICE, &usb_handle) != pdPASS) {
            printf("STRP: could not create USB task, USB off\n");
            usb_handle = NULL;
            usb_done = true;
            use_usb = false;
            delete packer;
            packer = NULL;
            if (!use_udp && !use_file) {
                stop();
                return;
            }
        }
    }
    printf("STRP: start mode %d enable %d before c%d s%02x e%d after c%d s%02x e%d core %d\n",
           mode, enable_value, count_before, status_before, enable_before,
           count_after, status_after, enable_after, hello[7]);
}

void SidTraceProbe :: S_poll_task(void *context)
{
    ((SidTraceProbe *)context)->pollTask();
}

// One drain pass: pops into the ring, updates statistics.
uint32_t SidTraceProbe :: pass()
{
    uint16_t now = getMsTimer();
    uint16_t interval = (uint16_t)(now - last_ms);
    last_ms = now;
    passes++;
    hist[(interval >= 16) ? 16 : interval]++;

    uint32_t count = C64_SIDTRACE_COUNT;
    if (count > max_count) {
        max_count = count;
    }
    uint32_t popped = 0;
    uint32_t head = ring_head;
    uint32_t tail = oldestTail(head);
    for (int i = 0; i < STRP_MAX_POPS; i++) {
        if (!(C64_SIDTRACE_STATUS & SIDTRACE_STAT_VALID)) {
            break;
        }
        uint32_t rec = C64_SIDTRACE_DATA;
        popped++;
        if ((head - tail) >= STRP_RING_RECORDS) {
            ring_dropped++;
        } else {
            ring[head & STRP_RING_MASK] = rec;
            head++;
        }
    }
    __asm__ volatile ("" ::: "memory");
    ring_head = head;
    total_records += popped;
    if (popped > max_popped) {
        max_popped = popped;
    }
    uint32_t fill = head - tail;
    if (fill > max_ring_fill) {
        max_ring_fill = fill;
    }
    if (use_usb) {
        uint32_t fill_usb = head - ring_tail_usb;
        if (fill_usb > ring_max_fill_usb) {
            ring_max_fill_usb = fill_usb;
        }
    }
    uint8_t status = C64_SIDTRACE_STATUS;
    if (status & SIDTRACE_STAT_FULL) {
        full_passes++;
    }
    if (status & (SIDTRACE_STAT_FULL | SIDTRACE_STAT_OVERFLOW)) {
        full_loops++;
    }
    if (status & SIDTRACE_STAT_OVERFLOW) {
        C64_SIDTRACE_STATUS = SIDTRACE_STAT_OVERFLOW;
        overflow_events++;
        if (n_ovf < STRP_OVF_MAX) {
            ovf[n_ovf][0] = now;
            ovf[n_ovf][1] = interval;
            ovf[n_ovf][2] = (popped > 0xFFFF) ? 0xFFFF : (uint16_t)popped;
            ovf[n_ovf][3] = 0;
        }
        n_ovf++;
    }
    return popped;
}

// No lwIP, FileManager or printf in this loop.
void SidTraceProbe :: pollTask()
{
    int busy = 0;
    while (!poll_stop) {
        uint32_t popped = pass();
        if (active_pmode == STRP_PMODE_TICK) {
            vTaskDelay(1);
        } else if (popped >= STRP_BUSY_POPS) {
            busy++;
            if (busy >= STRP_BUSY_LOOPS) {
                busy = 0;
                vTaskDelay(1);
            } else {
                taskYIELD();
            }
        } else {
            busy = 0;
            vTaskDelay(1);
        }
    }
    poll_done = true;
    vTaskDelete(NULL);
}

// Sender side: ring to UDP batch and RAM log.
void SidTraceProbe :: consume()
{
    uint32_t head = ring_head;
    uint32_t tail = ring_tail;
    while (tail != head) {
        uint32_t rec = ring[tail & STRP_RING_MASK];
        tail++;
        if (use_udp && batch) {
            batch[batch_n++] = rec;
            if (batch_n >= STRP_BATCH_MAX) {
                flushBatch(C64_SIDTRACE_STATUS);
            }
        }
        if (use_file) {
            if (log_n < STRP_LOG_RECORDS) {
                log[log_n++] = rec;
            } else {
                log_dropped++;
            }
        }
    }
    __asm__ volatile ("" ::: "memory");
    ring_tail = tail;
    if (batch_n > 0) {
        batch_loops++;
        if (batch_loops >= STRP_BATCH_LOOPS) {
            flushBatch(C64_SIDTRACE_STATUS);
        }
    }
    // INFO once per second in USBSID + UDP mode; info_ms = ms since start
    if (use_usb && use_udp) {
        uint16_t now = getMsTimer();
        uint16_t d = (uint16_t)(now - info_last_ms);
        info_last_ms = now;
        info_ms += d;
        info_acc_ms += d;
        if (info_acc_ms >= STRP_INFO_MS) {
            info_acc_ms -= STRP_INFO_MS;
            if (info_acc_ms >= STRP_INFO_MS) {
                info_acc_ms = 0;
            }
            sendInfo();
        }
    }
}

// Oldest tail of the active consumers (UDP/file and USB). Poll task side.
uint32_t SidTraceProbe :: oldestTail(uint32_t head)
{
    uint32_t tail = head;
    if (use_udp || use_file) {
        tail = ring_tail;
    }
    if (use_usb) {
        uint32_t t = ring_tail_usb;
        if ((head - t) > (head - tail)) {
            tail = t;
        }
    }
    return tail;
}

// Map string: 4 digits 0-3, trace SID index -> board SID. Anything else: identity.
void SidTraceProbe :: parseMap(const char *m)
{
    bool ok = m && (strlen(m) == 4);
    for (int i = 0; ok && (i < 4); i++) {
        if ((m[i] < '0') || (m[i] > '3')) {
            ok = false;
        }
    }
    for (int i = 0; i < 4; i++) {
        usb_map[i] = ok ? (uint8_t)(m[i] - '0') : (uint8_t)i;
    }
}

void SidTraceProbe :: S_usb_task(void *context)
{
    ((SidTraceProbe *)context)->usbTask();
}

// USB consumer task. Ends on usb_stop once the ring is empty, or on usb_abort.
void SidTraceProbe :: usbTask()
{
    while (1) {
        bool got = usbDrain();
        if (usb_abort) {
            break;
        }
        if (usb_reset_req && !usb_dead && (ring_tail_usb == ring_head)) {
            // Behind every write queued before the C64 reset
            usb_reset_req = false;
            usbFlush();
            usbsid_command(USBSID_CMD_RESET_SID);
            usb_first = true;
        }
        if (usb_stop && (ring_tail_usb == ring_head)) {
            break;
        }
        if (!got) {
            vTaskDelay(1);
        }
    }
    if (!usb_dead && !usb_abort) {
        usbFlush();
    }
    usb_done = true;
    vTaskDelete(NULL);
}

// Converts all available records, then flushes the partial packet.
// Returns false when nothing was available.
bool SidTraceProbe :: usbDrain()
{
    uint32_t tail = ring_tail_usb;
    if (tail == ring_head) {
        return false;
    }
    while (!usb_abort) {
        uint32_t head = ring_head;
        __asm__ volatile ("" ::: "memory");
        if (tail == head) {
            break;
        }
        uint32_t rec = ring[tail & STRP_RING_MASK];
        tail++;
        __asm__ volatile ("" ::: "memory");
        ring_tail_usb = tail; // slot free for the poll task
        if (!usb_dead) {
            usbConvert(rec);
        }
    }
    if (!usb_dead && !usb_abort) {
        usbFlush();
    }
    return true;
}

// Record -> cycled write; decode as probe-tests/replay/sidtrace_replay.cpp.
// The board waits `cycles` before each write, counted from the end of the previous
// write, or from arrival when its buffer is empty. The first write and any gap above
// latency D get D cycles: keeps the board buffered by D.
void SidTraceProbe :: usbConvert(uint32_t rec)
{
    usb_pending += rec >> 16;
    if (usb_pending > usb_lat) {
        usb_pending = usb_lat; // gap > D: D; also no wrap of the sum on long idle
    }
    if (!((rec >> 15) & 1)) {
        return; // wrap record: delta only
    }
    uint8_t sid = usb_map[((rec >> 14) & 1) * 2 + ((rec >> 13) & 1)];
    uint8_t reg = (uint8_t)((sid << 5) | ((rec >> 8) & 0x1F));
    uint8_t val = (uint8_t)(rec & 0xFF);
    if (usb_first) {
        usb_first = false;
        usb_pending = usb_lat; // first write: D cycles fill the board buffer
    }
    // Subtract board's extra cycle per delay word, fillers included
    while (usb_pending > STRP_USB_MAXDELAY + 1) {
        if (usb_abort) {
            return;
        }
        usbAdd((uint8_t)((usb_map[0] << 5) | STRP_USB_FILLER), 0, STRP_USB_MAXDELAY);
        usb_pending -= STRP_USB_MAXDELAY + 1;
        usb_filler++;
    }
    usbAdd(reg, val, (uint16_t)(usb_pending ? usb_pending - 1 : 0));
    usb_pending = 0;
}

void SidTraceProbe :: usbAdd(uint8_t reg, uint8_t val, uint16_t cycles)
{
    int before = packer->packets();
    uint16_t t0 = getMsTimer();
    packer->add(reg, val, cycles);
    if (packer->packets() != before) {
        usbAfterSend(t0);
    }
}

void SidTraceProbe :: usbFlush()
{
    int before = packer->packets();
    uint16_t t0 = getMsTimer();
    packer->flush();
    if (packer->packets() != before) {
        usbAfterSend(t0);
    }
}

// Send time and counters after one packer send; detects an unplugged board.
void SidTraceProbe :: usbAfterSend(uint16_t t0)
{
    uint32_t ms = (uint16_t)(getMsTimer() - t0);
    if (ms > usb_max_send_ms) {
        usb_max_send_ms = ms;
    }
    if (ms > usb_max_send_ms_sec) {
        usb_max_send_ms_sec = ms;
    }
    usb_writes = packer->writes();
    usb_packets = packer->packets();
    uint32_t e = packer->errors();
    if (e != usb_errors) {
        usb_errors = e;
        if (!usb_dead && !usbsid_present()) {
            usb_dead = true;
            printf("STRP: USBSID-Pico gone, USB output stopped\n");
        }
    }
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = v & 0xFF;
    p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF;
    p[3] = (v >> 24) & 0xFF;
}

// INFO body, little-endian: ms, USB ring fill, writes, packets, errors, max send ms (last second).
void SidTraceProbe :: sendInfo()
{
    uint8_t body[STRP_INFO_SIZE];
    put32(body + 0, info_ms);
    put32(body + 4, ring_head - ring_tail_usb);
    put32(body + 8, usb_writes);
    put32(body + 12, usb_packets);
    put32(body + 16, usb_errors);
    put32(body + 20, usb_max_send_ms_sec);
    usb_max_send_ms_sec = 0;
    sendPacket(STRP_PKT_INFO, C64_SIDTRACE_STATUS, body, STRP_INFO_SIZE, 0);
}

// STATS body, little-endian. Returns length.
int SidTraceProbe :: buildStats(uint8_t *out)
{
    uint32_t n = (n_ovf > STRP_OVF_MAX) ? STRP_OVF_MAX : n_ovf;
    uint8_t *w = out;
    uint32_t head[4] = { STRP_STATS_VERSION, (uint32_t)active_pprio, (uint32_t)active_pmode, passes };
    for (int i = 0; i < 4; i++) { put32(w, head[i]); w += 4; }
    for (int i = 0; i < STRP_HIST_BUCKETS; i++) { put32(w, hist[i]); w += 4; }
    uint32_t tail[5] = { max_popped, max_ring_fill, ring_dropped, full_passes, n_ovf };
    for (int i = 0; i < 5; i++) { put32(w, tail[i]); w += 4; }
    for (uint32_t i = 0; i < n; i++) {
        for (int j = 0; j < 4; j++) {
            *w++ = ovf[i][j] & 0xFF;
            *w++ = ovf[i][j] >> 8;
        }
    }
    // Version 4: USB fields after the overflow entries
    uint32_t usb[6] = { usb_writes, usb_packets, usb_errors, usb_filler, usb_max_send_ms, ring_max_fill_usb };
    for (int i = 0; i < 6; i++) { put32(w, usb[i]); w += 4; }
    return (int)(w - out);
}

// File layout: HELLO, DATA header (nrec 0) + u32 total, records, END.
void SidTraceProbe :: writeLog(const uint8_t *end_body, const uint8_t *stats_body, int stats_len)
{
    File *f = NULL;
    FileManager *fm = FileManager :: getFileManager();
    FRESULT fres = fm->fopen(path, FA_WRITE | FA_CREATE_ALWAYS, &f);
    if (fres != FR_OK) {
        printf("STRP: cannot open '%s' (%d)\n", path, (int)fres);
        return;
    }
    uint32_t trans;
    uint8_t buf[STRP_HDR_SIZE + 24];
    uint32_t file_seq = 0;
    uint8_t status = C64_SIDTRACE_STATUS;
    uint32_t saved_seq = seq;

    seq = file_seq++;
    fillHeader(buf, STRP_PKT_HELLO, status, 0);
    memcpy(buf + STRP_HDR_SIZE, hello, 8);
    if ((f->write(buf, STRP_HDR_SIZE + 8, &trans) != FR_OK) || (trans != STRP_HDR_SIZE + 8)) {
        printf("STRP: file write error (hello)\n");
    }

    seq = file_seq++;
    fillHeader(buf, STRP_PKT_DATA, status, 0);
    put32(buf + STRP_HDR_SIZE, log_n);
    if ((f->write(buf, STRP_HDR_SIZE + 4, &trans) != FR_OK) || (trans != STRP_HDR_SIZE + 4)) {
        printf("STRP: file write error (data header)\n");
    }

    // Records are little-endian in RAM on RISC-V, written as is.
    uint32_t bytes = log_n * 4;
    const uint8_t *src = (const uint8_t *)log;
    while (bytes) {
        uint32_t chunk = (bytes > STRP_FILE_CHUNK) ? STRP_FILE_CHUNK : bytes;
        if ((f->write(src, chunk, &trans) != FR_OK) || (trans != chunk)) {
            printf("STRP: file write error\n");
            break;
        }
        src += chunk;
        bytes -= chunk;
    }

    seq = file_seq++;
    fillHeader(buf, STRP_PKT_END, status, 0);
    memcpy(buf + STRP_HDR_SIZE, end_body, 24);
    if ((f->write(buf, STRP_HDR_SIZE + 24, &trans) != FR_OK) || (trans != STRP_HDR_SIZE + 24)) {
        printf("STRP: file write error (end)\n");
    }

    seq = file_seq++;
    fillHeader(buf, STRP_PKT_STATS, status, 0);
    if ((f->write(buf, STRP_HDR_SIZE, &trans) != FR_OK) || (trans != STRP_HDR_SIZE) ||
        (f->write(stats_body, stats_len, &trans) != FR_OK) || (trans != (uint32_t)stats_len)) {
        printf("STRP: file write error (stats)\n");
    }
    fm->fclose(f);
    seq = saved_seq;
}

void SidTraceProbe :: stop()
{
    // Poll task first, then a last drain from this task.
    poll_stop = true;
    for (int i = 0; (i < 500) && !poll_done; i++) {
        vTaskDelay(1);
    }
    if (!poll_done) {
        printf("STRP: poll task did not stop\n");
    } else {
        pass();
    }
    poll_handle = NULL;
    consume();
    if (!usb_done) {
        // USB task drains the rest and flushes; no MUTE, the board plays its buffer out
        usb_stop = true;
        for (int i = 0; (i < STRP_USB_WAIT) && !usb_done; i++) {
            vTaskDelay(1);
        }
        if (!usb_done) {
            printf("STRP: USB drain too slow, abort\n");
            usb_abort = true;
            for (int i = 0; (i < STRP_USB_ABORT) && !usb_done; i++) {
                vTaskDelay(1);
            }
        }
        if (!usb_done) {
            printf("STRP: USB task did not stop, ring kept\n");
        }
    }
    usb_handle = NULL;
    uint8_t status = C64_SIDTRACE_STATUS;
    flushBatch(status);

    uint8_t end_body[24];
    put32(end_body + 0, total_records);
    put32(end_body + 4, overflow_events);
    put32(end_body + 8, full_loops);
    put32(end_body + 12, max_count);
    put32(end_body + 16, udp_send_errors);
    put32(end_body + 20, log_dropped);
    sendPacket(STRP_PKT_END, status, end_body, 24, 0);

    uint8_t stats_body[STRP_STATS_MAX];
    int stats_len = buildStats(stats_body);
    sendPacket(STRP_PKT_STATS, status, stats_body, stats_len, 0);

    C64_SIDTRACE_ENABLE = 0;
    if (use_file && log && (log_n > 0)) {
        writeLog(end_body, stats_body, stats_len);
    }
    if (sock >= 0) {
        lwip_close(sock);
        sock = -1;
    }
    if (log) {
        free(log);
        log = NULL;
    }
    if (batch) {
        free(batch);
        batch = NULL;
    }
    if (usb_done) {
        if (packer) {
            delete packer;
            packer = NULL;
        }
    }
    if (usb_done && poll_done) {
        if (ring) {
            free(ring);
            ring = NULL;
        }
    } else if (!poll_done) {
        printf("STRP: poll task still running, ring kept\n");
    }
    running = false;
    use_udp = false;
    use_file = false;
    bool had_usb = use_usb;
    use_usb = false;
    printf("STRP: stop records %u overflow %u full_loops %u max_count %u udp_err %u log_dropped %u\n",
           (unsigned)total_records, (unsigned)overflow_events, (unsigned)full_loops,
           (unsigned)max_count, (unsigned)udp_send_errors, (unsigned)log_dropped);
    printf("STRP: passes %u max_popped %u max_ring_fill %u ring_dropped %u full_passes %u n_ovf %u\n",
           (unsigned)passes, (unsigned)max_popped, (unsigned)max_ring_fill,
           (unsigned)ring_dropped, (unsigned)full_passes, (unsigned)n_ovf);
    if (had_usb) {
        printf("STRP: usb writes %u packets %u errors %u filler %u max_send_ms %u max_fill %u\n",
               (unsigned)usb_writes, (unsigned)usb_packets, (unsigned)usb_errors,
               (unsigned)usb_filler, (unsigned)usb_max_send_ms, (unsigned)ring_max_fill_usb);
    }
}
