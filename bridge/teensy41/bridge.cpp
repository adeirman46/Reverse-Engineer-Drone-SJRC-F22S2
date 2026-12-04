/*
 * Pindad UGV-UAV USB bridge on a Teensy 4.1: the same job and the same rules as the ESP32-P4 bridge
 * (bridge/esp32p4/main/main.c) and the Android app's PC link: pose as the phone towards the SJRC remote and relay
 * everything over the network on TCP port 9000.
 *
 *   remote -> ground station:  every FF 56 53 frame from the remote (video, telemetry, status), raw
 *   ground station -> remote:  [type LE16][length LE16][payload] packets, sent on as FF 56 53 frames
 *
 * The bridge sends the remote's heartbeats itself, also with no ground station connected, so the remote keeps
 * streaming. Frame types 18 and 20 (power, relay firmware upgrade) are never sent.
 * One ground station at a time: while one is connected, others are refused (TCP keepalive notices one that
 * vanished), so two ground stations never take the drone from each other.
 * Video: the ground station asks for it with frame type 3 every second; the bridge sends the remote's video request
 * itself, and only while control comes first: when no drone message has arrived for 3 s with video on, it stops
 * asking (the remote stops the video about 5 s later) and asks again once the drone's messages flow again.
 * Frames for the remote are bundled: whatever waits when the remote has collected the previous transfer goes out
 * as one transfer, and a newer control or extend message (the ground station's 10 Hz sticks and buttons) or
 * heartbeat replaces the waiting one, so the remote always gets the newest and never a late stick.
 *
 * No RTOS: loop() gives each part its turn (USB, transfers to the remote, network, heartbeats) and nothing waits.
 * Network: Ethernet (PJRC kit), fixed address 192.168.50.3/24 (the ESP32-P4 bridge is .2, the DGX port .1).
 * Log: TCP 9001 (nc 192.168.50.3 9001) and pin 1 (Serial1 TX, 115200 baud, 3.3 V).
 */
#include <Arduino.h>
#include <NativeEthernet.h>
#include <stdarg.h>

#include "bridge.h"

#define FROM_REMOTE_BUF (128 * 1024)  // remote -> ground station backlog, about 0.3 s of video (power of 2)
#define MAX_PAYLOAD     4096          // longest packet accepted from the ground station
#define FRAME_HEADER    11            // FF 56 53 | seq LE16 | len LE16 | type LE16 | XOR(payload) | 00
#define PEND_MAX        8192          // frames waiting for the remote to collect them
#define LOG_BUF         8192          // the last lines of the log, for a new log reader (power of 2)
#define LED_PIN         13

static const IPAddress FIXED_IP(192, 168, 50, 3);
static const IPAddress NETMASK(255, 255, 255, 0);
static const IPAddress GATEWAY(192, 168, 50, 1);  // the DGX port; also given as DNS (neither is used)

// Heartbeats, every second (UsbWriteCommands in the official app; HB_* in protocol.py). The video one only while
// the ground station asks for video and control allows (see above).
static const uint8_t HB_TYPE1[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
static const uint8_t HB_TYPE5[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x25, 0x25};
static const uint8_t HB_VIDEO[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x28, 0x28};  // frame type 3: asks for video

DMAMEM static uint8_t s_ring[FROM_REMOTE_BUF];  // remote -> ground station
static uint32_t s_ring_w, s_ring_r;             // bytes ever written / sent

static uint8_t s_frame[FRAME_HEADER + MAX_PAYLOAD];
static uint16_t s_seq;
static uint8_t s_pend[PEND_MAX];
static size_t s_pend_len;
static uint8_t s_out[FRAME_HEADER + MAX_PAYLOAD];  // the batch on its way to the remote
static size_t s_out_len, s_out_pos, s_out_frames;
static bool s_out_zlp;

static EthernetServer s_gs_server(BRIDGE_TCP_PORT);
static EthernetServer s_log_server(BRIDGE_LOG_PORT);
static EthernetClient s_gs, s_logc;
static bool s_net_ok, s_gs_on, s_log_on;
static uint8_t s_in[4 + MAX_PAYLOAD];  // the ground station's packet being read: header, then payload
static size_t s_in_have, s_in_need = 4;

static char s_log[LOG_BUF];
static uint32_t s_log_w, s_log_r;
static uint8_t s_serial_tx[4096];  // Serial1's transmit buffer: a log line never waits for the UART

static bool s_remote;
static uint64_t s_rx_bytes, s_dropped;
static uint32_t s_tx_frames, s_tx_xfers, s_tx_replaced, s_tx_lost, s_rx_xfers;
static int64_t s_last_drone_ms = -100000;    // last drone message (frame type 6) from the remote
static int64_t s_video_wanted_ms = -100000;  // last video request from the ground station
static const char *s_video_state = "off";

static int64_t now_ms(void)
{
    static uint32_t last;
    static int64_t high;
    uint32_t m = millis();
    if (m < last) {
        high += (int64_t)1 << 32;
    }
    last = m;
    return high + m;
}

// ---------------------------------------------------------------- log

void blog(const char *fmt, ...)
{
    char line[256];
    int64_t t = now_ms();
    int n = snprintf(line, sizeof line, "%lu.%03u ", (unsigned long)(t / 1000), (unsigned)(t % 1000));
    va_list ap;
    va_start(ap, fmt);
    int m = vsnprintf(line + n, sizeof line - n - 1, fmt, ap);
    va_end(ap);
    n += m < 0 ? 0 : (m < (int)(sizeof line - n - 2) ? m : (int)(sizeof line - n - 2));
    line[n++] = '\n';
    for (int i = 0; i < n; i++) {
        s_log[(s_log_w + i) & (LOG_BUF - 1)] = line[i];
    }
    s_log_w += n;
    if (Serial1.availableForWrite() >= n) {
        Serial1.write(line, n);
    }
}

// ---------------------------------------------------------------- remote -> ground station

void bridge_remote_state(bool connected)
{
    if (connected == s_remote) {
        return;
    }
    s_remote = connected;
    blog(connected ? "Remote connected." : "Remote disconnected.");
}

// Follows the FF 56 53 frames in the remote's byte stream just enough to notice drone messages (type 6).
static void watch_frames(const uint8_t *p, size_t n)
{
    static uint8_t hdr[9];
    static size_t have;
    static uint32_t skip;
    for (size_t i = 0; i < n; i++) {
        if (skip > 0) {
            size_t k = skip < n - i ? skip : n - i;
            skip -= k;
            i += k - 1;
            continue;
        }
        uint8_t b = p[i];
        if (have < 3) {
            static const uint8_t magic[3] = {0xFF, 0x56, 0x53};
            if (b == magic[have]) {
                hdr[have++] = b;
            } else {
                have = (b == 0xFF) ? 1 : 0;
            }
            continue;
        }
        hdr[have++] = b;
        if (have == sizeof hdr) {  // FF 56 53 | seq LE16 | len LE16 | type LE16
            uint16_t len = hdr[5] | hdr[6] << 8;
            uint16_t type = hdr[7] | hdr[8] << 8;
            if (type == 6) {
                s_last_drone_ms = now_ms();
            }
            skip = 2u + len;  // XOR, 00, payload
            have = 0;
        }
    }
}

// From usb_aoa_task() (TinyUSB's callback), in loop(): never waits; a slow network only drops video.
void bridge_from_remote(const uint8_t *data, size_t len)
{
    s_rx_bytes += len;
    s_rx_xfers++;
    watch_frames(data, len);
    if (!s_gs_on) {
        return;  // no ground station: nobody to give it to
    }
    uint32_t room = FROM_REMOTE_BUF - (s_ring_w - s_ring_r);
    size_t n = len < room ? len : room;
    uint32_t at = s_ring_w & (FROM_REMOTE_BUF - 1);
    size_t first = n < FROM_REMOTE_BUF - at ? n : FROM_REMOTE_BUF - at;
    memcpy(s_ring + at, data, first);
    memcpy(s_ring, data + first, n - first);
    s_ring_w += n;
    if (n < len) {
        s_dropped += len - n;
    }
}

// ---------------------------------------------------------------- ground station -> remote

static size_t frame_len(const uint8_t *f)
{
    return FRAME_HEADER + (size_t)(f[5] | f[6] << 8);
}

// Frames that only carry the latest state: the heartbeats (one per type) and the drone messages 68 01 (control:
// sticks and buttons) and 68 0B (extend). A newer one replaces the waiting one.
static bool same_kind(const uint8_t *a, const uint8_t *b)
{
    if (a[7] != b[7] || a[8] != b[8]) {
        return false;
    }
    if ((a[7] | a[8] << 8) != 6) {
        return true;
    }
    if (frame_len(a) < FRAME_HEADER + 2 || frame_len(b) < FRAME_HEADER + 2) {
        return false;
    }
    const uint8_t *ma = a + FRAME_HEADER, *mb = b + FRAME_HEADER;
    return ma[0] == 0x68 && mb[0] == 0x68 && ma[1] == mb[1] && (ma[1] == 0x01 || ma[1] == 0x0B);
}

static void pend_remove(size_t at, size_t n)
{
    memmove(s_pend + at, s_pend + at + n, s_pend_len - at - n);
    s_pend_len -= n;
}

static bool queue_frame(uint16_t type, const uint8_t *payload, uint16_t len)
{
    if (type == 18 || type == 20) {
        blog("Refused frame type %u (power / firmware upgrade).", type);
        return false;
    }
    if (len > MAX_PAYLOAD || !usb_aoa_connected()) {
        return false;
    }
    uint8_t x = 0;
    for (uint16_t i = 0; i < len; i++) {
        x ^= payload[i];
    }
    uint16_t seq = ++s_seq;
    uint8_t *f = s_frame;
    f[0] = 0xFF;
    f[1] = 0x56;
    f[2] = 0x53;
    f[3] = seq & 0xFF;
    f[4] = seq >> 8;
    f[5] = len & 0xFF;
    f[6] = len >> 8;
    f[7] = type & 0xFF;
    f[8] = type >> 8;
    f[9] = x;
    f[10] = 0;
    memcpy(f + FRAME_HEADER, payload, len);
    const size_t n = FRAME_HEADER + len;
    for (size_t at = 0; at < s_pend_len;) {
        size_t m = frame_len(s_pend + at);
        if (same_kind(s_pend + at, f)) {
            pend_remove(at, m);
            s_tx_replaced++;
        } else {
            at += m;
        }
    }
    while (s_pend_len > 0 && s_pend_len + n > PEND_MAX) {  // the remote is not collecting: oldest out
        pend_remove(0, frame_len(s_pend));
        s_tx_lost++;
    }
    memcpy(s_pend + s_pend_len, f, n);
    s_pend_len += n;
    return true;
}

// Each time the remote has collected the previous transfer: the rest of the batch (one transfer carries up to
// 4 KB), its closing zero-length packet, or everything that waits now as the next batch.
static void tx_task(void)
{
    if (!usb_aoa_connected()) {
        s_pend_len = s_out_len = s_out_pos = 0;
        s_out_zlp = false;
        return;
    }
    if (!usb_aoa_idle()) {
        return;
    }
    if (s_out_pos >= s_out_len && !s_out_zlp) {
        if (s_pend_len == 0) {
            return;
        }
        size_t n = 0, frames = 0;
        while (n < s_pend_len) {
            size_t m = frame_len(s_pend + n);
            if (n + m > sizeof s_out) {
                break;
            }
            n += m;
            frames++;
        }
        memcpy(s_out, s_pend, n);
        pend_remove(0, n);
        s_out_len = n;
        s_out_pos = 0;
        s_out_frames = frames;
    }
    if (s_out_pos < s_out_len) {
        s_out_pos += usb_aoa_write(s_out + s_out_pos, s_out_len - s_out_pos);
        if (s_out_pos == s_out_len) {
            s_tx_frames += s_out_frames;
            s_tx_xfers++;
            // A batch filling its last packet exactly gets a zero-length packet, so the remote's read ends with it
            // (Android's accessory driver does the same).
            s_out_zlp = s_out_len % (usb_aoa_high_speed() ? 512 : 64) == 0;
        }
    } else if (s_out_zlp && usb_aoa_zlp()) {
        s_out_zlp = false;
    }
}

// ---------------------------------------------------------------- network

// For a client that accept() returned (a valid socket).
static void tcp_options(EthernetClient &c, bool keepalive)
{
    fnet_socket_t s = (fnet_socket_t)Ethernet.socket_ptr[c.getSocketNumber()];
    if (s == nullptr) {
        return;
    }
    fnet_uint32_t one = 1, idle = 5, interval = 2, count = 3;  // a vanished ground station is noticed in about 11 s
    fnet_socket_setopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    if (keepalive) {
        fnet_socket_setopt(s, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
        fnet_socket_setopt(s, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
        fnet_socket_setopt(s, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof interval);
        fnet_socket_setopt(s, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof count);
    }
}

static void ip_text(EthernetClient &c, char *buf, size_t len)
{
    IPAddress ip = c.remoteIP();
    snprintf(buf, len, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
}

static void gs_close(const char *why)
{
    s_gs.stop();
    s_gs_on = false;
    blog("Ground station disconnected%s.", why);
}

static void gs_accept(void)
{
    EthernetClient c = s_gs_server.accept();
    if (!c) {
        return;
    }
    char ip[16];
    ip_text(c, ip, sizeof ip);
    if (s_gs_on) {
        // One pilot at a time: the connected ground station keeps the link until it disconnects or vanishes.
        static int64_t last_note = -100000;
        if (now_ms() - last_note > 10000) {
            last_note = now_ms();
            blog("Refused a second ground station from %s: one is already connected.", ip);
        }
        c.stop();
        return;
    }
    tcp_options(c, true);
    s_gs = c;
    s_gs_on = true;
    s_ring_r = s_ring_w;  // what is still buffered was meant for the previous ground station
    s_in_have = 0;
    s_in_need = 4;
    blog("Ground station connected from %s.", ip);
}

// The ground station's packets: [type LE16][length LE16][payload]. False: close the connection.
static bool gs_read(void)
{
    for (int round = 0; round < 16; round++) {  // a bounded share of each loop()
        int avail = s_gs.available();
        if (avail <= 0) {
            return true;
        }
        size_t want = s_in_need - s_in_have;
        int n = s_gs.read(s_in + s_in_have, want < (size_t)avail ? want : (size_t)avail);
        if (n <= 0) {
            return true;
        }
        s_in_have += n;
        if (s_in_have < s_in_need) {
            continue;
        }
        uint16_t type = s_in[0] | s_in[1] << 8;
        uint16_t len = s_in[2] | s_in[3] << 8;
        if (s_in_need == 4 && len > 0) {
            if (len > MAX_PAYLOAD) {
                blog("Packet of %u bytes from the ground station is too long; closing the connection.", len);
                return false;
            }
            s_in_need = 4 + len;  // now the payload
            continue;
        }
        if (type == 3) {
            s_video_wanted_ms = now_ms();  // the heartbeat asks the remote, while control allows
        } else {
            queue_frame(type, s_in + 4, len);
        }
        s_in_have = 0;
        s_in_need = 4;
    }
    return true;
}

// The remote's frames, as far as the connection takes them without waiting. False: close the connection.
static bool gs_write(void)
{
    uint32_t pending = s_ring_w - s_ring_r;
    int room = pending ? s_gs.availableForWrite() : 0;
    if (room <= 0) {
        return true;
    }
    uint32_t at = s_ring_r & (FROM_REMOTE_BUF - 1);
    uint32_t n = pending < FROM_REMOTE_BUF - at ? pending : FROM_REMOTE_BUF - at;
    if (n > (uint32_t)room) {
        n = room;  // never more than fits: NativeEthernet's write() would wait for room
    }
    size_t w = s_gs.write(s_ring + at, n);
    if (w == 0) {
        return false;
    }
    s_ring_r += w;
    return true;
}

static void log_net(void)
{
    EthernetClient c = s_log_server.accept();
    if (c) {
        if (s_log_on) {
            s_logc.stop();  // the newest log reader wins
        }
        tcp_options(c, false);
        s_logc = c;
        s_log_on = true;
        s_log_r = s_log_w > LOG_BUF ? s_log_w - LOG_BUF : 0;  // starts with the last lines
    }
    if (!s_log_on) {
        return;
    }
    if (!s_logc.connected()) {
        s_logc.stop();
        s_log_on = false;
        return;
    }
    uint8_t junk[64];
    for (int i = 0; i < 4 && s_logc.available() > 0; i++) {
        s_logc.read(junk, sizeof junk);  // anything typed is ignored
    }
    if (s_log_w - s_log_r > LOG_BUF) {
        s_log_r = s_log_w - LOG_BUF;  // fell behind: skip to what is still kept
    }
    uint32_t pending = s_log_w - s_log_r;
    int room = pending ? s_logc.availableForWrite() : 0;
    if (room <= 0) {
        return;
    }
    uint32_t at = s_log_r & (LOG_BUF - 1);
    uint32_t n = pending < LOG_BUF - at ? pending : LOG_BUF - at;
    if (n > (uint32_t)room) {
        n = room;
    }
    size_t w = s_logc.write((const uint8_t *)s_log + at, n);
    if (w == 0) {
        s_logc.stop();
        s_log_on = false;
        return;
    }
    s_log_r += w;
}

// NativeEthernet runs FNET's poll from a timer interrupt (IntervalTimer, on the PIT) and its locks are empty: hold
// that interrupt off while loop() is inside the network stack, so the two never meet halfway. The poll then runs
// right after (a few microseconds late). The USB interrupt stays on.
struct NetLock {
    NetLock() { NVIC_DISABLE_IRQ(IRQ_PIT); }
    ~NetLock() { NVIC_ENABLE_IRQ(IRQ_PIT); }
};

static void net_task(void)
{
    if (!s_net_ok) {
        return;
    }
    NetLock lock;
    gs_accept();
    if (s_gs_on) {
        if (!s_gs.connected()) {
            gs_close("");
        } else if (!gs_read()) {
            gs_close(" (bad packet)");
        } else if (!gs_write()) {
            gs_close(" (send failed)");
        }
    }
    log_net();
}

static void read_mac(uint8_t *mac)
{
    uint32_t m1 = HW_OCOTP_MAC1, m0 = HW_OCOTP_MAC0;  // PJRC's MAC address, in the chip's fuses
    mac[0] = m1 >> 8;
    mac[1] = m1;
    mac[2] = m0 >> 24;
    mac[3] = m0 >> 16;
    mac[4] = m0 >> 8;
    mac[5] = m0;
}

static void net_start(const uint8_t *mac)
{
    Ethernet.setStackHeap(96 * 1024);
    Ethernet.setSocketSize(8 * 1024);  // per connection; plenty for 440 KB/s of video on a LAN
    Ethernet.setSocketNum(6);
    // NativeEthernet's begin() with a fixed address waits for the cable, forever without one, and meanwhile nobody
    // would answer the remote. So start the stack through its DHCP variant with a 1 ms timeout (it gives up at once)
    // and set the fixed address the way the fixed-address begin() does. With an address set, the library starts no
    // DHCP when the cable comes.
    Ethernet.begin((uint8_t *)mac, 1, 1000);
    NetLock lock;  // begin() has started the poll
    fnet_netif_desc_t netif = fnet_netif_get_default();
    if (netif == 0) {
        blog("Ethernet did not start (a Teensy 4.1 without the Ethernet chip?): no ground station can connect.");
        return;
    }
    fnet_dhcp_cln_release(fnet_dhcp_cln_get_by_netif(netif));
    fnet_netif_set_ip4_addr(netif, FIXED_IP, NETMASK);
    fnet_netif_set_ip4_gateway(netif, GATEWAY);
    fnet_netif_set_ip4_dns(netif, GATEWAY);
    s_gs_server.begin();
    s_log_server.begin();
    s_net_ok = true;
    blog("Address 192.168.50.3. Ground station: ./run-gui.sh tcp://192.168.50.3:%d (log: nc 192.168.50.3 %d)",
         BRIDGE_TCP_PORT, BRIDGE_LOG_PORT);
}

// ---------------------------------------------------------------- heartbeats, status

static void heartbeat_tick(int64_t now)
{
    static bool video, paused;
    static int64_t video_since, paused_at;
    // TinyUSB's state is the truth (as on the ESP32-P4, where a switched-off remote dropped the link silently).
    bool remote = usb_aoa_connected();
    bridge_remote_state(remote);
    if (remote) {
        queue_frame(1, HB_TYPE1, sizeof HB_TYPE1);
        queue_frame(5, HB_TYPE5, sizeof HB_TYPE5);
        bool wanted = s_gs_on && now - s_video_wanted_ms < 3000;
        if (video && now - video_since > 3000 && now - s_last_drone_ms > 3000) {
            // Video on and the drone silent for 3 s: the remote is busy with video. Control first.
            video = false;
            paused = true;
            paused_at = now;
            blog("No drone data for 3 s with video on: video paused until the drone's data is back.");
        }
        if (paused && ((now - paused_at > 2000 && now - s_last_drone_ms < 500) || now - paused_at > 30000)) {
            paused = false;  // the drone's messages flow again (or 30 s passed): video may come back
        }
        if (wanted && !paused) {
            if (!video) {
                video = true;
                video_since = now;
                blog("Video on (asked by the ground station).");
            }
            queue_frame(3, HB_VIDEO, sizeof HB_VIDEO);
        } else if (video) {
            video = false;
            blog("Video off.");
        }
    } else {
        video = paused = false;
    }
    s_video_state = video ? "on" : paused ? "paused" : "off";
}

static void stats_tick(void)
{
    static uint64_t rx0;
    static uint32_t rxx0, txf0, txx0;
    uint64_t rx = s_rx_bytes;
    uint32_t rxx = s_rx_xfers, txf = s_tx_frames, txx = s_tx_xfers;
    blog("remote=%s ground station=%s link=%s video=%s | from remote %lu KB/s in %lu transfers/s | to remote %lu "
         "frames/s in %lu transfers/s, replaced %lu lost %lu | network dropped %lu KB",
         s_remote ? "connected" : "waiting", s_gs_on ? "connected" : "waiting",
         Ethernet.linkStatus() == LinkON ? "up" : "down", s_video_state, (unsigned long)((rx - rx0) / 1024 / 15),
         (unsigned long)((rxx - rxx0) / 15), (unsigned long)((txf - txf0) / 15), (unsigned long)((txx - txx0) / 15),
         (unsigned long)s_tx_replaced, (unsigned long)s_tx_lost, (unsigned long)(s_dropped / 1024));
    rx0 = rx;
    rxx0 = rxx;
    txf0 = txf;
    txx0 = txx;
}

static void link_tick(void)
{
    static EthernetLinkStatus last = Unknown;
    EthernetLinkStatus link = Ethernet.linkStatus();
    if (link != last) {
        last = link;
        blog(link == LinkON ? "Ethernet cable connected." : "Ethernet cable disconnected.");
    }
}

// ---------------------------------------------------------------- setup, loop

void bridge_setup(void)
{
    pinMode(LED_PIN, OUTPUT);
    Serial1.begin(115200);
    Serial1.addMemoryForWrite(s_serial_tx, sizeof s_serial_tx);
    blog("Pindad UGV-UAV bridge %s on the Teensy 4.1", BRIDGE_VERSION);
    uint8_t mac[6];
    read_mac(mac);
    char serial[13];
    snprintf(serial, sizeof serial, "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    // The network first: Ethernet.begin() may take a moment, and while it runs nobody would answer the remote.
    // The phone appears on USB only after it.
    net_start(mac);
    usb_aoa_start(serial);
}

void bridge_loop(void)
{
    static int64_t next_beat, next_stats = 15000;
    usb_aoa_task();
    tx_task();
    net_task();
    tx_task();  // frames the ground station just sent go out at once
    int64_t now = now_ms();
    if (now >= next_beat) {
        next_beat = now + 1000;
        heartbeat_tick(now);
        link_tick();
    }
    if (now >= next_stats) {
        next_stats = now + 15000;
        stats_tick();
    }
    digitalWriteFast(LED_PIN, s_remote || (now / 500) % 2);  // on: remote connected; blinking: waiting for it
}
