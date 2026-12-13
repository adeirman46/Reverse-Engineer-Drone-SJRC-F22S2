/*
 * Pindad UGV-UAV USB bridge on an ESP32-P4 (Waveshare ESP32-P4 dev kit: 2 USB-C, 4 USB-A, Ethernet).
 *
 * Same job as dgx-spark/pindad_gcs/bridge.py on a Raspberry Pi and as the Android app's PC link: pose as the
 * phone towards the SJRC remote and relay everything over the network on TCP port 9000.
 *
 *   remote -> ground station:  every FF 56 53 frame from the remote (video, telemetry, status), raw
 *   ground station -> remote:  [type LE16][length LE16][payload] packets, sent on as FF 56 53 frames
 *
 * The bridge sends the remote's heartbeats itself, also with no ground station connected, so the remote keeps
 * streaming. Frame types 18 and 20 (power, relay firmware upgrade) are never sent.
 * Ground station:  python3 -m pindad_gcs --link tcp://auto   (or tcp://BRIDGE_IP:9000)
 * One ground station at a time: while one is connected, others are refused (unlike bridge.py, where the newest
 * wins and two ground stations that both reconnect take the link from each other every few seconds).
 *
 * Video: the ground station asks for it with frame type 3 every second; the bridge does not pass that on but sends
 * the remote's video request itself, and only while control comes first. The board's USB port is full speed
 * (12 Mbit/s): the video (about 300-430 KB/s) fits, but when the remote got busy with video it once stopped sending
 * the drone's messages and collected the bridge's frames only a few times a second. So when no drone message has
 * arrived for 3 s while video is on, the bridge stops asking for video (the remote stops it about 5 s later) and
 * asks again as soon as the drone's messages flow again.
 * Frames for the remote are bundled: whatever waits when the remote collects the previous transfer goes out as one
 * transfer (the remote's full-speed USB collects only about 12 transfers a second while it streams video). A newer
 * control or extend message (the ground station's 10 Hz sticks and buttons) or heartbeat replaces the waiting one, so
 * the remote always gets the newest and never a late stick.
 */
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "bridge.h"

static const char *TAG = "bridge";

#define FROM_REMOTE_BUF (128 * 1024)  // remote -> ground station backlog, about 0.3 s of video
#define MAX_PAYLOAD     4096          // longest packet accepted from the ground station
#define FRAME_HEADER    11            // FF 56 53 | seq LE16 | len LE16 | type LE16 | XOR(payload) | 00
#define PEND_MAX        8192          // frames waiting for the remote to collect them

// Heartbeats, every second (UsbWriteCommands in the official app; HB_* in protocol.py). The video one only while
// the ground station asks for video and control allows (see above).
static const uint8_t HB_TYPE1[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
static const uint8_t HB_TYPE5[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x25, 0x25};
static const uint8_t HB_VIDEO[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x28, 0x28};  // frame type 3: asks for video

static StreamBufferHandle_t s_from_remote;
static SemaphoreHandle_t s_tx_lock;  // guards s_frame, s_seq and the waiting frames
static uint8_t s_frame[FRAME_HEADER + MAX_PAYLOAD];
static uint16_t s_seq;
static uint8_t s_pend[PEND_MAX];
static size_t s_pend_len;
static TaskHandle_t s_tx_task;
static volatile int s_client = -1;
static volatile uint32_t s_client_gen;
static volatile bool s_remote;
static volatile uint64_t s_rx_bytes, s_dropped;
static volatile uint32_t s_tx_frames, s_tx_xfers, s_tx_replaced, s_tx_lost, s_rx_xfers;
static volatile int64_t s_last_drone_us;               // last drone message (frame type 6) from the remote
static volatile int64_t s_video_wanted_us = -100000000;  // last video request from the ground station

// ---------------------------------------------------------------- remote -> ground station

void bridge_remote_state(bool connected)
{
    if (connected == s_remote) {
        return;
    }
    s_remote = connected;
    if (connected) {
        ESP_LOGI(TAG, "Remote connected.");
    } else {
        ESP_LOGI(TAG, "Remote disconnected.");
    }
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
                s_last_drone_us = esp_timer_get_time();
            }
            skip = 2u + len;  // XOR, 00, payload
            have = 0;
        }
    }
}

void bridge_from_remote(const uint8_t *data, size_t len)
{
    s_rx_bytes += len;
    s_rx_xfers++;
    watch_frames(data, len);
    if (s_client < 0) {
        return;  // no ground station: nobody to give it to
    }
    size_t n = xStreamBufferSend(s_from_remote, data, len, 0);  // a slow network must never stall the USB side
    if (n < len) {
        s_dropped += len - n;
    }
}

static bool send_all(int sock, const uint8_t *p, size_t n)
{
    while (n > 0) {
        int r = send(sock, p, n, 0);
        if (r <= 0) {
            return false;
        }
        p += r;
        n -= r;
    }
    return true;
}

static void writer_task(void *arg)
{
    static uint8_t chunk[4096];
    uint32_t gen = s_client_gen;
    for (;;) {
        size_t n = xStreamBufferReceive(s_from_remote, chunk, sizeof chunk, pdMS_TO_TICKS(100));
        if (gen != s_client_gen) {
            // A new ground station: what is still buffered was meant for the previous one.
            gen = s_client_gen;
            while (xStreamBufferReceive(s_from_remote, chunk, sizeof chunk, 0) > 0) {
            }
            continue;
        }
        int sock = s_client;
        if (n > 0 && sock >= 0 && !send_all(sock, chunk, n)) {
            shutdown(sock, SHUT_RDWR);  // its reader task notices and cleans up
        }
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
        ESP_LOGW(TAG, "Refused frame type %u (power / firmware upgrade).", type);
        return false;
    }
    if (len > MAX_PAYLOAD || !usb_aoa_connected()) {
        return false;
    }
    uint8_t x = 0;
    for (uint16_t i = 0; i < len; i++) {
        x ^= payload[i];
    }
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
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
    xSemaphoreGive(s_tx_lock);
    xTaskNotifyGive(s_tx_task);
    return true;
}

// Sends everything that waits as one transfer each time the remote has collected the previous one.
static void tx_task(void *arg)
{
    static uint8_t out[FRAME_HEADER + MAX_PAYLOAD];  // holds at least one whole frame
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        while (s_pend_len > 0) {
            if (!usb_aoa_connected()) {
                xSemaphoreTake(s_tx_lock, portMAX_DELAY);
                s_pend_len = 0;
                xSemaphoreGive(s_tx_lock);
                break;
            }
            if (!usb_aoa_idle()) {
                vTaskDelay(1);  // the remote has not collected the previous transfer yet
                continue;
            }
            size_t n = 0, frames = 0;
            xSemaphoreTake(s_tx_lock, portMAX_DELAY);
            while (n < s_pend_len) {
                size_t m = frame_len(s_pend + n);
                if (n + m > sizeof out) {
                    break;
                }
                n += m;
                frames++;
            }
            memcpy(out, s_pend, n);
            pend_remove(0, n);
            xSemaphoreGive(s_tx_lock);
            if (usb_aoa_send(out, n, 1000)) {  // more than one transfer only for a batch over 4 KB
                s_tx_frames += frames;
                s_tx_xfers++;
            }
        }
    }
}

static bool recv_all(int sock, uint8_t *p, size_t n)
{
    while (n > 0) {
        int r = recv(sock, p, n, 0);
        if (r <= 0) {
            return false;
        }
        p += r;
        n -= r;
    }
    return true;
}

static void reader_task(void *arg)
{
    int sock = (int)(intptr_t)arg;
    uint8_t *buf = malloc(MAX_PAYLOAD);
    uint8_t hdr[4];
    while (buf != NULL && recv_all(sock, hdr, sizeof hdr)) {
        uint16_t type = hdr[0] | hdr[1] << 8;
        uint16_t len = hdr[2] | hdr[3] << 8;
        if (len > MAX_PAYLOAD) {
            ESP_LOGW(TAG, "Packet of %u bytes from the ground station is too long; closing the connection.", len);
            break;
        }
        if (!recv_all(sock, buf, len)) {
            break;
        }
        if (type == 3) {
            s_video_wanted_us = esp_timer_get_time();  // the heartbeat task asks the remote, while control allows
            continue;
        }
        queue_frame(type, buf, len);
    }
    free(buf);
    if (s_client == sock) {
        s_client = -1;
        ESP_LOGI(TAG, "Ground station disconnected.");
    }
    shutdown(sock, SHUT_RDWR);
    vTaskDelay(pdMS_TO_TICKS(100));  // let a send() in the writer task give up first
    close(sock);
    vTaskDelete(NULL);
}

static void server_task(void *arg)
{
    int one = 1;
    int srv = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(BRIDGE_TCP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (srv < 0 || bind(srv, (struct sockaddr *)&addr, sizeof addr) != 0 || listen(srv, 2) != 0) {
        ESP_LOGE(TAG, "Cannot listen on TCP port %d.", BRIDGE_TCP_PORT);
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "Waiting for the ground station on TCP port %d.", BRIDGE_TCP_PORT);
    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof peer;
        int c = accept(srv, (struct sockaddr *)&peer, &peer_len);
        if (c < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        int idle = 5, interval = 2, count = 3;  // notice a vanished ground station within about 11 s
        struct timeval send_timeout = {.tv_sec = 2};
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        setsockopt(c, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
        setsockopt(c, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
        setsockopt(c, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof interval);
        setsockopt(c, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof count);
        setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof send_timeout);
        char ip[16];
        inet_ntoa_r(peer.sin_addr, ip, sizeof ip);

        // One pilot at a time: the connected ground station keeps the link, a second one is refused until the
        // first disconnects (or vanishes: keepalive above). With "newest wins" two ground stations that both
        // reconnect every few seconds would take the drone from each other.
        if (s_client >= 0) {
            static int64_t last_note_us = -100000000;
            if (esp_timer_get_time() - last_note_us > 10000000) {
                last_note_us = esp_timer_get_time();
                ESP_LOGW(TAG, "Refused a second ground station from %s: one is already connected.", ip);
            }
            close(c);
            continue;
        }
        s_client = c;
        s_client_gen++;
        ESP_LOGI(TAG, "Ground station connected from %s.", ip);
        if (xTaskCreatePinnedToCore(reader_task, "gs-in", 4096, (void *)(intptr_t)c, 5, NULL, 0) != pdPASS) {
            s_client = -1;
            close(c);
        }
    }
}

// ---------------------------------------------------------------- heartbeats, status

static const char *s_video_state = "off";

static void heartbeat_task(void *arg)
{
    bool video = false, paused = false;
    int64_t video_since = 0, paused_at = 0;
    for (;;) {
        int64_t now = esp_timer_get_time();
        // TinyUSB's state is the truth: when the remote was switched off, TinyUSB dropped the link without a detach
        // or suspend event (no VBUS sensing on this port), and the log kept saying "connected".
        bool remote = usb_aoa_connected();
        bridge_remote_state(remote);
        if (remote) {
            queue_frame(1, HB_TYPE1, sizeof HB_TYPE1);
            queue_frame(5, HB_TYPE5, sizeof HB_TYPE5);
            bool wanted = s_client >= 0 && now - s_video_wanted_us < 3000000;
            if (video && now - video_since > 3000000 && now - s_last_drone_us > 3000000) {
                // Video on and the drone silent for 3 s: the remote is busy with video. Control first.
                video = false;
                paused = true;
                paused_at = now;
                ESP_LOGW(TAG, "No drone data for 3 s with video on: video paused until the drone's data is back.");
            }
            if (paused && ((now - paused_at > 2000000 && now - s_last_drone_us < 500000) || now - paused_at > 30000000)) {
                paused = false;  // the drone's messages flow again (or 30 s passed): video may come back
            }
            if (wanted && !paused) {
                if (!video) {
                    video = true;
                    video_since = now;
                    ESP_LOGI(TAG, "Video on (asked by the ground station).");
                }
                queue_frame(3, HB_VIDEO, sizeof HB_VIDEO);
            } else if (video) {
                video = false;
                ESP_LOGI(TAG, "Video off.");
            }
        } else {
            video = paused = false;
        }
        s_video_state = video ? "on" : paused ? "paused" : "off";
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Pindad UGV-UAV bridge %s on the ESP32-P4, %s: fixed address %s when no router answers.",
             BRIDGE_VERSION, CONFIG_BRIDGE_HOSTNAME, CONFIG_BRIDGE_FIXED_IP);
    s_from_remote = xStreamBufferCreate(FROM_REMOTE_BUF, 1);
    s_tx_lock = xSemaphoreCreateMutex();
    if (s_from_remote == NULL || s_tx_lock == NULL) {
        ESP_LOGE(TAG, "Out of memory.");
        return;
    }
    usb_aoa_start();  // first, so the remote finds its "phone" at once (Ethernet may wait for a link)
    net_start();
    // Core 0 with the network; core 1 belongs to the USB task.
    xTaskCreatePinnedToCore(tx_task, "usb-tx", 4096, NULL, 7, &s_tx_task, 0);
    xTaskCreatePinnedToCore(writer_task, "gs-out", 4096, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(server_task, "gs-server", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(heartbeat_task, "heartbeat", 3072, NULL, 5, NULL, 0);

    uint64_t rx0 = 0;
    uint32_t rxx0 = 0, txf0 = 0, txx0 = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(15000));
        char ip[16] = "none";
        net_ip(ip, sizeof ip);
        uint64_t rx = s_rx_bytes;
        uint32_t rxx = s_rx_xfers, txf = s_tx_frames, txx = s_tx_xfers;
        ESP_LOGI(TAG, "remote=%s ground station=%s address=%s video=%s | from remote %" PRIu64 " KB/s in %" PRIu32
                 " transfers/s | to remote %" PRIu32 " frames/s in %" PRIu32 " transfers/s, replaced %" PRIu32
                 " lost %" PRIu32 " | network dropped %" PRIu64 " KB",
                 s_remote ? "connected" : "waiting", s_client >= 0 ? "connected" : "waiting", ip, s_video_state,
                 (rx - rx0) / 1024 / 15, (rxx - rxx0) / 15, (txf - txf0) / 15, (txx - txx0) / 15, s_tx_replaced,
                 s_tx_lost, s_dropped / 1024);
        rx0 = rx;
        rxx0 = rxx;
        txf0 = txf;
        txx0 = txx;
    }
}
