/*
 * web.c - 외부 라이브러리 없는 최소 HTTP/1.1 + WebSocket(RFC 6455) 서버
 *
 *   GET /          -> dashboard.html (매 요청마다 파일을 읽음: HTML 수정 후 새로고침만 하면 됨)
 *   GET /status    -> 현재 상태 JSON (curl 테스트용)
 *   GET /ws        -> WebSocket
 *
 * 스레드: accept 스레드 1개 + 클라이언트당 1개(PRIO_WEB).
 * 송신은 클라이언트별 mutex 로 직렬화 (상태 방송 스레드와 카메라 스레드가 동시에 보냄).
 * 느린 클라이언트가 방송 스레드를 붙잡지 않도록 SO_SNDTIMEO 1초.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>

#include "robot.h"

#define MAX_CLIENTS   8
#define REQ_MAX       4096
#define WS_MAX_MSG    4096

typedef struct {
    int             fd;      /* -1 = 빈 슬롯 */
    int             ws;      /* WebSocket 핸드셰이크 완료 */
    pthread_mutex_t tx;
} client_t;

static client_t        clients[MAX_CLIENTS];
static pthread_mutex_t clients_lock = PTHREAD_MUTEX_INITIALIZER;
static int             ws_count;

static int                 listen_fd = -1;
static const char         *html_file;
static ws_text_handler_t   on_text;
static ws_empty_handler_t  on_empty;

/* ======================= SHA-1 / Base64 (핸드셰이크용) ======================= */
typedef struct { uint32_t h[5]; uint64_t len; unsigned char buf[64]; int n; } sha1_t;

static uint32_t rol(uint32_t x, int s) { return (x << s) | (x >> (32 - s)); }

static void sha1_block(sha1_t *c, const unsigned char *p)
{
    uint32_t w[80], a, b, cc, d, e, t;
    for (int i = 0; i < 16; i++)
        w[i] = (uint32_t)p[i*4] << 24 | (uint32_t)p[i*4+1] << 16 |
               (uint32_t)p[i*4+2] << 8 | p[i*4+3];
    for (int i = 16; i < 80; i++)
        w[i] = rol(w[i-3] ^ w[i-8] ^ w[i-14] ^ w[i-16], 1);
    a = c->h[0]; b = c->h[1]; cc = c->h[2]; d = c->h[3]; e = c->h[4];
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if      (i < 20) { f = (b & cc) | (~b & d);           k = 0x5A827999; }
        else if (i < 40) { f = b ^ cc ^ d;                    k = 0x6ED9EBA1; }
        else if (i < 60) { f = (b & cc) | (b & d) | (cc & d); k = 0x8F1BBCDC; }
        else             { f = b ^ cc ^ d;                    k = 0xCA62C1D6; }
        t = rol(a, 5) + f + e + k + w[i];
        e = d; d = cc; cc = rol(b, 30); b = a; a = t;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}

static void sha1(const void *data, size_t len, unsigned char out[20])
{
    sha1_t c = { { 0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0 }, 0, {0}, 0 };
    const unsigned char *p = data;
    c.len = (uint64_t)len * 8;
    for (size_t i = 0; i < len; i++) {
        c.buf[c.n++] = p[i];
        if (c.n == 64) { sha1_block(&c, c.buf); c.n = 0; }
    }
    c.buf[c.n++] = 0x80;
    if (c.n > 56) { while (c.n < 64) c.buf[c.n++] = 0; sha1_block(&c, c.buf); c.n = 0; }
    while (c.n < 56) c.buf[c.n++] = 0;
    for (int i = 7; i >= 0; i--) c.buf[c.n++] = (unsigned char)(c.len >> (i * 8));
    sha1_block(&c, c.buf);
    for (int i = 0; i < 5; i++) {
        out[i*4]   = c.h[i] >> 24; out[i*4+1] = c.h[i] >> 16;
        out[i*4+2] = c.h[i] >> 8;  out[i*4+3] = c.h[i];
    }
}

static void base64(const unsigned char *in, int len, char *out)
{
    static const char t[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int o = 0;
    for (int i = 0; i < len; i += 3) {
        uint32_t v = in[i] << 16 | (i + 1 < len ? in[i+1] << 8 : 0) |
                     (i + 2 < len ? in[i+2] : 0);
        out[o++] = t[(v >> 18) & 63];
        out[o++] = t[(v >> 12) & 63];
        out[o++] = i + 1 < len ? t[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < len ? t[v & 63] : '=';
    }
    out[o] = 0;
}

/* ============================== 송수신 유틸 =============================== */
static int send_all(int fd, const void *data, size_t len)
{
    const char *p = data;
    while (len > 0) {
        ssize_t n = send(fd, p, len, 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        p += n; len -= (size_t)n;
    }
    return 0;
}

static int recv_all(int fd, void *data, size_t len)
{
    char *p = data;
    while (len > 0) {
        ssize_t n = recv(fd, p, len, 0);
        if (n == 0) return -1;
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        p += n; len -= (size_t)n;
    }
    return 0;
}

static int ws_send(client_t *c, int opcode, const void *data, size_t len)
{
    unsigned char hdr[10];
    int hl = 0;
    hdr[hl++] = 0x80 | (opcode & 0x0f);     /* FIN */
    if (len < 126) {
        hdr[hl++] = (unsigned char)len;
    } else if (len < 65536) {
        hdr[hl++] = 126;
        hdr[hl++] = (unsigned char)(len >> 8);
        hdr[hl++] = (unsigned char)len;
    } else {
        hdr[hl++] = 127;
        for (int i = 7; i >= 0; i--)
            hdr[hl++] = (unsigned char)((uint64_t)len >> (i * 8));
    }
    pthread_mutex_lock(&c->tx);
    int rc = -1;
    if (c->fd >= 0 && c->ws) {   /* 슬롯이 재사용된 경우 보호 */
        rc = send_all(c->fd, hdr, hl);
        if (rc == 0 && len)
            rc = send_all(c->fd, data, len);
        if (rc != 0)
            shutdown(c->fd, SHUT_RDWR);   /* 수신 스레드가 정리 */
    }
    pthread_mutex_unlock(&c->tx);
    return rc;
}

static void broadcast(int opcode, const void *data, int len)
{
    /* clients_lock 은 슬롯 목록 보호용. 보내는 동안엔 잡지 않음 */
    client_t *list[MAX_CLIENTS];
    int n = 0;
    pthread_mutex_lock(&clients_lock);
    for (int i = 0; i < MAX_CLIENTS; i++)
        if (clients[i].fd >= 0 && clients[i].ws)
            list[n++] = &clients[i];
    pthread_mutex_unlock(&clients_lock);
    for (int i = 0; i < n; i++)
        ws_send(list[i], opcode, data, (size_t)len);
}

void web_broadcast_text(const char *s, int len)   { broadcast(0x1, s, len); }
void web_broadcast_binary(const void *d, int len) { broadcast(0x2, d, len); }

int web_client_count(void)
{
    pthread_mutex_lock(&clients_lock);
    int n = ws_count;
    pthread_mutex_unlock(&clients_lock);
    return n;
}

/* ============================== HTTP 응답 ================================= */
static void http_reply(int fd, const char *status, const char *ctype,
                       const void *body, size_t len)
{
    char hdr[256];
    int n = snprintf(hdr, sizeof(hdr),
                     "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                     status, ctype, len);
    send_all(fd, hdr, (size_t)n);
    if (len)
        send_all(fd, body, len);
}

static void serve_file(int fd, const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        char msg[300];
        int n = snprintf(msg, sizeof(msg),
                         "<h1>dashboard.html not found</h1><p>%s: %s</p>"
                         "<p>-w 옵션으로 경로를 지정하세요.</p>", path, strerror(errno));
        http_reply(fd, "404 Not Found", "text/html; charset=utf-8", msg, (size_t)n);
        return;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *buf = malloc(sz > 0 ? (size_t)sz : 1);
    size_t got = buf ? fread(buf, 1, (size_t)sz, f) : 0;
    fclose(f);
    http_reply(fd, "200 OK", "text/html; charset=utf-8", buf, got);
    free(buf);
}

/* 헤더 값 찾기 (대소문자 무시). out 에 복사, 없으면 0 */
static int header_value(const char *req, const char *name, char *out, int size)
{
    size_t nl = strlen(name);
    for (const char *p = strstr(req, "\r\n"); p && p[2]; p = strstr(p + 2, "\r\n")) {
        const char *line = p + 2;
        if (strncasecmp(line, name, nl) == 0 && line[nl] == ':') {
            const char *v = line + nl + 1;
            while (*v == ' ' || *v == '\t') v++;
            int i = 0;
            while (v[i] && v[i] != '\r' && i < size - 1) { out[i] = v[i]; i++; }
            out[i] = 0;
            return 1;
        }
    }
    return 0;
}

/* ============================ 클라이언트 스레드 =========================== */
static void ws_loop(client_t *c)
{
    char *msg = malloc(WS_MAX_MSG + 1);
    int msg_len = 0, msg_op = 0;
    if (!msg)
        return;

    for (;;) {
        unsigned char h[2];
        if (recv_all(c->fd, h, 2) != 0) break;
        int fin = h[0] & 0x80, op = h[0] & 0x0f, masked = h[1] & 0x80;
        uint64_t len = h[1] & 0x7f;
        if (len == 126) {
            unsigned char e[2];
            if (recv_all(c->fd, e, 2) != 0) break;
            len = (uint64_t)e[0] << 8 | e[1];
        } else if (len == 127) {
            unsigned char e[8];
            if (recv_all(c->fd, e, 8) != 0) break;
            len = 0;
            for (int i = 0; i < 8; i++) len = len << 8 | e[i];
        }
        unsigned char mask[4] = { 0 };
        if (masked && recv_all(c->fd, mask, 4) != 0) break;
        if (len > WS_MAX_MSG) break;            /* 너무 큼 -> 끊음 */

        unsigned char payload[WS_MAX_MSG];
        if (len && recv_all(c->fd, payload, (size_t)len) != 0) break;
        for (uint64_t i = 0; i < len; i++) payload[i] ^= mask[i & 3];

        if (op == 0x8) {                         /* close */
            ws_send(c, 0x8, payload, len >= 2 ? 2 : 0);
            break;
        } else if (op == 0x9) {                  /* ping -> pong */
            ws_send(c, 0xA, payload, (size_t)len);
        } else if (op == 0xA) {                  /* pong */
        } else if (op == 0x1 || op == 0x2 || op == 0x0) {
            if (op != 0) { msg_len = 0; msg_op = op; }
            if (msg_len + (int)len > WS_MAX_MSG) break;
            memcpy(msg + msg_len, payload, (size_t)len);
            msg_len += (int)len;
            if (fin) {
                msg[msg_len] = 0;
                if (msg_op == 0x1 && on_text)
                    on_text(msg, msg_len);
                msg_len = 0;
            }
        }
    }
    free(msg);
}

static void release_client(client_t *c)
{
    int was_ws, left;
    pthread_mutex_lock(&c->tx);
    close(c->fd);
    pthread_mutex_lock(&clients_lock);
    was_ws = c->ws;
    c->fd = -1;
    c->ws = 0;
    if (was_ws) ws_count--;
    left = ws_count;
    pthread_mutex_unlock(&clients_lock);
    pthread_mutex_unlock(&c->tx);

    if (was_ws) {
        fprintf(stderr, "[web] WebSocket 종료 (남은 연결 %d)\n", left);
        if (left == 0 && on_empty)
            on_empty();
    }
}

static void *client_main(void *arg)
{
    client_t *c = arg;
    char req[REQ_MAX + 1];
    int n = 0;

    /* 헤더 끝(\r\n\r\n)까지 읽기 */
    while (n < REQ_MAX) {
        ssize_t r = recv(c->fd, req + n, REQ_MAX - n, 0);
        if (r <= 0) { release_client(c); return NULL; }
        n += (int)r;
        req[n] = 0;
        if (strstr(req, "\r\n\r\n")) break;
    }

    char method[8] = "", path[128] = "";
    sscanf(req, "%7s %127s", method, path);
    char *q = strchr(path, '?');
    if (q) *q = 0;

    char upgrade[32], key[64];
    if (strcmp(path, "/ws") == 0 && header_value(req, "Upgrade", upgrade, sizeof(upgrade)) &&
        strcasecmp(upgrade, "websocket") == 0 &&
        header_value(req, "Sec-WebSocket-Key", key, sizeof(key))) {

        char cat[128];
        unsigned char dig[20];
        char acc[40];
        snprintf(cat, sizeof(cat), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
        sha1(cat, strlen(cat), dig);
        base64(dig, 20, acc);
        char resp[256];
        int rl = snprintf(resp, sizeof(resp),
                          "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                          "Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", acc);
        if (send_all(c->fd, resp, (size_t)rl) == 0) {
            int one = 1;
            setsockopt(c->fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            pthread_mutex_lock(&clients_lock);
            c->ws = 1;
            ws_count++;
            int cnt = ws_count;
            pthread_mutex_unlock(&clients_lock);
            fprintf(stderr, "[web] WebSocket 연결 (총 %d)\n", cnt);
            ws_loop(c);
        }
    } else if (strcmp(method, "GET") == 0 &&
               (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
        serve_file(c->fd, html_file);
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/status") == 0) {
        char js[4096];
        int jl = build_status_json(js, sizeof(js));
        http_reply(c->fd, "200 OK", "application/json", js, (size_t)jl);
    } else if (strcmp(path, "/favicon.ico") == 0) {
        http_reply(c->fd, "204 No Content", "text/plain", NULL, 0);
    } else {
        http_reply(c->fd, "404 Not Found", "text/plain", "not found\n", 10);
    }
    release_client(c);
    return NULL;
}

static void *accept_main(void *arg)
{
    (void)arg;
    for (;;) {
        struct sockaddr_in a;
        socklen_t al = sizeof(a);
        int fd = accept(listen_fd, (struct sockaddr *)&a, &al);
        if (fd < 0) {
            if (errno == EINTR) continue;
            perror("[web] accept");
            usleep(100000);
            continue;
        }
        struct timeval tv = { 1, 0 };
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
          /* A high-RTT Wi-Fi link otherwise stalls on each ~32 KB JPEG.
           * Bounded per-client buffering; capture retains only its latest frame. */
          int image_send_buffer=256*1024;
          setsockopt(fd,SOL_SOCKET,SO_SNDBUF,&image_send_buffer,sizeof(image_send_buffer));

        client_t *c = NULL;
        pthread_mutex_lock(&clients_lock);
        for (int i = 0; i < MAX_CLIENTS; i++)
            if (clients[i].fd < 0) { c = &clients[i]; c->fd = fd; c->ws = 0; break; }
        pthread_mutex_unlock(&clients_lock);
        if (!c) {
            http_reply(fd, "503 Service Unavailable", "text/plain", "busy\n", 5);
            close(fd);
            continue;
        }
        pthread_t t;
        if (start_thread(&t, PRIO_WEB, client_main, c, "web-client") != 0) {
            release_client(c);
            continue;
        }
        pthread_detach(t);
    }
    return NULL;
}

int web_start(int port, const char *html_path,
              ws_text_handler_t text_cb, ws_empty_handler_t empty_cb)
{
    html_file = html_path;
    on_text   = text_cb;
    on_empty  = empty_cb;
    for (int i = 0; i < MAX_CLIENTS; i++) {
        clients[i].fd = -1;
        pthread_mutex_init(&clients[i].tx, NULL);
    }

    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) { perror("[web] socket"); return -1; }
    int one = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family      = AF_INET;
    a.sin_port        = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(listen_fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
        perror("[web] bind");
        return -1;
    }
    if (listen(listen_fd, 8) < 0) { perror("[web] listen"); return -1; }

    pthread_t t;
    if (start_thread(&t, PRIO_WEB, accept_main, NULL, "web-accept") != 0)
        return -1;
    pthread_detach(t);
    fprintf(stderr, "[web] http://<파이IP>:%d/  (HTML: %s)\n", port, html_path);
    return 0;
}
