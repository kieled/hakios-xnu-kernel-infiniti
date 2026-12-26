/* SPDX-License-Identifier: MIT */
/*
 * hakios_usbmuxd.c: Lightweight Apple usbmux v2 USB-to-TCP multiplexer for /dev/hakios-usbmux.
 *
 * Speaks Apple's standard USB mux framing (16-byte mux_header + 8-byte version / 20-byte TCP
 * header) over /dev/hakios-usbmux so Windows iTunes / 3uTools / Aisi (Apple Mobile Device
 * Service) and macOS Finder/usbmuxd can connect to lockdownd (127.0.0.1:62078) and any
 * dynamically started lockdown services (AFC, installation_proxy, diagnostics, etc.).
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define USBMUX_DEV          "/dev/hakios-usbmux"
#define MUX_PROTO_VERSION   0u
#define MUX_PROTO_CONTROL   1u
#define MUX_PROTO_SETUP     2u
#define MUX_PROTO_TCP       6u
#define MUX_MAGIC           0xfeedfaceu
#define MUX_HDR_LEN         16u
#define MUX_VER_LEN         8u
#define TCP_HDR_LEN         20u
#define MAX_CONNS           32
#define MAX_USB_FRAME       16384u
#define MAX_TCP_PAYLOAD     14000u

#define TH_FIN  0x01u
#define TH_SYN  0x02u
#define TH_RST  0x04u
#define TH_PSH  0x08u
#define TH_ACK  0x10u

struct mux_conn {
	bool used;
	int fd;
	uint16_t host_port;
	uint16_t dev_port;
	uint32_t tx_seq;
	uint32_t rx_seq;
	uint32_t host_ack;
};

static int console_fd = -1;
static struct mux_conn conns[MAX_CONNS];
static uint16_t usb_tx_seq;
static uint16_t usb_rx_seq;
static uint32_t mux_proto_ver = 2;

static void
say(const char *fmt, ...)
{
	char line[300];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = snprintf(line, sizeof(line), "hakios-usbmuxd: ");
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = (int)sizeof(line) - 2;
	}
	line[n++] = '\n';
	if (console_fd >= 0) {
		(void)write(console_fd, line, (size_t)n);
	}
}

static uint32_t
rd32be(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static uint16_t
rd16be(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void
wr32be(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static void
wr16be(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static bool
usb_write_all(int fd, const uint8_t *buf, size_t len)
{
	size_t off = 0;

	while (off < len) {
		ssize_t w = write(fd, buf + off, len - off);
		if (w > 0) {
			off += (size_t)w;
			continue;
		}
		if (w < 0 && (errno == EINTR || errno == EAGAIN)) {
			usleep(1000);
			continue;
		}
		return false;
	}
	return true;
}

static void
send_mux_frame(int usb_fd, uint32_t proto, const uint8_t *body, size_t body_len)
{
	uint8_t frame[MAX_USB_FRAME];
	size_t hdr_len = (mux_proto_ver >= 2) ? MUX_HDR_LEN : 8u;
	size_t total = hdr_len + body_len;

	if (total > sizeof(frame)) {
		return;
	}
	wr32be(frame + 0, proto);
	wr32be(frame + 4, (uint32_t)total);
	if (hdr_len == MUX_HDR_LEN) {
		wr32be(frame + 8, MUX_MAGIC);
		wr16be(frame + 12, ++usb_tx_seq);
		wr16be(frame + 14, usb_rx_seq);
	}
	if (body_len > 0) {
		memcpy(frame + hdr_len, body, body_len);
	}
	(void)usb_write_all(usb_fd, frame, total);
}

static void
send_tcp_pkt(int usb_fd, uint16_t dev_port, uint16_t host_port, uint32_t seq, uint32_t ack,
    uint8_t flags, const uint8_t *data, size_t len)
{
	uint8_t pkt[TCP_HDR_LEN + MAX_TCP_PAYLOAD];

	if (len > MAX_TCP_PAYLOAD) {
		len = MAX_TCP_PAYLOAD;
	}
	memset(pkt, 0, TCP_HDR_LEN);
	wr16be(pkt + 0, dev_port);
	wr16be(pkt + 2, host_port);
	wr32be(pkt + 4, seq);
	wr32be(pkt + 8, ack);
	pkt[12] = (uint8_t)((TCP_HDR_LEN / 4u) << 4);
	pkt[13] = flags;
	wr16be(pkt + 14, 0x0200u);
	if (len > 0) {
		memcpy(pkt + TCP_HDR_LEN, data, len);
	}
	send_mux_frame(usb_fd, MUX_PROTO_TCP, pkt, TCP_HDR_LEN + len);
}

static struct mux_conn *
find_conn(uint16_t host_port, uint16_t dev_port)
{
	for (int i = 0; i < MAX_CONNS; i++) {
		if (conns[i].used && conns[i].host_port == host_port && conns[i].dev_port == dev_port) {
			return &conns[i];
		}
	}
	return NULL;
}

static void
close_conn(struct mux_conn *c)
{
	if (c->used) {
		if (c->fd >= 0) {
			close(c->fd);
		}
		memset(c, 0, sizeof(*c));
		c->fd = -1;
	}
}

static void
close_all_conns(void)
{
	for (int i = 0; i < MAX_CONNS; i++) {
		close_conn(&conns[i]);
	}
}

static int
connect_local(uint16_t port)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	struct sockaddr_in sa;
	int one = 1;

	if (fd < 0) {
		return -1;
	}
	(void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	memset(&sa, 0, sizeof(sa));
	sa.sin_family = AF_INET;
	sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	sa.sin_port = htons(port);
	if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
		close(fd);
		return -1;
	}
	(void)fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
	return fd;
}

static void
handle_tcp(int usb_fd, const uint8_t *pkt, size_t len)
{
	if (len < TCP_HDR_LEN) {
		return;
	}
	uint16_t host_port = rd16be(pkt + 0);
	uint16_t dev_port = rd16be(pkt + 2);
	uint32_t seq = rd32be(pkt + 4);
	uint32_t ack = rd32be(pkt + 8);
	size_t doff = ((size_t)(pkt[12] >> 4)) * 4u;
	uint8_t flags = pkt[13];

	if (doff < TCP_HDR_LEN || doff > len) {
		return;
	}
	const uint8_t *payload = pkt + doff;
	size_t plen = len - doff;
	struct mux_conn *c = find_conn(host_port, dev_port);

	if (flags & TH_RST) {
		if (c != NULL) {
			close_conn(c);
		}
		return;
	}
	if (flags & TH_SYN) {
		if (c != NULL) {
			close_conn(c);
		}
		for (int i = 0; i < MAX_CONNS; i++) {
			if (!conns[i].used) {
				c = &conns[i];
				break;
			}
		}
		int lfd = (c != NULL) ? connect_local(dev_port) : -1;
		if (lfd < 0) {
			send_tcp_pkt(usb_fd, dev_port, host_port, 0, seq + 1, TH_RST | TH_ACK, NULL, 0);
			return;
		}
		c->used = true;
		c->fd = lfd;
		c->host_port = host_port;
		c->dev_port = dev_port;
		c->tx_seq = 0;
		c->rx_seq = seq + 1;
		c->host_ack = 1;
		send_tcp_pkt(usb_fd, dev_port, host_port, c->tx_seq, c->rx_seq, TH_SYN | TH_ACK, NULL, 0);
		c->tx_seq = 1;
		say("connect host:%u -> 127.0.0.1:%u (fd=%d)", (unsigned)host_port, (unsigned)dev_port, lfd);
		return;
	}
	if (c == NULL) {
		if (!(flags & TH_FIN)) {
			send_tcp_pkt(usb_fd, dev_port, host_port, ack, seq + (uint32_t)plen, TH_RST, NULL, 0);
		}
		return;
	}
	c->host_ack = ack;
	if (plen > 0) {
		size_t off = 0;
		while (off < plen) {
			ssize_t w = write(c->fd, payload + off, plen - off);
			if (w > 0) {
				off += (size_t)w;
				continue;
			}
			if (w < 0 && (errno == EAGAIN || errno == EINTR)) {
				usleep(500);
				continue;
			}
			send_tcp_pkt(usb_fd, dev_port, host_port, c->tx_seq, c->rx_seq, TH_RST | TH_ACK, NULL, 0);
			close_conn(c);
			return;
		}
		c->rx_seq += (uint32_t)plen;
		send_tcp_pkt(usb_fd, dev_port, host_port, c->tx_seq, c->rx_seq, TH_ACK, NULL, 0);
	}
	if (flags & TH_FIN) {
		send_tcp_pkt(usb_fd, dev_port, host_port, c->tx_seq, c->rx_seq, TH_FIN | TH_ACK, NULL, 0);
		close_conn(c);
	}
}

static void
handle_mux_frame(int usb_fd, const uint8_t *frame, size_t len)
{
	if (len < 8u) {
		return;
	}
	uint32_t proto = rd32be(frame + 0);
	uint32_t flen = rd32be(frame + 4);
	size_t hdr_len = (len >= MUX_HDR_LEN && rd32be(frame + 8) == MUX_MAGIC) ? MUX_HDR_LEN : 8u;

	if (flen > len) {
		flen = (uint32_t)len;
	}
	if (hdr_len == MUX_HDR_LEN) {
		mux_proto_ver = 2;
		usb_rx_seq = rd16be(frame + 12);
	} else {
		mux_proto_ver = 1;
	}
	const uint8_t *body = frame + hdr_len;
	size_t blen = flen > hdr_len ? (flen - hdr_len) : 0;

	if (proto == MUX_PROTO_VERSION && blen >= MUX_VER_LEN) {
		uint32_t major = rd32be(body + 0);
		uint32_t minor = rd32be(body + 4);
		uint8_t reply[MUX_VER_LEN];

		wr32be(reply + 0, major >= 2 ? 2u : 1u);
		wr32be(reply + 4, 0u);
		usb_tx_seq = 0;
		send_mux_frame(usb_fd, MUX_PROTO_VERSION, reply, sizeof(reply));
		say("host version handshake v%u.%u -> ack v%u.0", major, minor, major >= 2 ? 2u : 1u);
	} else if (proto == MUX_PROTO_TCP) {
		handle_tcp(usb_fd, body, blen);
	}
}

static void
pump_local_sockets(int usb_fd)
{
	struct pollfd pfds[MAX_CONNS];
	int map[MAX_CONNS];
	int nfds = 0;

	for (int i = 0; i < MAX_CONNS; i++) {
		if (conns[i].used && conns[i].fd >= 0) {
			pfds[nfds].fd = conns[i].fd;
			pfds[nfds].events = POLLIN;
			pfds[nfds].revents = 0;
			map[nfds] = i;
			nfds++;
		}
	}
	if (nfds == 0 || poll(pfds, (nfds_t)nfds, 0) <= 0) {
		return;
	}
	uint8_t buf[MAX_TCP_PAYLOAD];
	for (int k = 0; k < nfds; k++) {
		if (!(pfds[k].revents & (POLLIN | POLLHUP | POLLERR))) {
			continue;
		}
		struct mux_conn *c = &conns[map[k]];
		ssize_t n = read(c->fd, buf, sizeof(buf));
		if (n > 0) {
			send_tcp_pkt(usb_fd, c->dev_port, c->host_port, c->tx_seq, c->rx_seq,
			    TH_ACK, buf, (size_t)n);
			c->tx_seq += (uint32_t)n;
		} else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
			send_tcp_pkt(usb_fd, c->dev_port, c->host_port, c->tx_seq, c->rx_seq,
			    TH_FIN | TH_ACK, NULL, 0);
			close_conn(c);
		}
	}
}

int
main(void)
{
	uint8_t rxbuf[MAX_USB_FRAME * 2];
	size_t rxlen = 0;

	signal(SIGPIPE, SIG_IGN);
	console_fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_CLOEXEC);
	for (int i = 0; i < MAX_CONNS; i++) {
		conns[i].fd = -1;
	}
	say("starting (waiting for %s)", USBMUX_DEV);

	for (;;) {
		int usb_fd = open(USBMUX_DEV, O_RDWR | O_NONBLOCK);
		if (usb_fd < 0) {
			sleep(2);
			continue;
		}
		say("opened %s", USBMUX_DEV);
		rxlen = 0;
		for (;;) {
			ssize_t r = read(usb_fd, rxbuf + rxlen, sizeof(rxbuf) - rxlen);
			if (r > 0) {
				rxlen += (size_t)r;
				while (rxlen >= 8u) {
					uint32_t flen = rd32be(rxbuf + 4);
					if (flen < 8u || flen > MAX_USB_FRAME) {
						/* Resync stream on framing error */
						rxlen = 0;
						break;
					}
					if (rxlen < flen) {
						break;
					}
					handle_mux_frame(usb_fd, rxbuf, flen);
					memmove(rxbuf, rxbuf + flen, rxlen - flen);
					rxlen -= flen;
				}
			} else if (r < 0 && errno != EAGAIN && errno != EINTR) {
				say("usb read error %d; resetting sessions", errno);
				break;
			}
			pump_local_sockets(usb_fd);
			if (r <= 0) {
				usleep(1000);
			}
		}
		close_all_conns();
		close(usb_fd);
		sleep(1);
	}
	return 0;
}
