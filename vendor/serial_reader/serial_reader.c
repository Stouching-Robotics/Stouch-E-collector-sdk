/*
 * collector-serial-reader: Standalone low-latency POSIX serial reader & timestamper.
 *
 * Decouples USB CDC-ACM serial read() + clock_gettime() completely from the
 * Python process (zero GIL, zero GC, optional SCHED_RR real-time priority).
 *
 * Usage: collector-serial-reader <port> <baudrate>
 *
 * Handshake (stdout):
 *   "SRDR_OK\n" (8 bytes) once serial port is opened and configured.
 *
 * Data frames (stdout, little-endian):
 *   uint32 magic   = 0x52445253 ("SRDR") for data chunk,
 *                    0x52535453 ("SRST") for reset_input barrier (length=0)
 *   uint32 length  = payload byte length (0..4096)
 *   int64  mono_ns = CLOCK_MONOTONIC nanoseconds captured immediately after read()
 *   int64  wall_ns = CLOCK_REALTIME  nanoseconds captured immediately after read()
 *   uint8  payload[length]
 *
 * Control commands (stdin):
 *   'W' + uint32_le length + uint8 payload[length] : write bytes to serial port
 *   'R'                                            : tcflush(TCIFLUSH) + emit SRST barrier
 *   'Q' (or stdin EOF)                             : close port and exit 0
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define MAGIC_DATA  0x52445253U  /* "SRDR" */
#define MAGIC_RESET 0x52535453U  /* "SRST" */

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t length;
    int64_t  mono_ns;
    int64_t  wall_ns;
} ChunkHeader;

static int64_t now_ns(clockid_t clk) {
    struct timespec ts;
    if (clock_gettime(clk, &ts) != 0) return 0;
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static int write_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0) {
        ssize_t n = write(fd, p, len);
        if (n > 0) {
            p += (size_t)n;
            len -= (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = { .fd = fd, .events = POLLOUT };
            int r = poll(&pfd, 1, 1000);
            if (r > 0 && (pfd.revents & POLLOUT)) continue;
            if (r < 0 && errno == EINTR) continue;
            if (r >= 0) errno = r == 0 ? ETIMEDOUT : EIO;
        } else if (n == 0) {
            errno = EIO;
        }
        return -1;
    }
    return 0;
}

static int read_all(int fd, void *buf, size_t len) {
    uint8_t *p = (uint8_t *)buf;
    while (len > 0) {
        ssize_t n = read(fd, p, len);
        if (n > 0) {
            p += (size_t)n;
            len -= (size_t)n;
            continue;
        }
        if (n == 0) return 0;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            struct pollfd pfd = { .fd = fd, .events = POLLIN };
            int r = poll(&pfd, 1, 1000);
            if (r > 0) continue;
        }
        return -1;
    }
    return 1;
}

static speed_t baud_to_speed(long baud) {
    switch (baud) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
        case 460800:  return B460800;
        case 500000:  return B500000;
        case 921600:  return B921600;
        case 1000000: return B1000000;
        default:      return B0;
    }
}

static void boost_priority(void) {
    /* Try modest real-time RR priority first (succeeds when running as root),
     * then fall back to nice -15. Failure is non-fatal. */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 20;
    if (sched_setscheduler(0, SCHED_RR, &sp) != 0) {
        (void)setpriority(PRIO_PROCESS, 0, -15);
    }
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: %s <port> <baudrate>\n", argv[0]);
        return 2;
    }
    const char *port = argv[1];
    char *end = NULL;
    errno = 0;
    long baud = strtol(argv[2], &end, 10);
    speed_t spd = baud_to_speed(baud);
    if (errno || end == argv[2] || *end || spd == B0) {
        fprintf(stderr, "unsupported baud rate: %s\n", argv[2]);
        return 2;
    }

    signal(SIGPIPE, SIG_IGN);
    boost_priority();

    int sfd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (sfd < 0) {
        fprintf(stderr, "open(%s) failed: %s\n", port, strerror(errno));
        return 3;
    }
    if (ioctl(sfd, TIOCEXCL) != 0) {
        fprintf(stderr, "TIOCEXCL(%s) failed: %s\n", port, strerror(errno));
        close(sfd);
        return 4;
    }

    struct termios tio;
    if (tcgetattr(sfd, &tio) != 0) {
        fprintf(stderr, "tcgetattr(%s) failed: %s\n", port, strerror(errno));
        close(sfd);
        return 5;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    if (cfsetispeed(&tio, spd) != 0 || cfsetospeed(&tio, spd) != 0 ||
        tcsetattr(sfd, TCSANOW, &tio) != 0) {
        fprintf(stderr, "tcsetattr(%s) failed: %s\n", port, strerror(errno));
        close(sfd);
        return 6;
    }
    /* Assert DTR/RTS like pyserial default so USB CDC-ACM devices stream immediately. */
    int mctl = 0;
    if (ioctl(sfd, TIOCMGET, &mctl) == 0) {
        mctl |= (TIOCM_DTR | TIOCM_RTS);
        (void)ioctl(sfd, TIOCMSET, &mctl);
    }
    tcflush(sfd, TCIFLUSH);

#ifdef F_SETPIPE_SZ
    (void)fcntl(STDOUT_FILENO, F_SETPIPE_SZ, 262144);
#endif

    if (write_all(STDOUT_FILENO, "SRDR_OK\n", 8) != 0) {
        close(sfd);
        return 7;
    }

    uint8_t rbuf[4096];
    uint8_t wbuf[4096];
    struct pollfd fds[2];
    fds[0].fd = sfd;
    fds[0].events = POLLIN;
    fds[1].fd = STDIN_FILENO;
    fds[1].events = POLLIN;

    int status = 0;
    for (;;) {
        int rc = poll(fds, 2, -1);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (fds[0].revents & POLLIN) {
            ssize_t n = read(sfd, rbuf, sizeof(rbuf));
            if (n > 0) {
                ChunkHeader hdr;
                hdr.magic = MAGIC_DATA;
                hdr.length = (uint32_t)n;
                hdr.mono_ns = now_ns(CLOCK_MONOTONIC);
                hdr.wall_ns = now_ns(CLOCK_REALTIME);
                if (write_all(STDOUT_FILENO, &hdr, sizeof(hdr)) != 0 ||
                    write_all(STDOUT_FILENO, rbuf, (size_t)n) != 0) {
                    break;
                }
            } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                break;
            }
        }
        if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            break;
        }
        if (fds[1].revents & POLLIN) {
            uint8_t cmd = 0;
            int rr = read_all(STDIN_FILENO, &cmd, 1);
            if (rr <= 0 || cmd == 'Q') {
                break;
            }
            if (cmd == 'R') {
                tcflush(sfd, TCIFLUSH);
                ChunkHeader hdr = { MAGIC_RESET, 0, 0, 0 };
                if (write_all(STDOUT_FILENO, &hdr, sizeof(hdr)) != 0) {
                    break;
                }
            } else if (cmd == 'W') {
                uint32_t wlen = 0;
                if (read_all(STDIN_FILENO, &wlen, sizeof(wlen)) != 1) {
                    break;
                }
                while (wlen > 0) {
                    size_t chunk = wlen > sizeof(wbuf) ? sizeof(wbuf) : (size_t)wlen;
                    if (read_all(STDIN_FILENO, wbuf, chunk) != 1) {
                        wlen = 0;
                        goto done;
                    }
                    if (write_all(sfd, wbuf, chunk) != 0) {
                        fprintf(stderr, "write(%s) failed: %s\n", port, strerror(errno));
                        status = 8;
                        goto done;
                    }
                    wlen -= (uint32_t)chunk;
                }
            }
        }
        if (fds[1].revents & (POLLHUP | POLLERR | POLLNVAL)) {
            break;
        }
    }

done:
    close(sfd);
    return status;
}
