#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

//---- SocketCAN helpers (formerly sockcan.h) ----
static int can_init(int ch){
    int fd;
    char buf[32];
    struct sockaddr_can addr;

    if ((fd = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
	perror("Socket");
	return -1;
    }

    int enable_canfd = 1;
    setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd));

    sprintf(buf, "can%d", ch);
    struct ifreq ifr= {0};
    strncpy(ifr.ifr_name, buf, IFNAMSIZ-1);
    ioctl(fd, SIOCGIFINDEX, &ifr);

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 500000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int priority=5;
    setsockopt(fd, SOL_SOCKET, SO_PRIORITY, &priority, sizeof(priority));

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
	perror("Bind");
	return -1;
    }

    return fd;
}

static int can_send_u16s(int fd, int id, int *d, int n){
    struct canfd_frame frame;
    frame.flags = 0; //BRS off
    frame.len = (unsigned char)2*n;

    frame.can_id = (unsigned int)id;
    int i;

    for(i = 0; i < n; i++){
        frame.data[2*i] = (unsigned char)(d[i] / 256);
	frame.data[2*i+1] = (unsigned char)(d[i] % 256);
    }

    if(write(fd, &frame, sizeof(frame)) != sizeof(frame)) {
	perror("Write.....");
	return -1;
    }

    return 0;
}

static volatile sig_atomic_t stopped;

static void stop(int sig) {
    (void)sig;
    stopped = 1;
}

#define MAX_BOARD 5   /* the H12 boards: 0x10 0x20 0x30 0x40 0x50 */

/* Adds the board CAN IDs of one argument ("20" or "20,30") to the list.
   Always hex, with or without 0x: "20" and "0x20" are both 0x20. */
static int add_boards(const char *arg, int *board, int *n) {
    const char *p = arg;
    for (;;) {
        char *end;
        long value = strtol(p, &end, 16);
        if (end == p || (*end && *end != ',') ||
            value < 0x10 || value > 0x50 || value % 0x10) {
            fprintf(stderr, "Invalid board CAN ID (one of 10 20 30 40 50): %s\n", arg);
            return -1;
        }
        for (int i = 0; i < *n; ++i) {
            if (board[i] == (int)value) {
                fprintf(stderr, "Board CAN ID given twice: 0x%lX\n", value);
                return -1;
            }
        }
        board[(*n)++] = (int)value;
        if (!*end) return 0;
        p = end + 1;
    }
}

int main(int argc, char **argv) {
    int ch = 0, board[MAX_BOARD], n_board = 0, opt, status = 0;
    while ((opt = getopt(argc, argv, "b:c:h")) != -1) {
        if (opt == 'c') {
            char *end;
            long value = strtol(optarg, &end, 10);
            if (!*optarg || *end || value < 0 || value > 999999) {
                fprintf(stderr, "Invalid CAN channel: %s\n", optarg);
                return 1;
            }
            ch = (int)value;
        } else if (opt == 'b') {
            if (add_boards(optarg, board, &n_board) < 0) return 1;
        } else {
            printf("Usage: %s [-b BOARD_ID...] [-c CAN_CHANNEL]\n"
                   "-b: board CAN IDs in hex, any of 10 20 30 40 50 (default 10)\n"
                   "    several boards get the same duties: -b 20 30, -b 20,30 or -b 20 -b 30\n"
                   "-c: CAN channel N of canN (default 0)\n"
                   "[ decrease both duties, ] increase both duties (motor 1: 0x1000, motor 2: 0x0800)\n"
                   "Space: neutral (0x8000), q/Ctrl+C: neutral and quit\n", argv[0]);
            return opt == 'h' ? 0 : 1;
        }
    }
    /* "-b 20 30": getopt leaves the IDs after the first one as plain arguments. */
    for (; optind < argc; ++optind) {
        if (add_boards(argv[optind], board, &n_board) < 0) return 1;
    }
    if (!n_board) board[n_board++] = 0x10;

    struct termios saved, raw;
    if (tcgetattr(STDIN_FILENO, &saved) < 0) {
        perror("tcgetattr");
        return 1;
    }
    /* can_init does not check SIOCGIFINDEX; reject missing interfaces here. */
    char name[32];
    snprintf(name, sizeof(name), "can%d", ch);
    if (!if_nametoindex(name)) {
        fprintf(stderr, "CAN interface not found: %s\n", name);
        return 1;
    }
    int fd = can_init(ch);
    if (fd < 0) return 1;

    struct sigaction action = {0};
    action.sa_handler = stop;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);
    sigaction(SIGHUP, &action, NULL);
    raw = saved;
    raw.c_lflag &= ~(ICANON | ECHO);
    raw.c_cc[VMIN] = 1;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) < 0) {
        perror("tcsetattr");
        close(fd);
        return 1;
    }

    int duty[2] = {0x8000, 0x8000};
    printf("%s, CAN ID", name);
    for (int i = 0; i < n_board; ++i) printf(" 0x%X", board[i]);
    printf(", motors 1 and 2 of each board\n"
           "[: decrease  ]: increase  Steps: motor 1=0x1000, motor 2=0x0800\n"
           "Space: neutral  q/Ctrl+C: quit\n"
           "duty: 0x8000 0x8000\n");
    /* Refresh the command every 10 ms, while servicing keys and CAN replies. */
    while (!stopped) {
        for (int i = 0; i < n_board; ++i) {
            if (can_send_u16s(fd, board[i], duty, 2) < 0) status = 1;
        }
        if (status) break;
        struct pollfd input = {.fd = STDIN_FILENO, .events = POLLIN};
        int ready = poll(&input, 1, 10);
        if (ready < 0) {
            if (errno == EINTR) continue;
            perror("poll");
            status = 1;
            break;
        }
        if (input.revents & POLLIN) {
            char key;
            if (read(STDIN_FILENO, &key, 1) != 1) break;
            if (key == 'q') break;
            if (key == '[' || key == ']' || key == ' ') {
                const int step[2] = {0x1000, 0x0800};
                for (int i = 0; i < 2; ++i) {
                    int value = key == ' ' ? 0x8000 :
                                duty[i] + (key == ']' ? step[i] : -step[i]);
                    if (value < 0) value = 0;
                    if (value > 0xffff) value = 0xffff;
                    duty[i] = value;
                }
                printf("duty: 0x%04X 0x%04X\n", duty[0], duty[1]);
            }
        }
        if (input.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        struct canfd_frame reply;
        /* Feedback is unused; drain without waiting for a connected motor. */
        for (int i = 0; i < 64; ++i) {
            if (recv(fd, &reply, sizeof(reply), MSG_DONTWAIT) <= 0) break;
        }
    }

    duty[0] = duty[1] = 0x8000;
    /* Every board is tried, so that one failure does not leave the others driven. */
    for (int i = 0; i < n_board; ++i) {
        if (can_send_u16s(fd, board[i], duty, 2) < 0) status = 1;
    }
    usleep(10000);
    close(fd);
    if (tcsetattr(STDIN_FILENO, TCSANOW, &saved) < 0) {
        perror("tcsetattr");
        status = 1;
    }
    return status;
}
