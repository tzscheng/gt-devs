#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <poll.h>
#include <stdarg.h>
#include <time.h>
#include <termio.h>
#include <pthread.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>


//#define N_DRIVER 1
#define N_DRIVER 5

int flag;
int opcode;
long cnt;

//hand type tables, selected by -t: [0]=left hand, [1]=right hand
static const int motor_map_tbl[2][10] = {
    {0, 1, 3, 2, 5, 4, 7, 6, 9, 8},
    {1, 0, 2, 3, 4, 5, 6, 7, 8, 9},
};
// NOTE: runner.c의 motor_dir[12]와 앞부분이 다른 것은 의도된 것임.
// runner.c의 motor_dir[0], [1]은 dynamixel(X330)용이고 (왼손 [0]=-1, 오른손 [1]=-1),
// CAN 모터 10개는 motor_dir[2..11]에 해당한다.
// drvchk는 dynamixel을 다루지 않으므로 여기 10개는 runner.c의 [2..11]과 대응하며 전부 +1이다.
static const int motor_dir_tbl[2][10] = {
    {+1, +1, +1, +1, +1, +1, +1, +1, +1, +1},
    {+1, +1, +1, +1, +1, +1, +1, +1, +1, +1},
};

int motor_map[10];
int motor_dir[10];

int motor;
int L;

int duty[10];
int dpos[10];
int dvel[10];
int dpos_old[10];


// ---- SocketCAN (CAN-FD) helpers ----
// Same reply handling as runner.c: stale frames are flushed before each request,
// a reply must be a complete data frame with the board's reply ID, and a failed
// exchange is reported and retried by the caller instead of ending the program.

#define CAN_REPLY_TIMEOUT       0.5    // [s] wait for a board's reply
#define CAN_REPLY_TIMEOUT_SHORT 0.05   // [s] for the other boards of a cycle once one has failed, and at shutdown
static int reply_id[N_DRIVER];   // reply CAN ID of each board (-1 = not known yet), learned on the first exchange
static int reply_id_shown;
static long can_dropped;         // frames thrown away: stale, malformed or with an unexpected ID

static double seconds_since(struct timespec t0){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (t.tv_sec-t0.tv_sec) + (t.tv_nsec-t0.tv_nsec)*1e-9;
}

// Error message, at most one per second: a dead bus fails on every cycle.
static void fail_log(const char *fmt, ...){
    static struct timespec last;
    static int shown;
    if (shown && seconds_since(last) < 1.0) return;
    clock_gettime(CLOCK_MONOTONIC, &last);
    shown = 1;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static int can_init(int ch){
    int fd;
    struct sockaddr_can addr;

    for(int i = 0; i < N_DRIVER; i++) reply_id[i] = -1;

    if ((fd = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
	perror("Socket");
	return -1;
    }

    int enable_canfd = 1;
    setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd));

    struct ifreq ifr= {0};
    snprintf(ifr.ifr_name, IFNAMSIZ, "can%d", ch);
    // Without this check a missing interface gives index 0 = "all CAN interfaces".
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
	perror(ifr.ifr_name);
	close(fd);
	return -1;
    }

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    int priority=5;
    setsockopt(fd, SOL_SOCKET, SO_PRIORITY, &priority, sizeof(priority));

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
	perror("Bind");
	close(fd);
	return -1;
    }

    return fd;
}

// Throw away whatever is already waiting (e.g. a reply that arrived after its timeout).
static void can_flush(int fd){
    struct canfd_frame old;
    while (recv(fd, &old, sizeof(old), MSG_DONTWAIT) > 0) can_dropped++;
}

static int can_send_u16s(int fd, int id, int *d, int n){
    struct canfd_frame frame;
    memset(&frame, 0, sizeof(frame));    // flags = 0: BRS off
    frame.len = (unsigned char)2*n;
    frame.can_id = (unsigned int)id;

    for(int i = 0; i < n; i++){
        frame.data[2*i] = (unsigned char)(d[i] / 256);
	frame.data[2*i+1] = (unsigned char)(d[i] % 256);
    }

    if(write(fd, &frame, sizeof(frame)) != sizeof(frame)) return -1;   // errno says why
    return 0;
}

// Wait up to `timeout` seconds for a data frame carrying n big-endian u32 values.
// want >= 0: only a frame with that CAN ID is taken; other frames are some other
// board's late reply and are dropped (taking one would put the encoder values on
// the wrong motors). want < 0: the first valid frame is taken.
// Returns 0 and fills *id and d[], or -1 with errno set (ETIMEDOUT on timeout).
static int can_recv_u32s(int fd, int want, int *id, int *d, int n, double timeout){
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    for (;;) {
	double left = timeout - seconds_since(t0);
	if (left <= 0) { errno = ETIMEDOUT; return -1; }

	struct pollfd p = {fd, POLLIN, 0};
	int ready = poll(&p, 1, (int)(left*1000.0) + 1);
	if (ready < 0) {
	    if (errno == EINTR) continue;    // a signal is not a bus error; the deadline still holds
	    return -1;
	}
	if (ready == 0) { errno = ETIMEDOUT; return -1; }

	struct canfd_frame frame;
	ssize_t ret = recv(fd, &frame, sizeof(frame), MSG_DONTWAIT);
	if (ret < 0) {
	    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
	    return -1;
	}

	// Only a complete classic/FD data frame that is long enough is a reply.
	if ((ret != CAN_MTU && ret != CANFD_MTU) || (frame.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) || frame.len < 4*n) {
	    can_dropped++;
	    continue;
	}
	int rid = (int)(frame.can_id & CAN_EFF_MASK);
	if (want >= 0 && rid != want) { can_dropped++; continue; }

	*id = rid;
	for(int i = 0; i < n; i++) d[i] = (int)frame.data[4*i]*256*256*256 + (int)frame.data[4*i+1]*256*256 + (int)frame.data[4*i+2]*256 + (int)frame.data[4*i+3];
	return 0;
    }
}

// One CAN round trip: a duty frame (2 motors) to each board, an encoder frame back
// from each, raw[2*i], raw[2*i+1] = the two values of board i. Every board is tried
// even after one has failed, so that a zero-duty command still reaches the boards
// that do answer. Returns 0 when all boards replied, -1 otherwise (raw[] is then
// only partly filled and must not be used).
static int can_exchange(int fd, const int *ids, int *duty_cmd, int *raw){
    int failed = 0;
    long dropped0 = can_dropped;

    for(int i = 0; i < N_DRIVER; i++) {
	int id;

	can_flush(fd);
	if (can_send_u16s(fd, ids[i], duty_cmd+2*i, 2) < 0) {
	    fail_log("CAN-FD send failed: board %d id 0x%x: %s", i, ids[i], strerror(errno));
	    failed = 1;
	    continue;
	}

	// The reply ID is not known in advance: the first reply of each board
	// defines it, and from then on only that ID is accepted for the board.
	double timeout = failed ? CAN_REPLY_TIMEOUT_SHORT : CAN_REPLY_TIMEOUT;
	if (can_recv_u32s(fd, reply_id[i], &id, raw+2*i, 2, timeout) < 0) {
	    if (reply_id[i] >= 0) fail_log("CAN-FD reply failed: board %d request 0x%x reply 0x%x: %s", i, ids[i], reply_id[i], strerror(errno));
	    else fail_log("CAN-FD reply failed: board %d request 0x%x: %s", i, ids[i], strerror(errno));
	    failed = 1;
	    continue;
	}
	reply_id[i] = id;
    }

    if (can_dropped != dropped0) fail_log("CAN-FD: dropped unexpected frames (%ld so far)", can_dropped);
    if (failed) return -1;

    if (!reply_id_shown) {
	reply_id_shown = 1;
	int distinct = 1;
	fprintf(stderr, "CAN reply IDs:");
	for(int i = 0; i < N_DRIVER; i++) {
	    fprintf(stderr, " 0x%x->0x%x", ids[i], reply_id[i]);
	    for(int k = 0; k < i; k++) if (reply_id[k] == reply_id[i]) distinct = 0;
	}
	fprintf(stderr, "\n");
	if (!distinct) fprintf(stderr, "CAN reply IDs are not distinct: a late reply of another board cannot be told apart\n");
    }
    return 0;
}


int getch(void){
    int ch;
    struct termios old;
    struct termios new;

    tcgetattr(0, &old);

    new = old;
    new.c_lflag &= ~(ICANON|ECHO);
    new.c_cc[VMIN] = 1;
    new.c_cc[VTIME] = 0;

    tcsetattr(0, TCSAFLUSH, &new);
    ch = getchar();
    tcsetattr(0, TCSAFLUSH, &old);

    return ch;
}


void* key_thread(void *args) {
    char ch;
    
    while(flag == 0) { 
	ch = getch();

	switch(ch){
	case '1': motor = motor_map[0]; L = 0; break;
	case '2': motor = motor_map[1]; L = 0; break;	    
	case '3': motor = motor_map[2]; L = 0; break;
	case '4': motor = motor_map[3]; L = 0; break;
	case '5': motor = motor_map[4]; L = 0; break;
	case '6': motor = motor_map[5]; L = 0; break;
	case '7': motor = motor_map[6]; L = 0; break;
	case '8': motor = motor_map[7]; L = 0; break;    
	case '9': motor = motor_map[8]; L = 0; break;
	case '0': motor = motor_map[9]; L = 0; break;    
	case '[': L -= 1; break;
	case ']': L += 1; break;
	case ' ': L =  0; break;
	case 'q': flag = -1;
	default: break;
	}

	if(L > 8) L = 8;
	else if(L < -8) L = -8;
    }

    pthread_exit(args);
}


static void usage(const char *prog){
    printf("usage: %s -t 0|1 [-c CAN-index]\n"
           "  -t 0=left, 1=right (required); -c defaults to 0\n"
           "keys: 1..9,0 select motor, [ ] duty down/up, space zero duty, q quit\n",
           prog);
}


int main(int argc, char* argv[]) {
    int i, opt, ch=0, type=-1;
    int send_id[5] = {0x10, 0x20, 0x30, 0x40, 0x50};
    //int send_id[5] = {0x40, 0x20, 0x30, 0x40, 0x50};
    int raw[10];
    long can_fail = 0;    // consecutive failed exchanges
    
    while((opt = getopt(argc, (char* const*)argv, "c:t:h")) != -1) {
	switch(opt) {
	case 'c': ch = atoi(optarg); break; //can channel
	case 't': //hand type: 0=left, 1=right
	    if (strcmp(optarg, "0") == 0) type = 0;
	    else if (strcmp(optarg, "1") == 0) type = 1;
	    else { usage(argv[0]); return 64; }
	    break;
	case 'h': usage(argv[0]); return 0;
	default: usage(argv[0]); return 64;
	}
    }

    if (optind != argc || type < 0) { usage(argv[0]); return 64; }

    memcpy(motor_map, motor_map_tbl[type], sizeof(motor_map));
    memcpy(motor_dir, motor_dir_tbl[type], sizeof(motor_dir));

    // Open the bus before the key thread switches the terminal to raw mode, so
    // that a failure here leaves the terminal as it was.
    int fd = can_init(ch);
    if (fd < 0) return 1;

    pthread_t th;
    pthread_create(&th, NULL, &key_thread, (void*)NULL);
    printf("start: %s hand, can%d\n", type == 0 ? "left" : "right", ch);

    struct timespec t1={0, 0}, t2={0, 0};
    clock_gettime(CLOCK_MONOTONIC, &t1);

    while(flag == 0) {
	for(i = 0; i < 10; i++) duty[i] = 0x8000;
	duty[motor] += motor_dir[motor] * L * 0x1000;
	
	for(i = 0; i < 10; i++){
	    if (duty[i] > 0xFFFF) duty[i] = 0xFFFF;
	    else if (duty[i] < 0x0000) duty[i] = 0x0000;
	}
	
 	//can_send_u16s(fd, send_id, duty, 10);
 	//can_send_u16s(fd, 0x11, duty, 2); 
	
	if (can_exchange(fd, send_id, duty, raw) < 0) {
	    // Lost the boards: stop driving (level 0) and keep retrying; the
	    // encoder values stay as they were. Raise the level again with ].
	    if (!can_fail) fprintf(stderr, "drvchk: CAN exchange failed, duty level set to 0; retrying\n");
	    can_fail++;
	    L = 0;
	    usleep(100000);
	    continue;
	}
	if (can_fail) { fprintf(stderr, "drvchk: CAN exchange recovered after %ld failures\n", can_fail); can_fail = 0; }
	for(i = 0; i < 10; i++) dpos[motor_map[i]] = raw[i];

	//int dd[10];
	//for(i = 0; i < 10; i++) dd[i] = dpos[i] - dpos_old[i];
	
	//printf("[%8ld:%d:%d]  %5x %5x | %5d %5d \n", cnt, motor, L, duty[0], duty[1], dpos[0], dpos[1]);
	printf("[%8ld:%d:%d]  %5x %5x %5x %5x %5x %5x %5x %5x %5x %5x| %5d %5d %5d %5d %5d %5d %5d %5d %5d %5d\n", cnt, motor, L, duty[0], duty[1], duty[2], duty[3], duty[4], duty[5], duty[6], duty[7], duty[8], duty[9], dpos[0], dpos[1], dpos[2], dpos[3], dpos[4], dpos[5], dpos[6], dpos[7], dpos[8], dpos[9]);
	
	for(i = 0; i < 10; i++) dpos_old[i] = dpos[i];
	cnt++;
    }

    //set zero duty
    for(i = 0; i < 10; i++) duty[i] = 0x8000;
    //can_send_u16s(fd, send_id, duty, 10);
    
    for(i = 0; i < N_DRIVER; i++){
	int id, reply[2];
	can_flush(fd);
	if (can_send_u16s(fd, send_id[i], duty+2*i, 2) < 0) continue;
	can_recv_u32s(fd, reply_id[i], &id, reply, 2, CAN_REPLY_TIMEOUT_SHORT);
    }


    //calculate communication frequency
    clock_gettime(CLOCK_MONOTONIC, &t2);
    double sec = ((double)t2.tv_sec+1.0e-9*t2.tv_nsec) - ((double)t1.tv_sec+1.0e-9*t1.tv_nsec);
    double hz = (double)cnt/sec;
    printf("time: %.5f sec  %.5f hz\n", sec, hz);

    usleep(10000);
    if (close(fd) < 0) perror("Close");
    usleep(10000);
    
    pthread_join(th, NULL);
    fprintf(stderr, "%s: shutdown\n", argv[0]);
    return 0;
}
