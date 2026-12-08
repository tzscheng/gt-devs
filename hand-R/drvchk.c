#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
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
int dtmp[2];	       


// ---- SocketCAN (CAN-FD) helpers ----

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


static int can_recv_u32s(int fd, int *id, int *d, int n){
    struct canfd_frame frame;

    int ret = read(fd, &frame, sizeof(frame));
    if (ret <= 0) return ret;

    *id = (int)frame.can_id;
    int i;

    for(i = 0; i < n; i++) d[i] = (int)frame.data[4*i]*256*256*256 + (int)frame.data[4*i+1]*256*256 + (int)frame.data[4*i+2]*256 + (int)frame.data[4*i+3];

    return ret;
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
    int recv_id;
    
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

    pthread_t th;
    pthread_create(&th, NULL, &key_thread, (void*)NULL);
    
    int fd = can_init(ch);
    if (fd < 0) exit(0);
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
	
	for(i = 0; i < N_DRIVER; i++){
	    can_send_u16s(fd, send_id[i], duty+2*i, 2);
	    can_recv_u32s(fd, &recv_id, dtmp, 2);
	    
	    dpos[motor_map[2*i]] = dtmp[0];
	    dpos[motor_map[2*i+1]] = dtmp[1];
	}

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
	can_send_u16s(fd, send_id[i], duty+2*i, 2);
	can_recv_u32s(fd, &recv_id, dpos+2*i, 2);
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
