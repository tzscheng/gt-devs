// H12 standalone 12-DOF joint position controller, UDP port 1234.
// Self-contained: the X330 + CAN-FD hardware layer (hw_init/hw_step/hw_finish) lives below.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>
#include <errno.h>
#include <limits.h>
#include <signal.h>
#include <time.h>
#include <netinet/in.h>

#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include "dynamixel_sdk.h"


#define N_JOINT 12

// ---- hardware layer: calibration, X330 (Dynamixel) + CAN-FD I/O, observations ----

#define N_PULSES_PER_REV 120000 //25600  //256*100
#define N_DRIVER 5
#define DT 0.002

//X330 address
#define ADDR_OPERATING_MODE         11
#define ADDR_TORQUE_ENABLE          64
#define ADDR_GOAL_CURRENT           102
#define ADDR_PRESENT_POSITION       132 

static int send_id[N_DRIVER] = {0x10, 0x20, 0x30, 0x40, 0x50};

static int flx_motor_map[10];
static int encoder_dir[12];
static int motor_dir[12];
static int dxl_off[2];

static int dpos[12]; 
static int duty[10];
static double q_old[12];

static int groupwrite_num;
static int groupread_num;

static int fd1; //can-fd file descripter
static int fd2; //dynamixel file descripter
static long cnt;
static int recv_id;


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

static int fail_step(const char *msg){
    fprintf(stderr, "%s\n", msg);
    fflush(stderr);
    return -1;
}

static void m2q(double *m, double *q){
    double ratio = 0.25;
    q[0] = m[0];
    q[1] = m[1];
    q[2] = m[2];
    q[3] = m[3] + ratio*q[2];
    q[4] = m[4];
    q[5] = m[5] + ratio*q[4];
    q[6] = m[6];
    q[7] = m[7] + ratio*q[6];
    q[8] = m[8];
    q[9] = m[9] + ratio*q[8];
    q[10] = m[10];
    q[11] = m[11] + ratio*q[10];
}

static int write_dynamixel_current(int *mA){
    int dxl_comm_result = COMM_TX_FAIL;
    uint8_t dxl_addparam_result = False;

    dxl_addparam_result = groupSyncWriteAddParam(groupwrite_num, 1, mA[0], 2);
    if (dxl_addparam_result != True) return fail_step("[ID1] groupSyncWrite addparam failed");
    dxl_addparam_result = groupSyncWriteAddParam(groupwrite_num, 2, mA[1], 2);
    if (dxl_addparam_result != True) return fail_step("[ID2] groupSyncWrite addparam failed");

    groupSyncWriteTxPacket(groupwrite_num);
    if ((dxl_comm_result = getLastTxRxResult(fd2, 2.0)) != COMM_SUCCESS) {
	fprintf(stderr, "Dynamixel write failed: %s\n", getTxRxResult(2.0, dxl_comm_result));
	return -1;
    }
    groupSyncWriteClearParam(groupwrite_num);
    return 0;
}

static int read_dynamixel_position(void){
    int dxl_comm_result = COMM_TX_FAIL;
    uint8_t dxl_getdata_result = False;

    groupSyncReadTxRxPacket(groupread_num);
    if ((dxl_comm_result = getLastTxRxResult(fd2, 2.0)) != COMM_SUCCESS) {
	fprintf(stderr, "Dynamixel read failed: %s\n", getTxRxResult(2.0, dxl_comm_result));
	return -1;
    }
    if ((dxl_getdata_result = groupSyncReadIsAvailable(groupread_num, 1, ADDR_PRESENT_POSITION, 4)) != True) return fail_step("[ID1] groupSyncRead getdata failed");
    if ((dxl_getdata_result = groupSyncReadIsAvailable(groupread_num, 2, ADDR_PRESENT_POSITION, 4)) != True) return fail_step("[ID2] groupSyncRead getdata failed");

    dpos[0] = groupSyncReadGetData(groupread_num, 1, ADDR_PRESENT_POSITION, 4);
    dpos[1] = groupSyncReadGetData(groupread_num, 2, ADDR_PRESENT_POSITION, 4);
    return 0;
}

static int exchange_can_duty(int *duty_cmd){
    int tmp[10];

    for(int i = 0; i < N_DRIVER; i++) {
	if (can_send_u16s(fd1, send_id[i], duty_cmd+2*i, 2) < 0) return -1;
	int ret = can_recv_u32s(fd1, &recv_id, tmp+2*i, 2);
	if (ret <= 0) {
	    fprintf(stderr, "CAN-FD receive failed at frame %d send_id=0x%x ret=%d\n", i, send_id[i], ret);
	    fflush(stderr);
	    return -1;
	}
    }
    for(int i = 0; i < 10; i++) dpos[i+2] = tmp[flx_motor_map[i]];
    return 0;
}

static void update_observation(double *y, int update_velocity){
    double q[12];
    double m[12];

    for(int i = 0; i < 2; i++) m[i] = (double)encoder_dir[i] * M_PI * (double)(dpos[i] - dxl_off[i])/2048.0;
    for(int i = 2; i < 12; i++) m[i] = (double)encoder_dir[i] * 2.0*M_PI * (double)dpos[i]/(double)N_PULSES_PER_REV;

    m2q(m, q);

    for(int i = 0; i < 12; i++) {
	y[i] = q[i];
	y[i+12] = update_velocity ? (q[i] - q_old[i])/DT : 0.0;
	q_old[i] = q[i];
    }

    printf("[%ld] %6.2f %6.2f %6.2f %6.2f   %6.2f %6.2f   %6.2f %6.2f   %6.2f %6.2f   %6.2f %6.2f\n", cnt, q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], q[8], q[9], q[10], q[11]);
}

static void hw_init(int ch, int tty, int type) {
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    //left hand case
    if (type == 0){
	flx_motor_map[0] = 0; flx_motor_map[1] = 1; flx_motor_map[2] = 3; flx_motor_map[3] = 2; flx_motor_map[4] = 5; flx_motor_map[5] = 4; flx_motor_map[6] = 7; flx_motor_map[7] = 6; flx_motor_map[8] = 9; flx_motor_map[9] = 8;
	motor_dir[0] = -1; motor_dir[1] = 1; motor_dir[2] = 1; motor_dir[3] = 1; motor_dir[4] = 1; motor_dir[5] = 1; motor_dir[6] = 1; motor_dir[7] = 1; motor_dir[8] = 1; motor_dir[9] = 1; motor_dir[10] = 1; motor_dir[11] = 1;
	encoder_dir[0] = -1; encoder_dir[1] = 1; encoder_dir[2] = 1; encoder_dir[3] = 1; encoder_dir[4] = 1; encoder_dir[5] = 1; encoder_dir[6] = 1; encoder_dir[7] = 1; encoder_dir[8] = 1; encoder_dir[9] = 1; encoder_dir[10] = 1; encoder_dir[11] = 1;
	dxl_off[0] = 1486;
	dxl_off[1] = 1540;
    }

    //right hand case
    else if(type == 1){
	flx_motor_map[0] = 1; flx_motor_map[1] = 0; flx_motor_map[2] = 2; flx_motor_map[3] = 3; flx_motor_map[4] = 4; flx_motor_map[5] = 5; flx_motor_map[6] = 6; flx_motor_map[7] = 7; flx_motor_map[8] = 8; flx_motor_map[9] = 9;
	motor_dir[0] = 1; motor_dir[1] = -1; motor_dir[2] = 1; motor_dir[3] = 1; motor_dir[4] = 1; motor_dir[5] = 1; motor_dir[6] = 1; motor_dir[7] = 1; motor_dir[8] = 1; motor_dir[9] = 1; motor_dir[10] = 1; motor_dir[11] = 1;
	encoder_dir[0] = 1; encoder_dir[1] = -1; encoder_dir[2] = 1; encoder_dir[3] = 1; encoder_dir[4] = 1; encoder_dir[5] = 1; encoder_dir[6] = 1; encoder_dir[7] = 1; encoder_dir[8] = 1; encoder_dir[9] = 1; encoder_dir[10] = 1; encoder_dir[11] = 1;
	dxl_off[0] = 1520;
	dxl_off[1] = 2510;
    }
    
    else {
	printf("Hand type=%d should be 0(left) or 1(right)\n", type);
	exit(1);
    }
    
    fd1 = can_init(ch);
    if(fd1 < 0) exit(1);

    char devname[32];
    sprintf(devname, "/dev/ttyUSB%d", tty);
    fd2 = portHandler(devname);
    if(fd2 < 0) exit(1);
		    
    // Initialize PacketHandler Structs
    packetHandler();
    groupwrite_num = groupSyncWrite(fd2, 2.0, ADDR_GOAL_CURRENT, 2);
    groupread_num = groupSyncRead(fd2, 2.0, ADDR_PRESENT_POSITION, 4);
    
    int dxl_comm_result = COMM_TX_FAIL;             // Communication result
    uint8_t dxl_addparam_result = False;              // AddParam result
    //uint8_t dxl_getdata_result = False;               // GetParam result
    uint8_t dxl_error = 0;                          // Dynamixel error

    // Open port
    if (openPort(fd2)) printf("Succeeded to open the port!\n");
    else {printf("Failed to open the port!\n"); exit(1);}

    // Set port baudrate
    if (setBaudRate(fd2, 1000000)) printf("Succeeded to change the baudrate!\n");
    else {printf("Failed to change the baudrate!\n"); exit(1);}
    
    // Enable Dynamixel1 Torque
    write1ByteTxRx(fd2, 2.0, 1, ADDR_TORQUE_ENABLE, 1);
    if ((dxl_comm_result = getLastTxRxResult(fd2, 2.0)) != COMM_SUCCESS) printf("%s\n", getTxRxResult(2.0, dxl_comm_result));
    else if ((dxl_error = getLastRxPacketError(fd2, 2.0)) != 0) printf("%s\n", getRxPacketError(2.0, dxl_error));
    else printf("Dynamixel1 has been successfully connected \n");

    // Enable Dynamixel2 Torque
    write1ByteTxRx(fd2, 2.0, 2, ADDR_TORQUE_ENABLE, 1);
    if ((dxl_comm_result = getLastTxRxResult(fd2, 2.0)) != COMM_SUCCESS) printf("%s\n", getTxRxResult(2.0, dxl_comm_result));
    else if ((dxl_error = getLastRxPacketError(fd2, 2.0)) != 0) printf("%s\n", getRxPacketError(2.0, dxl_error));
    else printf("Dynamixel2 has been successfully connected \n");

    // Add parameter storage for Dynamixel#1 present position value
    dxl_addparam_result = groupSyncReadAddParam(groupread_num, 1);
    if (dxl_addparam_result != True) { fprintf(stderr, "[ID1] groupSyncRead addparam failed\n"); exit(1); }

    // Add parameter storage for Dynamixel#2 present position value
    dxl_addparam_result = groupSyncReadAddParam(groupread_num, 2);
    if (dxl_addparam_result != True) { fprintf(stderr, "[ID2] groupSyncRead addparam failed\n"); exit(1); }
}

static int hw_step(double* tau, double* y){
    int mA[2];

    double v[10]; //normalized voltage (-1 ~ 1)
    int tmp[10];

    //torque to mA 
    for(int i = 0; i < 2; i++) {
	mA[i] = motor_dir[i]*(int)(1000.0*tau[i]);
	if(mA[i] > 600) mA[i] = 600;
	else if (mA[i] < -600) mA[i] = -600;
    }
			       
    //torque to duty (motor 3-12)
    for(int i = 0; i < 10; i++) {
	//torque to normalized voltage
	v[i] = (double)motor_dir[i+2] * 1.0 * tau[i+2];
	if (v[i] > 1.0) v[i] = 1.0;
	else if (v[i] < -1.0) v[i] = -1.0;

	//normalized voltage -> PWM duty (0-65536)
	tmp[i] = (int)((double)0x8000*v[i]) + 0x8000;
	//if(i >= 6) tmp[i] = 0x8000;
        //tmp[i] = 0x8000;
	
        //overflow check (double check)
	if(tmp[i] > 65535) tmp[i] = 0xFFFF;  //65535
	else if(tmp[i] < 0) tmp[i] = 0x0000; //0
    }

    if (write_dynamixel_current(mA) < 0) return -1;
    if (read_dynamixel_position() < 0) return -1;

    //cAN-FD send-receive
    for(int i = 0; i < 10; i++) duty[i] = tmp[flx_motor_map[i]];
    if (exchange_can_duty(duty) < 0) return -1;
    update_observation(y, cnt > 0);
    cnt++;
    return 0;
}

static void hw_finish(void){

    //CAN-FD
    for(int i = 0; i < 10; i++) duty[i] = 0x8000;
    for(int i = 0; i < N_DRIVER; i++) {
	can_send_u16s(fd1, send_id[i], duty+2*i, 2);
	can_recv_u32s(fd1, &recv_id, dpos+2*i, 2);
    }
    
    // Disable Dynamixel torque
    write1ByteTxRx(fd2, 2.0, 1, ADDR_TORQUE_ENABLE, 0);
    write1ByteTxRx(fd2, 2.0, 2, ADDR_TORQUE_ENABLE, 0);
    closePort(fd2);
    
    usleep(10000);
    if (close(fd1) < 0) perror("Close");
}

// ---- UDP command handling and PD position control ----

// Joint order: thumb1..4, index1..2, middle1..2, ring1..2, little1..2.
// The first two joints are X330; the remaining ten are CAN joints.
//static double kp[N_JOINT] = {1.0, 1.0, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6};
//static double kd[N_JOINT] = {0.02, 0.02, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01};
static double kp[N_JOINT] = {1.0, 1.0,    1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
static double kd[N_JOINT] = {0.02, 0.02,    0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02};



static int sd = -1;
static volatile sig_atomic_t exiting;
static int mode;                 // 0=stopped, 1=direct joint target, 2=ramp to target
static double target[N_JOINT];
static double ramp_start[N_JOINT];
static int ramp_tick = -1;       // -1: capture ramp_start from q on the next control tick

// Presets follow pytact/h12.py ('zero'/'home'); h12.py ramps over 700 ticks, this uses RAMP_TICKS.
#define RAMP_TICKS 200
static const double q_zero[N_JOINT] = {0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
static const double q_home[N_JOINT] = {0.4, 1.0, 0.6, 0.6, 0.5, 0.5, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6};

static void on_signal(int sig){ (void)sig; exiting = 1; }

static double seconds_between(struct timespec a, struct timespec b){
    return (a.tv_sec-b.tv_sec) + (a.tv_nsec-b.tv_nsec)*1e-9;
}

static void usage(const char *prog){
    printf("usage: %s -t 0|1 [-c CAN-index] [-u ttyUSB-index] [-v]\n"
           "  -t 0=left, 1=right (required); -c/-u default to 0\n"
           "  UDP :1234: joint q0 ... q11 (radians), zero, home, stop, quit\n"
           "  zero/home ramp from the current pose to the pytact/h12.py preset over %d ticks\n"
           "  q0/q1=X330 ID1/ID2, q2..q11=CAN flexion joints (hardware order)\n"
           "  Starts stopped; stop sends zero current/PWM, quit disables X330 torque.\n", prog, RAMP_TICKS);
}

// Validate the entire command before changing the active target or mode.
static int handle_command(char *buf){
    char *next_word;
    char *word = strtok_r(buf, " \t\r\n", &next_word);
    if (!word) return 1;

    double candidate[N_JOINT] = {0};
    int new_mode = 1;
    if (!strcmp(word, "joint")) {
        for (int i = 0; i < N_JOINT; i++) {
            char *value = strtok_r(NULL, " \t\r\n", &next_word), *end;
            if (!value) return 0;
            errno = 0;
            candidate[i] = strtod(value, &end);
            if (end == value || *end || errno || !isfinite(candidate[i])) return 0;
        }
    } else if (!strcmp(word, "zero")) {
        memcpy(candidate, q_zero, sizeof(candidate));
        new_mode = 2;
    } else if (!strcmp(word, "home")) {
        memcpy(candidate, q_home, sizeof(candidate));
        new_mode = 2;
    } else if (!strcmp(word, "stop")) new_mode = 0;
    else if (!strcmp(word, "quit")) new_mode = -1;
    else return 0;

    if (strtok_r(NULL, " \t\r\n", &next_word)) return 0;
    if (new_mode < 0) exiting = 1;
    else {
        memcpy(target, candidate, sizeof(target));
        mode = new_mode;
        ramp_tick = -1;   // a repeated zero/home restarts its ramp from the current pose
    }
    return 1;
}

int main(int argc, char **argv){
    int ch = 0, tty = 0, type = -1, verbose = 0, c, rc = 0;
    
    while ((c = getopt(argc, argv, "c:u:t:vh")) != -1) {
        if (c == 'h') { usage(argv[0]); return 0; }
        if (c == 'v') { verbose = 1; continue; }
        if (c != 'c' && c != 'u' && c != 't') { usage(argv[0]); return 64; }

	char *end;
        errno = 0;
        long value = strtol(optarg, &end, 10);
	
        if (errno || end == optarg || *end || value < 0 || value > INT_MAX) {
            usage(argv[0]); return 64;
        }
	
        if (c == 'c') ch = (int)value;
        else if (c == 'u') tty = (int)value;
        else type = (int)value;
    }
    
    if (optind != argc || (type != 0 && type != 1)) { usage(argv[0]); return 64; }
    struct sigaction sa = {0};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    sd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sd < 0) { perror("UDP socket"); return 1; }
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(1234);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(sd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("UDP bind");
        close(sd);
        return 1;
    }
    
    hw_init(ch, tty, type);
    printf("H12 %s: can%d, /dev/ttyUSB%d, UDP :1234; stopped\n", type == 0 ? "left" : "right", ch, tty);

    double y[2*N_JOINT] = {0}, tau[N_JOINT] = {0};
    double *q = y, *qd = y + N_JOINT;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long count = 0;
    
    while (!exiting) {
        // Bounded work per control tick; all targets update on this thread.
        for (int i = 0; i < 32 && !exiting; i++) {
            char buf[4096];
            ssize_t n = recv(sd, buf, sizeof(buf)-1, MSG_DONTWAIT | MSG_TRUNC);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
                perror("UDP recv");
                rc = 1;
                break;
            }
	    
            if ((size_t)n >= sizeof(buf) || memchr(buf, '\0', (size_t)n)) {
                fprintf(stderr, "Invalid UDP command length/content\n");
                continue;
            }
	    
            buf[n] = '\0';
            if (!handle_command(buf)) {
                fprintf(stderr, "Invalid command: joint needs exactly 12 finite radians; zero/home/stop/quit take no arguments\n");
            }
            // Apply stop before processing any subsequently queued movement.
            if (mode == 0) break;
        }
	
        if (exiting || rc) break;
        // The first transaction is zero drive to obtain initial joint positions.
        if (count) {
            double s = 1.0;   // fraction of the way from ramp_start to target
            if (mode == 2) {
                if (ramp_tick < 0) { memcpy(ramp_start, q, sizeof(ramp_start)); ramp_tick = 0; }
                s = (double)ramp_tick / RAMP_TICKS;
                if (ramp_tick < RAMP_TICKS) ramp_tick++;
            }
            for (int i = 0; i < N_JOINT; i++) {
                double ref = mode == 2 ? ramp_start[i] + s*(target[i] - ramp_start[i]) : target[i];
                tau[i] = mode ? kp[i]*(ref - q[i]) - kd[i]*qd[i] : 0.0;
            }
        }
	
        // Bound X330 input before hw_step converts it to an integer current.
        for (int i = 0; i < 2; i++) tau[i] = fmax(-0.6, fmin(0.6, tau[i]));
	
        if (hw_step(tau, y) < 0) {
            rc = 1;
            break;
        }
	
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (verbose && count % 50 == 0) {
            printf("[%ld mode:%d]", count, mode);
            for (int i = 0; i < N_JOINT; i++) printf(" %6.3f", q[i]);
            putchar('\n');
        }
	
        count++;
        next.tv_nsec += (long)(DT*1e9);
        if (next.tv_nsec >= 1000000000L) { next.tv_sec++; next.tv_nsec -= 1000000000L; }
        // Skip missed deadlines; hw_step computes velocity using its fixed DT.
        if (seconds_between(now, next) > 0) next = now;
	
        int error;
        do { error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL); }
        while (error == EINTR && !exiting);
        if (error && error != EINTR) { rc = 1; break; }
    }
    
    hw_finish();
    if (sd >= 0) close(sd);
    return rc;
}
