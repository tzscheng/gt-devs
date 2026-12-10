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
#include <poll.h>
#include <stdarg.h>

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
#define CAN_DUTY_LIMIT 0.9   // CAN motors: cut the normalized PWM duty at +-80% of full scale
#define CAN_KP 1.8           // CAN motors (motor 3-12): P gain [duty/rad]
#define CAN_KD 0.02          // CAN motors (motor 3-12): D gain [duty/(rad/s)]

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

// Set by SIGINT/SIGTERM. The I/O helpers below stop waiting when it is set.
static volatile sig_atomic_t exiting;

// CAN reply handling
#define CAN_REPLY_TIMEOUT       0.5    // [s] wait for a board's reply
#define CAN_REPLY_TIMEOUT_SHORT 0.05   // [s] for the other boards of a tick once one has failed, and at shutdown
static int reply_id[N_DRIVER] = {-1, -1, -1, -1, -1};   // reply CAN ID of each board, learned on the first exchange
static int reply_id_shown;
static long can_dropped;         // frames thrown away: stale, malformed or with an unexpected ID
static int obs_valid;            // the previous hw_step succeeded: q_old is fresh, velocity can be computed

static double seconds_since(struct timespec t0){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (t.tv_sec-t0.tv_sec) + (t.tv_nsec-t0.tv_nsec)*1e-9;
}

// Error message, at most one per second: a dead bus fails on every control tick.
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


// ---- SocketCAN (CAN-FD) helpers ----

static int can_init(int ch){
    int fd;
    struct sockaddr_can addr;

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
// the wrong joints). want < 0: the first valid frame is taken.
// Returns 0 and fills *id and d[], or -1 with errno set (ETIMEDOUT on timeout,
// EINTR when a signal asked the runner to exit).
static int can_recv_u32s(int fd, int want, int *id, int *d, int n, double timeout){
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    for (;;) {
	double left = timeout - seconds_since(t0);
	if (left <= 0) { errno = ETIMEDOUT; return -1; }

	struct pollfd p = {fd, POLLIN, 0};
	int ready = poll(&p, 1, (int)ceil(left*1000.0));
	if (ready < 0) {
	    if (errno == EINTR && !exiting) continue;
	    return -1;
	}
	if (ready == 0) { errno = ETIMEDOUT; return -1; }

	struct canfd_frame frame;
	ssize_t ret = recv(fd, &frame, sizeof(frame), MSG_DONTWAIT);
	if (ret < 0) {
	    if (errno == EAGAIN || errno == EWOULDBLOCK || (errno == EINTR && !exiting)) continue;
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

static int fail_step(const char *msg){
    fail_log("%s", msg);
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

    // A failed call may have left its parameters behind; adding them again would fail.
    groupSyncWriteClearParam(groupwrite_num);

    dxl_addparam_result = groupSyncWriteAddParam(groupwrite_num, 1, mA[0], 2);
    if (dxl_addparam_result != True) return fail_step("[ID1] groupSyncWrite addparam failed");
    dxl_addparam_result = groupSyncWriteAddParam(groupwrite_num, 2, mA[1], 2);
    if (dxl_addparam_result != True) return fail_step("[ID2] groupSyncWrite addparam failed");

    groupSyncWriteTxPacket(groupwrite_num);
    if ((dxl_comm_result = getLastTxRxResult(fd2, 2.0)) != COMM_SUCCESS) {
	fail_log("Dynamixel write failed: %s", getTxRxResult(2.0, dxl_comm_result));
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
	fail_log("Dynamixel read failed: %s", getTxRxResult(2.0, dxl_comm_result));
	return -1;
    }
    if ((dxl_getdata_result = groupSyncReadIsAvailable(groupread_num, 1, ADDR_PRESENT_POSITION, 4)) != True) return fail_step("[ID1] groupSyncRead getdata failed");
    if ((dxl_getdata_result = groupSyncReadIsAvailable(groupread_num, 2, ADDR_PRESENT_POSITION, 4)) != True) return fail_step("[ID2] groupSyncRead getdata failed");

    dpos[0] = groupSyncReadGetData(groupread_num, 1, ADDR_PRESENT_POSITION, 4);
    dpos[1] = groupSyncReadGetData(groupread_num, 2, ADDR_PRESENT_POSITION, 4);
    return 0;
}

// One CAN round trip: a duty frame to each of the 5 boards, an encoder frame back
// from each. Every board is tried even after one has failed, so that a zero-duty
// command still reaches the boards that do answer. dpos is updated only when all
// five replied. Returns 0 on success, -1 on any failure.
static int exchange_can_duty(int *duty_cmd){
    int tmp[10], failed = 0;
    long dropped0 = can_dropped;

    for(int i = 0; i < N_DRIVER; i++) {
	int id;

	can_flush(fd1);
	if (can_send_u16s(fd1, send_id[i], duty_cmd+2*i, 2) < 0) {
	    if (errno == EINTR && exiting) return -1;
	    fail_log("CAN-FD send failed: board %d id 0x%x: %s", i, send_id[i], strerror(errno));
	    failed = 1;
	    continue;
	}

	// The reply ID is not known in advance: the first reply of each board
	// defines it, and from then on only that ID is accepted for the board.
	double timeout = failed ? CAN_REPLY_TIMEOUT_SHORT : CAN_REPLY_TIMEOUT;
	if (can_recv_u32s(fd1, reply_id[i], &id, tmp+2*i, 2, timeout) < 0) {
	    if (errno == EINTR && exiting) return -1;
	    if (reply_id[i] >= 0) fail_log("CAN-FD reply failed: board %d request 0x%x reply 0x%x: %s", i, send_id[i], reply_id[i], strerror(errno));
	    else fail_log("CAN-FD reply failed: board %d request 0x%x: %s", i, send_id[i], strerror(errno));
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
	printf("CAN reply IDs:");
	for(int i = 0; i < N_DRIVER; i++) {
	    printf(" 0x%x->0x%x", send_id[i], reply_id[i]);
	    for(int k = 0; k < i; k++) if (reply_id[k] == reply_id[i]) distinct = 0;
	}
	printf("\n");
	if (!distinct) printf("CAN reply IDs are not distinct: a late reply of another board cannot be told apart\n");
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
	if (v[i] > CAN_DUTY_LIMIT) v[i] = CAN_DUTY_LIMIT;
	else if (v[i] < -CAN_DUTY_LIMIT) v[i] = -CAN_DUTY_LIMIT;

	//normalized voltage -> PWM duty (0-65536)
	tmp[i] = (int)((double)0x8000*v[i]) + 0x8000;
	//if(i >= 6) tmp[i] = 0x8000;
        //tmp[i] = 0x8000;
	
        //overflow check (double check)
	if(tmp[i] > 65535) tmp[i] = 0xFFFF;  //65535
	else if(tmp[i] < 0) tmp[i] = 0x0000; //0
    }

    // Both buses are served on every tick, even when one of them fails, so that a
    // zero command still reaches the side that works.
    int dxl_ok = write_dynamixel_current(mA) == 0 && read_dynamixel_position() == 0;

    //cAN-FD send-receive
    for(int i = 0; i < 10; i++) duty[i] = tmp[flx_motor_map[i]];
    int can_ok = exchange_can_duty(duty) == 0;

    if (!dxl_ok || !can_ok) {
	obs_valid = 0;   // y keeps its old value; no velocity from it after recovery
	return -1;
    }
    update_observation(y, obs_valid);
    obs_valid = 1;
    cnt++;
    return 0;
}

static void hw_finish(void){

    //CAN-FD
    for(int i = 0; i < 10; i++) duty[i] = 0x8000;
    for(int i = 0; i < N_DRIVER; i++) {
	int id, reply[2];
	can_flush(fd1);
	if (can_send_u16s(fd1, send_id[i], duty+2*i, 2) < 0) continue;
	can_recv_u32s(fd1, reply_id[i], &id, reply, 2, CAN_REPLY_TIMEOUT_SHORT);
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
static double kp[N_JOINT] = {1.0, 1.0,    CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP, CAN_KP};
static double kd[N_JOINT] = {0.02, 0.02,    CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD, CAN_KD};



static int sd = -1;
static int mode;                 // 0=stopped, 1=direct joint target, 2=ramp to target
static double target[N_JOINT];
static double ramp_start[N_JOINT];
static int ramp_tick = -1;       // -1: capture ramp_start from q on the next control tick

// Presets follow pytact/h12.py ('zero'/'home'); h12.py ramps over 700 ticks, this uses RAMP_TICKS.
#define RAMP_TICKS 200
static const double q_zero[N_JOINT] = {0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
static const double q_home[N_JOINT] = {0.4, 1.0, 0.6, 0.6, 0.5, 0.5, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6};

// jointpos log (CSV): one row per accepted jointpos command, holding the
// command and the joint angles measured at that moment (degrees, 2 decimals).
// The file is created on the first jointpos, so a run without any jointpos
// command leaves no file behind. It goes to the test/ folder next to the
// runner executable, whatever the current directory is.
static FILE *logfp;
static int log_failed;           // the file could not be created: do not retry
static struct timespec log_t0;   // time of the first logged command
static double cmd_deg[N_JOINT];  // last accepted jointpos command, as received (degrees)

static void on_signal(int sig){ (void)sig; exiting = 1; }

// q: latest measured joint angles in radians, or NULL before the first measurement.
static void log_jointpos(const double *q){
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    if (!logfp) {
        if (log_failed) return;
        // <folder of the runner executable>/test/runner-YYYYMMDD-HHMMSS.csv
        char name[PATH_MAX + 64], stamp[48];
        ssize_t len = readlink("/proc/self/exe", name, PATH_MAX - 1);
        char *slash = NULL;
        if (len > 0) { name[len] = '\0'; slash = strrchr(name, '/'); }
        if (slash) slash[1] = '\0';          // keep "<dir>/"
        else name[0] = '\0';                 // unknown: relative to the current directory
        time_t wall = time(NULL);
        struct tm tm;
        localtime_r(&wall, &tm);
        strftime(stamp, sizeof(stamp), "test/runner-%Y%m%d-%H%M%S.csv", &tm);
        strcat(name, stamp);
        logfp = fopen(name, "w");
        if (!logfp) { perror(name); log_failed = 1; return; }
        setvbuf(logfp, NULL, _IOLBF, 0);   // a line is on disk as soon as it is written
        log_t0 = now;
        // header: time,cmd0..cmd11,q0..q11 (time in seconds, angles in degrees)
        fprintf(logfp, "time");
        for (int i = 0; i < N_JOINT; i++) fprintf(logfp, ",cmd%d", i);
        for (int i = 0; i < N_JOINT; i++) fprintf(logfp, ",q%d", i);
        fputc('\n', logfp);
        printf("jointpos log: %s\n", name);
    }

    fprintf(logfp, "%.3f", (now.tv_sec-log_t0.tv_sec) + (now.tv_nsec-log_t0.tv_nsec)*1e-9);
    for (int i = 0; i < N_JOINT; i++) fprintf(logfp, ",%.2f", cmd_deg[i]);
    for (int i = 0; i < N_JOINT; i++) {
        if (q) fprintf(logfp, ",%.2f", q[i]*180.0/M_PI);
        else   fputc(',', logfp);          // no measurement yet: empty cell
    }
    fputc('\n', logfp);
}

static double seconds_between(struct timespec a, struct timespec b){
    return (a.tv_sec-b.tv_sec) + (a.tv_nsec-b.tv_nsec)*1e-9;
}

static void usage(const char *prog){
    printf("usage: %s -t 0|1 [-c CAN-index] [-u ttyUSB-index] [-v]\n"
           "  -t 0=left, 1=right (required); -c/-u default to 0\n"
           "  UDP :1234: jointpos q0 ... q11 (degrees), zero, home, stop, quit\n"
           "  zero/home ramp from the current pose to the pytact/h12.py preset over %d ticks\n"
           "  q0/q1=X330 ID1/ID2, q2..q11=CAN flexion joints (hardware order)\n"
           "  Starts stopped; stop sends zero current/PWM, quit disables X330 torque.\n", prog, RAMP_TICKS);
}

// Validate the entire command before changing the active target or mode.
// Returns 0 for an invalid command, 2 for an accepted jointpos, 1 otherwise.
// jointpos values arrive in DEGREES and are converted to radians here; the
// rest of the controller (target, presets, q, gains) works in radians.
static int handle_command(char *buf){
    char *next_word;
    char *word = strtok_r(buf, " \t\r\n", &next_word);
    if (!word) return 1;

    double candidate[N_JOINT] = {0};
    double deg[N_JOINT] = {0};
    int new_mode = 1, is_jointpos = 0;
    if (!strcmp(word, "jointpos")) {
        is_jointpos = 1;
        for (int i = 0; i < N_JOINT; i++) {
            char *value = strtok_r(NULL, " \t\r\n", &next_word), *end;
            if (!value) return 0;
            errno = 0;
            candidate[i] = strtod(value, &end);
            if (end == value || *end || errno || !isfinite(candidate[i])) return 0;
            deg[i] = candidate[i];
            candidate[i] *= M_PI/180.0;   // degrees -> radians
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
    if (is_jointpos) memcpy(cmd_deg, deg, sizeof(cmd_deg));
    return is_jointpos ? 2 : 1;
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
    long count = 0, comm_fail = 0;   // comm_fail: consecutive failed hw_step calls
    int q_valid = 0;                 // q holds the measurement of the previous tick
    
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
            int accepted = handle_command(buf);
            if (!accepted) {
                fprintf(stderr, "Invalid command: jointpos needs exactly 12 finite degrees; zero/home/stop/quit take no arguments\n");
            }
            // q is the measurement of the previous control tick (at most DT old);
            // before the first hw_step and while the hardware does not answer
            // there is none.
            if (accepted == 2) log_jointpos(q_valid ? q : NULL);
            // Apply stop before processing any subsequently queued movement.
            if (mode == 0) break;
        }
	
        if (exiting || rc) break;
        // Drive only on a fresh measurement: the first transaction, and every
        // one after a failed exchange, is zero drive to (re)read the joints.
        for (int i = 0; i < N_JOINT; i++) tau[i] = 0.0;
        if (q_valid) {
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
            if (exiting) break;
            // Lost the hand: release the motors until a new command arrives and
            // keep retrying; do not exit.
            if (!comm_fail) fprintf(stderr, "runner: hardware exchange failed, motors released; retrying\n");
            comm_fail++;
            q_valid = 0;
            mode = 0;
        } else {
            if (comm_fail) fprintf(stderr, "runner: hardware exchange recovered after %ld failed ticks\n", comm_fail);
            comm_fail = 0;
            q_valid = 1;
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
    if (logfp) fclose(logfp);
    if (sd >= 0) close(sd);
    return rc;
}
