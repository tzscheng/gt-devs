#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>
#include <errno.h>
#include <poll.h>
#include <stdarg.h>
#include <time.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include "dynamixel_sdk.h"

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

static int obs_valid;     // the previous exchange succeeded: q_old is fresh, velocity can be computed
static int drive_ok;      // the measurement the controller saw is fresh: its tau may be applied
static long comm_fail;    // consecutive failed step() calls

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

// dpos is updated only when all five boards replied.
static int exchange_can_duty(int *duty_cmd){
    int tmp[10];

    if (can_exchange(fd1, send_id, duty_cmd, tmp) < 0) return -1;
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

void init(const char* args) {
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    int ch, tty, type, ret;
    ret = sscanf(args, "%d %d %d", &ch, &tty, &type);
    if (ret != 3){
	fprintf(stderr, "argument error\n");
	exit(1);
    }
    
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
	//flx_motor_map[0] = 0; flx_motor_map[1] = 1; flx_motor_map[2] = 3; flx_motor_map[3] = 2; flx_motor_map[4] = 5; flx_motor_map[5] = 4; flx_motor_map[6] = 7; flx_motor_map[7] = 6; flx_motor_map[8] = 9; flx_motor_map[9] = 8;
	flx_motor_map[0] = 0; flx_motor_map[1] = 1; flx_motor_map[2] = 2; flx_motor_map[3] = 3; flx_motor_map[4] = 4; flx_motor_map[5] = 5; flx_motor_map[6] = 6; flx_motor_map[7] = 7; flx_motor_map[8] = 8; flx_motor_map[9] = 9;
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

// A communication failure (CAN-FD or Dynamixel) does not end the run: step()
// still returns 0 (tact.CEnv exits the process on a negative return), y keeps its
// last value, and the motors are released (zero output) and the exchange retried
// on every call. After the hardware answers again, one more zero-output step
// re-reads the joints; from the next call on tau is applied again.
int step(double* tau, double* q_ref, double* qd_ref, double* kp, double* kd, double* y){
    (void)q_ref; (void)qd_ref; (void)kp; (void)kd;   // real HW: motor controller has its own PD, ignore targets
    int mA[2];
    static double zero_tau[12];
    if (!drive_ok) tau = zero_tau;   // tau was computed from a stale y: do not apply it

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

    // Both buses are served on every call, even when one of them fails, so that a
    // zero command still reaches the side that works.
    int dxl_ok = write_dynamixel_current(mA) == 0 && read_dynamixel_position() == 0;

    //cAN-FD send-receive
    for(int i = 0; i < 10; i++) duty[i] = tmp[flx_motor_map[i]];
    int can_ok = exchange_can_duty(duty) == 0;

    if (!dxl_ok || !can_ok) {
	if (!comm_fail) fprintf(stderr, "eio: hardware exchange failed, motors released; retrying\n");
	comm_fail++;
	obs_valid = 0;   // y keeps its old value; no velocity from it after recovery
	drive_ok = 0;
	return 0;
    }
    if (comm_fail) fprintf(stderr, "eio: hardware exchange recovered after %ld failed steps\n", comm_fail);
    comm_fail = 0;
    update_observation(y, obs_valid);
    obs_valid = 1;
    drive_ok = 1;    // y is fresh: the next tau may be applied
    cnt++;
    return 0;
}

void reset(double* y){
    // Do not call step() here: it is an exported CEnv ABI symbol, and h12 has
    // hit loader/symbol-preemption issues when reset re-entered it internally.
    // Keep reset as a dedicated zero-command readback path.
    int zero_mA[2] = {0};

    for(int i = 0; i < 10; i++) duty[i] = 0x8000;

    if (write_dynamixel_current(zero_mA) < 0 ||
	read_dynamixel_position() < 0 ||
	exchange_can_duty(duty) < 0) {
	fprintf(stderr, "reset step failed\n");
	fflush(stderr);
	exit(1);
    }

    cnt = 0;
    comm_fail = 0;
    obs_valid = 0;   // as before: the first step() after reset reports zero velocity
    drive_ok = 1;
    update_observation(y, 0);
}


void finish(){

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
