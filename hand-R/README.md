# H12 hand bench

H12는 Robotis X330 두 개와 CAN-FD 모터 열 개로 구성된 12자유도 핸드다.
이 디렉터리는 팔 없이 한쪽 H12를 실제 하드웨어에서 제어하는 벤치
프로젝트이며, 왼손과 오른손을 모두 지원한다.

## 구성

| 파일 | 역할 |
| --- | --- |
| [runner.c](runner.c) → `runner` | UDP 명령으로 12관절 PD 위치제어. X330/CAN-FD 하드웨어 계층 포함 |
| [drvchk.c](drvchk.c) → `drvchk` | CAN 모터 10개의 개별 PWM 출력/엔코더 확인 |
| [build.sh](build.sh) | `drvchk`, `runner` 빌드 |
| `latency.sh`, `usermod.sh` | USB serial latency와 dialout 권한 설정 보조 스크립트 |
| `pytact/` | 예전 Python(tact) 기반 실행 경로(`run-h12`, `h12.py`, `eio.c` → `eio.so`, `h12-left.yaml`, `h12-right.yaml`). 자체 `build.sh`로 빌드하며 최상위 `build.sh`에는 포함되지 않음 |
| `test/` | `push-test.c` → `push-test`: 보드 하나의 모터 2개에 키보드로 PWM을 가하는 시험 프로그램. `-b`로 보드 CAN ID를 16진수로 고른다(`10 20 30 40 50` 중에서, 기본 `10`, 예: `-b 20`). 여러 개를 주면(`-b 20 30`) 그 보드들에 같은 duty를 동시에 가한다. 자체 `build.sh`로 빌드 |
| `test/plot-log` | `runner`의 jointpos 로그(CSV)를 읽어 12관절의 목표/실제 위치와 실제 속도를 PNG 한 장으로 그리는 Python 스크립트 (`uv` 필요) |

실행 경로는 다음과 같다.

```text
UDP 명령 → runner의 PD 제어 → 내장 하드웨어 계층 → X330 + CAN (실물)
키보드   → drvchk → CAN 10개 모터 (실물)
```

## 빌드와 환경

C 빌드에는 GCC, Linux SocketCAN, Dynamixel C SDK가 필요하다.
현재 SDK 헤더 경로는 `/usr/local/include/dynamixel_sdk`, 링크 라이브러리는
`libdxl_x64_c`다. 이 라이브러리를 런타임 링커에서도 찾을 수 있어야 한다.

```bash
cd hand-R
bash build.sh
```

`build.sh`는 현재 작업 디렉터리를 기준으로 파일을 찾는다. 이 디렉터리에서
실행해야 한다. `runner`만 빌드하려면 다음을 사용한다.

```bash
gcc -W -Wall -o runner runner.c -lm -I/usr/local/include/dynamixel_sdk -ldxl_x64_c
```

`runner.c`는 하드웨어 계층(`hw_init`/`hw_step`/`hw_finish`)을 자체 포함하며
SocketCAN 송수신 함수도 내장하므로 Dynamixel SDK 외에는 의존하지 않는다. `pytact/`와 `test/`의 파일은 쓰지 않으며, 그쪽 소스도 SocketCAN 함수를 각자 내장한다(`sockcan.h`는 없어졌다).

## 하드웨어 연결

CAN-FD 보드 5개가 모터를 두 개씩 담당하며 송신 ID는
`0x10`, `0x20`, `0x30`, `0x40`, `0x50`이다. X330은 USB serial 버스의
ID 1과 2를 사용한다. Dynamixel Protocol 2.0, baudrate 1 Mbps를 사용한다.

```bash
sudo ip link set can0 up type can bitrate 1000000 dbitrate 1000000 fd on  # can0: bitrate/dbitrate 1 Mbps, FD on
sudo ip link set can0 down                                                # can0 비활성화
```

CAN 인터페이스를 올리고 내리는 스크립트는 이 디렉터리에 들어 있지 않으므로 위 명령을 직접 실행한다.
`runner.c`/`drvchk.c`에 내장된 SocketCAN 송신은
BRS를 끈 CAN-FD 프레임이며, 수신 timeout은 500 ms다. 수신 방식은 아래 "통신 오류 처리"
절을 본다. `runner.c`, `drvchk.c`, `pytact/eio.c`가 같은 방식을 쓴다 (코드는 파일마다 따로 들어 있다).

USB 접근 권한이 필요하면 `bash usermod.sh`로 현재 사용자를 `dialout`에
추가한다. 새 그룹 적용에는 다시 로그인이 필요할 수 있다.
`bash latency.sh`는 **ttyUSB0**의 `latency_timer`를 1로 설정하므로,
다른 USB 포트를 쓰면 스크립트의 경로도 맞춰야 한다.
같은 하드웨어에 `runner`와 `drvchk`를 동시에 실행하지 않는다.

## 관절 순서와 하드웨어 보정

제어기 내부와 관측값의 단위는 rad, rad/s다. `jointpos` 명령만 도(degree) 단위로 받아 rad로 바꾼다.
모든 12관절 명령은 아래 순서를 따른다.

| 인덱스 | 관절 | 구동부 |
| --- | --- | --- |
| 0, 1 | thumb1, thumb2 | X330 ID 1, 2 |
| 2, 3 | thumb3, thumb4 | CAN 엄지 굽힘 |
| 4, 5 | index1, index2 | CAN 검지 |
| 6, 7 | middle1, middle2 | CAN 중지 |
| 8, 9 | ring1, ring2 | CAN 약지 |
| 10, 11 | little1, little2 | CAN 소지 |

관측값은 `y = [q0 ... q11, qd0 ... qd11]`이며 전류 피드백은 포함되지 않는다.

`runner.c`의 `hw_init()`에 들어 있는 현재 보정값은 다음과 같다.

| 항목 | 왼손 (`-t0`) | 오른손 (`-t1`) |
| --- | --- | --- |
| X330 encoder/motor 방향 | `[-1, +1]` | `[+1, -1]` |
| X330 영점 count | `[1486, 1540]` | `[1520, 2510]` |
| CAN encoder/motor 방향 | 10개 모두 `+1` | 10개 모두 `+1` |
| CAN 순열 | `[0, 1, 3, 2, 5, 4, 7, 6, 9, 8]` | `[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]` |

X330 위치는 4096 counts/revolution, CAN 위치는 120000 counts/revolution으로
환산한다. 모터 위치 `m`에서 관절 위치 `q`를 구할 때 손가락 연동을 보정한다.

```text
q[0] = m[0], q[1] = m[1]
i = 2, 4, 6, 8, 10:
    q[i]   = m[i]
    q[i+1] = m[i+1] + 0.25*q[i]
```

따라서 `runner`의 목표값도 이 보정을 포함한 관절 위치다. 예전 10축
`basic.c`(현 `runner.c`의 이전 버전)에서 사용하던 모터 위치와는 다르다.

## runner: C 단독 12관절 위치제어

```bash
./runner -t0 -c0 -u0 -v  # 왼손, can0, /dev/ttyUSB0
./runner -t1 -c0 -u0 -v  # 오른손
./runner -h            # 하드웨어를 열지 않고 사용법 출력
```

`-t`는 필수, `-c`/`-u`의 기본값은 0이다. 시작 상태는 정지이며
`-v`는 50 제어 주기마다 모드와 12관절 위치를 rad로 추가 출력한다.
하드웨어 계층 자체의 관절 출력은 `-v`와 관계없이 매 주기 발생한다.

UDP 포트 **1234**에 한 datagram당 ASCII 명령 하나를 보낸다.

| 명령 | 동작 |
| --- | --- |
| `jointpos q0 ... q11` | 정확히 12개의 유한한 **도(degree)** 목표값으로 PD 제어. 받은 값을 rad로 바꿔 쓴다 |
| `zero` | 현재 자세에서 `pytact/h12.py`의 zero 자세 `[0, 0.5, 0, ...]`로 200 주기(약 0.4초) 선형 ramp 후 유지 |
| `home` | 현재 자세에서 `pytact/h12.py`의 home 자세 `[0.4, 1.0, 0.6, 0.6, 0.5, 0.5, 0.6, ...]`로 같은 ramp 후 유지 |
| `stop` | X330 전류 0, CAN PWM 중립; 위치를 유지하는 명령이 아님 |
| `quit` | 출력 차단과 X330 torque disable 후 종료 |

```bash
python3 - <<'PY'
import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.sendto(b'jointpos 0 30 0 0 0 0 0 0 0 0 0 0', ('127.0.0.1', 1234))
PY
```

`jointpos` 목표값은 trajectory smoothing이나 관절 범위 clipping 없이 적용되며 다음
명령까지 유지된다. `zero`/`home`은 명령을 받은 뒤 첫 제어 주기의 관절 위치에서
출발하며, 다시 보내면 그 시점의 자세에서 ramp를 새로 시작한다. 잘못된 명령은
기존 목표값과 모드를 바꾸지 않는다. `pid`, `test`는 지원하지 않는다.

### jointpos 로그

`jointpos` 명령을 받을 때마다 받은 명령과 그 순간 측정된 관절각을 CSV 파일에 한 줄씩 남긴다.
엑셀에서 바로 열 수 있다.

- 파일은 첫 `jointpos` 명령을 받을 때 `test/runner-YYYYMMDD-HHMMSS.csv`로 만든다. `runner` 실행 파일 옆의 `test/` 폴더이며, 어느 폴더에서 실행해도 같다.
  `jointpos`가 한 번도 들어오지 않으면 파일을 만들지 않는다. `zero`/`home`/`stop`과 잘못된 명령은 기록하지 않는다.
- 쉼표로 구분한 25개 열이며 첫 줄은 머리글 `time,cmd0,...,cmd11,q0,...,q11`이다.
- 시간은 첫 기록부터의 경과 시간(초, 소수점 3자리), 각도는 모두 도(degree) 단위로 소수점 2자리다.
- 측정값은 직전 제어 주기(최대 2 ms 전)에 읽은 값이다. 첫 측정 전에 들어온 명령은 측정값 칸을 비워 둔다.
- 파일을 만들지 못하면 오류를 한 번 출력하고 로그 없이 제어를 계속한다.

로그는 `test/plot-log`로 그림으로 만든다. 관절마다 왼쪽에 목표/실제 위치, 오른쪽에 실제 속도를 그리고,
관절별 평균/최대 오차와 최대 속도를 터미널에 출력한다.

```bash
./test/plot-log                          # test/(또는 현재 폴더, hand-R/)의 가장 최근 runner-*.csv
./test/plot-log test/runner-xxx.csv      # 지정한 로그 → test/runner-xxx-plot.png
./test/plot-log test/runner-xxx.csv -o a.png  # 출력 파일 지정
./test/plot-log test/runner-xxx.csv --sharey  # 모든 관절의 세로축 범위를 같게
```

`uv`가 matplotlib을 자동으로 받아 실행한다. 속도는 로그의 실제 위치를 시간으로 미분한 값이라
로그 간격(30 Hz면 약 33 ms)의 평균 속도이며, `runner`가 제어에 쓰는 2 ms 속도와는 다르다.

`runner.c`는 하드웨어 구현을 `hw_init/hw_step/hw_finish`로 직접 포함하며,
UDP 명령 처리, 외부 PD, 주기 제어도 같은 파일에 있다. X330은 사전에 current mode(0)로 설정되어 있어야 하며,
초기화 시 operating mode를 자동 변경하지 않는다. 첫 `hw_step`은 출력 0으로
초기 관절 위치를 읽는다.

| 설정 | X330 2관절 | CAN 10관절 |
| --- | --- | --- |
| `kp` | `1.0` | `1.8` |
| `kd` | `0.02` | `0.02` |
| 적분 게인 | 0 | 0 |
| 출력 제한 | `motor_dir * 1000 * tau`, raw register 값 ±600 | normalized voltage ±0.8 (`CAN_DUTY_LIMIT`, 최대의 80%), PWM `0x199A..0xE666` |

게인은 `runner.c`의 `kp`/`kd` 배열에서 바꾼다. CAN 10관절은 `kp` 1.8, duty 제한 0.8이므로 오차 약 25도부터 출력이 제한값에 걸린다. 전류 레지스터
스케일과 제한은 `hw_step()`에 있으며, ±600은 코드의 raw 명령값이다.
제어 루프는 2 ms를 목표로 하고 속도는 고정 `DT=0.002`로 계산한다.
quit, SIGINT/SIGTERM 시 `hw_finish()`로 정리한다.
`hw_finish()`는 CAN 중립 PWM 송수신 후 X330 torque를 disable하고 포트를 닫는다.
초기화 오류 시 `hw_init()`은 내부에서 바로 종료할 수 있다.

### 통신 오류 처리

`hw_step`의 통신(CAN-FD 또는 Dynamixel)이 실패해도 `runner`는 종료하지 않는다.

- **실패하면** 모드를 정지로 바꿔 출력을 0으로 하고 매 주기 다시 시도한다. 처음 실패할 때
  `runner: hardware exchange failed, motors released; retrying`을 출력한다.
- **복구되면** `runner: hardware exchange recovered after N failed ticks`를 출력한다. 복구 직후
  한 주기는 출력 0으로 관절 위치만 다시 읽고, 그 뒤 새 명령(`jointpos`/`zero`/`home`)이 오면 다시 추종한다.
  장갑처럼 명령이 계속 들어오는 경우에는 복구되자마자 이어서 따라간다.
- **한쪽 버스만 실패해도** 두 버스를 매 주기 모두 시도한다. CAN 보드 하나가 응답하지 않아도 나머지 보드에는
  0 출력 명령이 전달된다.
- 실패 중에 들어온 `jointpos`는 로그의 측정값 칸이 비어 있다.
- 세부 오류 메시지는 1초에 한 번까지만 출력한다.

CAN-FD 응답은 다음과 같이 받는다 (`hand-1/runner.c`와 같은 방식).

- 보내기 전에 수신 큐에 남아 있던 프레임을 버린다.
- 보드마다 응답 CAN ID를 확인한다. 응답 ID는 첫 교환에서 받은 값으로 정해지며 시작할 때
  `CAN reply IDs: 0x10->0x.. ...`로 출력한다. 그 뒤로는 그 ID의 프레임만 해당 보드의 응답으로 쓴다.
- 길이가 8바이트보다 짧은 프레임, 에러 프레임, 다른 ID의 프레임은 버린다.
- 응답 대기 시간은 0.5초다. 한 주기에서 한 보드가 실패하면 나머지 보드는 0.05초만 기다린다.
- 응답을 기다리는 중의 Ctrl-C는 오류로 취급하지 않고 바로 종료 절차로 넘어간다.

`drvchk`와 `pytact/eio.c`(`run-h12 -x`)도 같은 방식으로 응답을 받고, 실패해도 종료하지 않고 다시 시도한다.

- **`drvchk`**: 실패하면 출력 단계를 0으로 내리고 0.1초 간격으로 다시 시도한다. 엔코더 값은 마지막 값을 유지한다.
  복구된 뒤에는 `]`로 출력 단계를 다시 올린다. `can` 인터페이스가 없으면 시작할 때 오류를 내고 끝난다.
- **`pytact/eio.c`**: `step()`이 실패해도 0을 돌려주므로 `run-h12`가 종료되지 않는다. 실패 중에는 출력을 0으로 하고
  관측값 `y`는 마지막 값을 유지한다. 복구되면 한 번은 출력 0으로 관절 위치만 다시 읽고 그다음부터 제어기의 `tau`를 쓴다.
  `reset()`(시작할 때의 첫 읽기)은 이전처럼 실패하면 종료한다.

## drvchk: CAN 모터 개별 확인

```bash
./drvchk -t0 -c0   # 왼손
./drvchk -t1 -c0   # 오른손
```

`-t`는 필수(0=왼손, 1=오른손)이며, 없거나 값이 잘못되면 usage를 출력하고 종료한다.
`-c`는 CAN 인덱스로 기본값 0이다.

위치제어 대신 선택한 CAN 모터에 직접 PWM을 가한다. X330은 다루지 않는다.

| 키 | 동작 |
| --- | --- |
| `1` … `9`, `0` | CAN 모터 10개 중 하나 선택; 출력 단계 0으로 초기화 |
| `[` / `]` | 출력 단계 감소/증가, 범위 `-8..8` |
| Space | 출력 단계 0 |
| `q` | 중립 PWM 전송 후 종료, 통신 주파수 출력 |

단계당 duty 변화량은 `0x1000`, 중립은 `0x8000`이다. 모터 map/direction은
`drvchk.c`에 좌우별 테이블로 별도로 들어 있으며 `-t`로 선택한다.

## Manus 연동

`/home/ubuntu/distro/dev/manus/manus-out -g3`은 H12용 12관절 `jointpos` 명령을
만든다. `manus-out`은 자신의 `calib/`를 참조하므로 해당 디렉터리에서 실행한다.
출력은 한 손뿐이다. 장갑이 하나만 연결되면 그 장갑을, 양손이 모두 연결되면
왼손만 보낸다. 메시지는 ZMQ와 UDP 모두 `jointpos v0 ... v11`로 같다.
단위는 도(degree)이며 `runner`와 `pytact/h12.py` 모두 `jointpos`를 도로 해석한다.
기본 출력은 ZMQ(`ipc:///dev/shm/default`)이며 `pytact/run-h12`가 이를 받아
`h12.py`의 `jointpos` 명령(도 단위)으로 처리한다.
`runner`은 ZMQ를 받지 않는다. `manus-out -g3 -u`는 `127.0.0.1`의 UDP 포트
1234(기본값)로 보내므로 같은 머신의 `runner`가 `jointpos` 명령으로 직접 받는다.
포트는 `-u3333` 또는 `-u 3333`처럼 바꿀 수 있다.

`manus-out`을 Ctrl-C(또는 SIGTERM)로 끝내면 마지막으로 `quit`을 같은 경로로 보낸다.
따라서 `runner`와 `pytact/run-h12`도 함께 종료한다.

## 검증 범위

하드웨어 계층을 내장한 `runner.c`는 경고를 오류로 처리한 컴파일과
하드웨어를 열지 않는 도움말/인자 검증을 확인했다. 변경 후 전체 실물 제어
루프는 아직 벤치 검증 전이다.
