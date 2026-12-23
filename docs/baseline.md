# 로봇 기준선 실측 기록

로봇(STELLA N2, ODROID-C4)의 현재 상태를 실측한 기록이다. 작업은 `openspec/changes/verify-robot-baseline`. 값은 **측정한 것만** 적고, 하지 못한 것은 "미측정"으로 둔다. IP·MAC·SSID·계정 정보는 적지 않는다.

측정일: 2026-12-12

> **2026-12-14 변경:** 이 문서의 실측 값은 모두 **Ubuntu 22.04(Humble)에서 잰 것**이다. 라이다 끊김이 다시 나와서 로봇 OS를 제조사 지원 버전인 20.04(Foxy)로 되돌리기로 했다([plan.md](plan.md) 12/14). 20.04 재설치 뒤에는 토픽 주기·CPU·메모리·`cmd_vel` 동작·네트워크를 **다시 잰다.** 아래 §0의 Humble 빌드 수정 표는 22.04에서만 필요하고, 20.04(Foxy)는 제조사 원본이 그대로 빌드되는지 먼저 확인한다(**미확인**). 부팅 설정(`overlays`)·장치 이름 규칙·모터 제어기 설정 확인은 OS와 무관하게 다시 해야 할 수 있다.

## 0. 환경

| 항목 | 값 | 비고 |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS (jammy) — **12/14에 20.04(Foxy)로 되돌리기로 함** | 12/10 팀 결정(공식 20.04·Foxy 이미지 대신 22.04). 24.04도 시도했으나 USB Wi-Fi 어댑터가 동작하지 않아 22.04로 확정했었음. 12/14에 라이다 끊김이 재발해 제조사 지원 버전으로 변경 |
| ROS 배포판 (`ROS_DISTRO`) | humble | `/opt/ros`에 `humble`만 있음 |
| 커널 | 4.9.337-17 (제조사 구형 커널) | UART가 `ttyS*`로 잡힘 |
| STELLA 패키지 (`~/colcon_ws/src`) | 제조사 저장소를 다시 받아 빌드함 (아래 수정 필요) | OS 재설치로 기존 `~/colcon_ws`가 사라졌었음 |
| bringup (`stella_bringup`) | `ros2 launch stella_bringup robot.launch.py`가 끝까지 시작됨 (12/12) | 라이다와 IMU 동작은 관찰로 확인. 바퀴는 속도 명령이 없어 정지(정상). 토픽 목록·주기·모터 구동은 미측정 |

### Humble에서 STELLA 패키지를 빌드할 때 필요한 수정

제조사 저장소(`ntrexlab/STELLA_ODROID_C4_ROS2`, `main` 브랜치 하나, 2022년 5월 이후 갱신 없음)는 Foxy 기준이라 Humble(C++17)에서 그대로는 빌드되지 않는다. 로봇의 사본(`~/colcon_ws/src`)에서만 고쳤고 이 저장소에는 제조사 코드를 올리지 않는다.

| 패키지 | 증상 | 수정 | 결과 |
|---|---|---|---|
| `stella_ahrs` | `listener.cpp`에서 `reference to 'data' is ambiguous`. `listener.h`의 `using namespace std;`와 전역 `char data[8];`가 C++17의 `std::data()`와 충돌 | `listener.h`, `listener.cpp`의 전역 변수 이름 `data`를 `ahrs_data`로 변경 | 빌드 성공 (29.7초, 경고만). `MwAHRS_arm.a` 링크도 통과 |
| `ydlidar` | `ydlidar_node.cpp`에서 `no matching function for call to Node::declare_parameter(const char[N])` 15건. Humble에서는 기본값 없는 `declare_parameter("이름")`가 없어짐 | 각 `declare_parameter("이름");`를 바로 아래 `get_parameter`에서 쓰는 변수(초기값 있음)를 기본값으로 넘기는 `declare_parameter("이름", 변수);`로 변경 | 빌드 성공 (30.9초) |
| `stella_md` | `ahrs` 실패로 중단됐을 뿐 자체 오류는 없었음 | 수정 없음 | 빌드 성공. `jetson_md.a` 링크 통과 (이 라이브러리가 ODROID-C4에서 실제로 동작하는지는 bringup에서 확인) |

최종: `colcon build --symlink-install` 결과 7개 패키지 모두 완료 (실패·중단 없음).

### 빌드 이후 bringup 실행에 필요했던 조치

| 증상 | 원인 | 조치 |
|---|---|---|
| `/dev/ttyS3`, `ttyS4`가 없음 (모터 `/dev/MW`, 블루투스 `/dev/BT`용). `ttyS0`(콘솔)과 `ttyS1`만 있었음 | 부팅 설정 `/media/boot/config.ini`의 `[generic]` 섹션이 기본값 `overlays="spi0 i2c0 i2c1 uart0"`. OS 재설치로 STELLA용 UART 설정이 초기화된 것으로 보임 | STELLA 공식 가이드(ODROID-C4 시리얼 설정)대로 `overlays="uart0 uart1 uart2 uart3"`로 교체(먼저 `config.ini.bak` 백업), 재부팅. 이후 `ttyS1`~`ttyS4`가 모두 생김 (기존 `spi0 i2c0 i2c1`은 빠짐. STELLA 구성에서는 쓰지 않는 것으로 보나 확인하지 못함) |
| `/dev/YDLIDAR`, `/dev/AHRS`, `/dev/MW`, `/dev/BT` 이름이 없음 | 장치 이름 규칙 미적용 | `stella_bringup/create_udev_rules.sh` 실행 (규칙 파일 하나를 `/etc/udev/rules.d`에 복사). `ttyUSB0`은 CP210x(`10c4:ea60`) 라이다, `ttyS1`=IMU, `ttyS3`=모터 |
| launch: `package 'joint_state_publisher' not found` | 별도 ROS 패키지 미설치 | `sudo apt install ros-humble-joint-state-publisher` (`robot_state_publisher`는 이미 있었음) |
| launch: `LifecycleNode.__init__() missing 2 required keyword-only arguments: 'name' and 'namespace'` | `ydlidar_launch.py`가 Foxy 시절 인자 이름(`node_executable`, `node_name`, `node_namespace`)을 씀 | `ydlidar_launch.py`, `ydlidar_launch_view.py`에서 각각 `executable`, `name`, `namespace`로 변경 (5곳). 다른 launch 파일은 이미 새 이름 사용 |

참고: 위 수정은 모두 로봇의 `~/colcon_ws/src` 사본에서만 했다. 새 로봇이나 재설치 때 같은 순서를 반복해야 하므로 이 표가 절차서 역할을 한다.

## 1. 토픽과 수신 주기

bringup 실행 중 `ros2 topic list`(12/12): `/cmd_vel` `/imu` `/odom` `/scan` `/tf` `/tf_static` `/joint_states` `/robot_description` `/parameter_events` `/rosout` `/ydlidar_node/transition_event`. 필요한 5개(`/cmd_vel` `/odom` `/scan` `/imu` `/tf`)가 모두 있음.

`ros2 topic hz`(로봇에서 직접 측정, 약 10초 구간):

| 토픽 | 평균 | 간격 최소~최대 | 표준편차 | 비고 |
|---|---|---|---|---|
| `/scan` | 7.6 Hz | 0.121~0.141 s | 약 0.005 s | 규약 A 초안은 10 Hz(`throttle_rate` 100 ms)로 가정했으나 **라이다 자체가 약 7.6 Hz**로 발행함. 전송 쪽에서 10 Hz로 맞출 수 없음 |
| `/odom` | 200.0 Hz | 0.001~0.018 s | 약 0.002 s | 규약 A 초안은 10 Hz로 가정. **rosbridge에서 `throttle_rate` 없이 구독하면 Wi-Fi·CPU 부하가 큼** |
| `/imu` | 10.0 Hz | 0.100 s | 0.00007 s | 규약 A 초안에 없는 토픽. 쓸지는 미정 |

**통합 bringup(v2.0 모터 노드 + 라이다 + IMU를 함께 켠 상태, 12/12)에서 다시 측정:** `/scan` 7.64 Hz(간격 0.123~0.139 s), `/odom` 약 179.6 Hz(간격 0.003~0.010 s, 표준편차 약 0.0004 s), `/imu` 10.0 Hz(표준편차 약 0.0003 s). 따로 켰을 때보다 `/odom`이 줄고 최대 간격이 늘었다. 원인은 확인하지 않았고, 세 노드가 함께 돌면서 생긴 CPU 경쟁으로 추정한다(아래 3. CPU 참고). 켜서 쓰는 모터 노드는 v2.0이며 `~/colcon_ws`(옛 패키지)와 `~/colcon_ws_v2`를 `source ~/stella_env.sh`로 겹쳐 불러온다(`colcon_ws_v2`가 앞).

**중요 사항: `/scan` 간헐 끊김(12/12).** 라이다가 몇 분에 한 번 약 7초(6.9~7.0초) 스캔을 보내지 않다가 스스로 돌아오고, 6번 시험 중 2번은 몇 분 동안 복구하지 못했다(원인 미확정, 조사 보류). 기준선 값은 정상 구간에서 잰 것이다. 이 때문에 **`/scan`이 일정 시간 오지 않을 때의 동작을 안전 설계와 판단(파이2)의 상태 머신에 넣어야 한다.** 시험 기록과 대응 순서는 [robot-troubleshooting.md](robot-troubleshooting.md).

규약 A·B의 `sensor`(0.1초마다)와 비교할 때 `/scan`이 7.6 Hz이면 100 ms 주기의 `sensor` 중 일부는 같은 스캔이 반복된다. 판단(파이2)의 상태 머신이 이를 감안하는지는 `docs/interfaces.md` 규약 A·B 확정 때 정해야 한다.

## 2. `cmd_vel` 중단 시 동작

바퀴를 띄운 상태, bringup 실행 중(12/12):

1. `/cmd_vel`에 `linear.x=0.05`를 한 번 발행(`ros2 topic pub --once`).
2. 이후 모터 노드(`stella_md_node`)가 `process has died ... exit code -11`(세그멘테이션 오류)로 종료됨. 정지 명령(`{}`)은 `/cmd_vel`을 받는 노드가 없어 전달되지 못함(`Waiting for at least 1 matching subscription`).
3. **노드가 죽은 뒤에도 바퀴가 마지막 속도로 계속 돌았음.** 로봇 전원을 꺼서 멈춤.

**관찰한 사실:** 모터 드라이버 보드는 명령이 끊겨도(노드 종료 포함) 마지막 속도를 스스로 멈추지 않는다. 즉 하드웨어 쪽에 명령 타임아웃이 없다.

소스(`stella_md/src/main.cpp`) 확인 결과(코드를 읽은 것, 별도 실측 아님): 모터 노드는 10 ms마다 마지막 `left_rpm`·`right_rpm`을 보내고, `/cmd_vel`이 끊겨도 이 값을 0으로 되돌리는 코드가 없다. 0 속도는 정상 종료 때(소멸자)만 한 번 보낸다. 크래시로 죽으면 이 정지 명령도 실행되지 않는다.

**v2.0 모터 노드로 같은 시험(12/12, 바퀴를 띄운 상태):** 모터 노드가 죽지 않고 살아 있는 상태에서 `/cmd_vel`에 `linear.x=0.05`를 한 번 발행하자 **바퀴가 돌았고, 이후 아무 명령도 보내지 않은 5초 안에 멈추지 않았다.** `{}`(0 속도)를 보낸 뒤에 멈췄다. 같은 시험에서 **`+0.05`(전진 명령)에 바퀴가 뒤쪽으로 돌았다**(눈으로 확인, 속도는 느렸음). **두 바퀴 모두 뒤쪽**으로 돌았고, `angular.z=+0.3`(ROS 기준 반시계)에는 **시계방향**으로 회전했다. 즉 전진과 회전이 모두 반대이며 두 바퀴의 방향 설정을 뒤집으면 맞아질 것으로 본다. AHRS를 다시 조립한 뒤에 같은 시험을 반복해도 결과가 같았다(전진 뒤, 회전 시계방향). IMU 장착은 바퀴 방향과 무관하다. `/odom`의 `x`는 증가한 것 같다는 인상만 있고 수치는 기록하지 못했다. 방향 부호 문제는 아래 "v2.0 모터 노드 수정 사항"의 `direction` 교체로 해결했다(`odom` 방향은 여전히 `imu/yaw` 입력이 없어 신뢰할 수 없다). 따라서 노드가 살아 있어도 명령이 끊기면 마지막 속도를 유지한다(노드 수준의 타임아웃 없음). 옛 노드는 같은 명령에서 죽었고(위 크래시 항목), 새 노드는 죽지 않았다.

시사점: `stella_safety`의 타임아웃 정지(`add-robot-safety` 2.3)는 선택이 아니라 필수다. 또한 모터 노드가 죽는 경우(이번처럼)까지 정지시킬 방법이 필요하다(안전 노드가 모터 노드와 별도로 0 속도를 계속 보내는 구조, 모터 노드 재시작 정책 등). 설계는 `add-robot-safety`에서 정한다.

### 모터 노드 크래시 (구 `stella_md`, `jetson_md.a`)

- 모터 노드만 `gdb` 아래에서 실행(12/12): 명령 없이 20초, `/cmd_vel` 0 속도 1회에는 죽지 않음. `linear.x=0.05` 1회에서 `SIGSEGV`.
- 백트레이스: `__memcpy_generic` ← `UsbPacket::SendPacket(Usb2Packet_TX*, int)` ← `UsbSerial::ThreadTransmit()` ← `ThreadTransmitStatic` ← `start_thread`. 즉 제조사가 미리 컴파일한 정적 라이브러리(`jetson_md.a`)의 송신 스레드 안이다. 소스(헤더만 있음)로는 고칠 수 없다.
- 이 라이브러리는 2022년(Foxy) 빌드이고, 같은 제조사의 2024년 이후 `v2.0` 저장소(Humble 기준)는 다른 구조의 `MW_MotorDriver_aarch64.a`를 쓴다 (아래 "대안" 참고).

### 대안: 제조사 v2.0 모터 드라이버

| 저장소 | 대상 | 비고 |
|---|---|---|
| `ntrexlab/STELLA_N2_PI_X4_ROS2_v2.0` | STELLA **N2**, Raspberry Pi, X4 라이다, ROS2 Humble (2024-08) | 모터·IMU를 **USB 시리얼**(FTDI `0403:6001`, CP210x `1234`)로 연결하는 배선 전제. 이 로봇은 모터가 보드 UART(`ttyS3`)에 연결돼 있고 USB에 FTDI 장치가 없음 |
| `ntrexlab/STELLA_N1_ODROID_N2_X4_ROS2_v2.0` | STELLA N1, ODROID N2, X4, Humble (2024-09) | 같은 `MW_MotorDriver_aarch64.a` 사용. N1 로봇용 값 |

v2.0 `stella_md`는 구조가 다르다. 노드가 시작할 때 **모터 컨트롤러에 설정을 써 넣는다**(`Set_MotorConfiguration`, `Set_Differential_MobileRobot_value`): 인코더 PPR, 최대 전압·전류·속도, 가감속, 과전압·저전압·과전류 한계, 회전 방향, 속도 PID 이득, 축 간 거리, 바퀴 반지름, 감속비. 값은 로봇 종류별로 두 세트다.

- `case 0`: 축 간 거리 0.33 m, 반지름 0.0875 m, 감속비 27 (큰 바퀴, N1로 보임)
- `case 1`: 축 간 거리 0.18064 m, 반지름 0.03355 m, 감속비 30 (이 로봇의 기존 값 `wheel_to_wheel_d` 0.18, `distance_per_rev` 0.21038 m와 일치하므로 N2로 보임)

`src/main.cpp` 확인 결과: `MW_Serial_Connect("/dev/MW", 115200)` 후 `Robot_Setting(::N2)`(`N2`=1이므로 `case 1`). `stella_setting()`은 시작할 때마다 값을 컨트롤러에 쓰고, 컨트롤러 값과 다르면 `SAVE_CONFIG_FLASH`로 **플래시에 저장**한다. 설정 실패 시 `RUN`이 꺼져 `/cmd_vel`을 오류 없이 무시한다. 속도 명령은 `dual_m_command(선속도, 각속도)`로 보내고 좌우 계산은 컨트롤러가 하며, 노드에 명령 타임아웃은 없다. `odom` 방향은 `imu/yaw` 토픽에 의존한다(v2.0 IMU 노드가 발행, 옛 IMU 노드는 발행하지 않음).

### 모터 컨트롤러의 현재 설정 (v2.0 노드에 `--dump` 옵션을 넣어 읽기만 함, 12/12)

장치: 제품 ID 102, 소프트웨어 1.08, 하드웨어 1.00, RS232 115200. 설정을 쓰지 않고 읽기만 했다.

| 항목 | 컨트롤러의 현재 값 (Motor1 / Motor2) | v2.0 노드의 `case 1`(N2)이 쓰려는 값 | 같은가 |
|---|---|---|---|
| encoder_ppr | 60000 / 60000 | 2000 / 2000 | **다름** |
| Acceleration | 3000 / 3000 | 20000 / 20000 | **다름** |
| Deceleration | 3000 / 3000 | 20000 / 20000 | **다름** |
| Max_current | 2.0 / 2.0 | 2.3 / 2.3 | **다름** |
| Max_voltage | 12.0 / 12.0 | 12.0 / 12.0 | 같음 |
| Max_velocity | 300 / 300 | 20000 / 20000 | **다름** |
| overvoltage_limit | 35 / 35 | 30 / 30 | **다름** |
| undervoltage_limit | 8 / 8 | 9 / 9 | **다름** |
| overcurrent_limit | 3.0 / 3.0 | 3.0 / 3.0 | 같음 |
| direction | Not_Change / Reverse_Direction | Not_Change / Reverse_Direction | 같음 |
| velocity_p_gain | 0.6 / 0.6 | 0.6 / 0.6 | 같음 |
| velocity_i_gain | 0.0001 / 0.0001 | 0.0001 / 0.0001 | 같음 |
| min/max_position | -1000000 / 1000000 | (쓰지 않음) | - |
| wheel_radius | 0.1 m | 0.03355 m | **다름** |
| axle_length | 0.5 m | 0.18064 m | **다름** |
| gear_ratio | 30 | 30 | 같음 |

해석(추정): 컨트롤러의 `wheel_radius` 0.1, `axle_length` 0.5는 이 로봇의 실제 치수(0.03355 m, 0.18064 m)와 맞지 않아 초기값으로 보인다. 옛 드라이버는 바퀴 rpm을 직접 계산해서 보냈기 때문에 컨트롤러의 기구학 값이 필요 없었다. v2.0 노드는 컨트롤러가 선속도·각속도로 계산하므로 이 값들이 반드시 바뀌어야 한다. `encoder_ppr`(60000 대 2000)과 `Max_velocity`(300 대 20000)는 단위가 다르게 쓰이는 것으로 보이며(단위는 확인하지 못함), `Max_velocity`가 크게 올라가는 것은 하드웨어 속도 상한이 느슨해진다는 뜻일 수 있다.

되돌리기: 위 표의 "컨트롤러의 현재 값" 열이 원래 설정이다.

### v2.0 모터 노드 수정 사항 (이 로봇에서 동작시키기 위해 로봇의 사본에서만 고침)

원본: `ntrexlab/STELLA_N2_PI_X4_ROS2_v2.0`의 `stella/stella_md`를 `~/colcon_ws_v2/src`에 받아 `colcon build --symlink-install --packages-select stella_md`. 제조사 코드는 이 저장소에 올리지 않는다.

| 파일 | 수정 | 이유 | 확인 |
|---|---|---|---|
| `src/main.cpp` | `MW_Serial_Connect("/dev/MW", 115200);` 바로 뒤에 `--dump` 옵션 추가: 컨트롤러의 제품 정보·설정만 읽어 출력하고 종료(설정은 쓰지 않음) | 노드가 컨트롤러 설정을 덮어쓰므로 쓰기 전에 현재 값을 기록하기 위해 | 동작함 (위 표의 값을 이것으로 읽음) |
| `mw/stella.cpp` | `FunctionMotorControlSystem(SAVE_CONFIG_FLASH);`를 주석 처리 | 노드가 컨트롤러 플래시에 설정을 영구 저장하지 않도록. 값이 RAM에만 있어 전원 재시작으로 원상 복구됨 | 전원 재시작 뒤 원래 값으로 돌아오는 것을 확인 |
| `mw/stella.cpp` | `case 1`(N2)의 `direction`을 교체: `channel_1` `Not_Change` → `Reverse_Direction`, `channel_2` `Reverse_Direction` → `Not_Change` (`case 0`은 그대로, 교체 결과가 N1용 `case 0`과 같은 조합) | 제조사 기본값으로는 `linear.x=+0.05`에 두 바퀴가 뒤로, `angular.z=+0.3`에 시계방향으로 돎. AHRS를 다시 조립해도 같았으므로 IMU와 무관 | 수정 뒤 전진 `+0.05`에 두 바퀴 앞, 회전 `+0.3`에 반시계로 정상 동작 (바퀴를 띄운 상태) |

### v2.0 모터 노드를 실행한 뒤의 설정 (12/12)

로봇의 `~/colcon_ws_v2` 사본에서 `SAVE_CONFIG_FLASH` 호출을 주석 처리하고(플래시 저장 방지) 노드를 실행했다. 노드를 끄고 `--dump`로 다시 읽은 결과, 컨트롤러의 값이 모두 위 표의 `case 1`(N2) 값으로 바뀌어 있었다: `wheel_radius` 0.03355, `axle_length` 0.18064, `gear_ratio` 30, `encoder_ppr` 2000, `Max_velocity`·`Acceleration`·`Deceleration` 20000, `Max_current` 2.3, `overvoltage` 30, `undervoltage` 9. 즉 **노드의 설정 쓰기는 동작한다.** 노드는 정상 연결(`/dev/MW Connect OK`)에서 `/odom`을 약 192 Hz(간격 0.005~0.006초)로 발행했고 `/cmd_vel` 0 속도와 0.05 m/s 1회에서 죽지 않았다.

확인함: 로봇을 종료하고 다시 켠 뒤 `--dump`로 읽은 설정이 **처음 읽은 원래 값과 모두 같다**(`wheel_radius` 0.1, `axle_length` 0.5, `encoder_ppr` 60000, `Max_velocity` 300 등). 즉 `SAVE_CONFIG_FLASH`를 막으면 노드가 쓴 값은 컨트롤러 RAM에만 있고 전원을 끄면 원래대로 돌아온다. 노드가 매번 시작할 때 값을 다시 쓰므로 운용에는 영향이 없고, 문제가 생겼을 때 전원 재시작이 원상 복구 수단이 된다. 이 노드를 영구 설정으로 쓰려면 `SAVE_CONFIG_FLASH`를 되살리는 별도 결정이 필요하다.

라이다 `Failed to get scan` 같은 실행 중 문제와 대응 순서는 [robot-troubleshooting.md](robot-troubleshooting.md)에 따로 적었다.

## 3. CPU·메모리

측정 조건(12/12): v2.0 모터 노드 + 라이다 + IMU를 `robot.launch.py`로 함께 켜고, 속도 명령 없이 바퀴 정지 상태에서 `top -b -n 3 -d 5` 3회(5초 간격).

| 항목 | 값 | 비고 |
|---|---|---|
| CPU 사용(user+system) | 약 79~86% (user 54~58%, system 24~28%, idle 14~21%) | 3회 측정 중 첫 회가 가장 높음(85.6%) |
| 메모리 | 총 3497 MiB, 사용 약 640 MiB, available 2681 MiB | 스왑 0 |
| CPU 온도 | `thermal_zone0/temp` = 4780 | 단위 미확인(섭씨 47.8도로 추정, 확인하지 못함) |

해석: 로봇 쪽 기본 3개 노드만으로 CPU가 약 80% 쓰인다. 여기에 rosbridge와 `stella_safety`를 더하면 여유가 작다. 프로세스별로 보면(`top -b -n 1 -w 200 -o %CPU`, 4코어 기준 합 400%): **`stella_ahrs_node` 185%, `stella_md_node` 90%**이고 라이다(`ydlidar_node`)는 상위에 없다. IMU는 10 Hz로 가벼운 센서인데 두 코어 가까이 쓰므로 비정상이다. 스레드별로 보면(`top -H`) 이 노드의 스레드 2개가 각각 99.9%다. 소스(`stella_ahrs/src/listener.cpp`)를 읽어 보니 `AHRS_thread`가 `while (run) { if (MW_SerialRecv(...)) {...} }`로 **데이터가 없을 때도 쉬지 않고 돈다.** `main`의 발행 루프는 `WallRate(10)`이라 문제가 아니다. 다른 뜨거운 스레드는 시리얼 라이브러리(`lib/MwAHRS_arm.a`, 제조사가 컴파일한 것) 안에 있는 것으로 보이며(스레드 번호 순서로 추정, 확인하지 않음), `MW_SerialOpen`·`MW_SerialRecv`의 구현이 이 라이브러리에 있어 우리가 소스로 고칠 수 없다. 메모리는 충분하다. `/odom`이 200 → 180 Hz로 줄어든 것과 관련이 있을 수 있으나 확인하지 않았다.

**옛 AHRS 노드를 v2.0 `stella_ahrs`(`colcon_ws_v2`)로 바꾼 뒤(12/12) 다시 측정:** 시작 시 `AHRS_Calibration OK`, `AHRS_Euler_RESET OK`, `RUN`이 나오고 토픽은 `imu/data_raw`·`imu/data`·`imu/mag`·`imu/yaw`로 바뀐다(`/imu` 없음). `imu/yaw`는 **약 600~640 Hz**로 나온다(센서 갱신은 10 ms 주기, 노드의 1 ms 타이머가 매번 발행하는 것으로 보이나 확인하지 않음). 프로세스별 CPU는 `stella_ahrs_node` 121%(옛 185%), `stella_md_node` 100%(옛 90%)이고, 전체는 user 29%·system 46%·idle 25%(다른 한 번은 idle 39%)로 **여전히 약 75% 사용**한다. AHRS 노드 스레드 하나(읽기 루프로 추정)가 87.5%다. `/odom`은 약 180 Hz로 달라지지 않았다. v2.0도 시리얼 읽기는 컴파일된 라이브러리(`lib/MW_AHRS_aarch64.a`)를 쓰지만 읽기 루프와 발행 타이머는 소스(`mw/mw_ahrs.cpp`)에 있다. rosbridge로 `imu/*`를 그대로 구독하면 안 된다(600 Hz × 토픽 4개).

**`mw_ahrs.cpp` 수정 후(12/12, 로봇 사본에서만 수정):** 읽기 루프에 `usleep(200)`을 넣고 발행 타이머를 `1ms`에서 `10ms`로 바꿔 다시 빌드했다. 결과: `imu/yaw`가 **약 100 Hz**로 내려갔다(수정 전 600 Hz 이상). 노드별 CPU는 `stella_md_node` 100%, `stella_ahrs_node` **약 89~94%**(수정 전 121%)다. 전체 CPU는 user 24%·system 50%·idle 26%(bringup 직후)와 idle 40%(몇 분 뒤) 두 번 측정했다. 같은 시점에 GUI 세션의 `nm-applet`이 44%, `NetworkManager`가 17% 쓰였다(로봇에 데스크톱 세션이 켜져 있음). bringup을 끈 뒤에는 idle 93%다. 즉 AHRS 노드의 CPU는 줄었지만 **여전히 코어 하나에 가깝다**(어느 스레드가 쓰는지는 이번에 확인하지 않았다). 수정 후 `/odom` 주기는 측정하지 못했다.

## 4. 네트워크

측정일 2026-12-12. 로봇의 무선 인터페이스는 `wlan0`(USB Wi-Fi 어댑터, 커널 로그상 `mt7601u`).

| 항목 | 값 | 비고 |
|---|---|---|
| 접속 주파수 | 2432 MHz (**2.4 GHz 대역**) | `iw phy`에 `Band`가 **하나(`Band 1`)뿐**이고 접속도 2.4 GHz이므로 **이 어댑터는 2.4 GHz 전용**으로 본다 |
| 신호 세기 | -29 dBm | 매우 강함. 공유기와 가까운 위치에서 측정한 것으로 보이며 **거리는 기록하지 않았다.** 복도 측정은 별도 |
| 송신 속도(`tx bitrate`) | 150 Mbit/s (MCS 7, 40 MHz, short GI) | |
| 수신 속도(`rx bitrate`) | 1.0 Mbit/s | 마지막으로 받은 프레임의 속도로, 대기 중에는 관리 프레임이라 낮게 나오는 값으로 보이며 의미를 두지 않는다(추정) |
| Wi-Fi 절전 모드 | `Power save: off` (현재 상태) | **그러나 NetworkManager 기본 설정은 절전 켜짐**: `/etc/NetworkManager/conf.d/default-wifi-powersave-on.conf`에 `wifi.powersave = 3`(켬). 지금 `off`로 보이는 이유(드라이버가 설정을 안 받는지 등)는 확인하지 못했다. 재부팅·재접속 뒤 값이 바뀔 수 있어 **확정이 아니다**. 12/12 결정: 현재 `off`이므로 영구 설정은 하지 않고, 재부팅 뒤 `on`으로 바뀌면 그때 고친다 |
| 로봇→공유기 ping 100회 (간격 0.2초) | 손실 0%, rtt min/avg/max = 2.36/5.28/17.19 ms, mdev 3.24 ms | 신호 -29 dBm인 위치에서 측정. 정지 상태(bringup 꺼짐) 기준값 |
| 노트북 → 로봇 ping 100회 (Windows `ping -n 100`, 간격 1초) | 손실 0% (100/100), 최소 6 ms, **최대 210 ms**, 평균 17 ms | 같은 공유기에 있는 노트북이 로봇에 닿으므로 **AP 격리는 꺼져 있다**(노트북↔로봇 한정). 평균은 작지만 **한 번 210 ms가 나왔다.** 이 값은 규약 A의 로봇 watchdog 0.5초의 약 40%다. 공유기→로봇 구간(최대 17 ms)보다 크므로 노트북 쪽 Wi-Fi나 공유기 경로에서 생긴 것으로 보이나 구간은 구분하지 못했다. 한 번의 측정이라 빈도는 모른다 |
| 로봇 → 노트북 ping 100회 (간격 0.2초, 노트북 방화벽에서 로봇의 ping을 허용한 뒤) | 손실 0%, rtt min/avg/max/mdev = 4.88 / 71.99 / 249.62 / 51.63 ms, `pipe 2` | **로봇 → 공유기(평균 5.3 ms, 최대 17 ms)보다 훨씬 나쁘다.** 로봇↔공유기 구간은 정상이므로 지연은 공유기↔노트북 구간에서 생기는 것으로 보이나 원인은 모른다. 노트북이 계속 ping을 보내 무선 칩을 깨워 둔 상태로 다시 쟀지만 평균 69.2 ms, 최대 307.6 ms, mdev 57.9 ms로 달라지지 않았다(같은 때 노트북 → 로봇은 34회, 손실 0%, 평균 20 ms, 최대 144 ms). **노트북 Wi-Fi 절전이 원인이라는 가설은 지지되지 않았다.** 노트북은 서버(파이1)의 대역이며, 실제 구간은 파이1이 준비된 뒤 다시 잰다 |
| 시간 동기화 | `System clock synchronized: yes`, NTP service active(`systemd-timesyncd`), 시간대 UTC | `chrony`는 설치되어 있지 않다(`chronyc` 없음). 오프셋 +3.158 ms, 지연(Delay) 249.8 ms, 지터 11.4 ms |

시간 동기화 해석: 오프셋 값은 작지만 NTP 서버까지 왕복 지연이 약 250 ms이므로 이 오프셋의 신뢰 범위는 크다(경로가 비대칭이면 최대 지연의 절반 정도 틀릴 수 있음). **허용 차이 0.05초를 만족한다고 말할 근거는 아직 없다.** 작업 0.5의 기준(파이1과 chrony로 동기화, 차이 기록)은 파이1이 준비된 뒤에 한다.

미측정: 노트북 쪽 지연의 원인 확인, DHCP 예약(재부팅 뒤 IP 유지), 복도 위치에서의 신호, bringup·rosbridge가 켜진 상태의 ping.

**결론(2.4 GHz 전용):** `docs/plan.md` 위험 표의 "5 GHz" 대응은 **로봇에서는 쓸 수 없다.** 대안은 2.4 GHz 채널 혼잡 확인 또는 5 GHz를 지원하는 USB 어댑터 교체(후자는 장비 구입이 필요해 팀 결정 사항).

## 5. 20.04(Foxy) 재측정 (12/14)

로봇을 제조사 ROS2 이미지(Ubuntu MATE 20.04.4, Foxy, 커널 4.9.277-83)로 다시 설치한 뒤의 값이다. 위 §0~§4는 22.04(Humble) 기준이다. 모터는 제조사 저장소의 원래 `stella_md`(`colcon_ws`)를 썼다. **v2.0 노드와 v2.0 AHRS 수정은 이 OS에 다시 적용하지 않았다.**

| 항목 | 값 | 비고 |
|---|---|---|
| OS, `ROS_DISTRO` | Ubuntu 20.04.4 LTS, `foxy` | `lsb_release -d`, `printenv ROS_DISTRO` |
| 장치 이름 | `/dev/AHRS`→`ttyS1`, `/dev/MW`→`ttyS3`, `/dev/BT`→`ttyS4`는 이미지에 있었음. `/dev/YDLIDAR`는 라이다 USB를 연결하자 `ttyUSB0`로 잡힘 | 라이다를 뽑은 채 시작하면 라이다 노드가 `cannot bind to the specified serial port[/dev/YDLIDAR]`로 종료함 |
| bringup | `ros2 launch stella_bringup robot.launch.py`가 시작되고 라이다·모터·AHRS·`robot_state_publisher` 노드가 모두 뜸 | 22.04에서 필요했던 launch 파일 이름 수정(`executable` 등)은 쓰지 않았다(제조사 원본 그대로). 모터 구동은 아직 시험하지 않음 |
| `/scan` | 7.68 Hz, 간격 0.119~0.139 s | 22.04와 같음 |
| `/odom` | 199.8 Hz, 간격 0.002~0.022 s | 22.04(약 192~200 Hz)와 같음. rosbridge에서는 `throttle_rate` 필요 |
| `/imu` | 10.0 Hz, 간격 0.097~0.103 s | 22.04와 같음 |
| CPU (bringup 전체, 한 번 측정) | user 87.7%, system 12.3%, **idle 0%**. `stella_md_node` 약 217%, `stella_ahrs_node` 약 150%, `ydlidar_node` 약 6% | **22.04의 idle 14~40%보다 여유가 없어 보이나 한 번의 측정이라 단정하지 않는다**(3회 평균은 하지 않았다). 같은 시간에 라이다 끊김이 있었으나 라이다만 켜도 끊겨 원인으로 보지 않는다(`docs/robot-troubleshooting.md`) |
| 메모리 | 총 3711 MiB, 사용 415.8 MiB, available 3131 MiB, 스왑 0 | |
| CPU 온도 | `thermal_zone0/temp` = 50200 | 단위 미확인(섭씨 50.2도로 추정) |
| Wi-Fi | 신호 -27 dBm, 절전 `off`(현재 상태) | 재부팅 뒤 `off` 유지 여부는 아직 확인하지 않음 |
| 로봇→공유기 ping 100회 (간격 0.2초) | 손실 0%, rtt min/avg/max/mdev = 1.155/4.838/26.547/4.302 ms | bringup 전체가 켜진 상태에서 측정 |
| 시간 동기화 | `System clock synchronized: yes`, NTP service active, 시간대 Asia/Seoul(KST) | 오프셋·지연은 측정하지 않음(`chrony` 여부 미확인) |
| 라이다 `Failed to get scan` | 20.04에서도 재현. 라이다만 5분에 28줄, bringup 전체 10분(아무 명령 없음)에 45줄(15회, 모두 약 6초 뒤 복구) | `docs/robot-troubleshooting.md` "20.04(Foxy) 재설치 후 재시험" |

미측정: `stella_md` 설정값(`ros2 param dump`가 현재 폴더에 파일로만 저장돼 `wheel_radius`·`axle_length`를 아직 읽지 못함), `cmd_vel` 중단 시 동작(§2)과 모터 구동·방향, `stella_safety`의 Foxy 빌드, rosbridge를 켠 상태의 CPU, CPU 3회 반복 측정, 라이다 15분 연속 시험.

## 6. rosbridge 연결 측정 (12/15, 20.04 Foxy)

파이1(Ubuntu 24.04)에서 로봇의 rosbridge에 접속해 잰 값이다. 모두 **한 번씩 잰 값**이고 반복하지 않았다. 로봇에는 bringup, 안전 노드(`stella_safety`), `scan_relay`, rosbridge 1.1.2(소스 빌드)가 한 벌씩 떠 있었다.

| 항목 | 값 | 비고 |
|---|---|---|
| 재부팅 뒤 OS, `ROS_DISTRO` | Ubuntu 20.04.4, `foxy` | |
| `/scan` (로봇 안) | 7.2 Hz(15초 108개), 재부팅 직후 3.7 Hz → 약 30초 뒤 6.9 Hz | 라이다 정상일 때 |
| `/scan_reliable` (로봇 안) | `/scan`과 같은 개수 | `scan_relay`가 그대로 재발행 |
| rosbridge로 받은 `/scan_reliable` | 7.2 Hz, 한 번에 719개 값 중 유효 약 340개 | `throttle_rate` 100 ms. 실제 최소 거리 약 0.32 m |
| rosbridge로 받은 `/odom`, `/safety_state` | 7.7 Hz, 6.6 Hz | `throttle_rate` 100 ms. `/safety_state`는 로봇 안에서 10 Hz로 나오지만 rosbridge에서 줄어듦. 서버의 끊김 기준(1초)에는 문제없음 |
| 로봇에 같은 노드가 중복으로 떠 있을 때 | 모든 토픽이 2.4~2.7 Hz, load average 약 20 | 모터 노드 3개, rosbridge 2개. 정리 뒤 위 값으로 회복 |
| 로봇 CPU (정리 뒤 `top` 한 번) | `stella_md_node` 약 178%, `stella_ahrs_node` 약 111%, rosbridge 약 50%, 안전 노드 약 11%, `scan_relay` 약 20%(재시작 직후), load average 약 10 | bringup 단독 비교값은 이날 재지 않았다 |
| rosbridge `/scan` 구독 | **받지 못함** | 라이다는 `BEST_EFFORT`, Foxy rosbridge 1.1.2는 `RELIABLE`로 구독해 QoS가 맞지 않음. `scan_relay`로 `/scan_reliable`을 `RELIABLE`로 내보내 해결 |
| `/estop` (파이1 → rosbridge) | 발동·해제 응답 `success: True`, `mode`가 `estop`→`boot` | 거치대에서 바퀴를 움직이지 않았다(명령 없음) |
| 라이다 끊김 (재부팅 뒤 약 15분 관찰) | 2회는 약 6.9초 뒤 스스로 복구, 3회째는 9분 넘게 복구 안 됨. USB를 다시 꽂아도 `ydlidar_node`는 계속 `Failed to get scan` | 노드를 다시 시작해야 복구됨(`docs/robot-troubleshooting.md` §1) |
| 라이다 끊김 (재부팅 뒤 5분 관찰, 2차) | 1회 끊김(7.0초)이 스스로 복구됨. 5분 중 약 7초. 복구 불가 상황은 없었다 | 서버 `pi1_robot`은 끊김 즉시 `lost`, 복구 1초 안에 `ok`. 안전 노드 로그에 끊김·복구가 한 쌍으로 남음. `Failed to get scan` 3줄(끊김 1회). 한 번의 관찰이라 주기나 복구 불가 조건은 단정하지 않는다 |
| 끊김 때 시스템 반응 | 서버 `pi1_robot`이 끊김 0.5초 뒤 `lost`, 안전 노드는 2초 뒤 전진 차단, 복구 즉시 `ok` | `scan_monitor` 기록(서버 복사본 기준) |

미측정: bringup 단독 CPU 재측정, 라이다 연속 가동 시간, `/scan` 지연(로봇·파이1 시계 차이 때문에 이 값은 신뢰하지 않아 적지 않음), 영상, 접근 제한.

## 7. 안전 노드 거치대 시험과 서버 경유 이동 시험 (12/15)

바퀴를 띄운 상태, 로봇 `stella_safety`(`timeout_s=0.5`, `max_linear=0.2`, `max_angular=1.5`, `front_stop_m=0.25`). 스크립트는 `robot/stella_safety/robot_test/`. 한 번씩 잰 값이고 반복 횟수는 표에 적었다.

### 7.1 안전 노드 (로봇 안에서 `/cmd_vel_auto`를 직접 발행, 서버는 끈 상태)

| 항목 | 결과 | 비고 |
|---|---|---|
| 타임아웃 정지 | 마지막 명령 뒤 `/cmd_vel`=0까지 **0.522 / 0.555 / 0.559 초**(유효 3회, 평균 0.545), `mode`는 `ok`→`timeout` | 목표 0.5초 이내에 **약간 못 미침**. 설정 0.5초에 제어 주기(20 Hz) 지연이 더해진 것으로 보이나 따로 검증하지 않았다. 해결 후보: `timeout_s`를 0.45초로 낮추기(규약 A 파라미터라 서버 담당 승인 필요, 아직 안 바꿈) |
| 비상정지 `/estop` 발동 | 호출 뒤 `/cmd_vel`=0까지 0.02초, `mode=estop`, 응답 `success` | |
| 비상정지 중 입력 | 0.1 m/s를 1.5초 계속 보내도 `/cmd_vel` 최대 (0.0, 0.0) | 입력 무시 확인 |
| 비상정지 해제 | 응답 `success`, 이후 0.1 m/s 입력이 `/cmd_vel` 0.1로 나가고 `mode=ok` | 해제 직후 `timeout`을 거치지 않았다(관찰된 범위) |
| 속도 상한 | 입력 (1.0 m/s, 3.0 rad/s) → `/cmd_vel` 최대 **(0.2, 1.5)** | 상한과 같음 |
| 라이다 끊김 | 명령을 계속 보내도 `/cmd_vel`=0, `mode=ok`, 안전 노드 로그에 "전진을 막음" | 후진·회전은 시험하지 않음 |
| 전방 근접 정지 | 정면 최소 거리가 0.25 m 아래로 내려오면 같은 순간(지연 약 0.1초 이내) `/cmd_vel`=0, 물러나면 0.1로 복귀 | 25초, 손으로 시험 |
| **전방 근접 정지의 틈** | 거리 값이 **약 0.12 m보다 가까워지면 라이다 유효값이 없어져 전방이 `None`이 되고, 그 순간 `/cmd_vel`이 다시 0.1로 돌아옴**(기록에 5번) | `core.py`가 `None`을 "앞이 비었다"로 본다. 손이 계속 같은 자리에 있었는지는 확인하지 못했다. **지면 이동 전에 정해야 함**. 후보: 직전에 0.25 m 안쪽이던 전방이 갑자기 `None`이 되면 일정 시간 차단 유지(안전 코드 변경, 서버 담당 승인) |

### 7.2 서버(파이1) 경유 (판단 대용 `hub/judge_client.py`, `/scan_reliable`을 구독하도록 바꾼 서버 복사본)

| 항목 | 결과 | 비고 |
|---|---|---|
| 연결 | `pi1_robot=ok`, `pi1_pi2=ok`, `scan=ok`, `safety=ok`, 실제 전방 거리 표시 | |
| `POST /api/auto` 시작 | `200 {"enabled": true}` | |
| 이동 경로(서버→판단→중계기→`/cmd_vel_auto`→안전 노드→모터) | 판단이 `FORWARD`, `odom` 선속도 **0.100 m/s가 약 7.5초 유지** (12/23 정정: 이 선속도는 명령 되돌림 값이라 바퀴가 실제로 0.1 m/s로 갔다는 근거가 아니다, §7.6) | **판단 복사본(정면 관측 규칙 생략)으로 한 시험.** 저장소 판단 코드로는 아래 7.3 때문에 출발하지 않음 |
| 브라우저 요청 멈춤 | 4~5초 멈춘 뒤 첫 요청에서 `auto.enabled=false` | 정확한 정지 시각(2초 규정)과 이동 중 정지 시간은 라이다 끊김이 겹쳐 **측정하지 못함** |
| `POST /api/estop` | 응답 0.06~0.21초, `safety=estop`, 자동 모드 꺼짐. 비상정지 중 `POST /api/auto`는 `409 estop`, 해제하면 `safety=ok` | 이동 중 정지 시간은 라이다 끊김이 겹쳐 분리하지 못함 |
| 로봇 끊김 중 `POST /api/auto` | `409 robot_lost` | 규약대로 |
| 판단이 시작을 거절해도 서버 `auto.enabled`가 `true`로 남음 | 화면에서 "켜졌는데 안 움직임"으로 보일 수 있음(`state=IDLE reason=disabled`) | 서버(HSJ)·판단(JSH) 확인 필요 |

### 7.3 판단의 "정면 관측" 규칙과 라이다 X4 스캔 (실측)

저장소의 판단 코드(`hub/judge/scan.py`)는 정면 통로를 왼쪽·가운데·오른쪽 3묶음으로 나누고 **각 묶음의 유효 빔 비율이 `min_valid_ratio`(0.30) 이상**일 때만 "관측됨"으로 본다. 관측되지 않으면 정지한다.

- 실제 라이다(719개 빔, 0.5° 간격)에서 정면 ±6° 안의 유효 빔은 67~71%이지만, 판단이 보는 범위(재시작 확인 거리 0.8 m 기준 ±14°)에서는 벽 폭이 모자라면 한쪽 묶음이 비어 `valid_ratio`가 0.00~0.16, `observed=False`가 된다.
- 벽 폭이 약 0.6 m인 판을 정면 2 m 앞에 둔 환경에서는 계속 `STOP (obstacle_front)`였다(정면 거리는 2.05 m로 충분했다). 폭 약 0.3 m 판을 1.1 m 앞에 둔 환경도 마찬가지였다. 8 m 이상 트인 방향은 정면 유효 빔이 부족해 같은 결과였다.
- 이 규칙은 보수적이라 안전하지만, 좁은 시험 환경이나 열린 공간에서는 출발하지 않는다. 시연 장소(복도 폭, 양쪽 벽)에서 맞는지 확인이 필요하다. 판단 담당(JSH)에게 전달할 항목이다.

### 7.4 라이다 끊김 (이날 전체)

- 부팅·재시작 뒤 정상으로 도는 시간은 대략 15~25분이었고, 그 사이 약 1분 간격으로 약 7초 끊겼다가 스스로 복구되는 끊김이 반복됐다. 그 뒤 **복구되지 않는 끊김**(`Failed to get scan`이 계속, 노드는 살아 있음)에 빠졌다. 이날 최소 5회.
- 복구되지 않을 때 USB를 다시 꽂는 것만으로는 안 되고 bringup 재시작이 필요했다. 어떤 때는 재시작 뒤 시작 단계에서 노드가 종료(`Failed to start scan mode` 또는 `Error initializing YDLIDAR check status`)돼 한 번 더 재시작하거나 USB를 다시 꽂아야 했다.
- 12/14에는 라이다만 켜도 끊겼다는 기록이 있어 소프트웨어 부하만의 문제는 아닌 것으로 보인다. 케이블·전원(USB 허브) 점검이 필요하다. 원인은 확정하지 못했다.

### 7.5 이동 중 비상정지 (12/22, 바퀴 공중, 서버·rosbridge 끔)

> **12/23 정정**: 이 절의 `/odom` 속도 값은 모터 노드가 `/cmd_vel` 명령을 그대로 되돌리는 값이라 실제 바퀴 속도가 아니다(§7.6). 아래 `/odom` 줄은 바퀴가 멈춘 시간이 아니라 명령이 0이 된 시간을 뒤따른 것이다. `/cmd_vel`이 0이 되는 시간과 `/estop` 응답 시간은 그대로 유효하다.

`robot/stella_safety/robot_test/bench_estop_moving.py`: `/cmd_vel_auto`로 0.1 m/s를 내 바퀴가 돌게 한 뒤 `/estop`을 발동하고 정지 시간을 쟀다(5회, 모두 유효). 서버를 끄지 않으면 서버 중계기의 0 명령이 섞이므로 `rosbridge`를 끈 상태에서 했다(`/cmd_vel_auto` 발행자 0).

| 항목 | 최소 | 평균 | 최대 |
|---|---|---|---|
| `/estop` 서비스 응답 | 0.017초 | 0.021초 | 0.023초 |
| `/cmd_vel`이 0이 되기까지 | 0.004초 | 0.011초 | 0.018초 |
| `/odom` 속도 값이 0이 되기까지 (**명령 되돌림 값이라 바퀴 정지 시간이 아님**, §7.6) | 0.016초 | 0.026초 | 0.039초 |

- 발동 중에도 0.1 m/s를 계속 보냈지만 `/cmd_vel` 최댓값은 0.000이었다(입력 무시).
- **한계**: 바퀴가 공중에 떠 있어 부하와 관성이 없는 값이다. 지면에서는 정지까지 더 걸릴 수 있어 이 값을 지면 안전 거리에 그대로 쓰면 안 된다. `/odom`은 발행 주기(약 20~40 ms)만큼의 분해능이 있다. 1회 구성이다.

**이동 중 타임아웃 정지(`/odom` 기준)**: `bench_timeout_moving.py`. 0.1 m/s로 바퀴를 돌리다가 `/cmd_vel_auto`를 끊고(마지막 명령 시각 기준) 정지 시간을 쟀다. 5회, 모두 유효(시험 중 `/scan` 끊김 없음).

| 항목 | 최소 | 평균 | 최대 |
|---|---|---|---|
| `/cmd_vel`이 0이 되기까지 | 0.515초 | 0.529초 | 0.554초 |
| `/odom` 속도 값이 0이 되기까지 (**명령 되돌림 값이라 바퀴 정지 시간이 아님**, §7.6) | 0.522초 | 0.535초 | 0.558초 |

- `/odom`은 `/cmd_vel`보다 0.003~0.013초 늦다. 목표 0.5초에는 0.02~0.06초 못 미친다(12/15 측정 0.52~0.56초와 같다). 타임아웃 설정 0.5초에 안전 노드 제어 주기(20 Hz)가 더해지는 것으로 보이며, 이 설명은 코드 기준 추정이고 따로 검증하지 않았다. `timeout_s`를 0.45초로 낮추면 최대 약 0.5초가 되는데 규약 A 파라미터라 서버 담당 승인이 필요하다.
- 한계는 위와 같다: 바퀴가 공중이라 지면 값이 아니고, 5회 1구성이다.

### 7.6 `/odom` 속도의 의미와 실제 이동 속도 (12/23, 지면과 거치대, 서버·rosbridge 끔)

**소스 확인**: `stella_md/src/main.cpp`의 `odom.twist.twist.linear.x = goal_linear_velocity_;`(99~100행)는 `/cmd_vel`로 받은 명령 값이다. 엔코더로 계산하는 것은 위치(`odom.pose`)와 yaw뿐이다(48~54행). 따라서 `/odom`의 속도 값은 바퀴 속도의 근거가 아니다. 좌우 바퀴 값은 토픽으로 나오지 않는다. 명령을 바퀴 rpm으로 바꾸는 `calculate_wheel_vel`과 `MDC24D_move`는 컴파일된 `jetson_md.a`에만 있고 소스가 없다.

**실제 속도는 명령의 약 37%**(위치 기준, 시험 스크립트는 `robot/stella_safety/robot_test/`).

| 조건 | 명령 | 위치 기준 실제 속도 | 비율 |
|---|---|---|---|
| 지면 14초(`ground_stop.py`) | 0.10 | 0.035 m/s (0.507 m) | 약 35% |
| 지면 5초(`odom_check.py`) | 0.10 | 0.035 m/s (0.169 m) | 약 35% |
| 지면 4단계(`speed_sweep.py`, 각 3초, 첫 1초 제외) | 0.05 / 0.10 / 0.15 / 0.20 | 0.018 / 0.037 / 0.055 / 0.071 m/s | 35 / 37 / 37 / 36% |
| 바퀴 공중 10초(`wheel_check.py`) 2회 | 0.10 | 0.039 m/s (0.387, 0.388 m) | 39% |
| 바퀴 공중 30초(`wheel_check.py`) | 0.10 | 0.037 m/s (1.115 m) | 37% |
| 바퀴 공중 9.4초(JSH 12/23 rosbag) | 0.10 | 기록 공백 때문에 비율 판정 불가 | 위치 이동 0.24 m, 명령 적분 대비 26~29%로 계산되나 `/odom` 기록에 빈 구간이 있어 근거로 쓰지 않는다 |

- 비율이 속도와 무관하게 일정하므로 저속 제어 한계나 바닥 마찰이 아니라 **명령에서 모터 회전으로 가는 환산이 약 2.7배(1/0.37) 어긋난 것**으로 보인다. 어느 상수(`motor_scale_const`, 감속비, 바퀴 둘레 0.21038 m)인지, 또는 컴파일된 라이브러리 안쪽인지는 확인하지 못했다.
- 바퀴 공중 30초에 엔코더는 좌 5.32회전, 우 5.28회전(좌우 차이 0.8%)이다. 명령대로면 14.26회전이다. 눈으로 센 바퀴 한 개는 "5바퀴 반보다 조금 적음"으로 엔코더와 일치했다(어느 쪽 바퀴인지는 기록하지 않음, 1회).
- 바퀴 공중 10초 2회는 엔코더 좌우 차이가 −0.5%, 0.0%였다.
- 지면 방향: 4단계 시험에서 yaw 변화 ±1.4도, 옆 이동 ±3 mm로 엔코더상 직진이었다. 그러나 눈으로는 좌우가 틀어졌다고 관찰했다(0.5 m 이동에서). 엔코더는 미끄러짐을 알지 못하므로 둘은 모순이 아니다. IMU 기준 yaw는 아직 재지 않았다.
- **지면 비상정지(1회, `odom_check.py`)**: 5초 전진 뒤 호출하자 호출 후 0.09초에 위치 변화가 멈췄고 6 mm 더 갔다(0.163 m에서 0.169 m). 실제 속도가 약 0.037 m/s일 때의 값이다.
- 영향: `max_linear` 0.2 m/s의 실제 최고 속도는 약 0.074 m/s다. 판단이 0.1 m/s를 내면 실제로는 약 0.037 m/s로 간다. 실제 0.1 m/s에서의 정지 거리는 지금 설정으로는 재지 못한다.
- 정면 거리(±30° 최솟값)는 옆 물체가 시야 안팎으로 들락거리면 1.1 m에서 1.5~2.0 m로 뛰었다. 벽 방향 값이 줄어드는 비율은 위치 속도와 같았다.
- 미확인: 위 환산 오차의 원인, 타임아웃 정지의 위치 기준 시간, 지면 정지 거리(안전 노드가 정면 0.25 m에서 막는 지점).

### 7.7 위치 기준 정지 시간과 지면 정지 (12/23 저녁, 서버·rosbridge 끔)

정지 시각은 `/odom` 위치(pose)가 최종 위치에서 0.5 mm 넘게 벗어나 있던 마지막 시각이다(속도 값은 쓰지 않음). 명령 0.2 m/s(실제 약 0.07 m/s). 시험 스크립트는 `robot/stella_safety/robot_test/`의 `bench_stop_pose.py`(거치대), `ground_short.py`(지면 타임아웃·비상정지), `ground_stop.py`(지면 근접 정지).

**바퀴 공중, 5회씩 2세트**
| 항목 | 1세트(수신 시각) | 2세트(수신 / `/odom` 헤더 시각) |
|---|---|---|
| 비상정지 `/cmd_vel` 0까지 | 0.006~0.017초 | 0.006~0.012초 |
| 비상정지 위치 정지까지 | 0.166~0.342초(평균 0.223), 호출 뒤 이동 최대 15.9 mm | 0.160~0.215 / 0.127~0.197초(평균 0.193 / 0.167), 최대 12.8 mm |
| 타임아웃 `/cmd_vel` 0까지 | 0.513~0.575초 | 0.478~0.546초 |
| 타임아웃 위치 정지까지 | 0.595~0.768초(평균 0.687), 마지막 명령 뒤 이동 최대 49.7 mm | 0.651~0.756 / 0.634~0.733초(평균 0.693 / 0.677), 최대 55.9 mm |
- 사전에 정한 기준(비상정지 0.2초 이내, 타임아웃 0.7초 이내)을 맞춘 횟수: 비상정지 1세트 3/5, 2세트 헤더 기준 5/5(수신 기준 4/5). 타임아웃 1세트 3/5, 2세트 헤더 기준 4/5(수신 기준 3/5). **기준을 넘은 시험이 있다.** 바퀴는 10/10 모두 멈췄다(위치 기준, 눈으로 보지는 않음).
- 2세트 타임아웃의 기준 시각은 "마지막으로 받은 `/cmd_vel`>0 시각"이라 마지막으로 보낸 시각보다 최대 약 0.05초 빨라 값이 낮게 나온다(0.478초가 목표 0.5초보다 짧은 이유).

**바닥, 정면 벽 약 1.1 m, 사람이 옆에서 전원을 잡고 있음**
| 시험 | 결과 |
|---|---|
| 타임아웃(1회, 마지막으로 보낸 시각 기준) | `/cmd_vel` 0까지 0.543초, 위치 정지까지 0.678초, 마지막 명령 뒤 45.2 mm |
| 비상정지(1회) | `/cmd_vel` 0까지 0.010초, 위치 정지까지 0.128초, 호출 뒤 8.3 mm |
| 근접 정지(3회, 합격) | 정면 0.242 / 0.248 / 0.248 m에서 `mode`=ok, 명령 나이 0.02~0.045초로 막힘, 막힌 뒤 7 / 11 / 10 mm 더 감, 최종 정면 0.231 / 0.230 / 0.234 m |
- 지면 위치 이동과 정면 변화가 서로 맞는지 확인하는 보호를 넣었다(이동 0.15 m에 정면 변화가 절반 미만이면 중단). 이 시험들에서는 걸리지 않았다.
- 무효 처리한 시험: 라이다 `/scan` 끊김으로 중단 2회(재시험), 바퀴가 공중에 있었는데 지면 스크립트를 실행한 1회(정면이 변하지 않아 지면 값으로 쓰지 않음).
- 좌우 틀어짐: 근접 정지 중 엔코더 yaw는 대체로 ±5도 안이었고, 사용자는 "오차 범위 안"으로 판단했다(수치 없음). 속도 구분 시험(§7.6)에서는 눈으로 확실히 틀어졌다고 관찰했었다. `/imu`의 yaw는 이번 시험 내내 0.0000이어서 쓸 수 없었다(원인 미확인).
- **한계**: 벽 하나, 지면 타임아웃과 비상정지는 각 1회, 실제 속도 약 0.07 m/s일 때의 값이다. 환산 오차(§7.6)가 고쳐지면 다시 재야 한다. 같은 날 `/scan` 끊김이 재시작 뒤 10번(모두 복구) 있었다.
- 서버를 켠 채(`rosbridge` 포함) 거치대에서 602초 `/odom`이 멈추지 않았다. 이는 재현 안 됨이지 해결이 아니다(따뜻한 재시작, 움직임 없음).

