# Jetson 실행

루트의 `start.sh`가 실행 모드에 맞는 tmuxp 설정을 선택한다. 젯슨 기본 자율주행은 `drive.yaml`, 기록을 포함하는 실험은 `config.yaml`, 기존 Gazebo·가상 오도메트리·주차 구성은 `simulation.yaml`을 사용한다.

## 현재 실행할 수 있는 범위

`prepare`는 실제 MID-360, 장착 TF, FAST-LIO, 지도 위치추정, MPCC 상태 입력, MPCC 계산, PS5 수동주행과 기록을 실행한다. MPCC가 차량을 운전하지는 않는다. 실제 젯슨에서 확인한 기존 설정을 사용한다.

`autonomy`는 실내 프로필 또는 두 개의 별도 실행 스크립트가 필요하다. 기본 실내 프로필은 MPCC가 0.1초 뒤에 예측한 전진 속도를 VESC의 속도 목표로 전달한다. 조향은 현재 MPCC 계산값을 서보 단위로 환산한다. `drive_normalized`는 MPCC 내부와 로그에 사용한다.

## 설정과 실행

젯슨의 저장소 루트에서 `operations/tmuxp_config/jetson.env`를 편집한다. 기본 경로는 `~/f1tenth_ws/live_indoor`, ROS는 Humble이다. 경로를 바꿀 때는 절대 경로를 사용한다. 초기 자세의 기본값은 `AAC_INITIAL_BASE_POSE=rviz`다. 고정 출발점이나 녹화 재생에는 지도 기준 `[x,y,z,roll,pitch,yaw]`를 m/rad로 지정할 수 있다.

```bash
cd ~/f1tenth_ws/src/aac_2026

# 설정 파일과 실행 중복 확인. 노드는 켜지지 않는다.
bash start.sh check prepare

# 센서·위치추정·수동주행·MPCC 계산/기록
bash start.sh prepare
# SSH에서 화면을 붙이지 않고 실행하려면:
bash start.sh prepare -d
tmux attach -t AAC_2026

# 해당 세션의 노드와 기록을 함께 종료
bash stop.sh
```

tmux 화면에서 빠져나오면서 계속 실행하려면 `Ctrl-b` 다음 `d`를 누른다. 기본 자율주행은 `Vehicle`, `Lidar`, `Localization`, `MPCC` 네 창을 연다. 위의 `prepare` 실험에서는 `Record` 창이 센서와 PS5 데이터를 녹화하고 `Monitor` 창이 `/mpcc/state` 발행률을 표시한다. 실패한 pane은 종료 상태와 오류를 남긴다.

기존 `aac-manual`, `aac-lidar`, `aac-localization`, `aac-drive-check` 등에서 같은 노드를 실행 중이면 새 시작이 중단된다. `indoor_tmux.sh stop`은 기록과 MPCC만 멈추므로 차량·센서 프로세스가 남아 있을 수 있다. 기존 세션의 상태를 확인하고 해당 실행의 원래 종료 방법으로 정리한다. 새 `stop.sh`는 `AAC_2026`만 정리하며 다른 세션이나 ROS 프로세스를 일괄 종료하지 않는다.

각 실행은 `~/f1tenth_ws/live_indoor/runs/날짜_고유번호/settings.env`에 그때의 설정을 보관한다. 녹화를 선택한 실험에서는 같은 폴더에 `sensors/`, `ps5/`, `mpcc.csv`와 각 pane의 `.log`도 저장한다. `AAC_RECORD_RUN`의 기본값은 `autonomy`에서 `0`, `prepare`에서 `1`이다. 한 번만 녹화하려면 시작할 때 이 값을 `1`로 지정한다. `prepare`의 센서·MPCC는 domain 43, 수동주행·PS5 녹화는 domain 42이다. 실차 센서·위치추정·MPCC는 `use_sim_time=false`를 사용한다.

종료가 15초 안에 완료되지 않으면 세션을 유지하고 실패를 표시한다. 남은 pane을 확인하고 `STOP_WAIT_SECONDS=60 bash stop.sh`로 더 기다릴 수 있다. 세션이 없어졌다는 것만으로 파일 저장이 정상 완료됐다고 가정하지 말고 rosbag의 `metadata.yaml`과 로그를 확인한다.

## RViz에서 초기 자세 지정

젯슨과 ROS 통신이 되는 PC에서 저장소 루트로 이동해 실행한다. ROS 도메인은 젯슨의 `AAC_SENSOR_DOMAIN`과 맞춘다.

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=43 rviz2 -d navigation/localization3d/initial_pose.rviz
```

1. 차량을 세우고 RViz에 실내 지도가 뜰 때까지 기다린다.
2. **2D Pose Estimate**를 누른다. 지도에서 차의 중심이 있는 곳을 클릭하고, 앞머리가 향하는 방향으로 드래그한다. 이 설정은 `indoor_map` 좌표로 `/initialpose`를 보낸다.
3. 실차 NDT 구성에서는 `/ndt/map_odom`과 `/localization/fused_odom`이 나오고 RViz에 차의 화살표가 표시되는지 확인한다. FAST-LIO/ICP 구성에서는 `Localization` 창에 `Initial pose confirmed by 3D ICP`가 뜬다. 정합이 안 되면 위치와 방향을 다시 찍는다.

### 오도메트리 궤적 3개 비교

실내 프로필에 아래 설정을 추가해 `autonomy`를 시작한다. 차를 세워 RViz에서 초기 자세를 찍은 뒤 PS5 수동 모드로 한 바퀴를 기록한다. 수동 주행으로 비교할 때도 선택기가 실제 보낸 명령과 VESC 피드백을 같은 ROS 도메인에서 받아야 한다. 하드웨어 모드에는 기존 실차 설정을 사용한다.

```bash
export AAC_INITIAL_BASE_POSE=rviz
export AAC_AUTONOMY_PROFILE="$PWD/system/f1tenth/config/agx/indoor_drive.yaml"
export AAC_ODOM_FUSION=1 AAC_RECORD_RUN=1
bash start.sh autonomy
```

같은 RViz 설정에서 파랑은 시작 시점에 지도 좌표로 옮긴 FAST-LIO 원본, 주황은 차량 모델, 초록은 GICP와 EKF를 사용한 융합 궤적이다. `Localization` 창에는 `Initial pose confirmed by 3D GICP`가 표시된다. 기록을 켜면 센서 bag에 세 오도메트리 출력이, 차량 bag에 `/drive/applied`와 `/vesc/sensors/core`가 함께 들어간다. [오도메트리와 재생 설정](../../navigation/localization3d/README.md#오도메트리-세-궤적-비교)

## 실내 단독 주행

실차 프로필의 자율 속도 요청 상한은 VESC ROS 드라이버 설정과 휠 환산값으로 산출한다. 현재 `manual.car.yaml`의 ±10,000 eRPM과 3,793 eRPM/(m/s)를 사용해 약 2.64 m/s가 된다. 수동 출력도 같은 ±10,000 eRPM을 사용한다. 수동 조향 명령 범위는 ±0.34 rad이며 서보 출력 범위는 0.20~0.80이다. 자율 MPCC는 ±0.30 rad 조향 명령을 사용한다. 속도·조향 환산은 2026-11-19 두 바퀴 주행의 VESC 기록과 FAST-LIO 상태를 비교한 추정값이다.

```bash
export AAC_INITIAL_BASE_POSE=rviz
export AAC_AUTONOMY_PROFILE="$PWD/system/f1tenth/config/agx/indoor_drive.yaml"
bash start.sh check autonomy
bash start.sh autonomy
```

이 구성은 `/drive/preview`에만 구동 명령을 낸다. 실제 VESC에 연결하려면 정지·방향·워치독을 확인할 수 있는 실차 환경에서 `AAC_AUTONOMY_HARDWARE=1`을 명시한다. preview는 격리된 ROS 세션의 VESC 피드백 또는 재생 데이터로 명령을 확인한다.

PS5에서 모든 버튼을 놓고 ○로 준비한다. 젯슨의 실차 프로필에서 R1을 누른 채 왼쪽 스틱을 위로 밀면 전진하고 아래로 당기면 후진한다. 오른쪽 스틱을 좌우로 움직여 조향한다. RViz에서 초기 자세를 찍고 지도 위치와 MPCC 요청이 유효해지면 R1을 놓고 L1을 새로 누른 채 유지해 자율 출력을 선택한다. R1을 누르면 수동이 우선이고, L1을 놓거나 ×를 누르면 정지 명령을 보낸다. MPCC 요청이 만료되거나 유효하지 않으면 정지하며 L1을 놓았다가 다시 눌러야 한다. 조이스틱이나 VESC 피드백이 끊겼거나 ×를 눌렀다면 ○부터 다시 시작한다.

오도메트리 융합을 켠 상태에서 MPCC 명령이 사용한 지도 보정만 250 ms를 넘기면 일시 정지한다. L1과 VESC 피드백이 계속 유효하고 새 지도 보정을 사용한 유효한 MPCC 명령이 들어오면 자동 출력을 재개한다.

기본 실내 자율주행은 차 앞머리가 가까운 쪽의 주행 방향을 선택하고 주행 중 그 방향을 유지한다. 차가 비스듬하고 정지 상태면 별도 프로세스에서 짧은 전진 원호를 검사한다. 경계 안에서 합류하고 끝 자세에서 MPCC가 이어받을 수 있으면 저속으로 출발한다. 합류할 공간이 없거나 합류 중 진행이 멈추면 정지한다. 반대 방향도 전진 속도로 주행한다. 주행 방향을 다시 선택하려면 L1을 놓고 정차한 뒤 차의 방향을 바꾼다.

ROS에서 보내는 정지는 VESC 속도 0 명령이다. 선택기 또는 USB 연결 자체가 사라진 경우에는 VESC 펌웨어의 타임아웃 설정에 의존한다. 주행 시험에서는 물리적인 정지 거리를 확인해야 한다.

2번 USB 포트를 쓰는 차량은 `AAC_VESC_CAN_SETUP`에 CAN 전달을 지원하는 VESC 드라이버 오버레이의 `local_setup.bash` 경로를 지정한다. 이때 실차 드라이버는 실내 프로필의 `controller_id`로 명령과 피드백 요청을 전달한다. 별도 젯슨 CAN 어댑터 없이 기존 USB 케이블을 사용한다.

오버레이는 젯슨의 `vesc_driver` 소스를 별도 작업공간에 복사해 [CAN 전달 패치](../f1tenth/patches/vesc-can-forwarding.patch)를 적용한 뒤, 기존 ROS Humble과 수동주행 설치를 source하고 `colcon build --packages-select vesc_driver`로 빌드한다. 이 설정을 비우면 USB에 직접 연결된 VESC를 사용한다.

다른 제어 구성은 `AAC_AUTONOMY_PROFILE` 대신 `jetson.env`의 두 실행 파일로 지정한다. 스크립트는 마지막에 장기 실행 프로세스를 `exec`하여 tmux의 종료 신호가 전달되게 한다.

- `AAC_CONTROL_START`: `/mpcc/state`를 받아 계산하고, 보정된 실제 구동·제동·조향 명령을 선택기에 전달하는 제어 실행 파일. 오래된 상태와 solver 실패 시 명령을 중단해야 한다.
- `AAC_VEHICLE_START`: VESC와 PS5 수동/자동 선택기 실행 파일. 시작 시 비활성 상태이며 수동 개입·정지·입력 끊김을 처리해야 한다. 현재 수동 전용 launch를 그대로 지정하면 자율 명령을 받지 않는다.

두 실행 파일은 센서·위치추정과 같은 domain 43 및 `AAC_TRACK_CSV`, `AAC_RUN_DIR` 환경을 받는다. 모터 설정을 새로 선택하거나 보정하는 작업은 이 실행 스크립트가 대신하지 않는다.

## 젯슨 부팅 시 실내 주행 준비

`aac-indoor.service`는 라이다 호스트 주소가 준비되면 배포된 `~/f1tenth_ws/live_indoor/indoor-drive/launch.sh drive -d`를 실행한다. 기본 실차 경로는 CUDA NDT, 휠·IMU 융합, C 배치 MPCC다. `AAC_2026`에는 라이다·위치추정·MPCC와 Vehicle 로그 창이 열린다. 자동 녹화는 꺼져 있다.

`aac-vehicle.service`는 라이다 주소와 별개로 DualSense와 VESC를 관리한다. 117번의 최신 피드백이 들어오면 서비스가 준비 상태가 된다. USB가 끊기거나 VESC 응답이 사라지면 재시도하고, 복구할 때 구동 선택기를 `stop`에서 시작한다. 사용자 계정의 linger가 켜져 있으면 두 서비스가 로그인 전에도 시작한다.

젯슨의 저장소 루트에서 설치한다. USB를 공유하는 기존 수동 서비스는 정지 상태에서 부팅 등록을 해제한다.

```bash
install -Dm644 operations/tmuxp_config/aac-indoor.service ~/.config/systemd/user/aac-indoor.service
install -Dm644 operations/tmuxp_config/aac-vehicle.service ~/.config/systemd/user/aac-vehicle.service
systemctl --user daemon-reload
systemctl --user disable f1tenth-manual.service
systemctl --user enable aac-indoor.service aac-vehicle.service
loginctl show-user "$USER" -p Linger
```

Vehicle은 `~/f1tenth_ws/src/aac_2026/system/f1tenth_manual/config/manual.car.yaml`의 실차 설정과 빌드한 수동 오버레이를 사용한다. 현재 설치된 CAN 오버레이 경로는 `~/f1tenth_ws/live_indoor/vesc-can.RsD4LB/install/local_setup.bash`다. 다른 경로에 빌드한 경우 `aac-vehicle.service`의 `AAC_VESC_CAN_SETUP`을 그 경로로 지정한다.

부팅 후 화면은 `~/.local/bin/tmux attach -t AAC_2026`으로 연다. 실험이 끝나면 `systemctl --user stop aac-indoor.service`로 노드를 종료한다. 같은 부팅에서 다시 시작하려면 `systemctl --user start aac-indoor.service`를 사용한다. 부팅 기록은 `journalctl --user -u aac-indoor.service -b`에서 확인할 수 있다.

## 기존 시뮬레이션

기존 Humble 컨테이너(`/ros_ws`)에서:

```bash
bash start.sh sim
bash stop.sh
```

`auto.sh`도 같은 인수를 지원한다. `kill_sys.sh`는 기존 Docker 컨테이너 제거용이므로 Jetson 네이티브 실행 종료에는 사용하지 않는다.
