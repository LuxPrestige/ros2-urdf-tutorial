# D-H 문제 1~6 — VMware / OMX-AI 컨테이너 실습

대상: VMware Ubuntu 24.04에 ROBOTIS open_manipulator 컨테이너가 이미 설치되고 실행 가능한 환경. Ubuntu에 ROS 2를 다시 설치하지 않습니다. 이 프로젝트는 시각화 전용이며 ROS 패키지 빌드가 필요하지 않습니다. 실제 OMX-AI 구동/bringup 및 다른 관절 상태 발행 노드를 종료하고 실습합니다.

## 1. Ubuntu 호스트 (컨테이너 밖)
ZIP을 Windows에서 Ubuntu의 `~/Downloads/dh_urdf_project.zip`으로 복사합니다. VMware 공유 폴더를 이미 설정한 경우 해당 폴더에서 복사해도 됩니다.

```bash
cd ~/open_manipulator/docker
./container.sh start  # 실행 중이면 생략
mkdir -p "$PWD/workspace"
python3 -m zipfile -e ~/Downloads/dh_urdf_project.zip "$PWD/workspace"
docker ps --format '{{.Names}}'
read -r -p 'OMX container name: ' NAME
docker inspect "$NAME" --format '{{range .Mounts}}{{println .Source "->" .Destination}}{{end}}'
```

`~/open_manipulator/docker/workspace -> /workspace` 매핑이면 바로 다음 단계로 진행. 매핑이 없다면 아래 명령으로 복사합니다(컨테이너 재생성 시 재복사 필요).

```bash
docker exec "$NAME" mkdir -p /workspace
docker cp "$PWD/workspace/dh_urdf_project" "$NAME:/workspace/"
```

Ubuntu에서 파일을 수정하면 bind mount가 있을 때 컨테이너에 즉시 반영됩니다. docker cp 방식은 수정 후 복사 명령을 다시 실행해야 합니다.

## 2. 각 Ubuntu 터미널에서 컨테이너 접속

```bash
cd ~/open_manipulator/docker
./container.sh enter
```

컨테이너 내부:

```bash
cd /workspace/dh_urdf_project
ls -l problem*.urdf
 echo "$ROS_DISTRO"
 echo "$RMW_IMPLEMENTATION"
ros2 pkg prefix rviz2
ros2 pkg prefix robot_state_publisher
ros2 pkg prefix joint_state_publisher_gui
ros2 pkg prefix tf2_ros
python3 -c 'import numpy; print(numpy.__version__)'
```

ROS 환경이 자동 설정되지 않은 경우 `source /opt/ros/jazzy/setup.bash`와 (존재하면) `source ~/ros2_ws/install/setup.bash`를 실행합니다. 모든 터미널은 동일한 RMW와 ROS_DOMAIN_ID를 사용합니다. Zenoh 사용 시 (`rmw_zenoh_cpp`) 라우터가 필요합니다. 기존 라우터가 없다면 별도 컨테이너 터미널에서 `ros2 run rmw_zenoh_cpp rmw_zenohd` 실행 후 유지합니다. 이미 있다면 중복 실행하지 않습니다.

## 3. 모델 선택 및 RViz2 GUI

```bash
cd /workspace/dh_urdf_project
ros2 launch "$PWD/view.launch.py" model:=problem1
```

`model:=problem2` ... `model:=problem6`으로 변경할 수 있습니다. 이전 launch를 Ctrl+C로 종료하고 다음 모델을 실행합니다. RViz2 Fixed Frame은 `base_link`, RobotModel의 Description Topic은 `/robot_description`, TF는 Show Axes/Names 활성화. 관절 슬라이더의 회전량은 rad, 직동량은 m입니다.

| 번호 | 형식 | 말단 TF | 예제 자세 |
|---|---|---|---|
| 1 | RR | link3 | fk, ik_a, ik_b |
| 2 | 평면 RRR | link4 | fk, ik_a, ik_b |
| 3 | RPP | link3 | fk, ik_a |
| 4 | RRP | link3 | fk, ik_a, ik_b |
| 5 | RRPR | link4 | fk, ik_a, ik_b |
| 6 | 수직 RRR | link4 | fk, ik_a, ik_b, ik_c, ik_d |

## 4. 정확한 관절값 발행 및 TF 검증

GUI launch를 종료한 뒤 각 컨테이너 터미널에서 프로젝트 경로로 이동합니다.

```bash
# 터미널 A
cd /workspace/dh_urdf_project
ros2 launch "$PWD/view.launch.py" model:=problem1 gui:=false
```

```bash
# 터미널 B
cd /workspace/dh_urdf_project
python3 publish_example.py problem1 fk
```

```bash
# 터미널 C
cd /workspace/dh_urdf_project
ros2 run tf2_ros tf2_echo base_link link3
```

기대 결과: Translation (1.073081, 1.272741, 0) m, Yaw 75°. 자세 변경 시 터미널 B에서 Ctrl+C 후 `python3 publish_example.py problem1 ik_a` 또는 `ik_b` 실행. 두 자세의 말단 위치는 (1.2, 0.9, 0) m로 같습니다. 모델 변경 시 A/B/C를 종료 후 동일 번호 및 말단 링크로 다시 실행합니다. GUI와 예제 발행기는 동시에 사용하지 않습니다.

```bash
python3 verify_fk.py          # 전체 19개 자세
python3 verify_fk.py problem6 # 한 모델만
```

이 스크립트는 URDF의 모든 링크 변환을 원본 수정 D-H 표의 행렬 및 별도의 말단 위치 공식과 대조합니다. ROS 노드를 실행하지 않으며 NumPy가 필요합니다. `verification.txt`는 제작 환경에서 검증한 출력입니다. 실제 VMware/ROS 실행은 별도 검증이 필요합니다.

## 5. 모델 읽기 및 수정
`problem1.urdf`~`problem6.urdf`는 원본 5-DH 시험문제의 좌표계, 길이, 관절 변수와 부호를 따릅니다. 시각 형상 두께와 관절 제한은 교육용입니다. D-H 프레임 {0}은 base_link, {i}는 linki입니다. 모든 가동 관절의 로컬 axis는 0 0 1이며 `origin rpy`로 비틀림을 반영합니다. 기본 도형만 사용하며 STL, collision, inertial, ros2_control은 없습니다. 문제 4/6의 일부 회전각은 ±180° 범위로 정규화하였습니다. 모델을 수정하면 launch를 다시 실행해야 합니다.

OMX-F 공식 모델을 보고 싶으면 기존 실습 종료 후 `ros2 launch open_manipulator_description omx_f.launch.py` 또는 `ros2 launch /workspace/dh_urdf_project/omx_urdf_view.launch.py`를 사용합니다. 후자는 공식 패키지의 설치 경로가 기존 자료와 동일한 경우에 사용 가능합니다. RViz2 Fixed Frame을 link0으로 지정하고 RobotModel 및 TF를 추가합니다.
