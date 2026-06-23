# demo_gnss

ROS 2 Humble용 데모 GNSS 패키지입니다.
`/base_controller/odom`의 x/y 변화량을 기준 위도/경도에 투영해서 `sensor_msgs/msg/NavSatFix`를 발행합니다.

이 패키지는 관제 표시 및 통신 경로 검증용입니다. 로봇 내부 localization, navigation, SLAM에는 연결하지 않는 것을 전제로 합니다.

## 기본 구조

```text
/base_controller/odom
  -> demo_gnss_from_odom
  -> /demo/navsatfix
  -> 관제 송신 노드 또는 MQTT bridge
```

## 빌드

워크스페이스 `src` 아래에 패키지를 넣습니다.

```bash
cd ~/ros2_ws/src
unzip /path/to/demo_gnss.zip
cd ~/ros2_ws
colcon build --packages-select demo_gnss
source install/setup.bash
```

## 실행

```bash
ros2 launch demo_gnss demo_gnss_from_odom.launch.py
```

## 확인

```bash
ros2 topic echo /demo/navsatfix
ros2 topic hz /demo/navsatfix
ros2 topic info /demo/navsatfix -v
```

## 주요 설정

`config/demo_gnss.yaml`을 수정합니다.

```yaml
demo_gnss_from_odom:
  ros__parameters:
    odom_topic: "/base_controller/odom"
    fix_topic: "/demo/navsatfix"
    frame_id: "gps_link"

    origin_latitude: 37.5665
    origin_longitude: 126.9780
    origin_altitude: 30.0

    odom_to_enu_yaw_deg: 0.0
    position_covariance: 9.0
    publish_rate_hz: 5.0
```

## 방향 보정

로봇이 전진했을 때 관제 지도에서 움직이는 방향이 이상하면 `odom_to_enu_yaw_deg`를 조정합니다.

- `0.0`: odom x축을 east로 해석
- `90.0`: odom x축을 north로 해석
- `180.0`: odom x축을 west로 해석
- `-90.0`: odom x축을 south로 해석

정확한 지리 정렬이 아니라 관제 데모 목적이면, 0도로 시작한 뒤 화면을 보며 조정하는 방식이 가장 빠릅니다.

## 실제 GNSS와 구분

기본 출력 topic은 `/demo/navsatfix`입니다.
실제 GNSS topic과 섞이지 않게 하려는 의도입니다.
관제 송신 노드가 반드시 `/navsatfix`만 구독한다면 `fix_topic`만 바꾸십시오.
