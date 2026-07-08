# ROS2 Waypoint Map Editor

![alt text](<GUI.png>)

[English README](README.md)

ROS2 occupancy map 위에서 waypoint YAML을 편집하는 GUI 도구입니다. 현장
엔지니어가 맵, waypoint, station pair, rotation profile을 한 화면에서 확인하고
검증할 수 있도록 구성했습니다.

## 주요 기능

- ROS map YAML과 참조된 PGM occupancy image 로드
- 캔버스 클릭/드래그로 waypoint 위치와 heading 편집
- waypoint YAML 정규화 저장 및 timestamp backup 생성
- `sequence`, `stations`, `frame_id` 필드 일관성 유지
- diff drag로 `station_N_sub_goal` / `station_N_goal` pair 생성
- station 1-20 competition waypoint set 생성
- grid, measurement, route sequence, rotation profile, robot footprint preview
- PGM map image를 free / occupied / unknown 값으로 직접 paint
- waypoint 이름 검색 필터
- Field Check로 현장 배포 전 오류 검증
- 선택 waypoint pose를 텍스트로 클립보드 복사

## 실행

워크스페이스 루트에서 빌드 후 실행합니다.

```bash
colcon build --packages-select ros2_waypoint_map_editor
source install/setup.bash

ros2 run ros2_waypoint_map_editor waypoint_editor \
  --map /path/to/map.yaml \
  --waypoints /path/to/waypoints.yaml
```

## 예제 맵 사용

패키지에는 `maps/` 아래에 예제 occupancy map이 포함되어 있습니다.

```text
maps/
  example_map.yaml
  example_map.pgm
```

`example_map.yaml`은 `image: example_map.pgm` 상대경로를 사용합니다. 따라서
YAML과 PGM은 같은 디렉터리에 있어야 합니다.

설치된 패키지의 `share` 디렉터리에 있는 맵은 읽기 전용 예제로 취급해야 합니다.
직접 수정하지 말고, 작업 디렉터리로 복사한 뒤 편집하세요.

```bash
MAP_DIR="$(ros2 pkg prefix ros2_waypoint_map_editor)/share/ros2_waypoint_map_editor/maps"
WORK_MAP_DIR="$HOME/waypoint_maps/example"
mkdir -p "$WORK_MAP_DIR"
cp "$MAP_DIR"/example_map.* "$WORK_MAP_DIR"/

ros2 run ros2_waypoint_map_editor waypoint_editor \
  --map "$WORK_MAP_DIR/example_map.yaml" \
  --waypoints "$WORK_MAP_DIR/waypoints.yaml"
```

이 경우 `Save Map`은 다음 파일을 저장합니다.

```text
~/waypoint_maps/example/example_map.pgm
```

## PGM 맵 편집

`Mode` 드롭다운에서 map paint 모드를 선택합니다.

- `paint free`: free-space pixel 값으로 paint
- `paint occupied`: occupied pixel 값으로 paint
- `paint unknown`: unknown pixel 값으로 paint

`Brush r m`은 브러시 반경을 meter 단위로 설정합니다. `Save Map`은 현재 map
YAML이 참조하는 PGM을 저장합니다. 현재 맵이 설치된 패키지의 예제 리소스인
경우에는 `Save Map As`를 사용해 작업 디렉터리에 편집 가능한 복사본을 만든 뒤
저장하세요.

저장 전 기존 PGM은 timestamp backup으로 보존됩니다. `Reload Map`은 저장하지
않은 map image 변경을 버리고 디스크에서 다시 로드합니다.

## 마우스 기반 Rotation Profile

1. `station_N_goal` waypoint를 선택합니다.
2. `Mode`를 `set rotation`으로 변경합니다.
3. 선택된 goal에서 원하는 최종 heading 방향으로 마우스를 드래그합니다.

드래그 방향에 따라 `clockwise` / `counterclockwise`와 `angle_deg`가 자동으로
계산되어 rotation profile에 기록됩니다. 수동 angle/direction 입력은
`Rotation Profile` 패널에서 계속 사용할 수 있습니다.

## Field Check

오른쪽 패널의 `Validate` 버튼은 저장 또는 현장 배포 전에 다음 항목을 점검합니다.

- map YAML 미로드
- 설치된 패키지 예제 맵을 편집 중인 상태
- waypoint 없음
- `sequence`의 누락/중복 참조
- map bounds 밖 waypoint
- station sequence의 누락 참조
- 불완전한 `station_N_sub_goal` / `station_N_goal` pair
- 누락되었거나 잘못된 rotation profile
- 저장하지 않은 waypoint 또는 map image 변경

## 개발

```bash
colcon build --packages-select ros2_waypoint_map_editor
colcon test --packages-select ros2_waypoint_map_editor
```

GUI와 독립적인 좌표 변환, waypoint document, map editing 로직은 단위 테스트로
검증됩니다.

