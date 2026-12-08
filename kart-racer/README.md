# Kart Racer — VTK 아케이드 카트 레이싱

VTK 9.6 + Qt 6로 만든 아케이드 카트 레이싱 데모. [LiDAR Drive](../lidar-drive)(컴퓨터 그래픽스 기말과제) 프로젝트의 육면체 메시 · PID 액터 구조(`SceneBuilder`, `PidActorManager`, `RoadModel`)를 그대로 가져와 오리지널 서킷과 카트 물리를 얹었다.

<img src="docs/kart.gif" width="440">

## 기능

- **오리지널 서킷**: Catmull-Rom 스플라인 18개 제어점, 한 바퀴 약 2.5 km, 고가 구간 · 다리 · 마을 · 숲
- **카트 물리**: 최고 속도 약 200 km/h, 부스터 약 300 km/h
  - 드리프트: 진행 방향은 관성으로 천천히 꺾이고 차체만 돌아가는 미끄러짐 (짧게 = 짧은 드리프트, 길게 = 깊은 드리프트, 카운터 스티어 · 끌기)
  - 드리프트 게이지 → 부스터, 드리프트 직후 가속 키를 다시 누르면 순간 부스터, 출발 부스터
- **AI 카트 3대**: 레이싱 라인 추종 + 드리프트, 랩 · 순위, 고스트
- **그래픽**: 부드러운 법선(feature angle 35°), 하늘 IBL, 톤 매핑, 부스터 불꽃 · 속도선, 미니맵, PID 목록 · 피킹 하이라이트, 전방 카메라

## 조작

| 키 | 동작 |
|---|---|
| 방향키 / WASD / 숫자 패드 8 4 5 6 | 가속 · 조향 · 브레이크(후진) |
| 왼쪽 Shift | 드리프트 |
| 왼쪽 Ctrl | 부스터 사용 |
| R | 레이스 다시 시작 |
| C | 카메라 전환 |
| G | 고스트 켜기 / 끄기 |
| F1 / F2 | 사용 안내 / 키 입력 표시 |

키보드는 물리 스캔코드로 추적하므로(Raw Input) Shift를 누른 상태에서 숫자 패드를 눌러도 키가 눌린 채로 남지 않는다.

## 빌드 (Windows)

필요: Visual Studio 2022 Build Tools (MSVC), Qt 6.10.2 `msvc2022_64`, VTK 9.6 (Qt · RenderingOpenGL2 모듈 포함)

```bat
build.bat      :: C:\dev\kart-racer-build 에 빌드 (경로는 build.bat 위쪽 변수에서 변경)
run.bat        :: 실행
```

빌드 폴더를 프로젝트 밖에 두는 이유: 한글이 들어간 경로에서 CMake 재생성이 실패하는 경우가 있어서.

`kart_sim` 은 GUI 없이 레이스를 끝까지 돌려 모든 카트가 완주하는지 확인하는 테스트다.

## 구조

```
src/core/   Track(서킷 메시 · PID 5~13), Kart(카트 물리), Race(AI · 랩 · 충돌), RoadModel, SceneBuilder
src/app/    KartWindow(렌더링 · HUD · 카메라), PidActorManager, RawKeyboard
src/kart_sim.cpp   헤드리스 레이스 테스트
```
