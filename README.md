# Computer Graphics Final

컴퓨터 그래픽스 기말 프로젝트 저장소. 수업 예제 `Autocomputergraphics2026/vtk/drive-vehicle`(PID 육면체 메시, 피킹 하이라이트, 전방 카메라)을 바탕으로 만든 두 프로그램이 들어 있다. 둘 다 VTK 9.6 + Qt 6.10, 모든 형상은 육면체(`VTK_HEXAHEDRON`) 메시이고 부품마다 PID · actor 하나로 관리한다.

| [LiDAR Drive](lidar-drive) (기말과제) | [Kart Racer](kart-racer) |
|:---:|:---:|
| <img src="lidar-drive/docs/gif/city.gif" width="440"> | <img src="kart-racer/docs/kart.gif" width="440"> |
| 도시 주행 시뮬레이터: 32채널 LiDAR, 자율주행, 충돌 변형, FAST-LIO SLAM 검증 | 같은 메시 · PID 구조로 만든 아케이드 카트 레이싱: 관성 드리프트, 부스터, AI 카트 |

## LiDAR Drive

| 충돌 변형 | 고가도로 진입 | 터널 LiDAR 점군 |
|:---:|:---:|:---:|
| <img src="lidar-drive/docs/gif/crash.gif" width="290"> | <img src="lidar-drive/docs/gif/viaduct.gif" width="290"> | <img src="lidar-drive/docs/gif/tunnel.gif" width="290"> |

- 육면체 메시 생성(`morphedHex`)으로 차량 4종과 도시 · 도로망을 만들고, 4×4 변환 행렬 하나로 차량 부품을 함께 움직임
- Velodyne VLP-32C 스펙의 LiDAR 레이캐스팅(한 바퀴 57,600 광선), 점군만 보고 판단하는 자율주행
- 충돌 에너지로 메시 절점을 직접 옮기는 차체 변형과 셀 변형률 컬러맵
- 투영 그림자, 노이즈 텍스처, 셰이더 안개, SSAO · 톤 매핑 · FXAA
- 시뮬레이터 데이터로 FAST-LIO 지도 작성 (5.14 km, ATE RMSE 5.12 m)

자세한 내용: [lidar-drive/README.md](lidar-drive/README.md)

## Kart Racer

- LiDAR Drive의 `SceneBuilder`, `PidActorManager`, `RoadModel`을 가져와 만든 오리지널 서킷(약 2.5 km)
- 드리프트하면 차체는 돌고 진행 방향은 관성으로 천천히 꺾임, 드리프트 게이지로 부스터 획득, 순간 · 출발 부스터
- AI 카트 3대, 랩 · 순위 · 고스트, 미니맵과 전방 카메라

자세한 내용: [kart-racer/README.md](kart-racer/README.md)

## 폴더 구성

```
lidar-drive/    LiDAR Drive (기말과제): src, docs, tools, build.bat, run.bat
kart-racer/     Kart Racer: src, docs, build.bat, run.bat
```

## 빌드

필요: Visual Studio 2022 Build Tools, Qt 6.10.2 (`msvc2022_64`), VTK 9.6 (Qt 지원으로 빌드). 두 프로젝트는 각 폴더에서 따로 빌드한다.

```bat
lidar-drive\build.bat    :: C:\dev\lidar-drive-build 에 LidarDrive.exe 생성,  lidar-drive\run.bat 으로 실행
kart-racer\build.bat     :: C:\dev\kart-racer-build 에 KartRacer.exe 생성,   kart-racer\run.bat 으로 실행
```
