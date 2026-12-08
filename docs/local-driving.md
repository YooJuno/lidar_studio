# Local driving · 라이다 주행 분석

**Open → Examples**에서 **Ouster OS0-128 · Urban drive** 또는 **MID-360 · Road driving**을 연다. **Mapping**에서 분석할 범위와 오도메트리를 고른 뒤 **Run mapping → Local driving**을 선택한다. 라이다 단독 녹화에는 **KISS-ICP**, 동기화된 MID-360 IMU가 있으면 **RKO-LIO**도 비교 가능.

1. **Robot profile**에서 차체 길이·폭·높이, 섀시 여유 높이와 라이다 장착 위치를 입력.
2. **Path candidates**에서 과거 스캔 수, 분석 거리, 최소 회전 반경을 설정. 같은 프레임에서 **Measured ground**와 **Level height band**를 바꿔 비교.
3. **Scan** 슬라이더로 필요한 장면을 선택하거나 순서대로 재생. 위쪽이 로봇 진행 방향. 흰색은 관측된 빈 공간, 검정은 점유, 회색은 미관측.
4. 직진과 좌우의 완만한·급한 회전 후보를 비교. 초록은 관측된 구간, 주황은 미관측, 빨강은 충돌 또는 통과성 제약. 각 행의 거리는 첫 제한 지점 전까지 이어지는 관측 거리. 별표는 설정한 제동 거리 내에서 관측된 구간이 확보된 후보 중 가장 멀리 이어지는 경로.

## 계산 기준

- 선택 프레임과 이전 최대 11개 스캔을 원본 오도메트리로 정렬. 설정한 차체 안의 센서 반사를 제외하고 스캔당 최대 32,768개 광선과 반사점으로 0.20 m 격자를 갱신. 결과는 이후에 들어오는 스캔과 독립적으로 계산.
- **Measured ground**는 지면 지지점과 연결성, 설정된 최대 경사·단차를 사용. **Level height band**는 구간 첫 자세의 센서 장착 높이로 기준 평면을 정해 비교하는 방식. 두 계산 모두 차체 높이와 섀시 여유 높이 사이의 장애물을 고려.
- 각 후보는 일정한 곡률을 갖는 호. 차체 중심점과 방향을 변화시키면서 직사각형 차체가 훑는 영역을 검사. 현재 차체가 이미 차지하는 영역의 미관측 셀은 별도로 처리하고, 그 밖의 미관측 구간에서 연속 관측 거리를 끊음.
- 설정한 속도와 감속도로 계산한 `v² / (2a)`를 관측 거리와 비교. 반응 지연, 도로 마찰, 동적 객체의 미래 이동은 현재 계산 범위 밖. 이 뷰는 녹화를 대상으로 정적 점유와 경로 제약을 비교하는 연구용 분석.

## 재생 검증

Ouster OS0-128 도심 녹화에서 20개 프레임, Boreas 눈길 녹화 첫 41개 스캔에서 4개 프레임을 골라 두 지면 모드를 비교. 최근 6개 스캔, 4.4 × 1.8 × 1.65 m 시험 차체, 10 m 분석 거리, 3 m/s와 3 m/s² 제동 조건 사용. 센서 높이는 각 녹화의 지면에서 추정. 이 조건에서는 제동 거리까지 연속 관측된 후보가 없었지만, 뒤쪽의 관측·미관측·충돌 구간을 각 경로에서 확인할 수 있었음. [Studio 예제 데이터](examples.md)

## 참고 연구와 공개 구현

| 출처 | Studio에서 확인하는 내용 |
| --- | --- |
| [Elfes, Using Occupancy Grids for Mobile Robot Perception and Navigation, 1989](https://ieeexplore.ieee.org/document/30720/) | 관측된 빈 공간·점유·미관측의 구분과 다중 스캔 증거 누적 |
| [Overbye & Saripalli, G-VOM, 2022](https://arxiv.org/abs/2109.13176) · [공개 구현](https://github.com/unmannedlab/G-VOM) | LiDAR와 오도메트리로 주변 지형을 누적하고 높이·경사·장애물을 경로 검사에 활용 |
| [Fox, Burgard & Thrun, The Dynamic Window Approach to Collision Avoidance, 1997](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance) | 회전 경로별 관측 거리와 제동 거리 비교. 이 뷰는 고정 곡률과 일정 감속 모델을 사용 |
| [Ort et al., MapLite, 2020](https://tisl.utm.utoronto.ca/publication/202004-ral-maplite/ral20-maplite.pdf) | 사전 정밀지도 없이 차량 기준 도로 구조와 경로를 함께 해석하는 연구. 차선과 교차로 경로 입력을 붙이는 데 참고 |
| [Casas et al., MP3, 2021](https://openaccess.thecvf.com/content/CVPR2021/papers/Casas_MP3_A_Unified_Model_To_Map_Perceive_Predict_and_Plan_CVPR_2021_paper.pdf) | 로컬 도로 구조와 동적 객체의 미래 점유를 별도 레이어로 표시하는 연구 |
| [TIER IV, Mapless Architecture for Autoware](https://github.com/tier4/mapless_autoware) | 로컬 차선 구조와 오도메트리를 경로 계획 입력으로 연결하는 공개 프로토타입 |

Studio의 점유 지도와 오도메트리 모듈을 재사용하고, 연구용 후보 검사와 UI는 각각 `local_driving.cpp`와 `local_driving_ui.cpp`에 둔다. 위 논문과 외부 구현은 설계 및 비교 자료.
