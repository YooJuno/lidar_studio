# LiDAR Studio 상세 가이드

기능 소개와 빠른 시작은 영문 [README](../README.md)를 참고하세요. 이 문서는 센서 설정, 알고리즘 파라미터, 라벨 형식, 테스트와 측정 기록을 다룹니다.

CMake + OpenGL 기반 LiDAR 뷰어입니다. 직접 연결한 Ethernet LiDAR, PCAP, BIN·NPY·PCD 파일, ROS 2 PointCloud2·Livox CustomMsg bag을 지원합니다.

## Build

```bash
git clone --recursive https://github.com/YooJuno/lidar_studio.git
cd lidar_studio
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
```

ROS 환경을 읽고 빌드하면 bag 입력이 활성화됩니다. `-DLIDAR_VIEWER_ENABLE_ROSBAG=OFF`로 구성하면 ROS 설치 없이 Ethernet 연결, PCAP 녹화·재생과 포인트 파일을 사용할 수 있습니다.
시스템 파일 선택 창에는 `zenity`가 필요합니다(Ubuntu: `sudo apt install zenity`). 파일 경로를 명령행에 직접 지정하는 실행과 `--inspect`는 파일 선택 창을 사용하지 않습니다.

UI는 고정 버전의 [Dear ImGui](https://github.com/ocornut/imgui/tree/f5befd2d29e66809cd1110a152e375a7f1981f06)와 GLFW/OpenGL 백엔드를 사용합니다. 최초 CMake 구성 시 소스를 받아 `build/_deps`에 보관하며, 이후에는 캐시를 사용합니다.

## Structure

센서 입력, 뷰어, 검출·추적, 벤치마크 소스와 외부 알고리즘의 연결 위치는 [코드 구조](code-structure.md)에 정리했습니다.

## Run

**공개 예제**는 하단 **Open → Examples**에서 장면을 골라 로그인 없이 내려받아 재생할 수 있습니다. 토론토 도심 교통과 보행자 밀집 구간, 눈길 주행, 고정형 라이다로 촬영한 교차로와 도로변, 실내 보행자 장면을 제공합니다. 같은 **Open** 화면에서 로컬 파일과 녹화 폴더를 열 수 있고, 받은 예제는 오프라인 재생과 앱 내 삭제가 가능합니다. [예제별 출처·정렬·라이선스](examples.md).

입력 경로를 생략하면 **빈 뷰어가 먼저 열립니다.** 하단 **Open → Open file**을 누르면 시스템 파일 탐색 창이 열립니다. bag 폴더 안의 `metadata.yaml` 또는 `.db3`·`.mcap` 파일을 선택하세요. 분할 파일을 골라도 같은 폴더의 기록 전체를 엽니다. 탐색 창을 취소해도 뷰어는 계속 열려 있습니다. 재생 컨트롤은 입력을 연 뒤 표시됩니다.

```bash
source /opt/ros/jazzy/setup.bash
./build/lidar_studio --sensor-height 0.57 --imu-level --2d
```

BIN 파일이나 단일 bag 폴더를 뷰어에 드래그해 열 수도 있습니다. 하단 **Open**에서 파일과 폴더를 열거나 녹화를 바꿉니다. 같은 바에서 재생과 타임라인을 조작하고, 캔버스 상단에서 2D·3D·Panorama를 전환합니다. ROI 탭에서 박스를 추가하고, 목록의 이름을 우클릭해 상세 설정·복제·삭제·이름 수정을 합니다.

상단 **설정(톱니바퀴) → Appearance → Light / Dark**에서 테마를 바꿉니다.
패널·상태 표시·점군 배경이 함께 바뀌며, 라이트 모드는 흰 캔버스와 대비를 조정한
일반점·라벨 색상을 사용합니다. 선택은 앱 설정에 자동 저장되어 재실행과
**Scan Viewer**, **Mapping**, **Dataset** 간 이동에도 유지됩니다. 데이터별 프로파일과 원본
점 좌표·라벨·내보내기 결과에는 영향을 주지 않습니다.

입력 경로를 직접 주면 해당 데이터를 열어 시작합니다.

```bash
./build/lidar_studio dataset/gangnam/2019_10_04_12_28_25.bin
```

## 파노라마 · Range view

캔버스 왼쪽 위 **3D / 2D / Panorama**에서 **Panorama**를 선택합니다. 또는 `lidar_studio INPUT --panorama`로 시작합니다.

- **파노라마.** 360° 스캔은 정면을 가운데에 두고 후방에서 이어집니다. AT128P처럼 한 방향을 촬영한 스캔은 관측된 좌우 범위와 고도에 맞춥니다.
- **4 views.** 앞·뒤·왼쪽·오른쪽을 2×2로 펼칩니다. 맞춤 상태에서 각 화면의 가로 시야각은 100°이며 이웃 화면과 10°씩 겹칩니다. 관측 범위가 닿지 않는 방향에는 **Outside fitted scan**이 표시됩니다. 휠은 네 화면을 같은 배율로 확대·축소하고, 버튼을 다시 누르면 단일 파노라마의 가로 위치와 시야각으로 돌아갑니다.
- **세로:** 포인트의 실제 고도각입니다. 링 번호가 없는 BIN·NPY·PCD도 지원하며, 각도가 불균일한 센서에 가상의 링 번호를 부여하지 않습니다.
- **드래그 / 휠 / F:** 이동 / 커서 기준 확대 / 현재 스캔 전체 각도 범위로 복귀. 재생·프레임 이동 중에는 시점을 유지하며 3D·2D 카메라는 별도로 보존합니다.
- **View → Color by**에서 **Distance**, **Intensity**, **Height**, **Uniform** 중 하나를 고릅니다. 거리 색상은 가까운 구간에 더 넓게 배분합니다. 우측 색상표 눈금에서 색이 나타내는 실제 거리(m)를 확인할 수 있고, 분류된 지면은 차분한 산호색으로 표시합니다. 포인트 라벨 표시가 켜져 있으면 **Point labels**를 선택할 수 있으며, `C`로 거리 색상과 마지막 포인트 색상을 전환합니다. [SemanticKITTI 거리 영상 뷰어](https://github.com/PRBonn/semantic-kitti-api/blob/master/auxiliary/laserscanvis.py#L73-L95)
- **View → Vertical field of view:** 상하 고도각을 조정합니다. Ctrl+클릭하면 직접 입력할 수 있습니다.

**Align → Yaw**를 바꾸면 두 보기 모두에서 정렬된 정면을 기준으로 포인트와 검출 박스의 방향이 바뀝니다. 예를 들어 +90°는 센서 정면을 왼쪽으로 돌립니다. 거리와 고도각은 센서 원점에서 계산하며 Pitch, Roll, IMU 레벨링, Z offset과 독립적입니다. 라벨링 데이터셋은 파일에 저장된 좌표계를 사용합니다.

표시 ROI와 지면/장애물 표시 설정은 유지합니다. **Objects**의 검출 결과는 파노라마에서도 윤곽, 클래스, 점수와 추적 ID로 표시됩니다. 4분할의 겹치는 영역에서는 같은 검출 결과와 추적 ID를 양쪽 화면에서 볼 수 있습니다. ROI 박스 편집은 **2D**에서 합니다. 같은 화면 픽셀에는 가까운 반사점이 우선합니다. 투영 좌표의 기준은 [SemanticKITTI spherical range projection](https://github.com/PRBonn/semantic-kitti-api/blob/master/auxiliary/laserscan.py)과 같습니다.

## 실시간 LiDAR · IMU

### 센서 직접 연결

1. 센서 전원과 Ethernet을 연결합니다. PC 유선 어댑터를 센서와 같은 IPv4 서브넷으로 설정하고, 센서의 UDP 목적지를 PC 주소 또는 해당 네트워크의 브로드캐스트 주소로 지정합니다.
2. **Scan Viewer** 아래의 **Live → Direct Ethernet**에서 **Auto** 또는 모델을 선택한 뒤 **Connect**를 누릅니다. 단독 설치에서는 **Live**를 열면 직접 연결 설정이 바로 표시됩니다. 기본 포트는 아래 표에서 확인할 수 있습니다. 변경한 포트, 센서 주소, 멀티캐스트 그룹, 보정 파일은 **Network and calibration**에서 설정합니다.
3. 첫 스캔을 기다리는 동안 수신 포트와 센서 주소 설정이 화면에 표시됩니다. **Live settings**에서 연결 설정을 다시 열 수 있습니다.
4. 화면 아래 **Record**를 누르면 수신 중인 스트림을 저장합니다. **Freeze** 또는 **Space**로 화면을 고정해도 수신과 녹화가 이어집니다. **Stop recording**으로 저장을 마친 뒤 같은 위치의 **Open PCAP**을 누르면 실시간 연결을 종료하고 녹화 파일을 엽니다.

| 센서 | 포인트 UDP | 보정·보조 스트림 |
| --- | ---: | --- |
| Hesai XT32 / XT16 / XT32M2X | 2368 | 장비 각도 CSV 선택 가능. 기본값은 공칭 빔 각도이며 GPS UDP 10110을 저장합니다. [PandarXT 규격](https://www.hesaitech.com/wp-content/uploads/2025/02/PandarXT_User_Manual_X01-en-250220.pdf) · [XT32M2X 규격](https://www.hesaitech.com/wp-content/uploads/2025/11/XT32M2X_User_Manual_X03-en-251110.pdf) |
| Hesai AT128 / AT128P | 2368 | 센서별 v1.5 각도 보정 `.dat` 필요. [AT128P 규격](https://www.hesaitech.com/wp-content/uploads/2025/03/AT128P_User_Manual_A02-en-250310.pdf) |
| Velodyne VLP-16 / Puck, Puck Hi-Res, HDL-32E, VLP-32C | 2368 | 모델 ID가 포함된 패킷 지원. 위치·GPS UDP 8308 저장. [Velodyne 드라이버](https://github.com/ros-drivers/velodyne/tree/ros2) |
| Livox Mid-360 | 56301 | 포인트 UDP 목적지를 미리 설정. IMU UDP 56401 저장. [Mid-360 프로토콜](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md) |
| Ouster OS0 / OS1 / OS2 | 7502 | 센서 IPv4로 메타데이터를 읽거나 `.json` 파일 지정. 설정된 IMU 포트 저장. [Ouster 데이터 규격](https://static.ouster.dev/sensor-docs/image_route1/image_route3/sensor_data/sensor-data.html) |
| RoboSense M1 / M2 / M3 | 6699 | 일반 MSOP 스트림 지원. DIFOP UDP 7788 저장. [RoboSense 드라이버](https://github.com/RoboSense-LiDAR/rs_driver/blob/main/doc/howto/09_online_lidar_advanced_topics.md) |

```bash
lidar_studio --live --lidar-model xt32
lidar_studio --live --lidar-model mid360 --lidar-ip 192.168.1.123
```

- **Recording parent folder** 아래 `sensors_YYYYMMDD_HHMMSS_microseconds/lidar.pcap`으로 저장합니다. PCAP에는 UDP 본문 전체와 PC 수신 시각, IP 주소와 포트가 들어갑니다. Ethernet 헤더 및 그 밖의 IP 헤더 필드는 소켓에 전달되지 않아 PCAP용 IPv4·UDP 헤더를 재구성합니다.
- 센서 타임스탬프는 UDP 본문에 원본 그대로 남습니다. 재생 프레임 간격은 정상 센서 시간을 우선 사용하며, 시간이 없거나 재설정되면 수신 시각으로 계산합니다. 앱은 선택한 센서와 같은 IP의 보조 UDP 패킷을 함께 저장합니다. 이 경로의 IMU 패킷은 저장할 수 있으며 화면 자세 보정은 ROS 2 토픽 연결에서 지원합니다.
- 녹화를 옮길 때 PCAP과 함께 `lidar.pcap.source` 및 보정 파일(`lidar.pcap.calibration`, 있는 경우)을 가져갑니다. `.source`는 여러 스트림이 한 PCAP에 섞여 있어도 라이브에서 보던 스트림을 재생하는 데 쓰입니다. 포인트 없이 보조 패킷만 저장한 경우에는 앱에 해당 상태가 표시됩니다. 외부 캡처에는 같은 이름의 `.json`, `.dat` 또는 `.csv` 보정 파일을 둘 수 있습니다. PCAP은 Wireshark에서도 열 수 있습니다.

### ROS 2 토픽 연결

기존 센서 드라이버로 받으려면 **Live → ROS 2 topics → Connect**를 선택합니다. 기본 토픽은 XT32 `/b2/points`, IMU `/vn100/imu/data_ned`입니다.

```bash
source /opt/ros/jazzy/setup.bash
./build/lidar_studio --ros-live --topic /b2/points \
  --imu-topic /vn100/imu/data_ned --sensor-height 0.57 --imu-level --2d
```

- **Freeze / Space**로 화면을 고정한 채 센서 구독을 유지합니다. 고정한 점군을 회전·확대하고 ROI를 수정할 수 있습니다.
- **Resume / Space**를 누르면 수신한 최신 프레임으로 돌아갑니다. 이전 구간을 재생하려면 녹화한 bag을 엽니다.
- **Record / Stop recording**으로 원본 LiDAR·IMU·`/tf`·`/tf_static`을 MCAP으로 저장합니다. 저장을 마치면 `metadata.yaml`이 생성됩니다.
- 저장 상위 폴더는 **Live**에서 설정합니다. 기본 저장 위치는 `~/Documents/LiDARViewer/recordings`이며, `--record-folder /path/to/bags`로도 지정할 수 있습니다. 각 녹화는 한국 시간의 `sensors_YYYYMMDD_HHMMSS_microseconds` 폴더에 저장됩니다.
- **Live → Disconnect**는 수신을 종료하고 진행 중인 녹화를 마무리합니다. 연결을 끊은 뒤 **Open → Recordings**에서 등록한 녹화 파일을 열 수 있습니다.
- 센서 QoS는 Best Effort/Volatile이며, 라이다 대기열은 두 프레임입니다. 표시가 늦어지면 과거 화면을 누적하지 않습니다. 녹화 큐는 별도 스레드에서 최대 256 MiB까지 보관하며, 디스크가 따라가지 못해 누락되면 횟수와 오류를 표시합니다. 센서·네트워크 단계의 무손실을 보장하는 기능은 아닙니다.
- 실시간 IMU도 수신 시각 차이 50ms 이내에서 중력을 대응합니다. 정지한 프레임에는 해당 프레임의 IMU 대응 결과가 고정됩니다. 실제 장착 회전과 센서 시간 동기화는 별도로 맞춰야 합니다.
- 같은 ROS domain/RMW 환경에서 실행해야 합니다. 예: 센서 실행 터미널과 뷰어 터미널의 `ROS_DOMAIN_ID`, 네트워크 검색 설정을 동일하게 사용합니다.

## 플랫폼별 빌드·배포

| 배포 | 지원 기능 | 실행 환경 |
| --- | --- | --- |
| `Ubuntu22.04-x86_64-standalone.deb` | 직접 Ethernet, PCAP, BIN·NPY·PCD | Ubuntu 22.04 |
| `Ubuntu24.04-x86_64-standalone.deb` | 직접 Ethernet, PCAP, BIN·NPY·PCD | Ubuntu 24.04 |
| `Ubuntu24.04-x86_64-jazzy.deb` | 직접 연결 및 ROS bag·실시간 ROS 토픽·MCAP 녹화 | Ubuntu 24.04, ROS 2 Jazzy APT 저장소 |
| Windows x64 `-Setup.exe` · 포터블 `.zip` | 직접 Ethernet, PCAP, BIN·NPY·PCD | Windows x64 |
| macOS ARM64 `.dmg` | 직접 Ethernet, PCAP, BIN·NPY·PCD | Apple Silicon, macOS 15 이상 (Intel Mac 미지원) |

배포 파일은 CPU 빌드입니다. CUDA는 소스에서 선택적으로 켭니다. Windows/macOS 배포에는 ROS 2가 포함되지 않아 ROS bag·실시간 ROS 연결은 비활성화됩니다. macOS 번들은 ad-hoc 서명이며 Apple Developer ID 서명·공증은 포함하지 않습니다.

- Ubuntu 버전에 맞는 `-standalone.deb`를 다운로드합니다. Ubuntu 22.04에서는 다운로드 폴더에서 `sudo apt install ./lidar_studio-*-Ubuntu22.04-x86_64-standalone.deb`를 실행하면 의존성도 함께 설치됩니다. Ubuntu 24.04에서 ROS가 필요하다면 Jazzy 저장소를 설정하고 `-jazzy.deb`를 설치합니다. 앱 메뉴의 **LiDAR Studio** 또는 `lidar_studio`로 실행합니다. v0.2.88의 `Linux-x86_64` 파일은 Ubuntu 24.04용입니다.
- 저장소·실행 파일·배포 파일 이름은 `lidar_studio`입니다. Ubuntu 패키지 ID는 Debian 명명 규칙에 맞춘 `lidar-studio`이며, 이전 `lidar-viewer` 실행 명령도 지원합니다. 설정·모델 저장 위치와 desktop ID는 기존 값을 유지해 ROI와 설치한 모델, 독 아이콘 연결을 이어 씁니다.
- Windows에서는 `Windows-AMD64-Setup.exe`를 열어 설치 경로를 선택하고, 설치가 끝나면 시작 메뉴의 **LiDAR Studio**를 실행합니다. Windows 설정의 **설치된 앱**에서 제거할 수 있습니다. 포터블 버전은 ZIP을 풀어 `lidar_studio.exe`를 실행합니다.
- macOS에서는 DMG를 열고 `LiDAR Studio.app`을 Applications에 복사합니다.
- 패키지 빌드는 `-DLIDAR_VIEWER_USER_SETTINGS=ON`을 사용해 사용자 설정을 Windows `%APPDATA%/LiDARViewer`, macOS `~/Library/Application Support/LiDARViewer`, Ubuntu `~/.config/lidar_viewer`에 저장합니다. 기본 설정은 배포 리소스에서 읽고 사용자 설정으로 덮어씁니다. 업데이트해도 사용자 ROI를 패키지 설정으로 덮어쓰지 않습니다. `XDG_CONFIG_HOME`도 지원합니다.
- 소스 빌드는 기존처럼 프로젝트 `config/profiles`에 저장합니다. 사용자 경로를 쓰려면 위 CMake 옵션을 켭니다.

Windows 소스 빌드는 저장소의 `vcpkg.json`과 `cmake/triplets/x64-windows-release.cmake`를 사용합니다. macOS 의존성은 `brew install pcl glfw glew nanoflann ninja openssl@3 libarchive hdf5 c-blosc`로 설치하고, CMake 검색 경로에 `$(brew --prefix libarchive)`와 `$(brew --prefix hdf5)`를 추가합니다. 두 플랫폼 모두 기본 CI 설정은 `-DLIDAR_VIEWER_ENABLE_CUDA=OFF -DLIDAR_VIEWER_ENABLE_ROSBAG=OFF`입니다.

<a id="macos-first-launch"></a>
### macOS 첫 실행

현재 macOS 배포는 **Apple Silicon / macOS 15 이상**을 지원합니다. 앱뿐 아니라 포함한 라이브러리에도 같은 최소 OS 조건이 적용됩니다. Intel 또는 이전 macOS에서는 ARM64 배포본을 사용할 수 없습니다.

앱은 임시(ad-hoc) 서명이며 Apple 공증이 없습니다. 빌드·실행 검사를 통과해도 다운로드한 앱의 Gatekeeper 허용을 의미하지 않습니다. [Apple의 공증 안내](https://developer.apple.com/documentation/security/notarizing-macos-software-before-distribution)를 참고하세요.

GitHub 공식 릴리스에서 받은 앱을 Applications에 복사합니다. ‘개발자를 확인할 수 없음’이면 **시스템 설정 → 개인정보 보호 및 보안 → 확인 없이 열기**를 사용할 수 있습니다. ‘손상되었기 때문에 열 수 없음’이면 먼저 릴리스의 `SHA256SUMS`로 다운로드를 확인하고 다음을 실행합니다. 서명 검사가 실패하면 뒤의 명령은 실행되지 않습니다. 검사 실패 메시지를 확인하고 다시 다운로드하세요.

**v0.2.55 DMG 주의:** 해당 버전은 문서 파일이 앱 서명 후 추가되는 패키징 오류가 있었습니다. 최신 릴리스로 다시 받으세요. 서명 검증이 실패한 앱에는 차단 예외를 적용하지 마세요. 이후 빌드는 모든 리소스를 설치한 후 서명하고, DMG에서 복사한 앱과 ZIP에서 추출한 앱의 서명을 각각 검증합니다.

```bash
codesign --verify --deep --strict "/Applications/LiDAR Studio.app" &&
xattr -dr com.apple.quarantine "/Applications/LiDAR Studio.app" &&
open "/Applications/LiDAR Studio.app"
```

이 명령은 해당 앱에만 예외를 적용합니다. 시스템 전체의 Gatekeeper 설정은 변경하지 않습니다. 이후에도 종료되면 터미널에서 `"/Applications/LiDAR Studio.app/Contents/MacOS/lidar_studio"`를 실행해 오류를 확인합니다.

CI에서는 DMG에서 앱을 복사한 후 서명 무결성, 라이브러리 포함, CLI 실행, 점군 파일 읽기를 검사합니다. 별도의 GLFW 3.3·4.1 검사까지 모두 동일한 NSGL pixel-format 오류를 내는 호스트에서는 GUI를 **미검증**으로 표시합니다. 그래픽 지원이 있는 Mac에서는 GUI 검사도 통과해야 하며, `python3 tests/macos_package_smoke.py --packages build/packages --require-gui`로 GUI 검증을 강제할 수 있습니다. Apple 공증 여부도 별도로 표시합니다. 일반 다운로드에서 경고 없는 실행을 제공하려면 Developer ID 인증서로 서명하고 Apple 공증을 완료해야 합니다.

GitHub Actions의 **Build and release**는 PR·main push·수동 실행에서 세 플랫폼을 빌드하고 CTest와 Ubuntu 실시간 GUI 검사와 ROI 생성·편집·복구 검사를 실행한 뒤 패키지를 아티팩트로 올립니다. **main 빌드가 세 플랫폼에서 모두 통과하면 버전을 자동 생성하고 GitHub Release에 패키지와 SHA256SUMS를 게시합니다.** CMake의 major/minor와 워크플로 실행 번호로 버전을 만들며, `vMAJOR.MINOR.PATCH` 태그 빌드는 지정한 버전을 유지합니다. 모든 파일의 업로드·검증이 끝나기 전에는 초안 상태를 유지하고, 완료한 릴리스를 Latest로 표시합니다. 이미 게시된 같은 버전은 재실행해도 덮어쓰지 않습니다. 릴리스용 비밀 토큰은 추가로 필요하지 않고, 해당 작업의 `GITHUB_TOKEN`에만 `contents: write` 권한을 부여합니다.

## 수집한 ROS 2 bag 열기

실행 중에는 하단 **Open → Open file** 또는 **Ctrl+O**로 시스템 파일 선택 창을 열 수 있습니다. 선택하면 해당 bag을 열고 첫 프레임에서 정지합니다. 취소하거나 열기에 실패하면 현재 점군을 유지하며, 재생 중이었다면 재생도 복원합니다. 로딩 카드에는 파일명·색인한 LiDAR 프레임/전체 수·IMU 표본 수·남은 시간(ETA)·선택 메시지의 스캔 진행률을 표시합니다. 전체 수를 아직 모르는 단계는 활동 표시줄로 구분합니다. **Cancel opening / Esc**로 취소할 수 있으며, 명령행에서 bag을 열어도 창이 먼저 표시됩니다. 단일 bag을 고르는 동작은 상위 폴더 전체를 등록하지 않습니다.

bag에 LiDAR 토픽이 여러 개 있으면 **Bag LiDAR topics**에서 재생할 토픽과 기준 라이다를 고릅니다. 기준 라이다의 시간축에 최대 50 ms 차이로 다른 스캔을 짝짓고, 기록된 `/tf_static`과 `/tf`로 기준 좌표계에 변환해 표시합니다. 상태 표시줄에서는 토픽별 TF 누락, 시간 불일치, 스캔 읽기 오류를 확인할 수 있습니다. 열린 bag의 선택은 **Open → LiDAR topics**에서 바꿀 수 있습니다.

터미널에서 한 토픽을 바로 열려면 `--topic /your/points`를 사용하세요.

여러 bag이 담긴 상위 폴더를 캔버스에 놓으면 기록을 찾아 목록에 추가하고 첫 bag을 엽니다. 하단 **Open → Recordings**에서 다른 bag으로 전환할 수 있습니다.

```bash
git clone --recursive https://github.com/YooJuno/lidar_studio.git
cd lidar_studio
source /opt/ros/jazzy/setup.bash
./build/lidar_studio \
  ~/shalom_ws/data/bags/sensors_20261023_120204_157971 \
  --topic /b2/points --sensor-height 0.57 --play
```

### 폴더를 등록해서 선택하기

1. 하단 **Open → Add folder to library**를 누릅니다.
2. `~/shalom_ws/data/bags` 같은 경로를 입력하거나 폴더를 찾은 뒤 **Add to library**를 누릅니다.
3. 등록이 끝나면 **Recordings**가 열립니다. 날짜를 선택하거나 이름을 검색해 원하는 녹화를 고릅니다.

각 행 오른쪽 휴지통은 **목록에서만 제거**합니다. 원본 파일과 현재 재생은 유지되며, 제외 상태는 재실행·폴더 재검색 후에도 유지됩니다. **Restore removed**로 복원하거나 **Open → Open file**로 해당 기록을 다시 열 수 있습니다. 실제 경로가 없는 항목은 `[Unavailable]`로 구분합니다. `Unknown date`는 파일명에서 날짜를 인식하지 못했다는 뜻입니다.

폴더는 하위 폴더까지 검색하며, 같은 bag의 분할 파일이나 중복 등록은 하나로 표시합니다. 날짜는 수집 파일명 기준이며, 날짜를 알 수 없는 이름은 `Unknown date`로 표시합니다. 등록할 때 현재 데이터는 유지하고, 다른 bag을 선택하면 해당 bag만 색인한 뒤 첫 프레임에서 정지합니다. 열기에 실패하면 이전 데이터를 유지합니다.

등록 경로는 `~/.config/lidar_viewer/data_folders.cfg`에 저장합니다. `XDG_CONFIG_HOME`을 지정하면 해당 경로 아래에 저장합니다. 다음 실행 때 목록을 복원하지만 bag은 자동으로 열지 않습니다. **Open → Open file**을 누르면 등록 폴더에서 탐색을 시작합니다. 새로운 bag을 같은 폴더에 넣었다면 폴더를 다시 추가하거나 앱을 재실행하면 목록을 갱신합니다. `--inspect`만 지정한 창 없는 실행은 등록 폴더의 최신 bag을 확인합니다.

폴더를 명령행에서 일회성으로 열 수도 있습니다.

```bash
./build/lidar_studio ~/shalom_ws/data/bags --sensor-height 0.57
```

- bag 폴더, `metadata.yaml`, 개별 `.mcap`·`.db3` 파일을 직접 읽습니다. 원본을 변경하거나 `.bin`으로 변환하지 않습니다.
- 처음에는 선택한 토픽의 프레임 시각을 색인하고, 화면에 필요한 프레임만 읽습니다. 큰 bag은 최초 색인에 시간이 걸립니다.
- `--play` 없이 실행하면 첫 프레임에서 일시정지합니다. `Space`로 재생/정지, 타임라인으로 이동합니다. 재생 FPS는 기록 시각 간격의 중앙값으로 초기화하며, 기록 중 긴 공백을 실시간 그대로 재현하는 플레이어는 아닙니다.
- `--sensor-height 0.57`은 **Align → Z offset**과 같은 점군 Z 이동입니다. 표시와 분석 입력을 +0.57 m 옮깁니다. 생략하면 `rosbag` 프로파일의 보정값을 사용합니다(초기값 0). bag에는 BIN의 자동 지면 높이 이동을 적용하지 않습니다.
- `rosbag` 프로파일은 기존 Gangnam/KITTI의 회전·높이 설정을 사용하지 않습니다. 처음에는 노면 제거·클러스터링이 꺼져 있으므로 원시 점군을 본 뒤 `Ground` 탭에서 켜서 비교할 수 있습니다.
- PointCloud2의 필드 offset·26바이트 stride·행 padding·endian을 읽어 XYZI를 추출합니다. 반사 강도는 읽기 단계에서 기존 방식대로 프레임별 정규화하며, 색상 표현은 기존 뷰어 설정을 따릅니다. IMU/odom 기반 deskew·SLAM은 수행하지 않습니다.
- ROS 노드나 DDS 통신 없이 오프라인으로 읽으므로 `ros2 bag play`, 센서 드라이버, RViz는 필요 없습니다.

창 없이 입력을 확인하려면 같은 명령에서 `--play` 대신 `--inspect`를 사용합니다.

### IMU 자동 수평 보정

`Align`은 자동 보정이 요청됐을 때 **APPLYING IMU**, **AUTO / IMU ACTIVE**, **MANUAL FALLBACK**을 표시합니다. IMU가 없거나 장착 회전·시각 대응을 사용할 수 없으면 수동 pitch/roll을 입력할 수 있습니다. 보정이 적용되면 입력 칸에 현재 점군에 적용된 IMU pitch/roll이 표시됩니다. 자동 보정을 끄면 저장된 수동 각도로 돌아갑니다.

**Reset rotation**은 IMU 자동 보정을 끄고 표시 yaw/pitch/roll을 0도로 돌립니다. **Reset all**은 Z offset까지 0으로 돌립니다.

**Sensor mounting (advanced)**는 IMU 센서축을 LiDAR 센서축으로 바꾸는 설정입니다. 화면의 작은 기울기를 조정하는 값과 구분하세요. 기본으로 켜진 **Automatic sensor axes**는 똑바로 장착한 `vn100_link_ned → pandar_xt32 / pandar_xt32_forward` 조합에서 빠진 NED/FRD→FLU 축 변환을 보완합니다. 작은 장착 각도와 축 변환을 함께 처리하고, 이미 변환된 데이터·기존 roll 180° 설정에 변환을 중복 적용하지 않습니다. 저장된 장착 각도는 덮어쓰지 않습니다. 의도적으로 뒤집어 장착한 장비에서는 이 옵션을 끄고 정확한 외부 보정값을 사용하세요. 정적 TF가 있으면 이를 우선하고 프로파일 장착 입력은 잠급니다. 옵션 변경은 실행 중 즉시 반영하며 **Save profile**로 저장합니다.

왼쪽 **Align → IMU auto level**을 켜면 중력의 반대 방향인 위쪽이 표시 좌표계의 +Z와 일치하도록 roll/pitch를 보정합니다. 보정한 점군을 지면 분할에도 사용합니다. yaw와 Z offset은 수동으로 설정합니다. 주행면 자체에 경사가 있으면 보정 후에도 경사가 보입니다.

```bash
./build/lidar_studio ~/shalom_ws/data/bags --topic /b2/points \
  --sensor-height 0.57 --imu-level --2d
```

- IMU 자세 quaternion이 유효하면 사용하고, 자세 정보가 없으면 가속도·자이로로 중력 방향을 추정합니다. 가속도 벡터를 평활해 진동의 영향을 줄이고, 자이로의 기울기 성분을 기준으로 가속도 신뢰도를 판단합니다. 방향만 바뀌는 yaw 회전에서도 보정을 유지합니다. 가속도를 잠깐 믿기 어려울 때는 정상 자이로로 기울기를 이어서 추정합니다. 장시간 단절된 추정값은 사용하지 않습니다.
- ROS bag의 점군과 IMU는 같은 시간 기준을 쓰는 유효한 헤더 시각이 있으면 **센서 획득 시각**으로 대응합니다. 헤더가 없거나 시계가 서로 다르면 **bag 수신 시각**을 사용합니다. 가장 가까운 유효 표본은 50ms 이내여야 합니다. Align에서 사용한 시각 기준과 표본 차이를 확인할 수 있습니다.
- IMU→LiDAR 회전은 기록된 `/tf_static` 경로를 우선 사용합니다. 경로가 없으면 명시한 프로파일의 센서 프레임 조합과 장착 회전을 사용합니다. 그 외에는 `Sensor mounting (advanced)`에서 장착 회전을 설정·확인해야 합니다.
- 기본 rosbag 프로파일의 `vn100_link_ned → pandar_xt32` 장착값은 roll 180°, pitch 0°, yaw −90°입니다. VN100의 FRD 축을 XT32의 네이티브 축으로 바꾸는 값입니다. 이전 기본 yaw 0°를 저장한 프로파일에서 같은 장착을 사용한다면 **Sensor mounting (advanced)**에서 yaw를 −90°로 조정하세요.
- 현재 VN100 원본 토픽의 quaternion은 단위값으로 고정돼 있어 자세 추정으로 사용하지 않습니다. `/vn100/imu/data_ned`가 있으면 이를 우선 선택해 가속도·자이로를 사용합니다. 다른 IMU 토픽은 `--imu-topic /your/imu`로 선택할 수 있습니다.
- IMU·장착 회전·시각 대응이 불충분하면 이유를 표시하고 기존 수동 보정을 유지합니다. 자동 보정 토글과 장착 회전은 `Save profile`로 저장합니다.

### 지면만 표시하기

**Ground → Expected ground Z**는 Align 적용 후 좌표계에서 예상하는 바닥 높이입니다. 바닥이 격자에 있으면 0 m를 사용합니다. 좌표 원점만 옮길 때는 **Align → Z offset**과 **Expected ground Z**를 같은 양만큼 옮깁니다. pitch나 roll을 바꾸면 점군의 방향이 바뀌므로 지면 분류도 달라질 수 있습니다.

**Ground → Show → Ground only**를 선택하면 지면으로 분류된 포인트만 표시합니다. ROI 안에서 판정을 건너뛴 점에는 지면 색을 붙이지 않습니다. **All points / Obstacles only**로 전체·지면 외 점을 표시할 수도 있습니다. 제한된 표시 모드를 선택하면 지면분리를 자동으로 켜고, 분류를 끄면 전체 표시로 복귀합니다. **Save profile**로 선택을 저장합니다.

분류 결과의 GPU 그리기 범위만 바꾸므로 표시 전환 때문에 지면분리·클러스터링을 다시 실행하거나 재생을 정지하지 않습니다. Ground only에서는 장애물 박스도 숨깁니다. 원본 데이터와 분석 결과는 유지합니다.

### LiDAR와 IMU 궤적 비교

**Open → Examples**에서 **MID-360 | Dormitory elevator**를 연 뒤 **Map recording**으로 이동. 이전에 받은 녹화에는 **Prepare LIO input**으로 포인트별 시각을 추가. 이 과정에서 원본 bag을 다시 받음.

- **Compare across full recording → Run mapping**으로 같은 녹화에 KISS-ICP와 지원되는 LIO를 실행. ICP, GICP, NDT, KISS-ICP는 LiDAR 정합. RKO-LIO와 ESKF-LIO는 LiDAR + IMU 사용. Elevator-LIO는 ESKF-LIO에 엘리베이터 상태 추정 적용. 각 결과로 3D 지도와 2D 점유 지도 생성.
- **Elevation**에서 공통 시작 스캔 기준 높이 변화와 최고·최저 높이 확인. 실내 녹화에서 비현실적인 속도가 추정되면 해당 방법의 궤적과 지도는 직전 포즈까지 사용.
- **RKO-LIO**는 AIST MID-360 도로 주행과 Elevator-LIO MID-360 공개 예제 5종 지원. **ESKF-LIO / Elevator-LIO**는 Elevator-LIO 예제 5종 지원. 이 예제들은 ROS 설치 없이 앱에서 준비하고 실행할 수 있음.
- **KISS-ICP**는 IMU 없이 BIN·NPY·PCD·PCAP 등 앱에서 열 수 있는 스캔 시퀀스에 사용 가능. 준비된 MID-360 예제에서는 포인트별 시각으로 스캔 왜곡을 보정.
- 소스 빌드에서 KISS-ICP와 RKO-LIO를 포함하려면 CMake 3.22 이상, C++20 지원 컴파일러, oneTBB와 함께 `-DLIDAR_STUDIO_ENABLE_EXTENDED_ODOMETRY=ON` 사용.

### 포인트별 시각, 스캔 라인, 휠 오도메트리

| Mapping 방식 | 추가 입력 |
| --- | --- |
| **LOAM features** | 포인트별 `ring` 또는 `scan_id`가 있는 회전형 LiDAR 녹화. Ouster PCAP나 해당 필드를 담은 PCD 사용 가능 |
| **Continuous-time ICP** | 기록된 포인트별 시각. 앱의 MID-360 시각 파일, Ouster PCAP 컬럼 시각, `timestamp_ns`가 포함된 PCD 사용 가능 |
| **Kinematic-ICP** | 휠 오도메트리 CSV와 LiDAR의 로봇 베이스 기준 장착 위치·방향 |

**Continuous-time ICP**는 스캔 시작·끝의 자세를 함께 맞추는 LiDAR Studio 구현. **LOAM features**는 스캔 라인에서 모서리와 평면 특징을 추출해 정합. **Kinematic-ICP**는 평면을 주행하는 바퀴 로봇의 이동 제약과 휠 오도메트리를 사용.

**Kinematic-ICP → Open wheel poses CSV**에서 CSV를 연 다음 **LiDAR to robot calibration**에 라이다 원점의 베이스 기준 XYZ와 roll/pitch/yaw 입력. CSV 헤더는 `timestamp_ns,x_m,y_m,yaw_deg` 또는 `scan,x_m,y_m,yaw_deg`. 시각은 LiDAR와 같은 시계의 나노초, 스캔 번호는 전체 녹화의 1번부터 시작. 시각 기반 입력은 두 휠 포즈 간격이 200 ms 이내일 때 보간. **LOAM features**를 소스 빌드에 포함하려면 Ceres 2.0 이상 필요.

## Controls

- **Scan Viewer**에서 점군을 재생하고 분석. 캔버스 아래 **Open**으로 파일·녹화·예제 열기, **Live**로 센서 연결.
- **Scan Viewer**에서 녹화를 열고 하단 **Map recording**을 누르면 현재 재생 중인 녹화나 시퀀스로 **Mapping**을 준비. **First scan / Last scan**으로 구간 지정. **Start at scan N**으로 뷰어에서 보고 있던 스캔을 시작점으로 사용.
- **Mapping**에서 스캔 정합, 3D 지도, 2D 점유 지도, 경로 여유 검사. 녹화를 바꾸면 **Input recording**에 새 입력을 표시하고 앞서 만든 지도는 **Result from an earlier recording**으로 표시.
- **Dataset → Samples**에서 점군 샘플과 라벨 검토. **Dataset → Training**에서 학습 환경과 작업 관리.
- 작업 공간을 이동해도 각 화면의 카메라, 재생 위치, 지도 결과 유지.
- 왼쪽 `View`: 색상·점 크기·격자·카메라 설정. UI 배율은 오른쪽 위 앱 설정에서 관리합니다.
- 왼쪽 `Ground`: 켜기·표시 대상·알고리즘 선택. 세부 파라미터는 **Algorithm settings**를 펼쳐 조절합니다.
- 왼쪽 `Objects`: 학습 모델 검출 방식·검출 대상 또는 기하학 클러스터링
- 왼쪽 `Align`: 표시용 yaw/pitch/roll/Z. 원본 데이터는 바꾸지 않습니다.
- 왼쪽 `ROI`: 표시 범위를 정하는 **Display ROI**와 지면 판정을 건너뛰는 **Ground exclusion**을 각각 편집
- 탭은 설정을 스크롤해도 상단에 고정되며 탭마다 스크롤 위치를 유지합니다. Controls 오른쪽 경계를 드래그해 폭을 조절하고 더블클릭으로 기본 폭을 복원합니다. 폭은 오른쪽 위 앱 설정에서도 바꿀 수 있으며 데이터 프로파일과 별도로 저장합니다.
- 녹화는 하단 **Open → Recordings**에서 선택합니다. 같은 바에서 재생·정지, 프레임 이동, 반복, 재생 속도를 제어합니다. 타임라인을 놓으면 선택한 위치를 표시하고, 읽기나 분석이 끝날 때까지 **Seeking**을 표시합니다. 기다리는 중 Pause를 눌러도 선택한 위치에서 멈춥니다.
- `Space`: 재생/정지. `Space`·`N/P`·좌우 방향키는 왼쪽·하단 패널을 클릭한 뒤에도 작동합니다. 숫자·텍스트 편집과 팝업에서는 해당 UI 입력이 우선합니다.
- `Save profile`: 현재 프로파일에 명시적으로 저장합니다. 저장 실패는 오류로 표시하고 기존 파일을 보존합니다.
- 하단 **Ground avg / Objects avg**는 각각 최근 30회 완료 작업의 평균을 초 단위로 표시합니다. 지면 시간은 지면 알고리즘만, 객체 시간은 데이터 패킹·프로세스 통신·모델 처리를 포함합니다. 파일 읽기·모델 로딩·대기 시간은 제외하며, 기하학 방식은 **Clusters avg**로 구분합니다. 정지·화면 갱신·점수 필터는 평균 표본을 늘리지 않습니다. 숫자는 1초 간격으로 갱신하며, 지면 시간 위에 마우스를 올리면 마지막 작업과 전체 처리 시간을 확인할 수 있습니다.
- 타임라인의 프레임 번호와 경과 시간은 선택한 녹화 기준입니다. BIN 폴더의 연속 파일은 하나의 시퀀스로 묶습니다. 여러 시퀀스가 있는 폴더에서 **Loop**와 프레임 이동은 선택한 시퀀스 안에서 동작합니다. BIN 시간은 입력 스캔 주기로 추정합니다. 상태줄의 **UI fps**는 재생 스캔 주기와 구분합니다.

- `Left drag`: 3D orbit / 2D pan
- `Right drag`: 3D pan / 2D rotation
- `Q` / `E`: 2D 회전. `View`의 회전 슬라이더·초기화 버튼도 지원합니다. 2D/3D 시점은 각각 저장합니다. 2D에서는 커서 위치를 중심으로 화면 높이 20cm까지 확대할 수 있습니다.
- `Wheel`: zoom

대기 중에는 불필요한 화면 재그리기에 대기 시간을 두고 입력 이벤트가 오면 즉시 깨어납니다. ROS 수신·원본 녹화는 별도 스레드에서 계속 동작합니다. 객체 Runtime 수치도 1초 간격으로 유지해 매 프레임 `Processing` 문구와 결과가 번갈아 표시되지 않습니다.
- `N` or `Right`: next frame
- `P` or `Left`: previous frame
- `F`: fit view
- `C`: intensity / height / uniform color cycle
- `[` `]`: point size
- 숫자 직접 입력: 슬라이더를 `Ctrl+click`한 뒤 입력·`Enter`
- `Esc`: quit
- `Ctrl+O`: 시스템 파일 탐색 창에서 bag 열기

## 3D ROI

ROI 탭 상단에서 용도를 선택합니다. 두 기능은 별도의 박스 목록을 사용하며 동시에 사용할 수 있습니다.

| 용도 | 동작 | 반영 방법 |
| --- | --- | --- |
| **Display ROI** | 활성 표시 박스의 합집합에서 활성 숨김 박스 안의 점을 뺍니다. 표시 박스가 모두 비활성이거나 없으면 전체 점군에서 숨김 영역을 뺍니다. | **Filter points**를 켜면 즉시 반영합니다. 끄면 전체 점군을 다시 표시합니다. |
| **Ground exclusion** | 박스 안의 점은 지면 검출 입력에서 빼고, 화면에는 그대로 남깁니다. | 편집 후 **Apply**로 현재 프레임에 반영합니다. |

표시용 박스를 우클릭해 **Hide points inside** 또는 **Show points inside**를 선택합니다. 숨김 박스에는 목록에서 **[Hide]**가 표시됩니다. 이 설정은 화면의 포인트만 거르므로 지면분리나 객체 검출을 다시 실행하지 않습니다. 필터링한 화면에도 **Ground only / Obstacles only**를 사용할 수 있습니다. 표시할 점이 없는 경우 **Show full cloud**로 표시 필터를 해제할 수 있습니다.

1. 용도를 선택하고 **+ Add region / R**을 누른 뒤 2D 화면에서 사각형을 드래그합니다. 기존 영역을 선택했다면 그 높이 범위를 이어받습니다. 표시용 ROI를 그리면 표시 제한도 자동으로 켜집니다.
2. 목록이나 화면에서 박스를 선택하고 내부를 끌어 이동하거나 모서리·변 핸들로 크기를 바꿉니다. 원형 핸들은 yaw를 회전하며 Shift로 15도 단위로 맞춥니다. 이름을 우클릭한 뒤 **Details…**를 열어 이름·중심·크기·yaw와 LiDAR 기준 높이 **Bottom / Top**을 수정하거나 꼭짓점을 복사합니다.
3. 지면 제외용 박스를 편집했다면 **Apply**를 누릅니다. 적용 전에는 이전에 적용한 영역을 계속 사용합니다. 박스를 전부 체크 해제하고 Apply하면 전체 점군이 지면 검출 입력으로 돌아갑니다.
4. 두 목록을 다음 실행에도 유지하려면 **Save profile / Ctrl+S**로 저장합니다. 지면 제외에 미적용 변경이 있으면 먼저 Apply합니다.

영역 목록은 박스 개수에 맞게 늘어나고 선택 항목을 자동으로 스크롤해 보여 줍니다. 선택한 용도에서 체크한 박스만 윤곽과 편집 핸들을 표시합니다. 기본 윤곽 색상은 표시 박스가 청록색, 숨김 및 지면 제외 박스가 주황색입니다. 두 용도는 동시에 적용할 수 있습니다.

박스는 IMU·수동 회전·Z 보정 전의 센서 좌표에 저장되며 점군과 같은 표시 변환을 사용합니다. 각 목록의 복제·삭제·되돌리기/다시 실행은 독립적이고, 우클릭 메뉴 또는 **Ctrl+D / Delete / Ctrl+Z / Ctrl+Y**로 조작합니다. 목록 더블클릭으로 해당 위치를 볼 수 있습니다. 용도마다 최대 128개입니다. 기존 `roi_*` 설정은 좌표·크기·체크 상태를 보존해 지면 제외용으로 불러오며, 표시용 박스는 별도의 `display_roi_*` 항목에 저장합니다.

Apply와 표시 제한 전환은 앱 재시작·bag 재로딩 없이 반영하며 재생·정지 상태를 유지합니다. 실제 박스 드래그 중에만 화면을 고정하고 놓거나 취소하면 이전 상태로 복귀합니다. 원본 ROS 구독·녹화는 계속됩니다. 파일 읽기·분석은 각각 재사용하는 작업 스레드에서 실행하고, 읽기 캐시는 최대 3프레임·64 MiB로 제한합니다. 단일 프레임이 64 MiB보다 크면 그 프레임 하나만 유지합니다.


ROI 이름 우클릭 → **Details… → Color**에서 청록·주황·초록·파랑·보라·분홍·노랑·빨강 중 하나를 선택합니다. 목록의 색 점과 윤곽·편집 핸들에 즉시 반영됩니다. 색은 프로필·복제·Undo/Redo와 내보내기 metadata에 보존하며, 기존 설정 파일의 박스 좌표 형식은 유지합니다.

### 학습·라벨링용 ROI 점군 내보내기

내보내기가 끝나면 **Review in Samples**로 저장한 폴더 열기. 내보내기 창과 **Ctrl+E**로 빠르게 저장한 뒤의 ROI 패널에서 사용 가능.

ROI 목록의 **이름 우클릭 → Rename… → 이름 입력 → Enter/Save**로 표시용·지면 제외용 박스의 이름을 바꿉니다. Cancel/Esc로 취소하며 이름 변경도 Undo/Redo와 프로필 저장을 지원합니다.

내보내기 창의 **Class label**은 공통 클래스 이름입니다. 비워 두면 **Use ROI names when class is empty** 설정에 따라 각 ROI 이름을 라벨 후보로 사용합니다. 공통 클래스를 입력하면 그 값을 우선하되 원래 ROI 이름도 함께 저장합니다. 예를 들어 ROI 이름 `front-left`, `front-right`와 공통 클래스 `train_front`를 함께 보존할 수 있습니다. 서로 다른 ROI 이름으로 만든 혼합 점군에는 단일 category를 붙이지 않습니다.

이 이름들은 JSON의 `labeling.regions`에 `roi_name`, `class_name`, 출처와 함께 **draft 라벨 후보**로 저장합니다. 하나의 클래스일 때는 `category`에도 기록합니다. NPY/PCD의 XYZI 형식과 파일 이름은 바꾸지 않으며, 포인트별 정답·객체 박스 라벨을 자동으로 만들지 않습니다. 실제 학습에는 해당 모델이 요구하는 라벨이 추가로 필요합니다.

**ROI → Display ROI → Export points…**에서 현재 프레임 또는 프레임 구간과 추출 간격을 정하고, **Browse…**로 저장할 상위 폴더를 선택한 뒤 **Export dataset**을 누릅니다. 표시·숨김 모드에 관계없이 활성화한 Display ROI 안의 점을 합집합으로 추출합니다. 실시간 입력에서는 버튼을 누른 시점에 표시 중인 프레임을 저장합니다.

**빠른 저장:** Export points 아래 **Export folder**에 경로를 입력하거나 폴더 아이콘으로 선택합니다. 경로는 프로그램을 다시 열어도 유지됩니다. **Ctrl+E**는 대화상자 없이 현재 프레임의 활성 표시 ROI를 저장합니다. 저장 좌표계·클래스 설정은 내보내기 창의 값을 사용하며, 프레임 구간 설정과 관계없이 한 프레임을 저장합니다.

내보내기는 별도 작업 스레드와 전용 bag 리더를 재사용하며 재생·센서 수신·원본 녹화를 유지합니다. 진행률에서 취소하거나 Hide로 창을 닫아 둘 수 있고 ROI 탭의 Export progress…로 다시 확인합니다. 폴더와 파일은 `20261028_134010_f14797_roi1-2`처럼 기록 시각·화면의 프레임 번호·ROI로 짧게 이름을 정합니다. 구간 폴더에는 처음·마지막 프레임과 추출 개수가 들어갑니다. 기본 이름 ROI 1·ROI 2는 `roi1-2`로 합치고, 박스가 더 많으면 `+Nmore`를 붙입니다. 전체 원본명·박스 좌표·좌표계는 JSON에 보존합니다. 동일한 이름은 `_2`, `_3` 폴더로 구분하여 덮어쓰지 않습니다. 실시간 데이터는 토픽명과 원래 수신 sequence를 사용합니다. 취소·오류가 발생한 작업의 새 폴더는 정리합니다. 강제 종료나 전원 중단으로 남은 폴더는 최상위 metadata의 status가 `complete`인지 확인해야 합니다.

```text
20261028_134010_f14797_roi1-2/
├── metadata.json           # 데이터셋 목록·ROI·보정 설정·완료 상태
├── points/20261028_134010_f14797_roi1-2.npy     # float32, N×4: x y z intensity
├── pointcloud/20261028_134010_f14797_roi1-2.pcd # 같은 XYZI의 binary PCD
└── metadata/20261028_134010_f14797_roi1-2.json  # 원본 경로·프레임·시각·IMU·좌표 변환
```

- **Sensor coordinates (original)**: 원래 센서 XYZ와 intensity를 저장합니다. BIN·bag 표시용 intensity 정규화를 적용하지 않고 원본에서 다시 읽습니다.
- **Aligned coordinates (as in viewer)**: 표시 yaw/pitch/roll/Z와 해당 프레임의 IMU 보정을 적용한 XYZ를 저장합니다. intensity는 원래 값입니다. 파일마다 원본 센서 좌표에서 출력 좌표로 가는 4×4 행렬을 함께 저장합니다.
- 포인트 순서와 중복점은 원본 디코딩 순서대로 유지합니다. 미수신을 나타내는 XYZ=0과 유효하지 않은 XYZ는 제거하고, 비정상 intensity는 0으로 처리합니다. ROI 안에 점이 없는 프레임은 건너뛰고 원본 프레임 번호를 metadata에 기록합니다.
- 구간 입력의 First/Last는 1부터 시작하며 양 끝을 포함하고, metadata의 source.frame_index는 0부터 시작합니다. 시각은 정밀도 손실을 피하기 위해 나노초 정수의 문자열로 저장하며, BIN처럼 시각이 없는 입력은 null입니다. 원본 frame_id·bag 경로·토픽·프레임 번호와 IMU 적용 여부·유효 보정 각도·장착 설정을 보존합니다. 원본 센서 좌표의 ROI와 출력 좌표 행렬을 함께 사용하면 라벨 좌표를 일관되게 맞출 수 있습니다.
- 내보낸 데이터는 `annotation_status: unlabeled`입니다. 객체 검출 예측이나 지면 분류 결과를 정답으로 저장하지 않습니다. 사람·차량 학습에는 별도로 클래스·3D 박스를 라벨링하고, 지면 분할 학습에는 각 포인트의 지면/비지면 라벨을 붙여야 합니다.

NPY는 [NumPy 표준 형식](https://numpy.org/doc/2.0/reference/generated/numpy.lib.format.html), PCD는 [PCL v0.7 binary 형식](https://pointclouds.org/documentation/tutorials/pcd_file_format.html)을 사용합니다. 예를 들어 metadata.json의 samples에 있는 points 경로를 `np.load(path, allow_pickle=False)`로 읽을 수 있습니다. OpenPCDet 커스텀 학습에는 points 아래 NPY와 별도로 작성한 라벨을 연결하고, PCD 라벨링 도구에는 pointcloud 아래 파일을 가져갑니다. 선택한 학습 프레임워크의 클래스·박스 좌표 규칙에 맞춰 라벨을 변환해야 합니다.

## 2D 점유 지도와 바닥 기준

**Mapping → 2D occupancy**에서 **Ground reference**를 선택하고 **Build 2D map**을 누릅니다.

- **Starting floor**는 시작 위치의 센서 높이에서 장착 높이를 빼 고정 바닥을 설정합니다. **Minimum / Maximum**으로 바닥 위 장애물 높이 범위를 지정합니다.
- **Local ground**는 등록된 센서 위치 근처에서 실제로 관측한 바닥을 찾아 인접 구역에 연결합니다. 구역별 바닥에서 차체 하부 여유부터 차체 높이까지 장애물을 검사합니다. 바닥 근거가 부족한 곳은 회색으로 남고, 허용 경사나 단차를 넘는 곳은 점유로 표시됩니다.
- **Robot profile**의 차체 크기, 여유 높이, 허용 경사·단차는 **Route clearance**와 공유합니다. **Apply robot footprint**는 차체 대각선 길이의 절반을 여유 기준으로 사용해 장애물과 미관측 구역 주변의 통과 가능 영역을 보수적으로 줄입니다.

조건을 바꾸면 화면에 이전 결과와 적용된 바닥 기준이 표시됩니다. **Rebuild 2D map** 후 **Save PGM + YAML**로 흰색(자유)·검은색(점유)·회색(미관측) 지도를 저장합니다. **Local ground**는 단일 바닥층 기준이며 서로 다른 높이의 통행면이 겹치는 곳을 층별로 구분할 수 없습니다.

## 데이터셋 열람과 학습

상단 **Dataset → Samples**에서 **Open samples**를 눌러 점군 파일이나 폴더를 선택합니다. **Scan Viewer** 버튼으로 기존 재생 상태와 시점을 유지한 채 돌아갑니다. 같은 입력란에 **파일 또는 폴더 경로**를 넣고 Enter/Open을 누릅니다. 파일이면 한 샘플, 폴더이면 내부 샘플 목록을 표시합니다. ROI 내보내기 폴더·그 안의 points 폴더·일반 NPY/PCD/XYZI BIN 폴더·coord.npy 샘플 폴더를 지원합니다. **Samples** 화면에서 **Open samples** 또는 Ctrl+O로 경로를 다시 선택합니다. **Browse…**의 **Choose folder… / Choose file…**에서 탐색기로 폴더나 파일을 고릅니다. **Data**의 Previous/Next, 목록, **←/→**로 하나씩 확인합니다. 폴더의 파일·샘플 폴더는 숫자 순서로 정렬하며, 프레임을 넘겨도 시점과 줌을 유지합니다. **Fit [F]**를 눌렀을 때만 현재 샘플에 화면을 맞춥니다. 경로를 다시 입력해 열면 외부에서 수정한 라벨도 다시 읽습니다.

**샘플 정리:** 이전/다음 옆 휴지통 버튼 또는 **Delete**로 현재 샘플을 삭제합니다. 목록 항목을 우클릭해 해당 샘플만 삭제할 수도 있습니다. 삭제 후 다음 샘플을 표시하며 시점은 유지합니다. 연결된 점군 형식·전용 라벨·메타데이터도 함께 정리하고 데이터셋 목록을 갱신합니다. **Ctrl+Z** 또는 되돌리기 아이콘으로 최근 삭제를 복구합니다(현재 데이터에서 최대 32건). 파일은 데이터 폴더의 `.lidar_studio_trash`에 이동하며 열람·학습에서 제외합니다. 원본 bag은 수정하지 않습니다.

검토 화면은 **Data / View** 탭으로 구성하며 저장된 좌표·점 순서를 유지합니다. **Color points by label**은 점별 ID를 색으로 표시하고 클래스별 점 개수를 보여 줍니다. 원본 metadata에 classes 배열이 있으면 해당 클래스 이름을 사용합니다. 포인트 라벨은 `labels/<id>.npy` 또는 `segment.npy`의 N개 정수(-1 무시, 0..65535 클래스 ID)입니다. 수동 라벨에 유효한 값이 없으면 `draft_segment.npy`, `weak_segment.npy` 순으로 찾아 **Unverified draft**로 구분합니다. ROI 이름으로 저장한 클래스 후보만 있는 데이터에는 점별 라벨이 없다고 표시합니다.

`annotations/<id>.json` 또는 `annotations.json`의 수동 3D 박스는 **Show annotated boxes**로 확인합니다. 빈 boxes는 배경 샘플입니다. 라벨 수·형식·좌표계가 맞지 않으면 점군을 유지하면서 오류를 표시합니다. NPY는 pickle 없는 C-order float32/float64 N×3/4, PCD는 ascii/binary XYZ와 선택 intensity를 지원합니다. 같은 샘플의 NPY와 PCD를 중복 표시하지 않습니다. 파일과 라벨 읽기는 별도 작업 스레드에서 처리합니다.

**Samples**의 **Use for training**으로 검토 중인 폴더를 학습 데이터 칸에 채우기. 학습 화면에는 검토한 샘플의 점 라벨과 3D 박스 여부를 표시. **Check setup**에서 선택한 모델의 라벨과 실행 환경을 검사.

**Dataset → Training**에서 모델·학습용 Python·트레이너 프로젝트·데이터·출력 폴더를 설정합니다. **Check setup**은 실제 선택한 Python에서 환경과 라벨을 검사합니다. **Start training**은 별도 프로세스로 실행하고 epoch·loss·로그를 표시합니다. 다른 작업 공간으로 이동해도 학습은 계속됩니다. **Stop training**으로 자식 프로세스까지 종료합니다. 출력은 `litept_001`, `centerpoint_001`처럼 분리하고 request·validation·result JSON, training.log, prepared 데이터, model 체크포인트를 보존합니다. 체크포인트는 추론 모델로 자동 교체하지 않습니다.

### LitePT

`training/run.py`와 `training/litept_adapter.py`가 있는 기존 LitePT 학습 프로젝트, 해당 프로젝트의 CUDA PyTorch 환경을 연결합니다. `training.run --model litept --recipe robust_v1`을 실행하며 epoch·샘플당 포인트 수·yaw 증강·seed를 설정합니다. optimizer와 한 스캔 단위 batch는 프로젝트 recipe를 따릅니다. 기존 구조물 모델 설정이 있으면 해당 환경과 프로젝트를 찾아 사용합니다.

내보내기 데이터에는 `labels/<샘플 id>.npy`, 정리된 샘플 폴더에는 `segment.npy`를 작성합니다. 포인트 순서와 같은 N개 정수이며 **-1 무시 / 0 배경 / 1 열차 전면부 / 2 철제**입니다. ROI만 골랐다는 이유로 모든 점을 양성 라벨로 만들지 않습니다. 배경과 전경이 모두 필요하며, `weak_segment.npy` 또는 weak/pseudo 표시 라벨은 **Allow existing weak ROI labels**를 켰을 때만 허용합니다. aligned 내보내기는 metadata의 강체 변환으로 센서 좌표를 복원합니다. 기존 `context_npz`·`train_indices`·`val_indices`가 있는 준비된 split JSON도 선택할 수 있습니다.

### CenterPoint

[MMDetection3D 1.x CenterPoint](https://github.com/open-mmlab/mmdetection3d/tree/v1.4.0/configs/centerpoint)의 실제 학습 경로를 사용합니다. Linux x64 NVIDIA CUDA 환경의 설치·등록:

```bash
python3 tools/setup_centerpoint_training.py --python python3.11
```

별도 가상환경에 PyTorch 2.1.2/cu118, MMCV 2.1.0, MMEngine 0.10.7, MMDetection 3.3.0, MMDetection3D v1.4.0을 고정합니다. 설치한 환경은 **Dataset → Training → CenterPoint → Environment**에 표시됩니다. 다른 환경은 Python·프로젝트·base config를 직접 지정합니다. 뷰어의 Windows·macOS 지원과 별개로 이 설치기는 Linux CUDA 학습용입니다.

`annotations/<샘플 id>.json` 또는 정리된 샘플 폴더의 `annotations.json`에 명시적인 3D 박스를 작성합니다. 빈 boxes는 배경 샘플입니다. 좌표계는 점군과 같아야 하며 크기는 XYZ 전체 길이, 중심은 기하학적 중심, yaw는 센서 Z축 기준 도 단위입니다.

```json
{"coordinate_space":"sensor","boxes":[
  {"class_name":"person","center_m":[2,0,0.8],"size_m":[0.6,0.6,1.7],"yaw_deg":0}
]}
```

클래스 목록은 annotation 이름에 맞춰 설정합니다. epoch·batch·learning rate·workers·seed를 조정할 수 있습니다. 단일 프레임 데이터에서 multi-sweep·외부 object database는 사용하지 않으며, 측정되지 않은 속도는 회귀 loss에서 제외합니다. 검증은 일반 3D box AP(IoU 0.25/0.5)이며 nuScenes NDS가 아닙니다. 정답이 없는 클래스는 AP 평가 불가로 로그에 표시하고 평균에서 제외합니다.

폴더 입력은 원본 recording 단위로 학습·검증을 분리합니다. recording 하나라면 100프레임 블록과 경계 10프레임 간격을 사용합니다. 충분한 독립 샘플이 없으면 학습을 시작하지 않습니다. 라벨 품질과 별도의 검증 세트 없이 epoch만 늘리는 것으로 노이즈 감소를 보장할 수 없습니다.

새 모델은 `python/lidar_training/adapters.json`에 항목을 추가하고 `validate(request)`, `run(request, output)` 어댑터를 구현해 연결합니다. 2026-11-06에 두 실제 CUDA 트레이너의 합성 데이터 1 epoch·검증·체크포인트 저장과 GUI 학습/취소를 검사했습니다. 이 검사는 현장 정확도 측정이 아닙니다.

## Notes

- KITTI 스타일 `float32 x, y, z, intensity` `.bin` 파일을 바로 지원합니다.
- Ouster `OS1-64 LEGACY` 레코드 컨테이너도 지원합니다.
- dataset profile은 입력 경로로 자동 감지됩니다. `gangnam`, `kitti`, `rosbag`, `default` 프로파일을 지원합니다.
- 저장된 설정은 프로젝트의 `config/profiles/<profile>.cfg`에 기록되고 다음 실행 때 자동으로 불러옵니다. 다른 폴더에서 실행해도 실행 파일 위치와 빌드 시 프로젝트 경로로 같은 설정·기본 데이터를 찾습니다. 프로파일이 없을 때의 좌표 보정 기본값은 회전 0, Z 0입니다.
- 노면 분할 토글·알고리즘과 셀 크기도 설정 파일에 함께 저장됩니다.
- calibration rotation과 z translation 값도 같은 설정 파일에 함께 저장됩니다.
- 기본값으로 모든 유효 포인트를 GPU에 올려서 그립니다. NaN/Inf 좌표 샘플은 BIN과 bag에서 동일하게 제외합니다.
- 노면 분할 기본값은 `fast_grid`입니다. 기존 CUDA 격자 경로의 규칙을 CPU에도 구현해 CUDA를 끄거나 사용할 수 없을 때 같은 방식으로 분류합니다. 원본 GSeg3D 라이브러리는 별도 `gseg3d` 모드(`GSeg3D`)로 선택하며 CUDA 토글에 영향을 받지 않습니다. 기존 프로파일에 `ground_mode=gseg3d`를 저장했다면 기준 CPU 구현을 선택합니다. 이전 CUDA 경로를 계속 사용하려면 UI에서 `Fast grid`를 고르고 프로파일을 저장합니다.
- GSeg3D는 ROS2 wrapper 없이 핵심 라이브러리만 `third_party/ground_segmentation` submodule로 포함합니다. `patchworkpp`는 [KAIST 원본 Patchwork++](https://github.com/url-kaist/patchwork-plusplus) submodule의 C++ 구현을 사용합니다. 원본의 R-VPF·적응형 GLE·TGR을 사용하고, 데이터/탐색 위치/파라미터가 바뀌면 적응 이력을 초기화합니다. 프레임별로 정규화된 강도를 원시 반사 강도로 오인하지 않도록 RNR은 끕니다. 알고리즘 입력은 보정된 센서 높이를 기준으로 변환하고, 반환 인덱스로 원본 점을 분류해 중복점·색상·범위 밖 점도 보존합니다. `grid`와 `ransac`은 각각 연결 격자와 전역 평면에 기반한 구현입니다.

GSeg3D의 원본 submodule은 그대로 두고 빌드 시 생성하는 헤더에서 셀 상태·법선·가상 지면 씨앗의 중심을 초기화합니다. 평면을 추정하지 않은 희소/선형 셀의 법선으로 주변 점을 지면에 편입하지 않도록 보완했습니다. 연결부는 점마다 해시 노드와 벡터를 만드는 대신 원본 인덱스를 전달하고 출력의 반사 강도·중복점을 복원합니다. 지면/비지면 출력 버퍼도 실제 분류 개수만큼 예약합니다.

2026-11-03, 실제 XT32 125,834점에서 같은 초기화 보완을 적용한 연결부끼리 비교한 GSeg3D CPU 처리 p50은 22.95→16.65ms였습니다. 반환한 지면의 XYZ·강도·중복 개수를 바이트 단위로 정렬해 동일함을 확인했습니다. 이 비교는 연결부 최적화 측정이며 모든 데이터의 처리 시간을 보장하지 않습니다.
- 클러스터링은 실제 점 간 수평 거리와 수직 간격을 검증하는 range-adaptive Euclidean 방식입니다. 작은 공간 해시 셀·거리별 검색 범위를 사용하고, 이미 연결한 점은 후보에서 제거해 고밀도 점군의 반복 검사를 줄입니다. 회전 박스의 긴 축을 길이로 정규화하며 CUDA 작업 버퍼는 프레임 간 재사용합니다.
- 기하학 클러스터는 장애물 점의 그룹을 표시합니다. 사람·차량 클래스는 Objects 탭의 학습 모델에서 확인합니다.

## Test

```bash
/usr/bin/ctest --test-dir build --output-on-failure
```

실시간 C++ 검사는 별도 ROS domain에서 합성 LiDAR/IMU를 발행해 최신 프레임 교체·정지 프레임 보존·IMU/TF 대응·원본 MCAP 저장·중지/연결 해제 시 메타데이터 완성을 검사합니다. 실제 장비 드라이버를 실행하지 않습니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_live_smoke.py \
  --viewer build/lidar_studio --output build/test_artifacts/live
```

알고리즘 회귀 검사는 음수 좌표, 물체 회전, 완전 탐색과의 클러스터 연결성 비교, 고밀도 입력, CPU/CUDA fast-grid 결과 일치와 버퍼 재사용을 확인합니다. 설정·입력 검사는 실행 디렉터리 독립성, 잘못된 숫자와 NaN/Inf BIN 샘플을 검사합니다.
IMU 검사는 ENU/NED, 센서 장착 회전, 중력 추정, 오래된 샘플 거부, 정적 TF 합성, 경사 지형 보존과 회전한 2D 시점의 이동을 검사합니다.
ROI 검사는 yaw·3D 경계, 다중 박스 합집합, IMU/표시 변환, 지면 입력 분리와 화면 점 보존, 설정 왕복과 잘못된 설정 거부를 검사합니다.
파일 선택 창 검사는 특수문자가 있는 경로의 전달, 취소·실패 처리, 실행 중인 선택 창의 종료를 검사합니다.

OpenGL 입력·배율·크기 변경 회귀 테스트는 별도 Xvfb에서 실행합니다. 실제 데스크톱의 입력이나 저장된 설정은 변경하지 않습니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_gl_smoke.py \
  --viewer build/lidar_studio \
  --bag ~/shalom_ws/data/bags/sensors_20261023_120204_157971 \
  --output build/test_artifacts/ui_redesign --dpi 192
```

2D 회전·IMU 토글·프로파일 저장 검사는 별도 실행 파일 복사본과 설정 폴더를 사용합니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_imu_rotation_smoke.py \
  --viewer build/lidar_studio \
  --bag ~/shalom_ws/data/bags/sensors_20261022_192513_438096 \
  --output build/test_artifacts/imu_rotation
```

ROI 편집·다중 박스·복제/삭제·저장/복원·표시 변환·지면분리 연동 검사는 합성 점군과 별도 설정 폴더를 사용합니다. IMU GUI 검사에 `--roi`를 추가하면 실제 bag의 ROI와 자동 수평 보정을 함께 검사합니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_roi_smoke.py \
  --viewer build/lidar_studio --output build/test_artifacts/roi
```

빈 뷰어 시작·자동 로딩 방지·빈 상태의 재생/프레임 조작·버튼으로 파일 탐색 창 열기·취소·분할 bag 전환은 별도 Xvfb에서 검사합니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_file_dialog_smoke.py \
  --viewer build/lidar_studio \
  --bag ~/shalom_ws/data/bags/sensors_20261022_192513_438096 \
  --target ~/shalom_ws/data/bags/sensors_20261023_120204_157971 \
  --output build/test_artifacts/file_dialog
```

### 지면분리 검증 범위

GSeg3D·Patchwork++·Patchwork·FugSeg는 원본 라이브러리를 연결합니다. **Patchwork (classic)**은 고정 높이·평탄도 기준으로 국소 평면을 분류합니다. 지면 분리를 끈 상태에서 방식을 선택하면 분류가 켜집니다. 파노라마의 **Distance** 색상에서도 분류된 지면은 빨간색으로 표시됩니다.

CTest는 여섯 방식 모두에 대해 정답이 정해진 평지·약 7도 경사와 45cm 이상 높이의 장애물 장면에서 지면 precision ≥98%, recall ≥85%, 전체 점 보존을 검사합니다. GSeg3D에서 지면이 0점이면 **Ground → Expected ground Z (m)**을 Align 적용 후의 바닥 높이로 설정하세요. 바닥이 격자에 놓였으면 0m입니다. 높이 연속성 기본값은 0.30m이며 **Algorithm settings**에서 조절할 수 있습니다.

Fast grid의 후보 높이 범위는 거리와 설정한 경사 한계에 따라 넓힙니다. 이전의 고정 Z 범위는 정상적인 긴 경사로를 잘랐습니다. 추가 합성 회귀에서는 70m 길이·경사 0.12의 지면 11,521점과 높이 60cm 이상 장애물을 사용해 지면 검출이 6,191→11,521점으로 바뀌고 장애물은 지면에서 제외되는지, CPU/CUDA 결과가 같은지 검사합니다. GSeg3D에는 희소/선형 셀 옆의 장애물과 서로 다른 반사 강도를 가진 중복점 보존 검사를 추가했습니다.

실제 bag의 1/4·1/2·3/4 프레임에서 여섯 방식의 처리 시간과 분류 수를 비교하려면 다음을 실행합니다. 출력의 분류 수는 정답 라벨이 없는 데이터의 정확도 점수가 아닙니다. 아래 VN100 NED → XT32 장착 변환과 0.57m 높이는 제공된 원본 bag에 대한 값입니다.

```bash
./build/algorithm_smoke_test /path/to/raw_vn100_xt32_bag 0.57
```

재생 중 버튼·ROI 조작과 앱 공통 설정 검사는 별도 설정·합성 bag을 사용합니다.

```bash
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_playback_smoke.py --viewer build/lidar_studio --output build/test_artifacts/playback
xvfb-run -a -s '-screen 0 1920x1200x24' /usr/bin/python3 tests/ui_app_settings_smoke.py --viewer build/lidar_studio --output build/test_artifacts/app-settings
```

## 사람·차량 인식 — 원본 TIER IV 모델

**Objects → Enable objects → Method**에서 다음 방식을 선택합니다. 검출 결과를 정답 라벨과 비교하려면 **Objects → Perception benchmark**를 엽니다.

- **AWML ShortRange (quality)** — 기본값: [TIER IV AWML CenterPoint-ShortRange base v2.0.0](https://github.com/tier4/AWML/blob/9e44a974aae03a196003950898dc909cd0c680ad/projects/CenterPoint/docs/CenterPoint-ShortRange/v2/base.md)의 원본 ConvNeXt 모델입니다. 공식 T4 평가 5,703프레임에서 mAP 83.9, 보행자 AP 77.5를 보고합니다. 이 수치는 해당 평가셋 결과이며 XT32 현장 정확도가 아닙니다. 앱은 오검출을 줄이는 시작값으로 Min score 0.50을 사용합니다.
- **CenterPoint tiny (fast)**: [CenterPoint 논문(CVPR 2021)](https://arxiv.org/abs/2006.11275)에 기반한 [Autoware의 원본 CenterPoint tiny v4.1 모델](https://huggingface.co/AutowareFoundation/lidar_centerpoint)입니다. **Targets**에서 Person·Bicycle·Car·Truck·Bus를 각각 켜고 끌 수 있고 All/Clear로 전체 선택·해제합니다. 대상과 Min score는 저장된 모델 결과를 즉시 필터링하며, 모델 로딩이나 추론을 다시 하지 않습니다. 선택은 프로파일에 저장합니다.
- **CenterPoint base**는 Autoware가 공개한 v4.1 원본 표준 모델입니다. XY 범위는 ±76.8m이며 시작 점수는 0.50입니다. [Autoware 모델 카드](https://huggingface.co/AutowareFoundation/lidar_centerpoint)
- **TransFusion LiDAR**는 Autoware의 LiDAR 전용 v2.1 원본 ONNX 모델입니다. 설치 용량은 약 165 MB입니다. 원본 8비트 범위 반사 강도가 보존된 점군을 입력으로 받습니다. 기본 점수는 0.25이며 Targets, 추적 ID와 함께 사용할 수 있습니다. [TransFusion 모델 카드](https://huggingface.co/AutowareFoundation/lidar_transfusion)
- **Euclidean 3D (clusters)**: 지면분리 후 가까운 장애물 점을 3차원 거리로 묶습니다. 사람·차량 클래스는 만들지 않습니다.
- **Projected XY (clusters)**: XY 거리와 수직 간격으로 묶습니다. 높이가 떨어진 면을 합칠 수 있으므로 보통 Euclidean 3D부터 사용합니다.

학습 모델은 **전체 수평 보정 스캔**을 받습니다. 지면 ROI·지면 분리·클러스터링은 모델 입력을 자르지 않습니다. CenterPoint 선택 시 **Cluster overlay**에서 기하학 그룹을 함께 볼 수도 있습니다.

기본 모델은 AWML ShortRange입니다. 연속 재생에서 다음 검출 결과를 기다리는 동안 직전 점군과 박스를 함께 표시합니다. 다음 결과가 도착하면 해당 점군과 박스를 동시에 갱신합니다.

```bash
source /opt/ros/jazzy/setup.bash
./build/lidar_studio --detect
```

공식 **Mac DMG/ZIP에는 tiny·ShortRange 원본 모델과 별도 CPU Python 실행환경이 포함**됩니다. Applications에 복사한 뒤 **Objects → Enable objects**를 켜면 됩니다. Homebrew나 시스템 Python 설치가 필요 없으며, 첫 모델 로딩에는 시간이 걸릴 수 있습니다. 사용자 `detector.cfg`에 지정한 환경은 번들보다 우선합니다. 모델 로딩·미설치·오류 상태는 Method 바로 아래에 표시합니다.

**Objects → Method**에서 흐리게 표시된 모델 옆 **Install**을 누르면 해당 모델을 설치합니다. 설치 진행률과 로그를 확인하고, 취소하거나 다시 시도할 수 있습니다. 검출이 켜져 있고 해당 모델을 선택한 상태라면 검증 후 자동으로 로딩합니다. 앱이 내려받은 모델은 같은 줄의 휴지통으로 삭제하고, 공유 실행환경은 다른 모델에서 계속 사용합니다. 앱에 포함된 모델은 **Bundled**, 사용자가 연결한 모델은 **External**로 표시합니다. Windows x64·Linux x64·Apple Silicon Mac은 필요한 전용 Python 런타임도 설치합니다.

**CenterPoint Sigma**, **Autoware ShortRange v4.1**도 Objects에서 선택한 뒤 설치할 수 있습니다. 기존 AWML ShortRange v2.0과 Autoware v4.1은 서로 다른 가중치이며 각각 유지됩니다. Sigma는 분산 예측 채널을 제외한 평균 박스를 표시하고, 분산·속도 예측은 Studio 추적기에 사용하지 않습니다. 두 모델 모두 CPU와 기존 CUDA 실행 경로를 공유합니다.

**Objects → Inference performance → CPU threads**에서 컴퓨터에 맞게 추론 스레드를 조절할 수 있습니다. Auto는 기존 제한된 기본값을 유지하고, 슬라이더에서 손을 떼면 모델을 다시 준비합니다. 스레드 수는 프로파일에 저장되며 CUDA 실행 풀은 별도로 유지합니다. [측정 방법](performance.md).

**Scan Viewer**와 **Dataset → Samples**는 SemanticKITTI·KITTI Object·nuScenes 원본 폴더를 직접 엽니다. **Scan Viewer**에서 탐지·지면 처리를 실행하고, **Samples**에서 SemanticKITTI 점 라벨과 보정된 KITTI 박스를 확인합니다. nuScenes는 XYZI 뒤의 ring 필드를 분리하고 촬영 시각을 유지합니다. [폴더 구조와 지원 범위](datasets.md).

별도 CUDA 환경이나 자동화에는 기존 명령행 설치기를 사용할 수 있습니다.

```bash
# CPU: Ubuntu / Windows / macOS
python3 tools/setup_detector.py
# NVIDIA GPU: Linux / Windows x64, CUDA 12 + cuDNN 9 런타임을 별도 환경에 설치
python3 tools/setup_detector.py --cuda
# Windows에서는 위 python3 대신 py -3.12 사용 가능
```

배포본에도 `python/`과 `tools/setup_detector.py`가 포함됩니다. Ubuntu 설치본의 setup 경로는 `/usr/share/lidar_studio/tools/setup_detector.py`, macOS는 앱의 `Contents/Resources/tools/setup_detector.py`입니다. TransFusion만 설치하려면 `--model transfusion`을 추가합니다. 설치 후 실행 중인 앱에서는 **Retry model**을 누르거나 Enable objects를 켭니다. CUDA가 실행되지 않으면 실제 사용 중인 CPU 백엔드를 표시합니다.

설치기는 ShortRange(약 14 MB)와 tiny(약 20 MB)를 함께 설치하고, 모델별 원본 ONNX·모델 카드의 SHA-256을 검증합니다. ShortRange는 AWML 모델 카드 revision `9e44a974aae03a196003950898dc909cd0c680ad`가 지정한 TIER IV model-zoo v2.0.0 파일을 사용합니다. tiny는 revision `494c8171def40bd36cc2feb323e0a5acbfab132b`에 고정합니다. 한 종류만 필요하면 `--model short_range` 또는 `--model tiny`로 설치할 수 있습니다. 기본 Linux 위치는 `~/.local/share/lidar_viewer/detector/`, 연결 설정은 `~/.config/lidar_viewer/detector.cfg`, 오류 로그는 같은 설정 폴더의 `detector.log`입니다. Windows는 LocalAppData/APPDATA, macOS는 Application Support를 사용합니다. 사용자 모델·가상환경은 Git에 넣지 않으며, Mac 공식 배포에만 검증한 기본 모델과 CPU 실행환경을 함께 담습니다.

Mac 번들은 [Python Build Standalone](https://github.com/astral-sh/python-build-standalone)의 CPython 3.12.16과 CPU ONNX Runtime 1.23.2를 사용합니다. Python 아카이브와 원본 모델의 SHA-256을 검증하고 버전을 고정합니다. 패키지에서 추출한 앱은 사용자 모델 설정 파일 없이 두 모델로 실제 야외 점군을 추론하고, 추론 후에도 앱 서명이 유지되는지 검사합니다. CPU의 quality 모델이 2초 이상 걸리더라도 파일 재생 중 검출 결과가 계속 버려지지 않도록 처리하며, UI 입력은 별도로 동작합니다. 속도가 우선이면 tiny를 사용합니다.

- **Align**에서 지면의 기울기와 높이를 먼저 맞춥니다. ShortRange 입력은 ±51.2 m XY, Z −3~5 m, tiny는 ±76.8 m XY, Z −4~6 m 범위이며 표시 yaw는 추론에서 되돌린 후 박스에 다시 적용합니다.
- 이 모델의 네 번째 입력은 intensity가 아닌 **시간 차이**입니다. 현재 스캔 하나의 시간 차이 0을 사용하며, 위치 추정 없이 이전 스캔을 억지로 합치지 않습니다. XT32의 미수신 XYZ=0 반환도 높이를 이동하기 전에 제외합니다.
- 원본 32-point pillar 특징을 사용합니다. ShortRange는 0.16 m voxel·10개 특징(Z 중심 오프셋 포함)·640×640 BEV·64,000 pillar, tiny는 0.32 m voxel·9개 특징·480×480 BEV·40,000 pillar로 각각 구분합니다. 표준 ONNX ScatterND로 encoder와 head를 연결해 TensorRT 플러그인·별도 CUDA 컴파일 없이 실행합니다. 샘플 선택은 일시정지 시 결과가 흔들리지 않도록 결정적입니다. 모델별 pillar 상한을 넘으면 가까운 pillar를 우선하고 잘린 수를 처리 시간 툴팁에 표시합니다.
- 원본 형식의 크기·높이·yaw를 ROS 축으로 변환하고 circle NMS와 회전 BEV IoU NMS로 중복 박스를 억제합니다. 박스 회전과 클래스·점수를 표시하며 겹치는 글자는 숨깁니다. **Min score**는 신경망 분류 점수로, 보정된 확률이 아닙니다. 점수 0.1 이상의 후보를 캐시하므로 슬라이더 조절은 모델을 다시 실행하지 않고 즉시 반영됩니다.
- 모델 로딩과 추론은 별도 프로세스/작업 스레드에서 실행합니다. 표시할 스캔과 같은 revision의 박스만 적용합니다. 준비 후 추론이 재생보다 느리면 표시 프레임을 기다리지만 UI와 원본 ROS 구독·녹화는 계속 동작합니다. 초기 로딩·오류·2초 이상 지연은 재생을 막지 않습니다. 지면 ROI의 편집·적용은 검출 입력과 검출 결과를 변경하거나 모델 추론을 반복하지 않습니다.
- 모델은 한 프로세스와 한 ONNX 세션을 계속 사용합니다. 기하학 방식에서 같은 모델로 복귀하거나 해제/재활성화·대상 선택을 할 때는 프로세스를 재시작하지 않습니다. 다른 신경망 모델 선택, 명시적인 Retry 또는 실패 복구 시 세션을 교체합니다. 검출 입력은 불변 스냅샷으로 공유하고 XYZ 변환·IPC 버퍼는 작업 스레드에서 재사용합니다. 지면 파라미터나 클러스터 거리만 바꾸면 학습 검출을 다시 실행하지 않습니다.
- 중복 제거는 원본 Autoware의 [circle NMS](https://github.com/autowarefoundation/autoware_universe/blob/7645a923be5357ad9480b012db52da4c4940f52d/perception/autoware_lidar_centerpoint/lib/postprocess/circle_nms_kernel.cu)와 [BEV IoU NMS](https://github.com/autowarefoundation/autoware_universe/blob/7645a923be5357ad9480b012db52da4c4940f52d/perception/perception_utils/src/iou_bev_nms.cpp)를 별도 단계로 적용합니다. IoU 단계에서 사람은 다른 클래스에 의해 제거하지 않으며, 모든 앞선 circle 생존자를 비교합니다. 이전의 단일 greedy 단계는 이 두 규칙과 달랐습니다. 공간 해시와 C++ 구현으로 가속하고 같은 규칙의 NumPy 대체 경로를 유지합니다. 가중치·입력 특징은 변경하지 않습니다. 처리 시간 툴팁에서 `NMS native/numpy`를 확인할 수 있습니다.
- CUDA 라이브러리는 [ONNX Runtime의 사전 로딩 API](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html#preload-dlls)를 사용하며 PyTorch 전체를 불러오지 않습니다.

아래 기존 최적화 측정은 **tiny 모델** 기준입니다. 2026-10-30, RTX 4060 Laptop / ORT 1.23.2, KITTI drive 0005의 41번 스캔(122,359개 유효 범위 점), 후보 점수 0.1, 준비 4회 후 30회 반복 측정: 변경 전후 검출 프로세스 RSS **1,142 → 719 MiB**, 모델 초기화 **2.92 → 0.48초**, 전체 파이프라인 p50 **69.3 → 62.9 ms**였습니다. 장비·입력·동시 작업에 따라 달라집니다. 원본 모델 그래프와의 수치 비교 및 NMS 완전 탐색 비교를 별도로 검사합니다. 현재 버전의 반복 시간과 메모리 변화는 설치된 검출용 Python으로 재측정할 수 있습니다.

추가 최적화에서는 XYZ 배열을 여러 번 복사하지 않고 인덱스만 정렬합니다. 빌드에 포함된 작은 C++ 라이브러리가 안정 계수 정렬과 모델별 특징 생성을 처리하며, 원래의 셔플 순서·pillar당 32점·float32 연산 순서·패딩을 유지합니다. 모델 가중치·입력 특징·박스 억제 기준은 동일합니다. Python/NumPy C ABI나 CUDA에 의존하지 않으며 Windows·Ubuntu·macOS 패키지에 포함합니다. 사용할 수 없을 때는 NumPy 구현으로 동작합니다. 실제 사용 경로는 처리 시간 툴팁과 벤치마크의 `preprocess_backend`에서 확인할 수 있습니다.

같은 PC에서 **tiny 기준** 이전 `bead926`와 추가 최적화를 **같은 ONNX 세션에서 교차 측정**했습니다. 5회 준비 후 30회, 후보 점수 0.1의 p50입니다.

| 점군 | 전처리 | 후처리 | 전체 검출 파이프라인 |
| --- | ---: | ---: | ---: |
| KITTI 41번, 122,490점 | 30.8 → 6.2 ms | 11.6 → 6.5 ms | **61.0 → 31.3 ms** |
| XT32 100번, 유효 반환 126,196점 | 25.7 → 5.5 ms | 2.3 → 1.9 ms | **42.6 → 21.7 ms** |

두 실제 점군의 특징·인덱스와 동일한 모델 출력으로 만든 최종 박스가 변경 전후 비트 단위로 일치했습니다. 무작위·고밀도·범위 경계·40,000 pillar 초과 입력도 이전 NumPy 구현과 비교합니다. NumPy 1.26/2.2 호환성과 네이티브 버퍼 경계·동시 호출·패키지에서 추출한 라이브러리 실행도 검사합니다. 정렬 작업 공간은 호출 스레드당 tiny 약 0.88 MiB, ShortRange 약 1.56 MiB로 재사용합니다.

```bash
~/.local/share/lidar_viewer/detector/runtime/bin/python tools/benchmark_detector.py \
  --model tiny --model-dir ~/.local/share/lidar_viewer/detector/centerpoint-tiny-v4.1 \
  --cloud dataset/2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/data/0000000041.bin \
  --iterations 100 --output /tmp/lidar-detector-benchmark.json
```

ShortRange 도입 비교(2026-10-30): 사용자가 사람이 없다고 확인한 corrected bag의 547번 프레임, 동일한 높이 보정 +0.57 m에서 사람 후보는 동일한 점수 0.16 기준 **tiny 11개 → ShortRange 2개**, 0.50 기준 **1개 → 0개**였습니다. 별도로 KITTI drive 0005의 보행자 라벨이 있는 22프레임(0–5, 138–153)을 검사해 ShortRange가 22/22에서 점수 0.50 이상·동일 클래스·XY 중심 거리 2 m 이내로 보행자를 검출하는지 확인했습니다. 같은 프레임들의 자전거는 22/22, 차량은 117/118개 라벨과 대응했습니다. RTX 4060 Laptop에서 같은 실제 XT32 점군 125,834점의 전체 검출 파이프라인은 준비 5회 후 30회 측정 p50 약 **112 ms**, p95 **113 ms**였습니다. tiny보다 느린 정확도 우선 선택지입니다. CPU에서는 더 느리므로 속도가 우선이면 tiny를 선택합니다. GPU에서는 ConvNeXt의 depthwise convolution에 맞춰 ONNX Runtime의 NHWC 실행 경로를 사용합니다. 입력·가중치는 FP32를 유지합니다. 이 검사는 공식 KITTI AP 평가가 아니며, 연속 프레임·한 개의 음성 장면을 사용한 제한적인 회귀 확인입니다. 기본값 0.50은 앱의 보수적인 시작값으로, 제조사에서 보정한 확률이나 모든 현장에서의 권장 임계값을 뜻하지 않습니다. 예전 프로파일에 모델 구분 없이 저장된 낮은 점수는 새 기본 모델에서 0.50 이상으로 시작하며, 명시적으로 저장한 모델별 점수는 유지합니다.

실제 KITTI 스캔과 XT32 bag에서 추론·박스 출력까지 확인했지만 **이 XT32 환경의 정답 라벨 기반 AP/recall을 측정한 것은 아닙니다.** 모델의 학습 센서와 장착 위치가 달라 오검출·미검출이 생길 수 있습니다. 다른 클래스나 현장 정확도 향상에는 해당 센서 데이터로 평가·추가 학습이 필요합니다.

2026-11-03 후처리 보완 검사: 동일한 신경망 출력·점수 0.50, KITTI 22프레임에서 같은 클래스·XY 2m 이내의 일대일 대응 수는 수정 전후 모두 보행자 22/22, 자전거 22/22, 차량 116/118을 유지했습니다. 이는 AP가 아닌 제한적인 회귀 검사입니다. 실제 XT32 547번 프레임에서 얻은 ShortRange 후보 62개에 대해 중복 제거만 준비 5회 후 30회 측정한 p50은 Python 1.81ms → C++ 0.020ms였습니다. 전체 신경망 추론의 90배 가속을 뜻하지 않습니다.

### 객체 ID와 시간 추적

학습 모델의 **Objects → IDs**에서 프레임 간 ID를 유지합니다. 3D 등속도 Kalman 필터가 중심·크기·yaw·속도를 추정합니다. Hungarian 매칭은 실제 거리, 위치 불확실성, 박스 치수와 최근 관측 여부를 함께 사용합니다. 강한 검출을 우선 연결한 뒤, 가까운 저점수 검출로 이미 확정된 트랙을 보완합니다. [AB3DMOT](https://arxiv.org/abs/2008.08063), [SimpleTrack](https://arxiv.org/abs/2111.09621).

- 기본 3회의 강한 관측으로 ID를 확정하며 짧은 누락 한 번은 허용합니다. 약한 관측으로 이어진 박스는 `weak`, 관측 없이 예측한 박스는 `est.`로 표시합니다. Car·Truck·Bus 사이의 한 번의 분류 변화는 기존 ID를 유지하며, Targets는 안정화된 차량 클래스를 따릅니다.
- **Tracking options → Keep ID for**에서 재연결 시간(기본 0.8초)을 설정합니다. 갓 확정된 트랙과 실제 검출에 겹친 예측 박스는 화면에서 더 일찍 사라질 수 있고, 유지 시간 동안 다시 나타나면 같은 ID를 쓸 수 있습니다.
- ROS PointCloud2와 Livox는 유효한 획득 시각 간격을 우선합니다. 사용할 수 없는 경우 기록·수신 시각 또는 스캔 주기(기본 10 Hz)를 사용합니다. 정지·필터 조절·ROI Apply는 추적 시간을 진행시키거나 모델을 재실행하지 않습니다.
- 녹화를 열거나 첫 프레임부터 다시 재생하면 이전 트랙을 지우고 ID 1부터 시작합니다. 반복 재생으로 첫 프레임에 돌아갈 때도 같은 규칙을 적용합니다. 녹화 중간으로 탐색하거나 모델·좌표 보정을 바꾸면 추적 상태를 초기화하고 ID 발급 순서를 이어갑니다. 실시간의 프레임 누락은 센서 시간 간격으로 예측하며 재생을 다시 시작해도 검출 프로세스를 재사용합니다.
- 현재 속도와 궤적은 **수평 보정한 센서 기준 상대 운동**입니다. 센서가 움직이면 정지 물체의 센서 상대 위치와 속도도 달라집니다.
- 후보·트랙은 각각 최대 256개, 궤적은 32개 위치로 제한하고 용량 초과 수와 추적 처리 시간을 표시합니다. CTest는 교차·검출 순서 변경·누락·재연결·yaw 경계·시간 불연속·초기화·용량 제한을 검사합니다. 별도 GUI 검사는 알려진 관측값으로 재생·ROI·모델 재사용을 검사하며, 실제 모델 정확도 평가를 대체하지 않습니다.

```bash
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s '-screen 0 1920x1200x24' \
  /usr/bin/python3 tests/ui_tracking_smoke.py --viewer build/lidar_studio --output build/test_artifacts/tracking
```

원본 encoder → 독립 NCHW scatter → 원본 head와 합친 ONNX의 수치 일치, 특징·좌표·NMS 및 프로세스 종료/파이프/최신 프레임 전달 검사는 다음으로 확인합니다. 가중치 경로를 생략한 Python 검사는 NumPy만 필요합니다.

```bash
ctest --test-dir build --output-on-failure
python3 tests/test_centerpoint.py
~/.local/share/lidar_viewer/detector/runtime/bin/python tests/test_centerpoint.py \
  --model tiny --model-dir ~/.local/share/lidar_viewer/detector/centerpoint-tiny-v4.1 \
  --cloud dataset/2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/data/0000000041.bin
./build/lidar_studio /path/to/scan.bin --detect --inspect
```

출처와 라이선스는 `third_party/licenses/Autoware-CenterPoint-NOTICE.txt`, `third_party/licenses/AWML-CenterPoint-NOTICE.txt` 및 모델 카드에 기록합니다.

## 앱 아이콘

점군·3D ROI 박스·스캔 링을 표현한 `resources/icons/lidar-studio.svg`가 아이콘 원본입니다. Windows 실행 파일에는 다중 해상도 ICO, macOS 앱 번들에는 ICNS, Ubuntu에는 hicolor PNG/SVG 및 desktop 연결을 포함합니다. 체크아웃에서 직접 실행할 때에도 창/작업 표시줄 아이콘을 지정합니다. 생성한 파일을 저장소에 포함하므로 일반 빌드에는 이미지 변환 도구가 필요 없습니다. 아이콘을 수정한 후에는 `uv run --with pillow --with cairosvg tools/generate_app_icons.py`로 다시 생성할 수 있습니다.

소스의 `build/lidar_studio`를 직접 실행할 때 Ubuntu 독·앱 메뉴의 아이콘을 연결하려면 한 번 등록합니다. 창 아이콘과 별도로 GNOME이 사용하는 `lidar-viewer.desktop` 항목이 필요합니다.

```bash
cmake --build build --target install-user-desktop
# 다른 빌드 폴더를 사용할 때
python3 tools/install_linux_desktop.py --binary /absolute/path/to/lidar_studio
```

등록은 sudo 없이 사용자 `~/.local/bin/lidar_studio`와 `~/.local/share/applications/lidar-viewer.desktop`, 사용자 아이콘 폴더에만 기록합니다. `XDG_DATA_HOME`도 따릅니다. 이후 앱 메뉴의 **LiDAR Studio** 또는 기존 `build/lidar_studio` 실행 모두 같은 아이콘에 연결됩니다. 이미 실행 중인 창은 앱을 다시 켜면 새 등록을 사용합니다. 배포 패키지는 시스템 desktop 항목을 함께 설치합니다.

## FugSeg 지면분리

**Ground → Method → FugSeg**에서 [FugSeg 원본 구현](https://github.com/Leo-YuLi/FugSeg)을 선택할 수 있습니다. [IEEE TITS 2026 논문](https://doi.org/10.1109/TITS.2026.3682176)의 불확실성 기반 극좌표 격자 방식으로, 반사 잡음·가림 구간을 고려해 지면 높이를 전파한 뒤 점 단위로 분리합니다. CPU에서 실행하며 별도 학습 모델이나 GPU는 필요 없습니다.

원본 commit `623f860cce70ffe0e3f673cd246254938ce8babe`의 코어를 고정하고, ROS 1·데이터셋 파일 I/O를 빌드에서 제외했습니다. 센서 연동은 `cmake/third_party/FugSeg.cmake`의 작은 생성 헤더 API로 처리합니다. 원본 분할 소스는 수정하지 않으며 다음을 보완합니다.

- Align에서 계산한 실제 센서 높이와 Ground reference를 사용하고, KITTI 차량에 고정된 차체 제외 영역을 해제합니다.
- 원본의 134,400점 고정 버퍼를 입력 크기에 맞춰 확장합니다. NaN/Inf·범위 밖 점도 장애물 쪽에 보존합니다.
- 원본 기본값(120개 각도 구간, 1m radial bin, 0.15m 두께, 7도 기울기 변화)을 제공하고 프로파일에 저장합니다. 고급 설정의 센서 잡음 기본값은 원본 KITTI 값이므로 현장 측정값에 맞게 조정할 수 있습니다.

정답이 정해진 평지·약 7도 경사와 45cm 이상 높이의 장애물 검사에서 FugSeg의 precision/recall은 모두 1.0이었습니다. 15만 점 이상 입력, 가까운 지면, 센서 높이 0.3/0.57/1.73m 변경, 지면 기준 Z 이동과 전체 점 보존도 검사합니다. 이 제한된 회귀 검사는 실제 XT32 환경 전체의 정확도 점수가 아닙니다.

현재 PC에서 XT32 실제 bag 2개·6개 프레임(각 128,000점)의 FugSeg CPU 처리 시간은 약 3.8–9.0ms였습니다. 센서 변환 뒤 지면분리 함수의 시간이며 로딩·렌더링을 포함하지 않습니다. 프레임별 지면 점 수는 정답 라벨 없이 정확도로 해석하지 않습니다.

## TerraSeg Small 지면분리

**Ground → Method → TerraSeg Small**은 [TU Delft의 공식 구현](https://github.com/tudelft-iv/TerraSeg)과 [비상업용 가중치](https://huggingface.co/TedLentsch/TerraSeg)를 사용합니다. Linux x86-64, NVIDIA Ampere·Ada·Hopper GPU, `git`, `uv`가 필요합니다. 배포 앱에서는 **Copy setup command**를 눌러 경로가 포함된 명령을 복사합니다. 소스 폴더에서는 다음을 실행합니다.

```bash
python3 tools/setup_terraseg.py --accept-noncommercial
```

설치 후 **Retry TerraSeg**를 누르면 열린 앱에서 모델을 준비합니다. **Ground Z**와 Align 설정으로 센서 높이와 수평을 맞추고 기존 지면 제외 ROI를 그대로 쓸 수 있습니다. Objects 탭의 TransFusion과 함께 활성화할 수 있습니다. 공식 가중치와 CUDA 환경은 사용자 데이터 폴더에 별도 설치되며 모델의 CC BY-NC-SA 4.0 및 데이터 관련 조건을 따릅니다.
