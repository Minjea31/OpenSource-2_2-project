# ROS 라인 추종과 Windows 제어 화면

2학년 2학기 오픈소스 프로젝트입니다. ROS 1에서 카메라 기반 라인 추종과 AR 마커 인식을 처리하고, Windows의 C++ MFC 앱과 ROS 노드를 연결합니다.

## 구성

| 경로 | 역할 |
| --- | --- |
| [line_following](src/line_following/) | 라인 추종 노드와 전체 실행 파일 |
| [ar_parking_crossroad](src/ar_parking_crossroad/) | AR 마커를 이용한 주차·교차로 노드 |
| [ros_mfc_com](src/ros_mfc_com/) | 카메라 영상과 MFC의 제어 값을 연결하는 ROS 브리지 |
| [RosBridge_MFC](RosBridge_MFC/) | Windows MFC 클라이언트 |

## 시작하기

ROS 측에는 ROS 1, Catkin과 `ar_track_alvar`가 필요합니다. [transport.launch](src/line_following/launch/transport.launch)에서 AR 추적, 라인 추종, 주차·교차로, MFC 브리지 노드를 함께 실행하도록 구성돼 있습니다.

```bash
catkin_make
source devel/setup.bash
roslaunch line_following transport.launch
```

Windows에서는 Visual Studio의 C++ 및 MFC 도구를 설치하고 [RosBridge_MFC.sln](RosBridge_MFC.sln)을 엽니다. 연결 전 [클라이언트 코드](RosBridge_MFC/RosBridge_MFCDlg.cpp)와 [브리지 코드](src/ros_mfc_com/src/ros_mfc_com.cpp)의 네트워크 설정을 실행 환경에 맞게 확인합니다.
