[English](README.md) · 한국어

# openarm-srf

**OpenArm 두 팔을 [srf](https://github.com/dooboostore-robotics/srf) 에서.** 장치 하나가 양팔과 그리퍼를 맡고, E-STOP 하나가 전부를 세운다. 지금은 시뮬레이터의 팔만 있다. 진짜 팔 (CAN) 은 아직 없다.

![오른손을 끌어 놓은 자리까지의 길을 미리 보는 화면](docs/images/openarm.png)

*tests/openarm 의 웹 화면. 팔은 srf-simulator 의 물리 속에 있다.*

## 들어 있는 것

| 층 | 클래스 | 하는 일 |
|---|---|---|
| 노드 | `openarm_srf::OpenArmNode` | **이것 하나만 만들면 된다.** 장치를 켜고 [srf-control](https://github.com/dooboostore-robotics/srf-control) 에 올리고 `diagnostics` 를 낸다 |
| 제어 | `openarm_srf::OpenArmControl` | 관절마다 상태 `position` · `velocity` · `effort`, 명령 `position` |
| 장치 | `openarm_srf::OpenArmDevice` | 목표가 모터로 가기 전에 지나는 곳: E-STOP → 한계 → 빠르기 |
| 시뮬레이터 | `openarm_srf::simulator::SimulatedOpenArm` | 같은 장치, [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) 의 로봇에 꽂는다 |

OpenArm 의 버전은 코드에서 가르지 않는다. 관절 이름 · 한계 · 손가락의 종류는 URDF 에서 읽는다 (`openarm_joints(urdf)`): `openarm_[right_|left_]joint1` … `joint7`, `finger_joint1`. v1.0 과 v2.0 은 서로 다른 로봇 설명이다. 돌려 본 것은 v1.0 이다.

```cpp
openarm_srf::simulator::SimulatedOpenArm device(openarm_srf::openarm_joints(urdf));
simulator.add_plugin(device, simulator.add_robot(body, app));

srf_control::ControlManager controls(app.context());
openarm_srf::OpenArmNode arms(app.context(), controls, device);  // controls 가 노드보다 오래 산다
controls.start();
```

제어기까지 갖춘 앱: [srf-examples/tests/openarm](https://github.com/dooboostore-robotics/srf-examples/tree/main/tests/openarm).

## E-STOP

| 값 | 팔 | 그리퍼 | 풀면 |
|---|---|---|---|
| `EStop::ReleaseTorque` (0) | **떨어진다** | 놓는다 | 떨어진 자리에서 토크가 돌아온다 |
| `EStop::HoldTorque` (1) | 그 자리에 선다 | 계속 쥔다 | 그대로 |

푼 뒤에는 새 목표가 와야 움직인다. 자세한 것: [구조](docs/architecture_KO.md).

## 빌드 · 시험

CMake 3.25, C++20 컴파일러, git, zlib, zstd, libsodium. srf-engine 과 srf-control 은 옆 폴더에 있으면 그것을, 없으면 GitHub 에서 받는다.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
ctest --test-dir build --output-on-failure   # 팔은 없어도 된다
```

시뮬레이터는 앱의 CMake 에서 srf-simulator 다음에 더한다: `add_subdirectory(<openarm-srf>/simulator …)`, 타깃 `openarm_srf::simulator`.

## 아직 없는 것

- 진짜 팔 (CAN). OpenArm 의 메시와 URDF 도 여기 없다: [openarm_description](https://github.com/enactic/openarm_description) 에서 읽는다.
- 중력 보상. 팔이 무게로 목표보다 몇 도 아래에 선다.
- 충돌 확인.

MIT 라이선스. OpenArm 은 Enactic, Inc. 의 것이고 이 저장소는 그 회사와 관계없다.
