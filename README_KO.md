[English](README.md) · 한국어

# openarm-srf

**OpenArm 두 팔을 [srf](https://github.com/dooboostore-robotics/srf) 에서.** 장치 하나가 양팔과 그리퍼를 맡고, E-STOP 하나가 전부를 세운다. 장치는 둘이다: 시뮬레이터의 팔과, CAN 으로 붙는 진짜 팔. **진짜 팔 쪽은 아직 팔에서 돌린 적이 없다.** 시험에서 지어낸 모터로만 돌렸다.

![오른손을 끌어 놓은 자리까지의 길을 미리 보는 화면](docs/images/openarm.png)

*examples/openarm 의 웹 화면. 팔은 srf-simulator 의 물리 속에 있다.*

## 들어 있는 것

| 층 | 클래스 | 하는 일 |
|---|---|---|
| 노드 | `openarm_srf::OpenArmNode` | **이것 하나만 만들면 된다.** 장치를 `context.devices()` 에 올리고 `diagnostics` 를 내고, 팔에 [ROS 2 드라이버의 상태](#상태)를 준다 |
| 제어 | `openarm_srf::OpenArmControl` | 관절마다 상태 `position` · `velocity` · `effort`, 명령 `position` |
| 장치 | `openarm_srf::OpenArmBaseHardware` | 목표가 모터로 가기 전에 지나는 곳: E-STOP → 한계 → 빠르기 → 앱이 넣은 검사 (`set_guard`) |
| 진짜 팔 | `openarm_srf::OpenArmHardware` | 같은 장치, CAN 으로. 팔마다 인터페이스 하나. 리눅스만, 타깃 `openarm_srf::hardware` |
| 검사 | `openarm_srf::check_trajectory` | 궤적을 보내기 전에 통째로 본다: 관절 · 숫자 · 한계 · 시작 · 빠르기. 충돌은 안 본다 |
| 앱의 두 팔 | `openarm_srf::ArmsConfig` · `ArmCheck` · `ArmWalk` · `ArmGoals` | 타깃 `openarm_srf::arms`, 빌드에 srf-manipulation 이 있으면 생긴다: `arms.yaml`, 가는 길이 다른 팔이나 몸에 닿나, 제어기에 잇달아 보내는 목표 |
| 시뮬레이터 | `openarm_srf::simulator::SimulatedOpenArmHardware` | 같은 장치, [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) 의 로봇에 꽂는다 |

OpenArm 의 버전은 코드에서 가르지 않는다. 관절 이름 · 한계 · 손가락의 종류는 URDF 에서 읽는다 (`openarm_joints(urdf)`): `openarm_[right_|left_]joint1` … `joint7`, `finger_joint1`. v1.0 과 v2.0 은 서로 다른 로봇 설명이다. 돌려 본 것은 v1.0 이다.

```cpp
openarm_srf::simulator::SimulatedOpenArmHardware device(openarm_srf::openarm_joints(urdf));
simulator.add_plugin(device, simulator.add_robot(body, app));

openarm_srf::OpenArmNode arms(app.context(), device);
app.context().devices().start();
```

제어기까지 갖춘 앱: [srf-examples/examples/openarm](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/openarm).

## 상태

`OpenArmNode` 는 ROS 2 로봇의 드라이버처럼 [`LifecycleNode`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/lifecycle_KO.md) 다.

| 전이 | 팔은 |
|---|---|
| `configure` | 장치를 열고 관절을 읽는다. 모터에는 아무 말도 하지 않는다 |
| `activate` | 지금 자세에서 토크를 얻는다. 조용하거나 한계에서 크게 벗어난 관절이 있을 때, E-STOP 이 걸려 있을 때, `torque = false` 일 때는 까닭과 함께 거절한다 |
| `deactivate` | **떨어진다**. 그리퍼는 놓는다. 관절은 계속 읽는다 |
| `cleanup` | 장치를 닫는다 |

**관절 하나의 토크**: `set_torque(관절, false)`, 또는 서비스 `<관절>/set_torque` (`std_srvs/SetBool`). 노드가 active 인 동안 그 관절만 **떨어지고** 나머지는 버틴다. 충돌을 보는 guard (`set_guard`) 가 있으면, 떨어지던 관절이 몸 가까이 오면 두 팔이 선다 (E-STOP 1 단계). E-STOP 을 걸었다 풀어도 풀린 채이고, 다시 켜거나 다음 `activate` 때 그 자리에서 토크를 얻는다. `diagnostics` 에 관절마다 `<관절>/torque` (`on` · `off`) 와 `<관절>/error` (답이 없음 · 모터의 고장) 가 있다.

노드는 저절로 active 까지 간다. 진짜 팔이면 `{{"autostart_node", false}}` 로 만들고 `configure()` 를 부른 뒤, 사람이 activate 하게 한다 (`openarm/change_state`). 케이블이 빠져도 상태는 바뀌지 않는다: 버스가 잠깐 끊겼다고 팔이 떨어지면 안 된다. 한 번 active 였던 노드는 프로그램이 끝날 때까지 모터에 계속 꺼져 있으라고 말한다.

## 진짜 팔

```cpp
openarm_srf::OpenArmHardware device(openarm_srf::openarm_joints(urdf), {.right = "can0", .left = "can1"});  // 나머지는 위와 같다
```

`CanOptions`: 인터페이스 둘, `fd` (CAN FD, 켜짐), `torque` (`false`: 모터를 켜지 않고 목표도 보내지 않는다. `activate` 도 거절한다), 그리고 모터의 세기 (기본은 제조사 드라이버의 값). 인터페이스가 올라와 있어야 한다. 내려가 있으면 `trouble()` 과 `diagnostics` 가 올리는 명령을 알려 준다.

- `activate` 다음의 제어 루프 한 바퀴가 모터를 지금 자세에서 켠다. 저절로 출발하는 관절은 없지만, 들려 있던 팔은 무게로 몇 도 처진다.
- **`stop()` 과 `disconnect()` 는 토크를 푼다: 팔이 떨어진다.** 그 뒤 `trouble()` 이, 풀었다고 답하지 않은 모터를 알려 준다.
- **강제로 죽은 프로세스 (`kill -9`) 는 모터가 마지막 목표를 쥔 채로 남긴다.** 팔을 받치고 전원을 끈다. 다음에 켠 프로그램이 저절로 풀지는 않는다: 아직 켜진 모터는 `trouble()` 이 이름으로 말하고, `ReleaseTorque` 가 푼다.
- **꺼졌던 모터는 다시 답하면 저절로 토크를 얻는다.** 그때 있는 자리에서다. `ReleaseTorque` 가 걸려 있거나 노드가 active 가 아니면 아니다.
- 새로 들어온 관절이 한계에서 0.2 rad (미끄러지는 손가락은 10 mm) 넘게 벗어나 있으면, 새로 들어오는 관절 모두에 토크를 주지 않는다: 영점이 틀렸거나 두 팔이 바뀌었다. 바뀐 두 팔이 모두 늘어져 있으면 알아채지 못한다.

## E-STOP

| 값 | 팔 | 그리퍼 | 풀면 |
|---|---|---|---|
| `EStop::ReleaseTorque` (0) | **떨어진다** | 놓는다 | 노드가 active 면 떨어진 자리에서 토크가 돌아온다 |
| `EStop::HoldTorque` (1) | 그 자리에 선다 | 계속 쥔다 | 그대로 |

푼 뒤에는 새 목표가 와야 움직인다. 검사 (guard) 가 까닭을 내면 장치가 스스로 1 을 누른다. 까닭은 `stopped_by()` 가 알려 준다. 자세한 것: [구조](docs/architecture_KO.md).

## 빌드 · 시험

CMake 3.25, C++20 컴파일러, git, zlib, zstd, libsodium. srf-engine 은 옆 폴더에 있으면 그것을, 없으면 GitHub 에서 받는다.

리눅스에서는 첫 configure 때 제조사의 [openarm_can](https://github.com/enactic/openarm_can) 1.4.1 (Apache-2.0) 도 받는다. 모터 메시지를 싸는 소스 파일 둘이 `openarm_srf::hardware` 에 함께 컴파일된다. 이 저장소에 복사해 둔 것은 없다. 진짜 팔 없이: `-DOPENARM_SRF_BUILD_DEVICE=OFF`. 받아 둔 것이 있으면: `-DFETCHCONTENT_SOURCE_DIR_OPENARM_CAN=<폴더>`.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
ctest --test-dir build --output-on-failure   # 팔은 없어도 된다
```

시뮬레이터는 앱의 CMake 에서 srf-simulator 다음에 더한다: `add_subdirectory(<openarm-srf>/simulator …)`, 타깃 `openarm_srf::simulator`.

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 화면의 두 팔: 관절마다 부하 · 오류 · 토크, 막대로 움직이기, 3D 에서 손을 끌어 계획한 길을 미리 보기, 기본자세, 멈추기. srf-viz · srf-manipulation · openarm-srf 다음에 `add_subdirectory(<openarm-srf>/viz …)`.

| 화면 | 타깃 | `main` 에서 |
|---|---|---|
| 웹 | `openarm_srf::viz_web` | `openarm_srf::viz::register_web_plugin(registry, teleop)`, `ArmTeleop` 하나와 |
| Qt | `openarm_srf::viz_qt` | `OpenArmQtPlugin(model, arms, screen)`, `ArmsModel` 하나와 |
| 터미널 | `openarm_srf::viz_tui` | `OpenArmTuiPlugin(arms, check)` |

- `viz/core/` 는 셋이 같이 쓴다: `ArmTeleop` (팔 명령), `ArmMover` (막대 · 기본자세 · 멈추기의 규칙), `ArmsModel` (보여 줄 값). 웹 화면은 열린 것마다 `viz/web/arm_page` 하나를 두고 움직이는 동안 0.1 초마다 부른다. 웹 칸은 `viz/web/front/` → `artifacts/viz/web/openarm_srf.js`.
- 화면의 App 은 `executor_threads` > 0 이고 `ArmTeleop::remappings(arms)` 를 가져야 한다.
- 팔을 스스로 움직이는 앱의 노드는 `also_stop` 으로 준다: **멈추기** 가 그것도 끈다. examples/openarm 이 폰을 그렇게 한다.

## 아직 없는 것

- 진짜 팔에서 돌려 본 것.
- OpenArm 의 메시와 URDF: [openarm_description](https://github.com/enactic/openarm_description) 에서 읽는다.
- 중력 보상. 팔이 무게로 목표보다 몇 도 아래에 선다.
- 저절로 하는 충돌 확인. 앱이 `ArmCheck::guard` 를 `set_guard` 로 넣는다. examples/openarm 이 그렇게 한다.

MIT 라이선스. OpenArm 은 Enactic, Inc. 의 것이고 이 저장소는 그 회사와 관계없다.
