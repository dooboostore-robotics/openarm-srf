// OpenArm 탭 (offscreen): 끌다가 다른 창이나 다른 탭으로 가거나 Esc 를 누르거나 놓는 것을 놓치면, 나중에 손을 떼도 팔에 아무것도 가지 않는다
#include <QApplication>
#include <QFocusEvent>
#include <QHideEvent>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>

#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>

#include "core/arm_mover.hpp"
#include "core/joint_limits.hpp"
#include "qt/arm_view/arm_view.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "support/check.hpp"

using namespace openarm_srf::viz;

namespace {

constexpr const char* kUrdf = R"(<robot name="arm">
  <link name="base"/><link name="a"/><link name="b"/><link name="c"/><link name="hand"/><link name="finger"/>
  <joint name="right_1" type="revolute"><parent link="base"/><child link="a"/><origin xyz="0 0 0.4"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
  <joint name="right_2" type="revolute"><parent link="a"/><child link="b"/><origin xyz="0.1 0 0"/><axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
  <joint name="right_3" type="revolute"><parent link="b"/><child link="c"/><origin xyz="0.1 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
  <joint name="right_tip" type="fixed"><parent link="c"/><child link="hand"/><origin xyz="0 0 0.05"/></joint>
  <joint name="right_finger" type="prismatic"><parent link="hand"/><child link="finger"/><axis xyz="0 1 0"/><limit lower="0" upper="0.04" effort="1" velocity="1"/></joint>
</robot>)";
constexpr const char* kArms = R"({"root_frame": "base", "controllers": {"right_arm": ["right_1", "right_2", "right_3"], "right_gripper": ["right_finger"]}, "tips": {"right_arm": "hand"}})";

struct Fixture {
  srf_engine::Context context{[] {
    srf_engine::Context::Options options;
    options.executor_threads = 2;  // ArmTeleop 이 바란다
    return options;
  }()};
  srf_engine::Node node{context, "arm"};
  srf_viz::qt::VizModel model{context};
  openarm_srf::ArmsConfig arms{*srf_engine::Json::parse(kArms)};
  ArmTeleop teleop{context, arms, nullptr};
  srf_viz::core::QueueDispatcher screen;
  ArmMover mover{teleop, screen};
  ArmView view{model, mover, arms};
  srf_viz::qt::SceneView* scene = view.findChild<srf_viz::qt::SceneView*>();

  Fixture() {
    srf_engine::msgs::TransformStamped base;
    base.header.frame_id = "odom", base.child_frame_id = "base", base.transform.rotation.w = 1.0;
    srf_engine::msgs::JointState joints;
    joints.name = {"right_1", "right_2", "right_3", "right_finger"}, joints.position = {0.2, 0.3, 0.2, 0.02};
    node.publish("robot_description", srf_engine::msgs::String{kUrdf}, srf_engine::QOS_LATCHED);
    node.publish("tf_static", srf_engine::msgs::TFMessage{{base}}, srf_engine::QOS_TF_STATIC);
    node.publish("joint_states", joints);
    for (int i = 0; i < 400 && !(model.transform_in_fixed("base") && model.robot_description() && model.joint_states()); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    srf_manipulation::Pose at;
    for (std::size_t i = 0; i < joints.name.size(); ++i) at[joints.name[i]] = joints.position[i];
    mover.hear(at, JointLimits::of(kUrdf));
    view.resize(800, 600);
    view.show();
    QApplication::processEvents();
    view.refresh();
  }

  void mouse(QEvent::Type type, QPointF at, Qt::MouseButton button, Qt::MouseButtons held) {
    QMouseEvent event(type, at, scene->mapToGlobal(at), button, held, Qt::NoModifier);
    QApplication::sendEvent(scene, &event);
  }
  void escape() {
    QKeyEvent event(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(scene, &event);
  }
  [[nodiscard]] bool planned() const { return mover.busy(); }
  // 이 화면은 팔을 안 움직이니 (켜지 않았다) 그리퍼를 시키면 그렇다고 적는다
  [[nodiscard]] bool gripped() const {
    for (const auto* label : scene->findChildren<QLabel*>()) if (label->text() == QObject::tr("openarm-srf.arms.move_is_off")) return true;
    return false;
  }
  // 장면의 모든 곳에서 끌었다가 제자리에서 놓는다. leave: 손을 떼기 전에 일어나는 일
  template <class Leave>
  void drag_everything(Leave leave) {
    for (int y = 4; y < scene->height(); y += 8) {
      for (int x = 4; x < scene->width(); x += 8) {
        if (planned() && gripped()) return;
        const QPointF at(x, y);
        mouse(QEvent::MouseButtonPress, at, Qt::LeftButton, Qt::LeftButton);
        for (const int by : {4, 0}) mouse(QEvent::MouseMove, at + QPointF(by, 0), Qt::NoButton, Qt::LeftButton);
        leave();
        mouse(QEvent::MouseMove, at, Qt::NoButton, Qt::LeftButton);
        mouse(QEvent::MouseButtonRelease, at, Qt::LeftButton, Qt::NoButton);
      }
    }
  }
};

}  // namespace

TEST(arm_view_plans_and_grips_when_the_hand_opens) {
  Fixture f;
  f.drag_everything([] {});
  CHECK(f.planned());
  CHECK(f.gripped());
}

TEST(arm_view_sends_nothing_after_the_window_was_left) {
  Fixture f;
  f.drag_everything([&] {
    QFocusEvent away(QEvent::FocusOut, Qt::ActiveWindowFocusReason);
    QApplication::sendEvent(f.scene, &away);
  });
  CHECK(!f.planned());
  CHECK(!f.gripped());
}

TEST(arm_view_sends_nothing_after_the_tab_was_left) {
  Fixture f;
  f.drag_everything([&] {
    QHideEvent away;
    QApplication::sendEvent(f.scene, &away);
  });
  CHECK(!f.planned());
  CHECK(!f.gripped());
}

TEST(arm_view_sends_nothing_when_the_release_was_lost_and_the_next_press_is_beside_the_arm) {
  Fixture f;
  const QPointF beside(1, 1);
  f.drag_everything([&] {
    f.mouse(QEvent::MouseButtonPress, beside, Qt::LeftButton, Qt::LeftButton);
    f.mouse(QEvent::MouseButtonRelease, beside, Qt::LeftButton, Qt::NoButton);
  });
  CHECK(!f.planned());
  CHECK(!f.gripped());
}

TEST(arm_view_escape_ends_the_drag_and_not_the_window) {
  Fixture f;
  bool open = true;
  f.drag_everything([&] {
    f.escape();
    open = open && f.view.isVisible();
  });
  CHECK(open);
  CHECK(!f.planned());
  CHECK(!f.gripped());
  f.escape();  // nothing is dragged
  CHECK(!f.view.isVisible());
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/openarm_srf_viz_qt_tests_config", 1);  // 사용자의 설정을 안 쓴다
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
