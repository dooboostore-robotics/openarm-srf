#include "qt/arm_view/arm_view.hpp"

#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QTimer>
#include <QVBoxLayout>

#include "srf_viz/qt/translator.hpp"

namespace openarm_srf::viz {
namespace {

constexpr int kNoteMs = 4000;

}  // namespace

ArmView::ArmView(srf_viz::qt::VizModel& viz, ArmMover& mover, const ArmsConfig& arms, QWidget* parent)
    : QWidget(parent), mover_(mover), arms_(viz, mover, arms, this), scene_(arms_.view()), bar_(new PlanBar(scene_)), note_(new QLabel(scene_)), player_(mover, *bar_, [this] { let_go(); }), timer_(new QTimer(this)) {
  auto* all = new QVBoxLayout(this);
  all->setContentsMargins(0, 0, 0, 0);
  all->addWidget(scene_);
  scene_->look_from(-0.42, 0.47, 1.15, QVector3D(0.1F, 0.0F, 0.42F));  // 앞에서, 조금 위에서
  scene_->installEventFilter(this);
  scene_->add_overlay([this](QPainter& painter, const auto&) { draw(painter); });
  auto* over = new QVBoxLayout(scene_);
  over->setContentsMargins(12, 10, 12, 8);
  over->setSpacing(8);
  note_->setStyleSheet("color: #ffb36b; font-size: 14px; font-weight: 600;");
  note_->setAttribute(Qt::WA_TransparentForMouseEvents);
  auto* hint = srf_viz::qt::say(new QLabel(scene_), "openarm-srf.arms.how_to_drag");
  hint->setObjectName("hint");
  hint->setWordWrap(true);
  hint->setAttribute(Qt::WA_TransparentForMouseEvents);
  over->addWidget(note_);
  over->addStretch(1);
  over->addWidget(bar_);
  over->addWidget(hint);
  connect(timer_, &QTimer::timeout, this, [this] { if (isVisible()) refresh(); });
  timer_->start(33);
}

void ArmView::refresh() {
  if (arms_.read()) {
    player_.clear();
    drag_.reset(), over_.reset();
  }
  player_.step();
  auto ghosts = arms_.ways().ghosts();
  for (const auto& arm : arms_.arms()) {
    if (mover_.runs().contains(arm.controller()) && !arm.goal()) continue;  // ArmWays 가 보인다
    const auto played = player_.playing(arm);
    const auto q = played ? played : arm.goal() ? std::optional(arm.goal()->q) : arm.aim();
    if (q) ghosts.push_back(arms_.ways().ghost(arm.pose(*q), played || !arm.goal() || arm.goal()->reached ? ArmWays::kGhost : ArmWays::kNoWay));
  }
  scene_->set_ghosts(std::move(ghosts));
  if (noted_.isValid() && noted_.elapsed() > kNoteMs) note_->clear(), noted_.invalidate();
}

void ArmView::draw(QPainter& painter) {
  const auto eye = scene_->eye(arms_.root());
  if (!eye) return;
  arms_.ways().draw(painter, *scene_, arms_.root(), arms_.arms());
  const auto way = player_.way();
  scene_->draw_way(painter, arms_.root(), way, QColor("#ffdc5a"), 3.0);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor("#ffdc5a"));
  for (const auto& point : way) if (const auto at = eye->project(point)) painter.drawEllipse(*at, 2.5, 2.5);
  const auto& lit = drag_ ? drag_ : over_;
  for (const auto& arm : arms_.arms()) arm.draw(painter, *eye, lit && lit->arm == &arm ? std::optional(lit->part) : std::nullopt);
}

// 공이 먼저다 (둘이 겹치면 앞의 것), 그다음 손가락 · 화살표 · 고리
std::optional<ArmView::Drag> ArmView::pick(QPointF at) {
  const auto eye = scene_->eye(arms_.root());
  if (!eye) return std::nullopt;
  std::optional<Drag> best;
  std::pair<bool, double> rank;
  for (auto& arm : arms_.arms()) {
    const auto hit = arm.pick(*eye, at);
    if (!hit) continue;
    const std::pair<bool, double> next(hit->part.kind != srf_viz::qt::TipHandle::Kind::Ball, hit->depth);
    if (!best || next < rank) best = Drag{&arm, hit->part, at}, rank = next;
  }
  return best;
}

bool ArmView::eventFilter(QObject* watched, QEvent* event) {
  if (watched != scene_) return QWidget::eventFilter(watched, event);
  const auto* mouse = static_cast<QMouseEvent*>(event);
  const bool press = event->type() == QEvent::MouseButtonPress || event->type() == QEvent::MouseButtonDblClick;
  if (press && drag_) {
    if (mouse->button() != Qt::LeftButton && mouse->buttons() & Qt::LeftButton) return true;  // 잡은 채 다른 단추
    give_up();  // 놓는 것이 오지 않았다: 이번에 놓는 것이 옛 끌기를 보내면 안 된다
  }
  if (press && mouse->button() == Qt::LeftButton) {
    drag_ = pick(mouse->position());
    if (!drag_) return false;
    if (drag_->part.kind != srf_viz::qt::TipHandle::Kind::Finger) {  // 새 자세: 계획했던 것은 끝났다
      for (auto& arm : arms_.arms()) if (&arm != drag_->arm) arm.let_go();
      player_.forget();
    }
    return true;
  }
  if (event->type() == QEvent::MouseMove) {
    if (drag_ && !(mouse->buttons() & Qt::LeftButton)) give_up();  // 다른 창이 놓은 것을 가져갔다
    if (!drag_) {
      if (mouse->buttons() == Qt::NoButton) {
        over_ = pick(mouse->position());
        scene_->setCursor(over_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      }
      return false;
    }
    if (const auto eye = scene_->eye(arms_.root())) drag_->arm->drag(*eye, drag_->part, drag_->at, mouse->position());
    drag_->at = mouse->position();
    return true;
  }
  if (event->type() == QEvent::MouseButtonRelease && drag_ && mouse->button() == Qt::LeftButton) {
    drop();
    return true;
  }
  if (event->type() == QEvent::KeyPress && drag_ && static_cast<QKeyEvent*>(event)->key() == Qt::Key_Escape) {  // 장면이 받으면 창을 닫는다
    give_up();
    return true;
  }
  if (event->type() == QEvent::Hide || event->type() == QEvent::FocusOut) give_up();  // 끌다가 다른 탭이나 다른 창으로 갔다
  return false;
}

// 잡고 있던 것을 놓는다. 아무것도 보내지 않는다: 손을 떼는 것은 나중이다
void ArmView::give_up() {
  if (!drag_) return;
  const auto held = *std::exchange(drag_, std::nullopt);
  if (held.part.kind == srf_viz::qt::TipHandle::Kind::Finger) held.arm->drop_fingers();  // 팔의 계획은 남는다
  else let_go();
}

void ArmView::drop() {
  const auto held = *std::exchange(drag_, std::nullopt);
  if (held.part.kind == srf_viz::qt::TipHandle::Kind::Finger) {
    if (!held.arm->open_gripper()) tell("openarm-srf.arms.move_is_off");
    return;
  }
  if (!held.arm->held() || !held.arm->goal()) return;
  if (held.arm->goal()->reached && !held.arm->aim()) return player_.ask(*held.arm);
  tell(held.arm->goal()->reached ? "openarm-srf.arms.still_moving" : "openarm-srf.arms.out_of_reach");
  let_go();
}

void ArmView::let_go() {
  for (auto& arm : arms_.arms()) arm.let_go();
  player_.forget();
}

void ArmView::tell(const char* key) {
  note_->setText(QObject::tr(key));
  noted_.start();
}

}  // namespace openarm_srf::viz
