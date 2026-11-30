#pragma once

// 결합 상태 기계. CLU 버튼으로 결합·해제하고(on_button), 그 틱의 차단 분류로 해제·결합 거부·Panda 허가 유예·해제 예고를
// 정한다(update). LateralController가 틱마다 on_button → 차단 사유 계산(engaged를 읽는다) → update 순서로 부른다.
// 해제하면서 제어 상태(토크, 85도 규칙)를 처음으로 돌리는 것은 컨트롤러 몫이라 해제했는지를 돌려준다.

#include "controls/control_block.h"

// openpilot selfdrived SOFT_DISABLE_TIME: 해제 전 경고를 띄운 채 조향을 유지하는 시간.
constexpr double kSoftDisableS = 3.0;
// 결합 중 입력이 끊긴 뒤(BlockKind::Interrupt) 해제하기까지의 시간. 조향은 그동안 쉰다. 해제 예고는 끊김이
// kInterruptAlertS 넘게 이어지면 띄운다: 해제 없이 지나가야 할 짧은 끊김(Panda 허가·계획)은 녹화에서 0.3초를 넘지
// 않았다(docs/lateral-control.md의 Interrupted inputs). 상류도 서비스가 0.5초쯤 끊겨야 commIssue로 본다.
constexpr double kInterruptDisengageS = kSoftDisableS;
constexpr double kInterruptAlertS = 0.5;

struct EngagementOutput {
    bool engaged = false;          // 결합 상태(강제 결합 포함)
    bool active = false;           // 조향해도 된다: 차단이 없거나, SoftDisable 사유로 해제 예고 중이다
    bool soft_disabling = false;   // 해제 예고를 띄운다(SoftDisable 사유, 또는 입력 끊김이 kInterruptAlertS를 넘음)
    bool engage_rejected = false;  // 이번 틱의 결합 요청을 거부했다
    bool disengaged = false;       // 이번 틱에 해제했다(해제 또는 결합 거부)
};

class Engagement {
public:
    // force_engaged면 버튼 없이 늘 결합이다(EDGEPILOT_FORCE_ENGAGED, 재생 도구).
    explicit Engagement(bool force_engaged = false) : force_engaged_(force_engaged) {}

    // 틱의 처음에 CLU 버튼을 본다: SET을 놓으면 결합하고(그 틱이 결합 요청이다) CANCEL은 해제한다. CANCEL로 해제했으면
    // 참.
    bool on_button(int button, double now_s);
    // 결합 상태(강제 결합 포함)
    bool engaged() const { return force_engaged_ || engaged_; }
    // 이번 틱의 차단 분류(kind)와 SoftDisable 사유가 있는지(soft_condition)로 해제·결합 거부·Panda 유예를 정한다.
    EngagementOutput update(BlockKind kind, bool soft_condition, double now_s);
    // 마지막으로 해제한 시각. 컨트롤러가 해제 직후 0 토크 프레임을 이어 보내는 동안을 잰다.
    double last_disengage_s() const { return last_disengage_s_; }

private:
    // 결합과 Panda 유예를 푼다(해제·결합 거부·CANCEL 공통).
    void disengage(double now_s);

    bool force_engaged_ = false;
    bool engaged_ = false;
    int last_button_ = 0;
    bool engage_requested_ = false;  // 이번 틱에 SET을 놓았다(on_button이 정하고 같은 틱의 update가 쓴다)
    double soft_disable_start_s_ = -1.0;
    double interrupt_start_s_ = -1.0;  // 결합 중 입력이 끊긴 시각(BlockKind::Interrupt), 없으면 음수
    double last_disengage_s_ = -1000.0;
    // Panda health는 100 Hz 컨트롤러보다 낮은 주기로 발행된다. 비동기 허가가 도착할 때까지 SET 요청을 잠시 보류하고,
    // 이후에도 Panda나 다른 gate가 차단 중이면 요청을 거부한다.
    bool panda_engage_pending_ = false;
    double panda_engage_pending_s_ = -1000.0;
};
