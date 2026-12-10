#include "hud/hud_renderer.h"

#include "car/can_frame.h"
#include "common/utils_math.h"  // kPiF
#include "hud/hud_draw.h"

#include <algorithm>
#include <cmath>
#include <string>

// MaixCAM2 HUD(640x480). 주행 화면에는 필요한 것만 둔다: 상태 테두리, 현재 속도와 그 양옆
// 깜빡이·비상등(노랑), 설정 속도(비전 크루즈가 낮게 잡으면 SET도)와 기어, 조향 모드와 하고 있는
// 조작(차선 변경), 경로·차선과 길 위의 차선 안 위치 눈금, 앞차, 토크 바(운전자 토크 눈금 포함),
// 알림, 오토 홀드(속도 아래 큰 배지). 아래 두 모서리에는 TPMS와 카메라 보정을, 그 위에는 보드 상태와
// 주행에 쓰는 학습값을 좌우 짝으로 늘 두고, 오른쪽 위 상태 알약은 녹화·OBD·GPS·와이파이를 보이며 누르면
// 네트워크·GPS 카드를 연다. panda·저장 공간은 문제가 있을 때 칩으로도 띄우고(온도는 보드 상태 카드가 색으로),
// 다른 카드에 없는 수치 진단은 왼쪽 열을 누르면(처음에는 꺼져 있다) 진단 카드에 모은다. 색·간격·글꼴
// 크기는 hud_draw.h의 토큰 한 곳에서 정한다. 도로 장면은 hud_scene.cc, 카드는
// hud_cards.cc가 그린다. 크기는 2.4" 패널(333 ppi)을 차 안에서 읽을 만큼(2026-10-04
// 실차에서 한 번 키움).

namespace hud_draw {
namespace {

constexpr int kTurnLitSteps = 15;  // 깜빡이 한 주기(hud_state.h kTurnSignalSteps 단계) 중 켜져 있는 단계
constexpr int kTurnChevronStartStep[] = {0, 4, 8};
constexpr float kTurnChevronAlpha[] = {0.35f, 0.65f, 1.0f};

// ---- 상태 → 문구 ----

std::string mode_text(const HudState &hud) {
    if (hud.controller_active) return hud.laneless_mode ? "LANELESS" : "LANE";
    if (!hud.controller_engaged) return hud.controller_enabled ? "READY" : "OFF";
    if (hud.active_block[0] == '\0') return "READY";
    return engage_block_label(hud.active_block);
}

const char *gear_text(int gear) {
    switch (gear) {
        case kGearPark:
            return "P";
        case kGearDrive:
            return "D";
        case kGearNeutral:
            return "N";
        case kGearReverse:
            return "R";
        case kGearSport:
            return "S";
        default:
            return "-";
    }
}

// 기어 카드의 색: 후진은 주황, 주차·중립은 흐리게.
uint32_t gear_color(int gear) {
    if (gear == kGearReverse) return kAmber;
    return gear == kGearDrive || gear == kGearSport ? kText : kTextSecondary;
}

bool speed_valid(float kph) { return kph > 0.0f; }

// ---- 알림 ----

uint32_t alert_color(HudAlertLevel level) {
    switch (level) {
        case HudAlertLevel::Proceed:
            return kGreen;
        case HudAlertLevel::Caution:
            return kAmber;
        case HudAlertLevel::Critical:
            return kRed;
        case HudAlertLevel::Notice:
            break;
    }
    return kText;
}

// ---- 공통 부품 ----

// 칩 앞 표시: 색 점 또는 방향 화살표.
enum class ChipMark { Dot, Left, Right };

// 방향 화살표: 가운데 (cx, cy), 폭 w, 높이 h인 삼각형. direction은 -1(왼쪽) 또는 1.
void draw_arrow(HudCanvas &canvas, float cx, float cy, float w, float h, int direction, uint32_t color) {
    const float tip = cx + direction * w / 2.0f, back = cx - direction * w / 2.0f;
    const HudPoint points[] = {{tip, cy}, {back, cy - h / 2.0f}, {back, cy + h / 2.0f}};
    canvas.fill_polygon(points, 3, color);
}

// 신호 대기: 한국식 가로 신호등(빨강·노랑·초록 중 빨강만 켜짐), 글 없이 아이콘만. 오른쪽 끝
// right, 위 y, 높이 h.
void draw_traffic_light(HudCanvas &canvas, int right, int y, int h) {
    const int lamp = h - 4, w = 3 * lamp + 8, x = right - w;
    canvas.fill_round_rect(x, y, w, h, h / 2.0f, kSignalHousing);
    const uint32_t lamps[] = {kRed, hud_fade(kAmber, 0.25f), hud_fade(kGreen, 0.25f)};
    for (int i = 0; i < 3; ++i)
        canvas.fill_round_rect(x + 2 + i * (lamp + 2), y + 2, lamp, lamp, lamp / 2.0f, lamps[i]);
}

// 둥근 칩: 앞 표시와 글. x는 align 기준점. 그린 폭을 돌려준다.
int chip(HudCanvas &canvas, int x, int y, const std::string &text, uint32_t color, HudAlign align = HudAlign::Left,
         ChipMark mark = ChipMark::Dot) {
    constexpr int kArrowW = 10;
    const int mark_w = mark == ChipMark::Dot ? kDot : kArrowW;
    const int w = 2 * kChipPadX + mark_w + 6 + kHudBodyFont.width(text);
    const int left = align == HudAlign::Right ? x - w : align == HudAlign::Center ? x - w / 2 : x;
    canvas.fill_round_rect(left, y, w, kChipH, kChipH / 2.0f, kCard);
    const int mark_x = left + kChipPadX;
    if (mark == ChipMark::Dot)
        canvas.fill_round_rect(mark_x, y + (kChipH - kDot) / 2, kDot, kDot, kDot / 2.0f, color);
    else
        draw_arrow(canvas, mark_x + kArrowW / 2.0f, y + kChipH / 2.0f, kArrowW, 13.0f, mark == ChipMark::Left ? -1 : 1,
                   color);
    canvas.text(mark_x + mark_w + 6, centered_line_top(kHudBodyFont, y, kChipH), text, kHudBodyFont, kText);
    return w;
}

// ---- 위쪽과 아래 가장자리 ----

void draw_border(HudCanvas &canvas, uint32_t color) {
    if (!color) return;
    const int w = canvas.width(), h = canvas.height();
    canvas.fill_rect(0, 0, w, kBorder, color);
    canvas.fill_rect(0, h - kBorder, w, kBorder, color);
    canvas.fill_rect(0, kBorder, kBorder, h - 2 * kBorder, color);
    canvas.fill_rect(w - kBorder, kBorder, kBorder, h - 2 * kBorder, color);
}

// 현재 속도 아래 "km/h" 줄의 위 y.
int speed_unit_line() { return kMargin + kHudSpeedFont.glyph('0')->h + 4; }

// 가운데 현재 속도와 그 양옆 깜빡이 화살표. 화살표 기준으로 쓸 숫자 폭을 돌려준다.
int draw_speed(HudCanvas &canvas, const HudState &hud) {
    const std::string speed = format_text("%.0f", hud.cluster_speed_kph);
    const int center = canvas.width() / 2;
    const int top = kMargin - kHudSpeedFont.glyph('0')->top;
    const int width = canvas.text(center, top, speed, kHudSpeedFont, kText, HudAlign::Center, true);
    canvas.text(center, speed_unit_line(), "km/h", kHudCaptionFont, kTextSecondary, HudAlign::Center, true);
    return width;
}

// 오토 홀드: 현재 속도 바로 아래 가운데의 큰 배지. 차 계기판처럼 초록 글씨로, 정차해 브레이크를
// 잡고 있는 동안 멀리서도 보이게.
void draw_brake_hold(HudCanvas &canvas, const HudState &hud) {
    if (!hud.brake_hold) return;
    constexpr int kH = 40, kPadX = 20;
    const char *text = "AUTO HOLD";
    const int w = 2 * kPadX + kHudTitleFont.width(text);
    const int y = speed_unit_line() + kHudCaptionFont.ascent + kGap;
    canvas.fill_round_rect((canvas.width() - w) / 2, y, w, kH, kH / 2.0f, kCardStrong);
    canvas.text(canvas.width() / 2, centered_line_top(kHudTitleFont, y, kH), text, kHudTitleFont, kGreen,
                HudAlign::Center);
}

// 현재 속도 양옆의 깜빡이 화살표(노랑, 비상등이면 양쪽). 세 개가 차례로 켜진다. 숫자에서 18 px
// 띄우되, 세 자리 속도에서도 왼쪽 위 카드에 닿지 않게 안쪽으로 당긴다(오른쪽은 대칭).
void draw_turn_signals(HudCanvas &canvas, const HudState &hud, int speed_width) {
    if (!hud.left_blinker && !hud.right_blinker) return;
    const int step = hud.turn_signal_step;
    if (step >= kTurnLitSteps) return;
    const float center_y = kMargin + kHudSpeedFont.glyph('0')->h / 2.0f;
    constexpr float kHalfH = 18.0f, kWidth = 18.0f, kThickness = 9.0f, kStep = 17.0f;
    constexpr float kReach = 2.0f * kStep + kThickness + kWidth;  // 안쪽 끝에서 바깥 화살표 끝까지
    constexpr float kCardsRight = kMargin + kSetCardW + kGap + kGearCardW + kGap;
    const float offset = std::min(speed_width / 2.0f + 18.0f, canvas.width() / 2.0f - kCardsRight - kReach);

    auto side = [&](bool active, float direction) {
        if (!active) return;
        const float inner = canvas.width() / 2.0f + direction * offset;
        for (int i = 0; i < 3 && step >= kTurnChevronStartStep[i]; ++i) {
            const float x = inner + direction * i * kStep;
            const HudPoint points[] = {{x, center_y - kHalfH},
                                       {x + direction * kThickness, center_y - kHalfH},
                                       {x + direction * (kThickness + kWidth), center_y},
                                       {x + direction * kThickness, center_y + kHalfH},
                                       {x, center_y + kHalfH},
                                       {x + direction * kWidth, center_y}};
            canvas.fill_polygon(points, 6, hud_fade(kYellow, kTurnChevronAlpha[i]));
        }
    };
    side(hud.left_blinker, -1.0f);
    side(hud.right_blinker, 1.0f);
}

// 왼쪽 위 값 카드 하나: 위에 작은 이름, 그 아래 큰 값. sub가 있으면 큰 값을 이름 바로 아래로
// 올리고 카드 아래쪽에 sub를 작게 쓴다.
void top_card(HudCanvas &canvas, int x, int w, const char *title, const std::string &value, uint32_t color,
              const std::string &sub = {}, uint32_t sub_color = kTextSecondary) {
    const int y = kMargin, header_bottom = y + kCardPad + cap_glyph(kHudCaptionFont).h;
    canvas.fill_round_rect(x, y, w, kTopCardH, kRadius, kCard);
    canvas.text(x + w / 2, cap_line(kHudCaptionFont, y + kCardPad), title, kHudCaptionFont, kTextSecondary,
                HudAlign::Center);
    if (sub.empty()) {
        canvas.text(x + w / 2, centered_line_top(kHudValueFont, header_bottom, y + kTopCardH - 4 - header_bottom),
                    value, kHudValueFont, color, HudAlign::Center);
        return;
    }
    canvas.text(x + w / 2, cap_line(kHudValueFont, header_bottom + 7), value, kHudValueFont, color, HudAlign::Center);
    canvas.text(x + w / 2, base_line(kHudBodyFont, y + kTopCardH - kCardPad), sub, kHudBodyFont, sub_color,
                HudAlign::Center);
}

// 왼쪽 위: 설정 속도 카드와 기어 카드, 그 아래 조향 모드 칩. 비전 크루즈가 설정보다 낮게 잡고
// 있으면 그 속도를 설정 속도 카드 아래쪽에 SET으로. 다음 칩이 올 y를 돌려준다.
int draw_cruise(HudCanvas &canvas, const HudState &hud) {
    const int x = kMargin, y = kMargin;
    const bool max_valid = speed_valid(hud.cruise_max_speed_kph);
    const bool limited = max_valid && speed_valid(hud.cruise_command_speed_kph) &&
                         hud.cruise_command_speed_kph < hud.cruise_max_speed_kph - 2.0f;
    top_card(canvas, x, kSetCardW, "MAX", max_valid ? format_text("%.0f", hud.cruise_max_speed_kph) : "-",
             max_valid && hud.cruise_active ? kText : kTextSecondary,
             limited ? format_text("SET %.0f", hud.cruise_command_speed_kph) : std::string(), kAmber);
    // 차 상태가 없으면 기어도 모른다(gear 0은 P와 같다)
    top_card(canvas, x + kSetCardW + kGap, kGearCardW, "GEAR", hud.vehicle_fresh ? gear_text(hud.gear) : "-",
             hud.vehicle_fresh ? gear_color(hud.gear) : kTextSecondary);

    const int chip_y = y + kTopCardH + kGap;
    chip(canvas, x, chip_y, mode_text(hud), state_color(hud) ? state_color(hud) : kGray);
    return chip_y + kChipH + kGap;
}

constexpr float kWifiRadius = 20.5f;   // 와이파이 부채의 바깥 반지름(아이콘 폭 = 2·r·sin45°)
constexpr int kObdW = 24, kObdH = 15;  // OBD 단자 아이콘

constexpr int kGpsW = 26;          // GPS 인공위성 아이콘 폭(45° 기울인 전지판 끝에서 신호 호 끝까지)
constexpr float kGpsShift = 0.7f;  // 신호 호가 왼쪽 위로 더 나가 몸체를 오른쪽 아래로 옮겨 아이콘을 가운데에
constexpr float kSlashW = 2.5f, kSlashGap = 1.5f;  // 끊김 빗금 굵기와 그 양쪽을 비우는 폭

// 상태 알약 아이콘 하나를 칠한다. 끊겼으면(slashed) center를 지나는 왼쪽 위 → 오른쪽 아래 빗금 둘레를 비우고
// 칠한다(조각마다 빗금 띠 양쪽 반평면으로 잘라 따로 칠한다). 빗금은 slash()로 긋는다.
class PillIcon {
public:
    PillIcon(HudCanvas &canvas, HudPoint center, bool slashed) : canvas_(canvas), center_(center), slashed_(slashed) {}

    void fill(const HudPoint *points, int count, uint32_t color) const {
        if (!slashed_) {
            canvas_.fill_polygon(points, count, color);
            return;
        }
        for (const float side : {-1.0f, 1.0f}) {
            // 잘린 조각은 빗금 선과 만나는 변의 수만큼 점이 는다(가장 큰 OBD 단자 고리가 42점에서 50점 안쪽)
            HudPoint piece[kHudMaxPolygonPoints];
            const int n = clip(points, count, side, piece);
            if (n >= 3) canvas_.fill_polygon(piece, n, color);
        }
    }

    void disc(HudPoint c, float r, uint32_t color) const {
        if (!slashed_) {
            canvas_.fill_round_rect(c.x - r, c.y - r, 2.0f * r, 2.0f * r, r, color);
            return;
        }
        constexpr int kSegments = 12;
        HudPoint points[kSegments];
        for (int i = 0; i < kSegments; ++i) {
            const float angle = 2.0f * kPiF * static_cast<float>(i) / kSegments;
            points[i] = {c.x + r * std::cos(angle), c.y + r * std::sin(angle)};
        }
        fill(points, kSegments, color);
    }

    // 빗금: center에서 가로·세로로 ±reach까지, 끝은 둥글게.
    void slash(float reach, uint32_t color) const {
        constexpr int kCap = 4;
        const float r = kSlashW / 2.0f;
        HudPoint points[2 * (kCap + 1)];
        for (int i = 0; i <= kCap; ++i) {  // 오른쪽 아래 끝의 반원(-45°~135°), 이어서 왼쪽 위 끝의 반원
            const float angle = kPiF * (-0.25f + static_cast<float>(i) / kCap);
            const float c = r * std::cos(angle), s = r * std::sin(angle);
            points[i] = {center_.x + reach + c, center_.y + reach + s};
            points[kCap + 1 + i] = {center_.x - reach - c, center_.y - reach - s};
        }
        canvas_.fill_polygon(points, 2 * (kCap + 1), color);
    }

private:
    // 다각형에서 빗금 띠 side 쪽(+1 오른쪽 위, -1 왼쪽 아래)으로 kSlashW/2 + kSlashGap보다 먼 부분
    // (Sutherland–Hodgman, 반평면 하나).
    int clip(const HudPoint *in, int count, float side, HudPoint *out) const {
        constexpr float kHalf = 0.70710678f;  // cos 45°
        auto beyond = [&](HudPoint p) {
            return side * (p.x - center_.x - (p.y - center_.y)) * kHalf - (kSlashW / 2.0f + kSlashGap);
        };
        int n = 0;
        for (int i = 0; i < count; ++i) {
            const HudPoint a = in[i], b = in[(i + 1) % count];
            const float da = beyond(a), db = beyond(b);
            if (da >= 0.0f) out[n++] = a;
            if ((da >= 0.0f) != (db >= 0.0f)) {
                const float t = da / (da - db);
                out[n++] = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
            }
        }
        return n;
    }

    HudCanvas &canvas_;
    HudPoint center_;
    bool slashed_;
};

// 위가 넓은 사다리꼴((x, top)부터 폭 w, 높이 h, 아래 변은 양쪽에서 inset 들어간다)의 각 변을 grow만큼 바깥으로(음수면
// 안으로) 옮기고 모서리를 반지름 r로 둥글린 둘레를 화면에서 시계 방향으로 out에 둔다(모서리마다 kArc + 1점).
constexpr int kTrapezoidArc = 4;
constexpr int kTrapezoidPoints = 4 * (kTrapezoidArc + 1);
void rounded_trapezoid(float x, float top, float w, float h, float inset, float r, float grow, HudPoint *out) {
    const HudPoint corners[4] = {{x, top}, {x + w, top}, {x + w - inset, top + h}, {x + inset, top + h}};
    float normal[4];  // 변 i(꼭짓점 i → i+1)의 바깥 법선 방향
    HudPoint shifted[4];
    for (int i = 0; i < 4; ++i) {
        const HudPoint a = corners[i], b = corners[(i + 1) % 4];
        normal[i] = std::atan2(b.y - a.y, b.x - a.x) - kPiF / 2.0f;
        shifted[i] = {a.x + (grow - r) * std::cos(normal[i]), a.y + (grow - r) * std::sin(normal[i])};
    }
    for (int i = 0; i < 4; ++i) {
        // 앞 변과 이 변을 옮긴 두 직선이 만나는 곳이 모서리 호의 중심
        const int prev = (i + 3) % 4;
        const HudPoint a = shifted[prev], b = shifted[i];
        const HudPoint da = {corners[i].x - corners[prev].x, corners[i].y - corners[prev].y};
        const HudPoint db = {corners[(i + 1) % 4].x - corners[i].x, corners[(i + 1) % 4].y - corners[i].y};
        const float t = ((b.x - a.x) * db.y - (b.y - a.y) * db.x) / (da.x * db.y - da.y * db.x);
        const HudPoint center = {a.x + da.x * t, a.y + da.y * t};
        float start = normal[prev], end = normal[i];
        if (end < start) end += 2.0f * kPiF;
        for (int k = 0; k <= kTrapezoidArc; ++k) {
            const float angle = start + (end - start) * static_cast<float>(k) / kTrapezoidArc;
            out[i * (kTrapezoidArc + 1) + k] = {center.x + r * std::cos(angle), center.y + r * std::sin(angle)};
        }
    }
}

// OBD-II 단자: 모서리가 둥근 사다리꼴 테두리 안에 핀 두 줄(3개, 2개). ELM327이 붙어 있으면 흰색, 떨어졌으면 회색에
// 빗금. 테두리는 바깥 둘레와 거꾸로 돈 안쪽 둘레를 이은 다각형 하나다(잇는 변은 오가며 지워진다). (x, top)은 왼쪽 위.
void draw_obd_icon(HudCanvas &canvas, float x, float top, bool connected) {
    constexpr float kInset = 3.5f, kStroke = 2.25f, kPinR = 1.6f, kPitch = 5.5f;
    const PillIcon icon(canvas, {x + kObdW / 2.0f, top + kObdH / 2.0f}, !connected);
    const uint32_t color = connected ? kText : kGray;
    HudPoint outer[kTrapezoidPoints], inner[kTrapezoidPoints];
    rounded_trapezoid(x, top, kObdW, kObdH, kInset, 3.0f, 0.0f, outer);
    rounded_trapezoid(x, top, kObdW, kObdH, kInset, 0.75f, -kStroke, inner);
    HudPoint ring[2 * kTrapezoidPoints + 2];
    for (int i = 0; i < kTrapezoidPoints; ++i) {
        ring[i] = outer[i];
        ring[kTrapezoidPoints + 1 + i] = inner[(kTrapezoidPoints - i) % kTrapezoidPoints];
    }
    ring[kTrapezoidPoints] = outer[0];
    ring[2 * kTrapezoidPoints + 1] = inner[0];
    icon.fill(ring, 2 * kTrapezoidPoints + 2, color);
    for (int row = 0; row < 2; ++row) {
        const int pins = 3 - row;
        const float left = x + (kObdW - kPitch * static_cast<float>(pins - 1)) / 2.0f;  // 첫 핀 가운데
        const float cy = top + 5.4f + 4.4f * static_cast<float>(row);
        for (int i = 0; i < pins; ++i) icon.disc({left + kPitch * static_cast<float>(i), cy}, kPinR, color);
    }
    if (!connected) icon.slash(8.5f, kGray);
}

// GPS 인공위성: 가운데 몸체, 양쪽 태양 전지판, 몸체 위 안테나를 45° 기울여(전지판은 왼쪽 아래에서
// 오른쪽 위로, 안테나는 왼쪽 위로) 그린다. 위치를 잡았으면 흰색에 안테나 신호 호 둘, 모듈이 보내지만 위치를 찾는
// 중이면 흰색에 빗금, 끊겼으면 회색에 빗금. 색은 모두 불투명이라 조각이 겹쳐도 된다. (cx, cy)는 몸체 가운데.
void draw_gps_icon(HudCanvas &canvas, float cx, float cy, bool receiving, bool fix) {
    constexpr float kHalf = 0.70710678f;  // cos 45°
    constexpr float kTipY = -7.5f;        // 안테나 끝(위성 좌표)
    // 위성 좌표(x = 전지판 쪽, y = 아래가 +, 안테나는 -y) → 화면: +x는 오른쪽 위, -y는 왼쪽 위
    auto at = [&](float x, float y) { return HudPoint{cx + (x + y) * kHalf, cy + (y - x) * kHalf}; };
    const PillIcon icon(canvas, {cx, cy}, !fix);
    const uint32_t color = receiving ? kText : kGray;
    auto rect = [&](float x0, float y0, float x1, float y1) {
        const HudPoint points[4] = {at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)};
        icon.fill(points, 4, color);
    };
    rect(-3.75f, -3.75f, 3.75f, 3.75f);  // 몸체
    rect(-7.0f, -1.25f, 7.0f, 1.25f);    // 전지판 지지대(몸체와 전지판 사이가 보이게)
    rect(-1.25f, kTipY, 1.25f, -3.75f);  // 안테나 기둥
    for (const float side : {-1.0f, 1.0f}) rect(side * 6.25f, -4.75f, side * 12.5f, 4.75f);  // 전지판
    icon.disc(at(0.0f, kTipY), 2.0f, color);
    if (!fix) {
        icon.slash(9.0f, color);
        return;
    }
    constexpr int kSegments = 6;
    constexpr float kBands[2][2] = {{3.0f, 5.0f}, {6.25f, 8.25f}};
    for (const auto &band : kBands) {  // 안테나 끝을 가운데로 한 ±45° 호
        HudPoint points[2 * (kSegments + 1)];
        for (int i = 0; i <= kSegments; ++i) {
            const float angle = (static_cast<float>(i) / kSegments - 0.5f) * (kPiF / 2.0f);
            const float sx = std::sin(angle), sy = -std::cos(angle);
            points[i] = at(band[1] * sx, kTipY + band[1] * sy);
            points[2 * kSegments + 1 - i] = at(band[0] * sx, kTipY + band[0] * sy);
        }
        icon.fill(points, 2 * (kSegments + 1), kText);
    }
}

// 와이파이 부채: 아래 꼭짓점의 점과 그 위 호 셋(45°~135°). 세기만큼 점부터 켜고 나머지 호는
// 흐리게, 가장 약하면 점만 주황. 무선이 아니면(dbm 0) 다 켠다. 끊겼으면 다 회색에 빗금. (cx, apex)는 꼭짓점.
void draw_wifi_icon(HudCanvas &canvas, float cx, float apex, bool online, int dbm) {
    constexpr int kSegments = 8;
    constexpr float kBands[3][2] = {{7.0f, 9.5f}, {12.5f, 15.0f}, {18.0f, kWifiRadius}};
    const int level = !online || dbm == 0 || dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm > kWeakWifiDbm ? 2 : 1;
    const uint32_t lit = !online ? kGray : level <= 1 ? kAmber : kText;
    const PillIcon icon(canvas, {cx, apex - kWifiRadius / 2.0f}, !online);
    icon.disc({cx, apex - 2.5f}, 2.5f, lit);
    for (int band = 0; band < 3; ++band) {
        HudPoint points[2 * (kSegments + 1)];
        for (int i = 0; i <= kSegments; ++i) {
            const float angle = (0.25f + 0.5f * static_cast<float>(i) / kSegments) * kPiF;
            const float c = std::cos(angle), s = std::sin(angle);
            points[i] = {cx + kBands[band][1] * c, apex - kBands[band][1] * s};
            points[2 * kSegments + 1 - i] = {cx + kBands[band][0] * c, apex - kBands[band][0] * s};
        }
        icon.fill(points, 2 * (kSegments + 1), band + 1 < level ? lit : kTrack);
    }
    if (!online) icon.slash(9.5f, kGray);
}

// 오른쪽 위 상태 알약: 녹화 중이면 빨간 점과 REC, ELM327의 OBD 단자, GPS 인공위성(위치를 잡으면 신호 호, 찾는
// 중이면 흰색에 빗금), 와이파이 부채. OBD·GPS·와이파이는 끊기면 회색에 빗금이다. 누르면 네트워크·GPS 카드가 열린다
// (hud_status_touch). 다음 줄 y를 돌려준다.
int draw_status_pill(HudCanvas &canvas, const HudState &hud) {
    constexpr int kWifiW = 30, kItemGap = 12;  // kWifiW ≈ 2·kWifiRadius·sin45°
    const int y = kMargin;
    const int rec_w = hud.recording ? kDot + 6 + kHudBodyFont.width("REC") + kItemGap : 0;
    const int w = 2 * kChipPadX + rec_w + kObdW + kItemGap + kGpsW + kItemGap + kWifiW;
    int x = canvas.width() - kMargin - w;
    canvas.fill_round_rect(x, y, w, kChipH, kChipH / 2.0f, kCard);
    x += kChipPadX;
    const int line = centered_line_top(kHudBodyFont, y, kChipH);
    if (hud.recording) {
        canvas.fill_round_rect(x, y + (kChipH - kDot) / 2, kDot, kDot, kDot / 2.0f, kRed);
        canvas.text(x + kDot + 6, line, "REC", kHudBodyFont, kText);
        x += rec_w;
    }
    draw_obd_icon(canvas, x, y + (kChipH - kObdH) / 2.0f, hud.obd_connected);
    x += kObdW + kItemGap;
    draw_gps_icon(canvas, x + kGpsW / 2.0f + kGpsShift, y + kChipH / 2.0f + kGpsShift, hud.gps_receiving, hud.gps_fix);
    x += kGpsW + kItemGap;
    // 부채 높이(바깥 반지름)를 알약 높이 가운데에
    draw_wifi_icon(canvas, x + kWifiW / 2.0f, y + (kChipH + kWifiRadius) / 2.0f, hud.network_connected,
                   hud.wifi_signal_dbm);
    return y + kChipH + kGap;
}

// 오른쪽 위: 상태 알약, 열려 있으면 네트워크·GPS 카드, 그 아래 문제 칩(panda, 저장 공간, 레이더 앞차)과
// 신호 대기 신호등. CPU 온도는 보드 상태 카드가 색으로 알린다.
void draw_status(HudCanvas &canvas, const HudState &hud, const LeadInfo &lead) {
    const int right = canvas.width() - kMargin;
    int y = draw_status_pill(canvas, hud);
    if (hud.network_card) y = draw_gps_card(canvas, draw_network_card(canvas, y, hud), hud);
    auto warn = [&](const std::string &text, uint32_t color) {
        chip(canvas, right, y, text, color, HudAlign::Right);
        y += kChipH + kGap;
    };
    if (!hud.panda_connected || !hud.panda_healthy) warn("PANDA", kAmber);
    if (hud.storage_full) warn("STORAGE FULL", kAmber);
    if (hud.storage_slow) warn("SD CARD SLOW", kAmber);
    if (lead.radar && !lead.vision) warn(format_text("LEAD %s", lead_text(lead).c_str()), kText);
    if (hud.green_light_alert_armed) draw_traffic_light(canvas, right, y, kChipH);
}

// 아래 가장자리 토크 바: 보낸 토크를 가운데에서 회전 쪽으로 채우고, 운전자 토크를 같은 눈금에
// 하늘색 세로 눈금으로 얹는다. 시스템과 운전자가 서로 미는지 바로 보인다. + = 왼쪽.
void draw_torque_bar(HudCanvas &canvas, const HudState &hud) {
    if (!hud.controller_engaged) return;
    constexpr float kDriverTickMin = 0.05f;  // 이보다 작은 운전자 토크(손을 얹은 정도)는 그리지 않는다
    const float cx = canvas.width() / 2.0f, half = kTorqueBarW / 2.0f;
    const float y = static_cast<float>(canvas.height() - kMargin - kTorqueBarH);
    const bool steering = steering_now(hud);
    canvas.fill_round_rect(cx - half, y, kTorqueBarW, kTorqueBarH, kTorqueBarH / 2.0f,
                           steering ? kTrack : hud_fade(kTrack, 0.5f));
    const float fraction = steering ? hud.steer_torque_fraction : 0.0f;
    const float length = std::fabs(fraction) * half;
    if (length >= 1.0f) {
        // openpilot mici 토크 바처럼 출력 한계의 75%를 넘으면 흰색에서 주황으로. 길이는 최대 토크 눈금 그대로라
        // 한계(steer_torque_max)가 낮으면 바가 끝까지 차지 않는다. + = 왼쪽 조향은 왼쪽으로 찬다.
        const float strain = std::fabs(fraction) / hud.steer_torque_limit_fraction;
        const uint32_t color = mix(kText, kAmber, (strain - 0.75f) * 4.0f);
        canvas.fill_round_rect(fraction > 0.0f ? cx - length : cx, y, length, kTorqueBarH, kTorqueBarH / 2.0f, color);
    }
    const float driver = hud.driver_torque_fraction;
    if (std::fabs(driver) >= kDriverTickMin)
        canvas.fill_round_rect(cx - driver * half - 1.5f, y - 5.0f, 3.0f, kTorqueBarH + 10.0f, 1.5f, kDriverTorque);
}

// 아래 가운데 알림 카드(hud_select_alert). 아래 모서리 카드 사이에 들어간다.
void draw_alert(HudCanvas &canvas, const HudAlertCard &alert) {
    if (alert.empty()) return;
    const int max_w = canvas.width() - 2 * (kMargin + kCornerCardW + kGap);
    const int text_w = std::max(kHudTitleFont.width(alert.title), kHudBodyFont.width(alert.detail));
    const int w = std::clamp(text_w + kAlertTextPad, kAlertMinW, max_w);
    const int x = (canvas.width() - w) / 2, center = canvas.width() / 2;
    const int y = canvas.height() - kMargin - kTorqueBarH - kGap - kAlertH;
    constexpr int kInset = 16;  // 제목 윗선·설명 기준선과 색 막대 끝
    canvas.fill_round_rect(x, y, w, kAlertH, kRadius + 4, kCardStrong);
    canvas.fill_round_rect(x + 12, y + kInset, 4, kAlertH - 2 * kInset, 2.0f, alert_color(alert.level));
    const int title_w =
        canvas.text(center, cap_line(kHudTitleFont, y + kInset), alert.title, kHudTitleFont, kText, HudAlign::Center);
    if (alert.arrow)
        draw_arrow(canvas, center + alert.arrow * (title_w / 2.0f + kAlertArrowGap),
                   y + kInset + cap_glyph(kHudTitleFont).h / 2.0f, kAlertArrowW, 16.0f, alert.arrow, kText);
    canvas.text(center, base_line(kHudBodyFont, y + kAlertH - kInset), alert.detail, kHudBodyFont, kTextSecondary,
                HudAlign::Center);
}

// 왼쪽 열: 조향 중에 하고 있는 조작(차선 변경). 다음 칩이 올 y를 돌려준다.
int draw_maneuver(HudCanvas &canvas, int y, const HudState &hud) {
    if (!steering_now(hud) || hud.lane_change != HudLaneChange::Changing) return y;
    chip(canvas, kMargin, y, "CHANGING LANES", state_color(hud), HudAlign::Left,
         hud.lane_change_direction < 0 ? ChipMark::Left : ChipMark::Right);
    return y + kChipH + kGap;
}

}  // namespace
}  // namespace hud_draw

void HudRenderer::draw(const HudTarget &target, const ParsedModelOutput &output, const ProjectionState &projection,
                       const HudState &hud) {
    using namespace hud_draw;
    const bool known = target.map == map_;
    if (!known) damage_.clear();
    map_ = target.map;
    HudCanvas canvas(target.map, static_cast<int>(target.width), static_cast<int>(target.height),
                     static_cast<int>(target.stride), coverage_, damage_, target.transpose);
    canvas.clear(known);
    tile_shift_ = canvas.tile_shift();
    const LeadInfo lead = lead_info(hud, output);
    draw_scene(canvas, output, projection, hud, lead);
    draw_lane_position(canvas, output, projection, hud.lane_center_offset_m,
                       steering_now(hud) ? state_color(hud) : kText);
    draw_border(canvas, state_color(hud));
    draw_turn_signals(canvas, hud, draw_speed(canvas, hud));
    draw_brake_hold(canvas, hud);
    const int left_y = draw_maneuver(canvas, draw_cruise(canvas, hud), hud);
    draw_system(canvas, hud);
    // 진단 카드는 보드 상태 카드 뒤에: 조작 칩까지 있어 길어지면 위에 겹쳐 보인다
    if (hud.debug_card) draw_debug_card(canvas, left_y, hud);
    // 학습 카드는 오른쪽 열 칩보다 먼저: 칩이 많아 겹치면 경고가 위에 보인다
    draw_learned(canvas, hud);
    draw_status(canvas, hud, lead);
    draw_tpms(canvas, hud);
    draw_calibration(canvas, hud);
    draw_torque_bar(canvas, hud);
    draw_alert(canvas, hud_select_alert(hud, output.valid));
}

bool hud_status_touch(int x, int y, int width) {
    using namespace hud_draw;
    return x >= width - kStatusTouchW && y < kStatusTouchH;
}

bool hud_left_column_touch(int x, int y, int height) {
    using namespace hud_draw;
    return x < kLeftColumnTouchW && y < height - kMargin - kCornerCardH;
}
