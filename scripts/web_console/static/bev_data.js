// 보드의 모델과 controlsd가 발행하는 것을 BEV(bev.js)가 그리는 형태로 옮긴다. 보드는 복사만 한다:
// /api/bev는 BEV가 읽는 필드가 ModelState와 ControlState의 어디에 있는지 알려 주고
// (src/common/ipc_messages.h; 둘이 맞는지는 check_web_console.py가 지킨다), /api/bev/stream은 두 페이로드를
// 발행된 그대로, 새 모델 프레임마다 한 프레임씩 보낸다. 프레임은 16바이트 머리와 그 뒤의 페이로드다. 머리는
// 매직 "BEV1"(u32), ModelState와 ControlState 바이트 수(각 u16), 보드의 CLOCK_BOOTTIME ns(u64)다.
// 페이로드는 보드에 그것이 없거나, 모델이면 새것이 없을 때 0바이트다: 모델이 멈춰도 프레임은 그대로 매초 온다.
//
// scene()은 bev.js가 그리는 것으로, 차량 좌표계다: 미터, x는 앞 범퍼에서 앞으로, y는 왼쪽. 모델의 점은
// 카메라 기준이고 y가 오른쪽이다. 카메라는 controlsd와 HUD가 잡는 대로 범퍼에서 RADAR_TO_CAMERA 뒤에 있다.
// 모델은 이미 차의 중심선에서 보므로(modeld가 camera_offset_m만큼 워프한다) y는 옮길 필요가 없다. 점의 높이는
// 따로 노면 하나로 모은다(scene().road, bev_road.js). 선과 경로의 점은 x, y만 갖고 그 노면 위에 그려진다.
//
// 두 자차 차선선은 controlsd의 플래너가 보는 대로 그린다: 같은 차선선 필터(lane_filter.js)에 캡처 시각과
// controlsd의 속도·측정 곡률로 거른다. 모델 자체의 차선선도 함께 남는다(scene().lanes raw).

import {t} from "./i18n.js";
import {clamp} from "./bev_math.js";
import {RADAR_TO_CAMERA} from "./bev_odometry.js";
import {FLAT, roadProfile, roadSlope} from "./bev_road.js";
import {LaneLineFilter} from "./lane_filter.js";
import {api} from "./ui.js";

const MAGIC = 0x31564542;
const HEADER = 16;
const TRAJECTORY = 33;
// openpilot T_IDXS: 차가 각 계획 점에 있게 되는 시각, s
const T_IDXS = Array.from({length: TRAJECTORY}, (_, i) => 10 * (i / (TRAJECTORY - 1)) ** 2);
// openpilot X_IDXS(float32, model_output.h model_x_idx): 차선·도로 경계 점의 앞 거리, m. ModelState는 그 점의 y, z만 싣는다
const X_IDXS = Array.from({length: TRAJECTORY}, (_, i) => Math.fround(192 * (i / (TRAJECTORY - 1)) ** 2));
const LINE_X = X_IDXS.map((x) => x - RADAR_TO_CAMERA);   // 차선·도로 경계 점의 범퍼에서 앞 거리, m
// 선이 카메라 화면에 막 들어온 곳의 점 셋(범퍼 앞 3.2~7.7, 5.2~10.5, 7.7~13.7 m, 옆으로 먼 선일수록 멀다): bev_memory.js가
// 남겨 두었다가 그보다 가까운 곳을 그린다
const SEEN = {ego: [5, 6, 7], outer: [6, 7, 8], edge: [7, 8, 9]};
// 길의 모양을 모으는 점, 범퍼 앞 7.7~89 m: 더 가까운 노면의 기울기는 모델이 실제의 0.4배로만 낸다(bev_road.js RoadMap)
export const SHAPE = LINE_X.slice(7, 23);
// 노면 높이(bev_road.js)에서 경로의 무게: 확실한 선(확률·신뢰도 1)의 10분의 1이라 선이 다 흐릴 때만 노면을 정한다
const PATH_HEIGHT_WEIGHT = 0.1;
const LEAD_PROBABILITY = 0.5;           // model_output.h kLeadProbabilityThreshold (check_web_console.py)
export const LANE_SURE = 0.5;           // 차로 폭을 재려면 두 자차 차선선 모두 이만큼 확실해야 한다(bev.js도 쓴다)
const LANE_WIDTH_INDEX = 6;             // hud_scene.cc kLaneRulerIndex: 카메라에서 6.75 m
// hud_scene.cc draw_scene: 차선선과 경로는 계획이 닿는 데까지, 10~100 m
const DRAW = {min: 10, max: 100};
const PLAN_NOW_INDEX = 2;               // 계획의 현재 속도: 첫 점의 잡음을 지난 0.04 s 지점
const GAS_PRESS_HORIZON = 1;            // controls_tick.cc가 출발 알림에 넣는 gas_press_probs[1], 2 s 후
const DRIVE_GEAR = 5;                   // can_frame.h kGearDrive: 출발 알림은 D에서만 본다
const REVERSE_GEAR = 7;                 // can_frame.h kGearReverse: 자차의 후진등
const STEER_MAX = 384;                  // hyundai_can.h kHyundaiSteerMax: normalized_output·steer_torque_limit의 눈금
export const HISTORY_S = 10;            // 출발 알림 카드가 입력을 얼마나 남겨 두는지
export const DEPARTURE_ALERT = {none: 0, leadDeparted: 1, greenLight: 2};  // ipc_messages.h DepartureAlertType
// 앞차 카드: 최근 LEAD_HISTORY_S 동안 앞차의 거리와 자차 대비 상대 속도를 모델, 광류(속도만), modeld의
// 앞차 추적(둘을 융합한 것)에서 가져와 모델 자체 거리의 추세와 견준다. 추세는 앞차 하나의 ±half s에 맞춘
// 직선이다(끊김 없이, jump m보다 큰 튐 없이, 양 끝에서 edge s 안까지 닿는 points 프레임 이상).
// docs/lead-flow.md가 이들을 검증하는 방식대로다. 추세는 half s 늦게 알게 된다.
export const LEAD_HISTORY_S = 20;
const TREND = {half: 2, jump: 4, points: 60, edge: 0.1};
// 화면에 "멈췄다"고 알리는 나이. 제어기가 계획을 버리는 나이(control_params.h kModelTimeoutS 0.25 s)나 서버가 상태를
// 읽을 때 믿는 나이(state_layout.py <STRUCT>_MAX_AGE_S)와는 다른 물음이라 값이 다르다.
const MODEL_STALE_S = 0.5, CONTROL_STALE_S = 1.0;
const RETRY_MS = [500, 5000];
// 스트림이 이만큼 조용하면 끊긴 것으로 보고 다시 연결한다. 서버는 모델이 멈춰도 1초마다 보내므로
// (bev_stream.BEV_IDLE_S) 조용하다는 것은 보드나 연결이 사라졌다는 뜻이다. 그대로 기다리면 화면이 '정상'으로 멈췄다.
const STREAM_SILENCE_MS = 3000;
// 이 페이지가 읽는 필드. 그중 하나라도 위치를 알려 주지 않는 서버는 페이지보다 오래됐거나 새것이다
const NEEDS = {
  model: ["size", "capture_timestamp_ns", "model_timestamp_ns", "valid", "plan", "lanes", "lane_probabilities", "road_edges", "road_edge_stds",
          "lead", "pose", "calibration", "camera_offset_m", "camera_height_m", "gas_press_probs", "lead_flow", "lead_track"],
  control: ["size", "timestamp_ns", "enabled", "engaged", "active", "steering_fault", "left_blinker", "right_blinker", "gear",
            "desired_curvature", "actual_curvature",
            "normalized_output", "departure_alert_type", "green_light_alert_armed", "hud_flags", "ego_speed_kph",
            "steer_torque_limit"],
  hud_flags: ["Laneless", "Action", "SoftDisabling", "SteerPaused", "BrakeLights"],
};


// 페이로드 하나를 읽는 도구(리틀 엔디안). seconds는 ns(u64) 시각을 초로.
function reader(bytes) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  return {view, f32: offset => view.getFloat32(offset, true), u32: offset => view.getUint32(offset, true),
          seconds: offset => Number(view.getBigUint64(offset, true)) * 1e-9};
}

// 모델 점 xs, ys의 [[x, y(, speed)], ...]. HUD가 그것들로 띠를 그리듯, 유한하고 x가 커지며 reach(모델 x)보다
// 멀지 않은 점만.
function linePoints(xs, ys, reach, speeds = null) {
  const points = [];
  let last = -Infinity;
  for (let i = 0; i < xs.length; i++) {
    const x = xs[i], y = ys[i];
    if (!Number.isFinite(x) || !Number.isFinite(y) || x > reach || x <= last) break;
    points.push(speeds ? [x - RADAR_TO_CAMERA, -y, speeds[i]] : [x - RADAR_TO_CAMERA, -y]);
    last = x;
  }
  return points;
}

// 선의 SEEN 점들. 그려지는 데(reach)가 그보다 짧아도 있다.
const seenPoints = (kind, ys) => SEEN[kind].map((i) => [LINE_X[i], -ys[i]]);

// offset에 있는 IpcLanePoint(y, z) 배열을 X_IDXS 위의 x, y, z로.
function lanePointsAt(view, offset) {
  const column = (k) => Array.from({length: TRAJECTORY}, (_, i) => view.getFloat32(offset + 8 * i + 4 * k, true));
  return [X_IDXS, column(0), column(1)];
}

// offset에 있는 IpcPoint 배열의 x, y, z.
function pointsAt(view, offset) {
  const xs = [], ys = [], zs = [];
  for (let i = 0; i < TRAJECTORY; i++) {
    xs.push(view.getFloat32(offset + 12 * i, true));
    ys.push(view.getFloat32(offset + 12 * i + 4, true));
    zs.push(view.getFloat32(offset + 12 * i + 8, true));
  }
  return [xs, ys, zs];
}

// 모델의 노면(bev_road.js) {road, slope, ahead}, road는 그려지는 데(reach, 모델 x)까지: 네 차선선은 확률, 두 도로 경계는
// 신뢰도(1 - std), 경로는 PATH_HEIGHT_WEIGHT를 무게로 한다. 경로는 유한하고 앞으로 가는 점까지만 본다(정차 중이면 범퍼를
// 덮지 않아 빠진다).
function roadOf(lanes, lines, edges, edgeLines, [px, , pz], reach) {
  let n = 0;
  while (n < TRAJECTORY && Number.isFinite(px[n]) && Number.isFinite(pz[n]) && (n === 0 || px[n] > px[n - 1])) n++;
  const sources = [
    ...lines.map(([, , zs], i) => ({xs: LINE_X, zs, weight: lanes[i].probability})),
    ...edgeLines.map(([, , zs], i) => ({xs: LINE_X, zs, weight: clamp(1 - edges[i].std, 0, 1)})),
    {xs: px.slice(0, n).map((x) => x - RADAR_TO_CAMERA), zs: pz.slice(0, n), weight: PATH_HEIGHT_WEIGHT},
  ];
  const {xs, hs} = roadProfile(sources, SHAPE);
  return {road: roadProfile(sources, LINE_X.filter((x, i) => x > 0 && X_IDXS[i] <= reach)), slope: roadSlope(sources), ahead: {xs: xs.slice(1), hs: hs.slice(1)}};
}

// 각 점에서 계획의 속도(m/s)를 T_IDXS에 걸친 위치로 구한다. 모델 자체의 속도 출력(ModelState에 없음)과
// 비교하면 2 s에서 0.04 m/s, 4 s에서 0.07 m/s 어긋나고(중앙값, 2026-10-04 주행), 보드의 U16 모델도 이를
// 지킨다(4 s까지 fp32와 상관 0.997).
function planSpeeds(view, offset) {
  const at = (i, k) => view.getFloat32(offset + 12 * i + 4 * k, true);
  return T_IDXS.map((_, i) => {
    const a = Math.max(0, i - 1), b = Math.min(TRAJECTORY - 1, i + 1);
    return Math.hypot(at(b, 0) - at(a, 0), at(b, 1) - at(a, 1)) / (T_IDXS[b] - T_IDXS[a]);
  });
}

// ModelState 페이로드(bytes) 하나를 layout이 알려 준 위치에서 읽는다.
function readModel(at, bytes) {
  const {view, f32, u32, seconds} = reader(bytes);
  const planEnd = f32(at.plan + 12 * (TRAJECTORY - 1));
  const reach = Number.isFinite(planEnd) ? clamp(planEnd, DRAW.min, DRAW.max) : DRAW.max;
  const speeds = planSpeeds(view, at.plan);
  const plan = pointsAt(view, at.plan);
  const lines = [0, 1, 2, 3].map((i) => lanePointsAt(view, at.lanes + 8 * TRAJECTORY * i));
  const edgeLines = [0, 1].map((i) => lanePointsAt(view, at.road_edges + 8 * TRAJECTORY * i));
  const lanes = lines.map(([xs, ys], i) => ({probability: f32(at.lane_probabilities + 4 * i), points: linePoints(xs, ys, reach),
                                             seen: seenPoints(i === 1 || i === 2 ? "ego" : "outer", ys)}));
  const edges = edgeLines.map(([xs, ys], i) => ({std: f32(at.road_edge_stds + 4 * i), points: linePoints(xs, ys, reach),
                                                 seen: seenPoints("edge", ys)}));
  const lead = at.lead, flow = at.lead_flow, track = at.lead_track, pose = at.pose, mount = at.calibration;
  return {
    stamp: view.getBigUint64(at.model_timestamp_ns, true),
    captured: seconds(at.capture_timestamp_ns),
    valid: u32(at.valid) !== 0,
    path: linePoints(plan[0], plan[1], reach, speeds),
    planNow: speeds[PLAN_NOW_INDEX],
    planEnd,
    gas: f32(at.gas_press_probs + 4 * GAS_PRESS_HORIZON),
    lanes, reach,
    egoLines: [lines[1], lines[2]],     // 차선선 필터(BevStream)에 넣을 자차 차선선의 모델 점
    edges,
    ...roadOf(lanes, lines, edges, edgeLines, plan, reach),
    laneWidth: laneWidth(lanes, lines[1][1], lines[2][1]),
    lead: u32(lead)
      ? {probability: f32(lead + 4), x: f32(lead + 8), y: f32(lead + 12), speed: f32(lead + 16), accel: f32(lead + 20)} : null,
    // LeadFlowState: 약 0.5 s 동안 앞차의 확대율(1/s, +면 가까워진다)과 그것을 구한 모델 거리
    // (m, 카메라 기준)
    flow: u32(flow + 8) ? {rate: f32(flow + 20), x: f32(flow + 28)} : null,
    // LeadTrackState: 모델 거리와 광류를 융합한 값(카메라에서 m, m/s, -면 가까워진다)
    track: u32(track) ? {x: f32(track + 8), relative: f32(track + 12)} : null,
    // 실제 영상(bev_camera.js)이 쓰는 것: 이 프레임의 롤 속도와 요 레이트(PoseState rot[0]·rot[2], 기기 좌표라 오른쪽이 +)와
    // 카메라 장착(CalibrationState rpy rad, 높이 m, 차 중심선에서 왼쪽으로 벗어난 거리 m)
    camera: {rollRate: u32(pose) ? f32(pose + 16) : NaN, yawRate: u32(pose) ? -f32(pose + 24) : NaN,
             roll: f32(mount + 8), pitch: f32(mount + 12), yaw: f32(mount + 16),
             height: f32(at.camera_height_m), offset: f32(at.camera_offset_m)},
  };
}

// LANE_WIDTH_INDEX에서 두 자차 차선선 사이의 폭. 둘 다 확실하지 않으면 NaN.
function laneWidth(lanes, left, right) {
  return lanes[1].probability >= LANE_SURE && lanes[2].probability >= LANE_SURE
    ? right[LANE_WIDTH_INDEX] - left[LANE_WIDTH_INDEX] : NaN;
}

const limitFraction = raw => raw > 0 ? Math.min(Math.max(raw / STEER_MAX, 0.1), 1) : 1;

// ControlState 페이로드 하나.
function readControl(at, flags, bytes) {
  const {view, f32, u32} = reader(bytes);
  const hud = u32(at.hud_flags), flag = name => (hud >>> flags[name] & 1) === 1;
  return {
    stamp: view.getBigUint64(at.timestamp_ns, true),
    enabled: u32(at.enabled) !== 0, engaged: u32(at.engaged) !== 0, active: u32(at.active) !== 0,
    // HUD가 빨강으로 그리는 상태: 조향 결함, 3초 뒤 해제 예고
    alarm: u32(at.steering_fault) !== 0 || flag("SoftDisabling"),
    laneless: flag("Laneless"), action: flag("Action"), paused: flag("SteerPaused"), braking: flag("BrakeLights"),
    output: f32(at.normalized_output), speedKph: f32(at.ego_speed_kph),
    // 컨트롤러 출력 한계 / STEER_MAX(hud_state.cc와 같다). 0은 그 값을 싣기 전 녹화라 한계가 STEER_MAX였다
    limit: limitFraction(view.getInt32(at.steer_torque_limit, true)),
    desired: f32(at.desired_curvature), actual: f32(at.actual_curvature),
    alert: u32(at.departure_alert_type), armed: u32(at.green_light_alert_armed) !== 0,
    drive: view.getInt32(at.gear, true) === DRIVE_GEAR, reverse: view.getInt32(at.gear, true) === REVERSE_GEAR,
    left: u32(at.left_blinker) !== 0, right: u32(at.right_blinker) !== 0,
  };
}

const ageOf = (now, stamp) => stamp ? Number(now - stamp) / 1e9 : Infinity;

// 모델이 본 앞차의 상대 속도(m/s). 모델은 자차 속도도 영상으로 짐작하므로 앞차 속도를 휠 속도(wheel)가 아니라 모델이 짐작한
// 자차 속도(ego, planNow)와 견준다. 비전 크루즈와 같은 식이다(controls_tick.cc model_relative_speed_mps).
export const modelRelative = (lead, ego, wheel) => ego > 3 ? wheel * (lead / ego - 1) : lead - wheel;

// controlsd가 없거나 낡았을 때 scene()이 쓰는 제어 상태(readControl의 꼴)
const NO_CONTROL = {enabled: false, engaged: false, active: false, alarm: false, laneless: false, action: false,
                    paused: false, braking: false, output: 0, speedKph: NaN, desired: NaN, actual: NaN, alert: 0,
                    armed: false, drive: false, reverse: false, limit: 1};

// 보드 시각 now에서 최신 모델·제어 상태(둘 다 null일 수 있다)의 장면:
//   path [[x, y, 계획 속도 m/s]], planNow (m/s), lanes [{probability, points, raw, seen}] ×4 (왼쪽 바깥, 왼쪽,
//   오른쪽, 오른쪽 바깥. controlsd가 도는 동안 자차 차선선의 points는 플래너가 거르는 대로 거른 것이고, raw는
//   모델 자체의 것으로 자차 차선선에만 있다. seen은 SEEN의 점들이다), edges [{std, points, seen}] ×2, laneWidth (m,
//   그려진 차선선 사이, 두 자차 차선선이 다 확실하지 않으면 NaN), road (노면 높이 bev_road.js RoadProfile, 모델이 없으면
//   평평), slope (road의 기울기 bev_road.js roadSlope, 모르면 NaN), ahead ({xs, hs}: SHAPE에서 본 노면의 모양, 모델이 없으면
//   null)
//   lead {x: 앞차 뒷면, y, gap, speed, accel, relative (m/s, 자차 속도가 없으면 null), ttc (s, 가까워지지
//     않으면 Infinity), tracked (x, gap, relative, speed가 앞차 추적에서 온다), raw {x, relative} (모델 자체의
//     것), flow {relative: -x · rate (m/s, 광류에서)} 또는 null} 또는 null
//   leads [{t s, x, v (모델의 것), flow, fx, fv (앞차 추적의 것), trend, level, segment}, ...]: 앞차 카드의
//     최근 LEAD_HISTORY_S, 거리는 자차 범퍼 기준. BevStream이 채운다(BevStream.addLead)
//   state {enabled, engaged, active, alarm (조향 결함이나 해제 예고), steering, laneless, action, output}, speedKph
//   (controlsd가 없으면 NaN)
//   curvature {desired, actual} (1/m, controlsd처럼 +가 오른쪽), controlsd가 없으면 null
//   blinkers {left, right} (둘 다면 비상등), controlsd가 없으면 null. controlsd는 램프가 마지막으로 깜박인
//   뒤 0.5 s 동안 각각을 켜 두므로, 램프가 깜박이는 동안 켜진 채로 있다
//   brakeLights: 자차의 브레이크등(페달을 밟았거나 AUTO HOLD: vehicle_can brake_lights_on), reverse: 후진 기어
//   departure {drive (D 단), armed, alert (DEPARTURE_ALERT), gas (2 s 가속 페달 확률),
//   plan10 (m, 10 s의 모델 x), history [[t s, gas 2 s, plan10]]}: departure_alert.cc가 판단에 쓰는 것
//   camera {t (캡처 시각 s), rollRate (rad/s, 오른쪽이 내려가면 +), yawRate (rad/s, 왼쪽 +), roll, pitch, yaw, height,
//   offset}: 모델의 카메라 장착과 움직임(bev_odometry.js Motion, bev_camera.js), 모델이 없으면 null
//   modelAge, controlAge (s, 없으면 Infinity)
function scene(model, control, now, history = []) {
  const modelAge = model ? ageOf(now, model.stamp) : Infinity;
  const controlAge = control ? ageOf(now, control.stamp) : Infinity;
  const live = control && controlAge <= CONTROL_STALE_S ? control : null;
  const c = live || NO_CONTROL;
  const speed = c.speedKph / 3.6;
  const shown = model && model.valid ? model : null;
  const lead = shown && shown.lead;
  const seen = lead && lead.probability >= LEAD_PROBABILITY && Number.isFinite(lead.x) && Number.isFinite(lead.speed);
  const flow = seen && shown.flow && Number.isFinite(shown.flow.rate) && Number.isFinite(shown.flow.x) ? shown.flow : null;
  const track = seen && shown.track && Number.isFinite(shown.track.x) && Number.isFinite(shown.track.relative) ? shown.track : null;
  const raw = seen ? {x: lead.x - RADAR_TO_CAMERA, relative: Number.isFinite(speed) ? modelRelative(lead.speed, shown.planNow, speed) : null} : null;
  const x = track ? track.x - RADAR_TO_CAMERA : raw && raw.x, relative = track ? track.relative : raw && raw.relative;
  return {
    modelAge, controlAge, stale: modelAge > MODEL_STALE_S,
    path: shown ? shown.path : [], planNow: shown ? shown.planNow : NaN,
    lanes: shown ? shown.lanes : [], edges: shown ? shown.edges : [],
    laneWidth: shown ? shown.laneWidth : NaN, road: shown ? shown.road : FLAT, slope: shown ? shown.slope : NaN, ahead: shown ? shown.ahead : null,
    lead: seen ? {x, y: -lead.y, gap: Math.max(0, x), accel: lead.accel, relative,
                  speed: track ? (Number.isFinite(speed) ? speed + track.relative : lead.speed) : lead.speed,
                  ttc: relative !== null && relative < -0.1 ? Math.max(0, x) / -relative : Infinity,
                  tracked: !!track, raw, flow: flow ? {relative: -flow.x * flow.rate} : null} : null,
    state: {enabled: c.enabled, engaged: c.engaged, active: c.active, alarm: c.alarm, steering: c.active && !c.paused,
            laneless: c.laneless, action: c.action, output: c.output, limit: c.limit},
    speedKph: c.speedKph,
    camera: shown ? {t: shown.captured, ...shown.camera} : null,
    curvature: Number.isFinite(c.desired) && Number.isFinite(c.actual) ? {desired: c.desired, actual: c.actual} : null,
    blinkers: live ? {left: live.left, right: live.right} : null,
    brakeLights: c.braking, reverse: c.reverse,
    departure: {drive: c.drive, armed: c.armed, alert: c.alert, gas: shown ? shown.gas : NaN,
                plan10: shown ? shown.planEnd : NaN, history},
  };
}

// rows[i] 앞차의 모델 거리에 ±TREND.half s 동안 맞춘 직선: [기울기 m/s, rows[i] 시각의 level m]. 그 앞차가
// 창을 다 덮지 않으면 NaN (scene().leads).
function trendAt(rows, i) {
  const {t: at, segment} = rows[i];   // t는 번역 함수라 가리지 않는다
  let a = i, b = i;
  while (a > 0 && rows[a - 1].segment === segment && rows[a - 1].t >= at - TREND.half) a--;
  while (b + 1 < rows.length && rows[b + 1].segment === segment && rows[b + 1].t <= at + TREND.half) b++;
  const n = b - a + 1, reach = TREND.half - TREND.edge;
  if (n < TREND.points || rows[a].t > at - reach || rows[b].t < at + reach) return [NaN, NaN];
  let st = 0, sx = 0, stt = 0, stx = 0;
  for (let j = a; j <= b; j++) {
    const dt = rows[j].t - at, x = rows[j].x;
    st += dt; sx += x; stt += dt * dt; stx += dt * x;
  }
  const d = n * stt - st * st;
  if (!(d > 0)) return [NaN, NaN];
  const slope = (n * stx - st * sx) / d;
  return [slope, (sx - slope * st) / n];
}

// 스트림 조각 하나를 STREAM_SILENCE_MS까지만 기다린다. 넘으면 오류로 끝내고, Stream이 응답을 닫고 다시 연결한다.
function silenceLimited(read) {
  let timer;
  const silence = new Promise((_, reject) => {
    timer = setTimeout(() => reject(new Error(t("bev.silent", {seconds: STREAM_SILENCE_MS / 1000}))), STREAM_SILENCE_MS);
  });
  return Promise.race([read, silence]).finally(() => clearTimeout(timer));
}

function concat(a, b) {
  const joined = new Uint8Array(a.length + b.length);
  joined.set(a);
  joined.set(b, a.length);
  return joined;
}

// start()부터 stop()까지 스스로 다시 연결하는 스트림(BevStream, bev_camera.js CameraStream). 실패할 때마다 더 오래
// 기다리고, 한 번 이어지면 처음부터 센다. 물려받는 쪽이 open(signal)(응답), parse(바이트)(읽고 남은 것을 돌려준다),
// closed(오류, 서버가 끝냈으면 null)를 둔다.
export class Stream {
  run = 0;
  abort = null;

  start() {
    if (this.abort) return;
    this.loop(++this.run);
  }

  stop() {
    this.run++;
    if (this.abort) this.abort.abort();
    this.abort = null;
  }

  async loop(run) {
    let wait = RETRY_MS[0];
    while (run === this.run) {
      const abort = this.abort = new AbortController();
      try {
        const response = await this.open(abort.signal);
        if (!response.ok || !response.body) throw new Error(`HTTP ${response.status}`);
        wait = RETRY_MS[0];
        await this.read(response.body.getReader(), run);
        if (run === this.run) this.closed(null);
      } catch (error) {
        if (run !== this.run) return;
        this.closed(error);
      } finally {
        // 읽다 실패해도(잘못된 프레임) 그 응답을 닫는다: 열린 채 두면 다시 연결할 때마다 연결이 하나씩
        // 쌓여 브라우저의 호스트당 연결(6개)을 다 쓰고 콘솔의 다른 요청까지 멈춘다
        abort.abort();
      }
      if (run !== this.run) return;
      await new Promise((resolve) => setTimeout(resolve, wait));
      wait = Math.min(2 * wait, RETRY_MS[1]);
    }
  }

  async read(reader, run) {
    let pending = new Uint8Array(0);
    for (;;) {
      const {value, done} = await silenceLimited(reader.read());
      if (done || run !== this.run) return;
      pending = this.parse(pending.length ? concat(pending, value) : value);
    }
  }
}

// 최근 seconds 동안의 행, 오래된 것부터. timeOf(행)이 그 시각(s)이고, 시각이 거꾸로 가면(보드 재부팅) 처음부터
// 다시 쌓는다.
class Recent {
  constructor(seconds, timeOf) {
    Object.assign(this, {seconds, timeOf});
    this.rows = [];
  }

  add(row) {
    const rows = this.rows, time = this.timeOf(row);
    if (rows.length && time < this.timeOf(rows[rows.length - 1])) rows.length = 0;
    rows.push(row);
    this.trim(time);
  }

  // now보다 seconds 넘게 오래된 행을 버린다
  trim(now) {
    while (this.rows.length && this.timeOf(this.rows[0]) < now - this.seconds) this.rows.shift();
  }
}

// BEV 탭이 보이는 동안의 스트림: 프레임마다 onScene(scene()), 알릴 내용이 바뀌면 onStatus({state, text}). state는
// good(모델과 controlsd가 다 온다), warn(모델만), bad(끊김, 모델 없음·멈춤), wait(연결 중)이다. 연결할 때마다 필드
// 위치(/api/bev)부터 다시 받는다: 서버가 다시 뜨며 배치가 바뀌었으면 옛 위치로 읽지 않는다.
export class BevStream extends Stream {
  constructor({onScene, onStatus}) {
    super();
    Object.assign(this, {onScene, onStatus});
    this.layout = null;
    this.model = this.control = null;
    this.arrivals = new Recent(1, (time) => time);              // 모델 프레임이 페이지에 온 시각, s
    this.history = new Recent(HISTORY_S, (row) => row[0]);      // 모델 프레임의 [t s, gas 2 s, plan10]
    this.leads = new Recent(LEAD_HISTORY_S, (row) => row.t);    // 앞차 카드의 행(scene().leads), 모델 프레임마다 하나
    this.segment = 0;                   // 행이 어느 앞차의 것인지(추세 맞춤은 한 앞차 안에서만)
    this.laneFilters = [new LaneLineFilter(), new LaneLineFilter()];   // 자차 차선선, 플래너의 것처럼
    this.said = "";
  }

  status(state, text) {
    if (state + text === this.said) return;
    this.said = state + text;
    this.onStatus({state, text});
  }

  async open(signal) {
    this.status("wait", t("bev.connecting"));
    const layout = await api.get("/api/bev", {signal});
    const missing = Object.entries(NEEDS).flatMap(([part, keys]) => keys.filter((key) => !(key in (layout[part] || {}))));
    if (missing.length) throw new Error(t("bev.version_mismatch", {fields: missing.join(", ")}));
    this.layout = layout;
    return fetch("/api/bev/stream", {cache: "no-store", signal});
  }

  closed(error) {
    if (error) this.status("bad", t("bev.disconnected", {error: error.message || error}));
    else this.status("wait", t("bev.reconnecting"));
  }

  parse(pending) {
    let at = 0;
    while (pending.length - at >= HEADER) {
      const head = new DataView(pending.buffer, pending.byteOffset + at, HEADER);
      if (head.getUint32(0, true) !== MAGIC) throw new Error(t("bev.bad_frame"));
      const model = head.getUint16(4, true), control = head.getUint16(6, true), end = at + HEADER + model + control;
      if (end > pending.length) break;
      this.frame(pending.subarray(at + HEADER, at + HEADER + model), pending.subarray(at + HEADER + model, end),
                 head.getBigUint64(8, true));
      at = end;
    }
    return pending.subarray(at);
  }

  // 모델 프레임 하나의 앞차를 앞차 카드(scene().leads)에 넣는다. 행의 trend와 level은 그보다 TREND.half s
  // 뒤의 행들이 들어오면 채워진다. 아직 기다리는 행은 언제나 가장 새로운 것들이다.
  addLead(stamp, lead) {
    const rows = this.leads.rows, last = rows[rows.length - 1];
    const x = lead ? lead.raw.x : NaN;
    if (!lead || !last || !Number.isFinite(last.x) || Math.abs(x - last.x) > TREND.jump) this.segment++;
    this.leads.add({t: stamp, x, v: lead && lead.raw.relative !== null ? lead.raw.relative : NaN, flow: lead && lead.flow ? lead.flow.relative : NaN,
               fx: lead && lead.tracked ? lead.x : NaN, fv: lead && lead.tracked ? lead.relative : NaN,
               trend: undefined, level: undefined, segment: lead ? this.segment : -1});
    let i = rows.length - 1;
    while (i > 0 && rows[i - 1].trend === undefined) i--;
    for (; i < rows.length && rows[i].t <= stamp - TREND.half; i++) {
      [rows[i].trend, rows[i].level] = rows[i].segment < 0 ? [NaN, NaN] : trendAt(rows, i);
    }
  }

  // 자차 차선선을 controlsd의 속도와 측정 곡률(플래너가 받는 그대로, ControlState ego_speed_kph와
  // actual_curvature)로 플래너의 차선선 필터에 거른다. 플래너처럼, 유효하지 않은 모델 프레임은 필터를 건드리지
  // 않는다. controlsd가 없으면 모델의 차선선이 그대로 남고 필터는 처음부터 다시 시작한다.
  filterLanes(model, now) {
    if (!model.valid) return;
    const control = this.control && ageOf(now, this.control.stamp) <= CONTROL_STALE_S ? this.control : null;
    const speed = control ? control.speedKph / 3.6 : NaN, curvature = control ? control.actual : NaN;
    if (!Number.isFinite(speed) || !Number.isFinite(curvature)) {
      for (const filter of this.laneFilters) filter.reset();
      return;
    }
    const filtered = model.egoLines.map(([xs, ys], side) =>
      this.laneFilters[side].update(model.captured, xs, ys, speed, curvature));
    model.egoLines.forEach(([xs], side) => {
      const lane = model.lanes[1 + side];
      model.lanes[1 + side] = {...lane, raw: lane.points, points: linePoints(xs, filtered[side], model.reach), seen: seenPoints("ego", filtered[side])};
    });
    model.laneWidth = laneWidth(model.lanes, filtered[0], filtered[1]);
  }

  frame(model, control, now) {
    const layout = this.layout, fresh = model.length >= layout.model.size;
    let stamp = 0;  // 모델 프레임 시각(s). t는 번역 함수라 쓰지 않는다
    this.control = control.length >= layout.control.size ? readControl(layout.control, layout.hud_flags, control) : null;
    if (fresh) {
      this.model = readModel(layout.model, model);
      this.filterLanes(this.model, now);
      this.arrivals.add(performance.now() / 1000);
      stamp = Number(this.model.stamp) / 1e9;
      this.history.add([stamp, this.model.gas, this.model.planEnd]);
    }
    // 보드가 다시 켜지면 시각이 처음부터 간다: 지난 부팅의 모델은 버린다(두면 나이가 음수라 멈춘 것으로 보이지 않는다)
    if (this.model && now < this.model.stamp) this.model = null;
    const shown = scene(this.model, this.control, now, this.history.rows);
    if (fresh) this.addLead(stamp, shown.lead);
    shown.leads = this.leads.rows;
    this.onScene(shown);
    this.arrivals.trim(performance.now() / 1000);
    // 서버는 controlsd가 멈춰도 마지막 ControlState를 계속 보낸다: 오래된 것은 멈춤으로 알린다
    const note = !this.control ? ` · ${t("bev.no_controlsd")}`
      : shown.controlAge > CONTROL_STALE_S ? ` · ${t("bev.controlsd_stalled")}` : "";
    if (!this.model) this.status("bad", t("bev.no_model") + note);
    else if (shown.stale) this.status("bad", t("bev.model_stalled", {seconds: Math.round(shown.modelAge)}) + note);
    else this.status(note ? "warn" : "good", t("bev.model_rate", {hz: this.arrivals.rows.length}) + note);
  }
}
