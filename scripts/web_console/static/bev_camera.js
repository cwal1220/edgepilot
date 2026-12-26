// BEV의 실제 영상(docs/bev-camera.md): 카메라가 찍은 길을 BEV 장면에 입힌다. 차 뒤에 놓은 가상 카메라의 자리는 우리
// 카메라가 몇 초 전에 지나온 곳이라, 그때 찍은 영상을 노면과 길가에 다시 비추면 뒤에서 본 모습이 된다. 신경망도
// 3차원 복원도 쓰지 않고, 보드는 JPEG와 자이로 표본을 보내기만 한다.
//   노면과 사진  차 가까이는 노면(bev_road.js)과 길가의 면에 펴고, 앞차 자리(멀거나 없으면 WALL.far)부터 그 너머는 찍힌
//                사진을 그대로 세운다(bev_gl.js standing). 멀리 있는 차와 건물은 영상만으로는 거리를 몰라, 노면에 펴면
//                길게 늘어나고 언덕에서는 찢어진다.
//   어느 영상을  시점이 있는 자리에서 찍은 영상 하나(주 영상)로 칠하고, 그 영상이 못 본 곳만 다른 영상으로 메운다. 옆 차가
//                조각나지 않는 대신 그 영상을 찍은 때의 자리에 보인다.
//   앞차         주 영상에는 1초 전 자리에 더 크게 찍혀 있다. 그것이 가린 곳은 다른 영상으로 메우고 앞차는 가장 새 영상에서
//                가져오는데, 둘 다 그 속의 앞차가 지금 자리에 제 크기로 서도록 놓는다(placeLead).
//   높은 시점    거의 위에서 내려다보면 서 있는 것은 어느 영상으로도 맞지 않는다: 평평한 노면만 지금 영상으로 칠하고 길가와
//                먼 곳은 배경으로 흐린다(FLAT).
//   자차 차로    점마다 카메라 앞 OWN.best m쯤에 있을 때 본 영상 여럿을 섞는다: 선명하고, 빗방울과 보닛의 반사는 옅어진다.
//   흔들림       영상마다 찍힌 순간 차가 기운 각을 되돌린다(bev_attitude.js): 노면이 화면에 가만히 있다.

import * as THREE from "three";
import {turned, within} from "./bev_attitude.js";
import {concat, LANE_SURE, silenceLimited} from "./bev_data.js";
import {STANDING, SHARED, WALL_FOOT, noWall} from "./bev_gl.js";
import {CROP, LeadShape} from "./bev_lead.js";
import {cameraMatrix, mountAxes, placeOf, RADAR_TO_CAMERA, SETTLE_S} from "./bev_odometry.js";
import {clamp} from "./bev_math.js";
import {t} from "./i18n.js";

const IMAGE_MAGIC = 0x314D4143, GYRO_MAGIC = 0x31525947;   // bev_camera.py CAMERA_CHUNK_MAGIC, GYRO_CHUNK_MAGIC
const CHUNK = 8, HEADER = 48;             // CAMERA_CHUNK, CameraJpegHeader
const GYRO = {count: 8, first: 16, stride: 40, rate: 20};   // ImuBatch와 ImuSample의 자리(state_layout.py가 대조한다)
const RETRY_MS = [500, 5000];
const NO_IMAGE_S = 1.5;                   // 영상이 이만큼 오지 않으면 없다고 알린다
// 영상 LAYERS장을 KEYFRAME_M마다 하나씩 남긴다(가장 새것은 늘 있다): 시점이 범퍼 뒤 13 m까지 내려가도 그 자리의 영상이
// 있다. 1280x720이면 GPU 메모리 약 74 MB다.
const LAYERS = 20, KEYFRAME_M = 0.75;
const REACH_M = KEYFRAME_M * (LAYERS - 3);
const SETBACK_M = 1.4;                    // 시점보다 이만큼 뒤의 영상을 쓴다: 바로 그 자리의 것은 화면 아래쪽 노면을 못 본다
const BESIDE_M = 11;                      // 주 영상이 못 본 곳(차 옆과 뒤)은 카메라 뒤 이만큼의 영상부터 찾는다
// 가장 새것보다 이만큼 넘게 뒤에서 찍은 영상은 쓰지 않는다: 영상이 끊긴 동안 지나온 길은 비워 둔다
const FARTHEST_M = 22;
// 시점의 자리에서 찍은 쓸 만한 영상이 없을 때가 있다. 서행하거나 서 있으면 그 자리의 것은 STALE_S보다 묵었고, 빨리 달리는데
// 영상이 늦게 오면 아직 그 자리의 것이 오지 않았다. 그때는 가장 가까운 것을 그 자리에서 찍은 것처럼 옮겨 쓴다: 시점보다
// NEAR_M의 [뒤로, 앞으로] 안으로. 길가와 옆 차는 옮긴 만큼(정차하면 10 m) 어긋난 자리에 보이고 앞차는 제자리다. 옮기지 않으면
// 시점보다 10 m 앞에서 본 영상은 화면 가운데에 조각처럼 붙고, 한참 뒤에서 본 영상은 기둥과 벽이 휜다.
const STALE_S = 2, NEAR_M = [2, 0.4];
const MOVED_M = [1, 5];                   // 옮긴 거리가 이 사이에서 자차 차로도 주 영상으로 칠하게 바뀐다
// 자차 차로는 점이 카메라 앞 best m일 때의 영상을 가장 좋게 보고, 범퍼 앞 far m에 걸쳐 주 영상으로 돌아간다
const OWN = {best: 8.5, far: [15, 28]};
const LOST_S = 3;                         // 새 영상이 이만큼 오지 않으면 그리지 않는다
// 자차 차로로 칠하는 폭: 자차 경로에서 자차 차선선까지(min~max m, 모르면 usual). 차선은 그 안에서 한 가지로 칠한다
const LANE = {usual: 1.75, min: 1.3, max: 2.3, at: 7};
// 도로 경계 밖의 면: [경계에서 바깥으로, 높이] m. 노면 가장자리는 평평하고 그 밖은 점점 가팔라진다.
const BOWL = [[0, 0], [1.2, 0], [2.2, 0.5], [3.4, 1.6], [5, 3.6], [8, 8], [14, 16], [30, 34]];
// 시점이 eyeHeight m보다 높으면 평평하게 칠한다. 노면은 앞으로 far m에 걸쳐, 옆으로는 그릇 높이 side m에 걸쳐 흐려진다.
const FLAT = {eyeHeight: 6, far: [32, 58], side: [0.5, 8]};
// 도로 경계는 카메라 앞 이 거리의 것을 지나온 길에 남긴다. 그보다 앞은 지금 모델의 경계다.
const EDGE = {ahead: 8, min: 2.2, max: 13, smooth: 0.12, every: 1, keep: 60, widen: 0.3};
const STATIONS = [...range(-24, 0, 2), ...range(0, 30, 1.5), ...range(30, 102, 6)];
// 사진이 서는 곳, 범퍼 앞 m. 가까울수록 차와 건물이 찍힌 그대로고, 멀수록 노면이 길게 펴진다: 보통 far, 더 가까운 앞차가
// 있으면 그 자리(near까지). 옮길 때는 ease초에 걸쳐 옮긴다
const WALL = {near: 2.5, far: 15, ease: 0.4};
// 이 거리(m) 안의 앞차만 다룬다(다루던 앞차는 lost까지). 더 멀면 주 영상 속 모습 그대로도 크기가 비슷하다. jump보다 많이
// 옮겨 갔으면 다른 차고, 옆자리는 프레임마다 smooth만큼 새 값으로 간다
const LEAD = {near: 1, far: 45, lost: 50, jump: 12, smooth: 0.15};
const OLDER = 0.02;                       // 둘레를 메울 영상을 고를 때 1 m 전의 것이 지는 값
const LEAD_KEEP_S = 3;                    // 늦게 온 영상도 찍힌 때의 앞차 자리를 찾는다
// 영상에서 앞차(bev_lead.js)가 가린 것으로 볼 둘레의 여유, m
const LEAD_ROOM = {side: 0.2, over: 0.15, under: 0.2};
// 승합차와 SUV는 뒷유리 위 모서리가 지붕으로 잡히기 쉽다: 그 위로 지붕과 짐대가 더 있다. 승용차 지붕(from m)보다 높은 만큼,
// max m까지 더 높게 본다
const TALL = {from: 1.4, max: 0.25};
// 노면에서 이 높이(from m)를 지나며 길가의 면이 아니라 사진의 카메라 앞 away m쯤에 있는 것(표지, 가로등, 건물)으로 본다
const HIGH = {from: [5, 20], away: 70};
export const BONNET_ROW = [0.744, 0.762];        // 이 아래(영상 높이의 비율)는 보닛이다

function range(from, to, step) {
  return Array.from({length: Math.round((to - from) / step)}, (_, i) => from + i * step);
}

// 노면·길가와 세운 사진. aAcross는 자차 경로에서 옆으로(m), aRise는 노면에서의 높이(m)다. uBackdrop이 1이면 정점은 방향만 주고
// 벽의 점을 본다. 점마다 영상 하나하나에서 볼 자리와 값(cost, 작을수록 낫다)을 구해 가장 나은 것들을 섞는다.
const SURFACE = [`
  attribute float aAcross; attribute float aRise;
  uniform float uFlat; uniform float uBackdrop;
  ${STANDING}
  varying vec3 vPlace; varying float vNear; varying float vAcross; varying float vRise;
  void main() {
    vec4 world = modelMatrix * vec4(position, 1.0);
    world.z += aRise * (1.0 - uFlat);
    vNear = uBackdrop > 0.5 ? 0.0 : drawnIn(world.xyz);
    vPlace = uBackdrop > 0.5 ? world.xyz : standing(world.xyz);      // where it is drawn
    vAcross = aAcross; vRise = aRise;
    gl_Position = projectionMatrix * viewMatrix * vec4(vPlace, 1.0);
  }`, `
  uniform highp sampler2DArray uImages; uniform vec2 uSize;
  uniform mat4 uCamera[${LAYERS}]; uniform vec4 uLead[${LAYERS}]; uniform float uCost[${LAYERS}];
  uniform vec4 uK; uniform vec3 uBackground; uniform float uBackdrop; uniform float uFlat; uniform float uOwn; uniform vec2 uLane;
  uniform int uMain; uniform int uLatest; uniform int uRound;
  uniform mat4 uNewest; uniform vec4 uThen; uniform mat4 uAround; uniform vec2 uGap;
  ${STANDING}
  varying vec3 vPlace; varying float vNear; varying float vAcross; varying float vRise;

  vec3 look(int i, vec2 p) { return texture(uImages, vec3(p / uSize, float(i))).rgb; }
  // Where a camera sees the thing drawn at q: px, and above 0 if it is in front. The thing is on the ray from uFrom through q,
  // which is near times as far along it (1: the thing is at q, 0: endlessly far)
  vec3 seen(mat4 camera, vec3 q, float near) {
    vec3 c = (camera * vec4(q - (1.0 - near) * uFrom, near)).xyz;
    return vec3(c.xy / c.z * uK.xy + uK.zw, c.z);
  }
  // How good a spot of an image is: 0 at its rim and on the bonnet
  float usable(vec2 p) {
    vec2 q = p / uSize;
    float corner = 1.0 - smoothstep(-0.35, 0.0, (p.x - uSize.x) / 150.0 + (q.y - 0.6) * uSize.y / 150.0);
    return smoothstep(0.0, 0.03, q.x) * smoothstep(0.0, 0.03, 1.0 - q.x) * smoothstep(0.0, 0.02, q.y)
         * (1.0 - smoothstep(${BONNET_ROW[0]}, ${BONNET_ROW[1]}, q.y)) * corner;
  }
  // 0 well inside the image, up to 2 at its rim: another image takes over there without a hard seam
  float rim(vec2 p) {
    vec2 q = p / uSize;
    return 2.0 - 2.0 * smoothstep(0.0, 0.12, min(min(q.x, 1.0 - q.x), min(q.y, ${BONNET_ROW[1]} - q.y)));
  }
  // How far outside the lead (left, top, right, bottom px) a spot is, in widths of the lead
  float outside(vec4 lead, vec2 p) {
    vec2 off = max(lead.xy - p, p - lead.zw);
    return lead.z > lead.x ? max(off.x, off.y) / (lead.z - lead.x) : 1e3;
  }

  vec3 color; float total, known;
  void put(int i, vec3 p, float share) {
    share *= p.z > 0.8 ? usable(p.xy) : 0.0;
    color = mix(color, look(i, p.xy), share);
    total = max(total, share);
    known = max(known, share);
  }

  void main() {
    vec3 way = normalize(vPlace - cameraPosition), q = vPlace;
    if (uBackdrop > 0.5) q = cameraPosition + way * (uWall - cameraPosition.x) / max(way.x, 0.3);
    // Things are on the road and its sides; higher up nothing is known, and they are taken to be at the usual distance
    float high = smoothstep(${HIGH.from[0].toFixed(1)}, ${HIGH.from[1].toFixed(1)}, vRise) * (1.0 - uFlat);
    float near = mix(vNear, (uWall - uFrom.x) / ${HIGH.away.toFixed(1)}, max(high, uBackdrop));
    float x = uFrom.x + (q.x - uFrom.x) / max(vNear, 0.01);
    float upright = step(vNear, ${WALL_FOOT});     // 1 on the standing photo, 0 on the road and its sides
    float ground = (1.0 - upright) * (1.0 - smoothstep(0.02, 0.3, vRise)), side = vAcross > 0.0 ? uLane.x : uLane.y;
    // Where the lead covers the main image: it stood there about a second ago
    vec3 m = seen(uCamera[uMain], q, near);
    float off = m.z > 0.8 ? outside(uLead[uMain], m.xy) : 1e3, shut = 1.0 - smoothstep(0.0, 0.08, off);
    float lane = uOwn * ground * (1.0 - smoothstep(side + 0.12, side + 0.5, abs(vAcross)))
               * max(shut, 1.0 - smoothstep(${OWN.far[0].toFixed(1)}, ${OWN.far[1].toFixed(1)}, x));
    vec2 at[${LAYERS}]; float use[${LAYERS}]; float key[${LAYERS}];
    float best = 1e9;
    known = total = 0.0;
    for (int i = 0; i < ${LAYERS}; i++) {
      use[i] = 0.0;
      if (uCost[i] > 1e5) continue;
      vec3 p = seen(uCamera[i], q, near);
      if (p.z < 0.8) continue;
      float clear = i == uMain ? 1.0 - shut : smoothstep(0.0, 0.08, outside(uLead[i], p.xy)), good = usable(p.xy);
      known = max(known, good);
      good *= clear;
      if (good < 0.04) continue;
      at[i] = p.xy; use[i] = good;
      // the main image first, then its neighbours; in the own lane several images that had the spot at the best distance
      float far = p.z - ${OWN.best.toFixed(1)};
      key[i] = mix((uCost[i] + rim(p.xy)) / 0.13, max(far / 0.6, -far / 2.0), lane) + 15.0 * (1.0 - clear);
      best = min(best, key[i]);
    }
    vec3 sum = vec3(0.0);
    for (int i = 0; i < ${LAYERS}; i++) {
      if (use[i] <= 0.0) continue;
      float w = use[i] * exp(best - key[i]);
      if (w < 0.004) continue;
      sum += w * look(i, at[i]);
      total += w;
    }
    color = total > 0.0 ? sum / total : vec3(0.0);
    if (uFlat < 0.5) {
      // There, and a little round it, the image that fits best round the lead. The road it saw before its lead (at uGap.x) stays
      // where it is; from the lead of now (at uGap.y) on it is laid so that the two leads are one. The road between was never
      // seen: it becomes the road close behind the lead
      float road = clamp((uGap.y - 1.0 - x) / max(uGap.y - uGap.x, 5.0), 0.0, 1.0);
      put(uRound, mix(seen(uAround, q, 1.0), seen(uCamera[uRound], q, near), road), 1.0 - smoothstep(0.0, 0.12, off));
      // Then the lead itself from the newest image
      vec3 n = seen(uNewest, q, 1.0);
      put(uLatest, n, 1.0 - smoothstep(0.0, 0.12, outside(uThen, n.xy)));
    }
    float shown = smoothstep(0.04, 0.6, known) * smoothstep(0.0, 0.02, total);
    if (uBackdrop > 0.5 && (shown == 0.0 || uFlat > 0.5)) discard;
    shown *= 1.0 - uFlat * (1.0 - (1.0 - smoothstep(${FLAT.far[0].toFixed(1)}, ${FLAT.far[1].toFixed(1)}, vPlace.x))
                                 * (1.0 - smoothstep(${FLAT.side[0].toFixed(1)}, ${FLAT.side[1].toFixed(1)}, vRise)));
    gl_FragColor = vec4(mix(linearToOutputTexel(vec4(uBackground, 1.0)).rgb, color, shown), 1.0);
  }`];

// 카메라 영상 층: BEV 장면에 넣을 object와, 영상(addImage)·장면(track, update)·시점(aim)을 받아 그것을 바꾸는 일. motion은 차의
// 움직임(bev_odometry.js Motion)이고, 장면은 거기에 먼저 넣는다.
export class CameraLayer {
  constructor(renderer, background, motion) {
    this.renderer = renderer;
    this.motion = motion;
    this.images = null;
    this.shape = new LeadShape();
    this.crop = null;                     // 앞차 둘레를 잘라 읽는 작은 캔버스
    this.restart();
    const one = (value) => ({value}), each = (make) => one(Array.from({length: LAYERS}, make));
    const shared = this.uniforms = {
      uImages: one(null), uSize: one(new THREE.Vector2(1, 1)), uK: one(new THREE.Vector4()), uBackground: one(background),
      uCamera: each(() => new THREE.Matrix4()), uLead: each(() => new THREE.Vector4()), uCost: each(() => 1e6),
      uMain: one(0), uLatest: one(0), uRound: one(0),
      uNewest: one(new THREE.Matrix4()), uThen: one(new THREE.Vector4()),
      uAround: one(new THREE.Matrix4()), uGap: one(new THREE.Vector2()),
      uFlat: one(0), uOwn: one(1), uLane: one(new THREE.Vector2(LANE.usual, LANE.usual)),
      uWall: SHARED.uWall, uFrom: SHARED.uFrom};
    const material = (backdrop, options) => new THREE.ShaderMaterial({
      uniforms: {...shared, uBackdrop: {value: backdrop}}, vertexShader: SURFACE[0], fragmentShader: SURFACE[1], ...options});
    this.surface = new THREE.Mesh(surfaceGeometry(), material(0, {side: THREE.DoubleSide}));
    this.backdrop = new THREE.Mesh(new THREE.SphereGeometry(200, 24, 16), material(1, {side: THREE.BackSide, depthTest: false, depthWrite: false}));
    this.backdrop.onBeforeRender = (_, __, camera) => this.backdrop.position.copy(camera.position);
    this.object = new THREE.Group();
    [this.backdrop, this.surface].forEach((mesh, i) => {
      Object.assign(mesh, {frustumCulled: false, renderOrder: i - 10});
      this.object.add(mesh);
    });
    this.object.visible = false;
  }

  // 남긴 것을 모두 버린다: 켤 때, 그리고 거리를 처음부터 다시 셀 때(전의 자리와는 견줄 수 없다).
  restart() {
    this.epoch = this.motion.odometry.epoch;
    this.edges = [];                            // 지나온 길의 도로 경계 [{pose(주행 거리계의 자리), left, right}]
    this.edge = null;                           // 매끈하게 한 지금 경계 [왼쪽, 오른쪽] m
    // 장면마다의 앞차 {t, x, y, z, place(그때의 this.lead)}, 없었으면 x가 NaN. 새것이 끝에 있다
    this.leads = [];
    this.lead = null;                           // 마지막 장면의 앞차를 그릴 자리 {x, y}
    this.wall = WALL.far;                       // 사진이 서는 곳, 범퍼 앞 m
    this.wallAt = -Infinity;                    // 그것을 옮긴 시각, s
    this.clear();
  }

  clear() {
    this.kept = new Array(LAYERS).fill(null);   // 층마다 {t, pose, lead(찍힌 때의 앞차 {x, y, z}나 null)}
    this.latest = -1;
    this.keyframe = null;                       // 마지막으로 남긴 영상의 위치
    this.source = null;                         // 지금 화면을 칠하는 영상
  }

  // 그릴 만한 영상이 있는지: 끊긴 채 LOST_S가 지나면 옛 영상 대신 원래 BEV를 보인다. 영상이 와도 차속이 없으면 놓을 자리를
  // 몰라 받지 못하므로, 멈춰 있는 odometry가 아니라 장면의 시각과 견준다.
  get ready() { return this.latest >= 0 && this.motion.time - this.kept[this.latest].t < LOST_S; }

  // 영상 하나(머리와 ImageBitmap, 닫는 것은 부른 쪽이). 가장 새 층이 앞 키프레임에서 KEYFRAME_M을 못 갔으면 그 층을 덮어쓴다.
  addImage(header, bitmap) {
    const pose = this.motion.odometry.at(header.t);
    if (!pose || !this.mount) return;
    this.resize(header);
    const last = this.latest >= 0 ? this.kept[this.latest] : null;
    const keep = last && (!this.keyframe || Math.hypot(...placeOf(last.pose, this.keyframe)) >= KEYFRAME_M);
    if (keep) this.keyframe = last.pose;
    const layer = !last ? 0 : keep ? (this.latest + 1) % LAYERS : this.latest;
    const source = new THREE.Texture(bitmap);
    source.flipY = false;
    this.renderer.copyTextureToTexture(source, this.images, null, new THREE.Vector3(0, 0, layer));
    source.dispose();
    const lead = this.leadAt(header.t);
    if (lead) this.shape.next(header.t, this.cropOf(bitmap, lead), lead, this.motion.odometry.now.speed);
    this.kept[layer] = {t: header.t, pose, lead};
    this.latest = layer;
  }

  // 영상에서 앞차 둘레(CROP)를 잘라 낸 작은 그림의 RGBA.
  cropOf(bitmap, lead) {
    const {left, right, top, bottom, width, height} = CROP;
    this.crop ||= Object.assign(document.createElement("canvas"), {width, height}).getContext("2d", {willReadFrequently: true});
    const [x0, y0, x1, y1] = this.boxOf(lead, left, right, bottom, top);
    this.crop.clearRect(0, 0, width, height);
    this.crop.drawImage(bitmap, x0, y0, x1 - x0, y1 - y0, 0, 0, width, height);
    return this.crop.getImageData(0, 0, width, height).data;
  }

  // 영상 크기가 처음 정해지거나 바뀌면 배열 텍스처를 새로 잡는다.
  resize(header) {
    const {uK, uSize, uImages} = this.uniforms;
    uK.value.set(header.fx, header.fy, header.cx, header.cy);
    if (this.images && uSize.value.x === header.width && uSize.value.y === header.height) return;
    if (this.images) this.images.dispose();
    this.clear();
    uSize.value.set(header.width, header.height);
    const texture = this.images = uImages.value = new THREE.DataArrayTexture(null, header.width, header.height, LAYERS);
    Object.assign(texture, {minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, generateMipmaps: false, needsUpdate: true});
    texture.source.dataReady = false;         // 자리만 잡고, 층은 영상이 올 때 하나씩 채운다
    this.renderer.initTexture(texture);
  }

  // 캡처 시각 stamp의 앞차 {x, y, z}, 없었으면 null. 영상이 제 장면보다 먼저 왔으면 마지막 장면의 것이다.
  leadAt(stamp) {
    const seen = this.leads.findLast((lead) => lead.t <= stamp + 1e-3);
    return seen && Number.isFinite(seen.x) ? seen : null;
  }

  // 앞차 뒷면에서 가운데 오른쪽으로 from~to, 노면에서 위로 low~high m인 네모가 그것을 찍은 영상에서 차지하는 자리 [왼쪽, 위,
  // 오른쪽, 아래] px. 앞차의 자리는 그 프레임의 모델이 본 것이라 그 순간의 흔들림이 이미 들어 있다: 장착 각 그대로 비춘다.
  boxOf({x, y, z}, from, to, low, high) {
    const {forward, left, up, height, offset} = this.mount, {x: fx, y: fy, z: cx, w: cy} = this.uniforms.uK.value;
    const at = (right, rise) => {
      const c = forward.map((f, i) => f * (x + RADAR_TO_CAMERA) + left[i] * (y - right - offset) + up[i] * (z + rise - height));
      return [c[0] / c[2] * fx + cx, c[1] / c[2] * fy + cy];
    };
    return [...at(from, high), ...at(to, low)];
  }

  // 앞차 {x, y, z}가 그것을 찍은 영상에서 가린 자리, px(boxOf).
  coverOf(lead) {
    const {centre, half, roof} = this.shape, {side, over, under} = LEAD_ROOM;
    return this.boxOf(lead, centre - half - side, centre + half + side, -under, roof + over + clamp(roof - TALL.from, 0, TALL.max));
  }

  // 스트림이 준 장면(bev_data.js scene(), 노면에서 흔들림을 빼기 전) 하나하나. 늦게 올 영상을 위해 앞차의 자리를 남긴다.
  track(scene) {
    if (this.epoch !== this.motion.odometry.epoch) this.restart();
    const camera = this.camera = scene.camera;
    this.mount = this.mountAt({roll: 0, pitch: 0});
    // 영상 속 자리는 모델 자체의 앞차 자리와 노면(흔들림을 빼기 전)으로, 그릴 자리는 거른 거리와 옆자리로 정한다
    const {lead} = scene, on = lead && lead.raw.x > LEAD.near && lead.raw.x < (this.lead ? LEAD.lost : LEAD.far);
    if (on) {
      const before = this.lead && Math.abs(lead.x - this.lead.x) < LEAD.jump ? this.lead.y : lead.y;
      this.lead = {x: lead.x, y: before + LEAD.smooth * (lead.y - before)};
      this.leads.push({t: camera.t, x: lead.raw.x, y: lead.y, z: scene.road.at(lead.raw.x), place: this.lead});
    } else {
      this.lead = null;
      this.leads.push({t: camera.t, x: NaN});
    }
    while (this.leads[0].t < camera.t - LEAD_KEEP_S) this.leads.shift();
  }

  // 차가 {roll, pitch}만큼 기운 순간의 장착: cameraMatrix의 mount.
  mountAt({roll, pitch}) {
    const c = this.camera;
    return {...mountAxes({roll: c.roll + roll, pitch: c.pitch + pitch, yaw: c.yaw}), height: c.height, offset: c.offset};
  }

  // 그릴 장면에 맞춰 면과 사진이 서는 곳을 놓는다.
  update(scene) {
    if (!this.camera) return;
    const {path, lanes} = scene, wall = this.lead ? clamp(this.lead.x, WALL.near, WALL.far) : WALL.far;
    this.wall += (wall - this.wall) * clamp((this.motion.time - this.wallAt) / WALL.ease, 0, 1);
    this.wallAt = this.motion.time;
    this.placeSurface(scene);
    if (!lanes.length) return;
    const [left, right] = [lanes[1], lanes[2]].map(({points, probability}) => {
      return probability > LANE_SURE ? clamp(Math.abs(lineAt(points, LANE.at) - (lineAt(path, LANE.at) || 0)), LANE.min, LANE.max) : LANE.usual;
    });
    this.uniforms.uLane.value.lerp(new THREE.Vector2(left, right), EDGE.smooth);
  }

  // 노면과 길가의 면. 가로로는 도로 경계에서 시작하고, 지나온 쪽은 지나오며 본 경계, 앞쪽은 지금 모델의 경계를 쓴다.
  placeSurface(scene) {
    const now = this.motion.odometry.now, ahead = EDGE.ahead - RADAR_TO_CAMERA;
    const middleAt = (x) => lineAt(x < 0 ? track : scene.path, x) || 0;
    const widthAt = (edge, x, fallback) => {             // 자차 경로에서 그 경계까지
      const y = edge ? lineAt(edge.points, x) : NaN;
      return Number.isFinite(y) ? clamp(Math.abs(y - middleAt(x)), EDGE.min, EDGE.max) : fallback;
    };
    const seen = scene.edges.map((edge) => widthAt(edge, ahead, null));
    this.edge = [0, 1].map((side) => {
      const before = this.edge ? this.edge[side] : seen[side] ?? 4, target = seen[side] ?? before;
      return before + EDGE.smooth * (target - before);
    });
    const last = this.edges[this.edges.length - 1];
    if (!last || Math.hypot(...placeOf(last.pose, now)) >= EDGE.every) {
      this.edges.push({pose: now, left: this.edge[0], right: this.edge[1]});
      if (this.edges.length > EDGE.keep) this.edges.shift();
    }
    // 지나온 길 track(카메라의 자리 [x, y], 앞 거리가 커지는 순서)과, 그 자리마다 EDGE.ahead 앞에서 본 경계 past.
    const track = this.edges.map((e) => placeOf(e.pose, now)).map(([x, y]) => [x - RADAR_TO_CAMERA, y]);
    const past = this.edges.map((e, i) => {
      const [fx, fy] = within(now.axes, e.pose.axes[0]), x = track[i][0] + fx * EDGE.ahead, y = track[i][1] + fy * EDGE.ahead;
      return {x, left: y + e.left, right: y - e.right};
    });
    track.push([-RADAR_TO_CAMERA, 0]);
    const geometry = this.surface.geometry, {position, aAcross, aRise} = geometry.attributes, n = BOWL.length;
    const width = [Infinity, Infinity];
    STATIONS.forEach((x, i) => {
      const middle = middleAt(x);
      let left, right;
      if (x >= ahead) {
        // 멀리서 벌어지는 벽이 시점의 시선과 나란해지면 그 위의 그림이 끊긴다: 시선이 벌어지는 정도의 EDGE.widen배까지만 벌어진다
        const from = STATIONS[i - 1], slope = EDGE.widen / (from + 12);
        [0, 1].forEach((k) => { width[k] = Math.min(widthAt(scene.edges[k], x, this.edge[k]), width[k] + (x - from) * slope * (width[k] + 4)); });
        [left, right] = [middle + width[0], middle - width[1]];
      } else {
        ({left, right} = past.reduce((best, p) => (Math.abs(p.x - x) < Math.abs(best.x - x) ? p : best)));
      }
      const ground = scene.road.at(x);
      BOWL.forEach(([out, rise], j) => {
        for (const [k, y] of [[n - 1 - j, left + out], [n + j, right - out]]) {
          const v = i * 2 * n + k;
          position.setXYZ(v, x, y, ground - 0.01);
          aAcross.setX(v, y - middle);
          aRise.setX(v, rise);
        }
      });
    });
    for (const attribute of [position, aAcross, aRise]) attribute.needsUpdate = true;
  }

  // 시점 eye(BEV 좌표)에 맞춰 어느 영상으로 칠할지 정한다. 칠하는 영상의 나이(s)를 source.age에 둔다.
  aim(eye) {
    if (!this.ready || !this.mount) return;
    const {odometry, attitude, time} = this.motion, now = odometry.now, u = this.uniforms, kept = this.kept, newest = kept[this.latest];
    for (const k of kept) if (k && k.t > now.t - 2 * SETTLE_S) k.pose = odometry.at(k.t) || k.pose;   // 늦게 온 자이로로 고친 자리
    const places = kept.map((k) => k && placeOf(k.pose, now));
    const flat = eye.z > FLAT.eyeHeight, want = flat ? 0 : clamp(eye.x + RADAR_TO_CAMERA - SETBACK_M, -REACH_M, 0);
    // 주 영상: STALE_S 안에 찍은 것 가운데 시점의 자리에 가장 가까운 것
    const main = places.reduce((best, p, i) => {
      if (!p || newest.t - kept[i].t > STALE_S) return best;
      return Math.hypot(p[0] - want, p[1]) < Math.hypot(places[best][0] - want, places[best][1]) ? i : best;
    }, this.latest);
    const from = places[main][0], place = flat ? from : clamp(from, want - NEAR_M[0], want + NEAR_M[1]), moved = Math.abs(place - from);
    // 지금 영상에 다룰 앞차가 없으면(놓쳤거나 멀다) 주 영상 속 앞차를 그대로 둔다
    const treated = flat || (!!this.lead && !!newest.lead && Math.abs(newest.lead.place.x - this.lead.x) < LEAD.jump);
    kept.forEach((k, i) => {
      const near = k && places[i][0] > places[this.latest][0] - FARTHEST_M;
      u.uCost.value[i] = !near ? 1e6 : i === main ? 0 : 1 + Math.hypot(places[i][0] + BESIDE_M, places[i][1]);
      if (!k) return;
      const pose = i === main && moved > 0 ? this.passedAt(place) : k.pose;
      u.uCamera.value[i].fromArray(cameraMatrix(pose, now, this.mountAt(attitude.tilt(k.t))));
      u.uLead.value[i].set(...(k.lead && (i !== main || treated) ? this.coverOf(k.lead) : [0, 0, 0, 0]));
    });
    // 사진은 시점의 자리 want에서 본 대로 선다. 주 영상을 찍은 자리로 하면 영상이 바뀔 때마다 먼 풍경이 커졌다 작아진다
    if (flat) noWall();
    else {
      const camera = new THREE.Matrix4().fromArray(cameraMatrix(this.passedAt(want), now, this.mount));
      u.uFrom.value.setFromMatrixPosition(camera.invert());
      u.uWall.value = this.wall;
    }
    u.uThen.value.set(...(treated && !flat ? this.coverOf(newest.lead) : [0, 0, 0, 0]));
    if (treated && !flat) this.placeLead(newest, places.map((p, i) => p && (i === main ? place : p[0])), places[this.latest][0]);
    u.uMain.value = main;
    u.uLatest.value = this.latest;
    u.uOwn.value = 1 - THREE.MathUtils.smoothstep(moved, ...MOVED_M);
    u.uFlat.value = flat ? 1 : 0;
    this.source = {age: Math.max(0, time - kept[main].t)};
    this.leadPainted = !flat;     // 앞차가 영상에 있다: 로우폴리 앞차를 그리지 않는다
  }

  // 앞차를 그릴 가장 새 영상(newest)과 그 둘레를 메울 영상을 놓는다: 그 속의 앞차가 지금 자리에, 사진에서 그 거리의 것이 보이는
  // 크기로 선다. 찍힌 때와 지금의 앞차가 겹치는 자리와 사진의 카메라(uFrom) 사이, 앞차가 벽 위에서 scale배가 되는 곳이다. 찍힌
  // 방향은 그대로 둔다. seats는 영상마다 찍힌 자리(지금 카메라의 앞 m), latest는 가장 새것의 것이다.
  placeLead(newest, seats, latest) {
    const {uFrom, uNewest, uAround, uGap, uRound} = this.uniforms, from = uFrom.value, {height, offset} = this.mount;
    const {odometry, attitude} = this.motion, now = odometry.now, scale = (this.wall - from.x) / (this.lead.x - from.x);
    const placeOfCamera = ({pose, lead: {place}}) => {
      const [x, y] = within(now.axes, turned(pose.axes, [place.x + RADAR_TO_CAMERA, place.y - offset, 0]));     // 카메라에서 앞차까지
      return from.clone().lerp(new THREE.Vector3(this.lead.x - x, this.lead.y - y, height), scale);
    };
    const matrix = (k) => {
      const {x, y, z} = placeOfCamera(k), off = turned(now.axes, [x + RADAR_TO_CAMERA, y - offset, z - height]);
      return cameraMatrix({at: now.at.map((v, i) => v + off[i]), axes: k.pose.axes}, now, this.mountAt(attitude.tilt(k.t)));
    };
    // 둘레의 풍경은 그 크기가 사진과 가장 비슷한 것으로: 달릴 때는 거의 지금 것이고, 바짝 붙어 서 있으면 다가올 때의 것이다
    const cost = (k, i) => {
      const behind = k ? latest - seats[i] : Infinity;
      if (behind > FARTHEST_M || !k.lead) return Infinity;
      return Math.abs(Math.log((this.wall - placeOfCamera(k).x) / (this.wall - from.x))) + OLDER * behind;
    };
    const costs = this.kept.map(cost), round = costs.indexOf(Math.min(...costs)), around = this.kept[round];
    uNewest.value.fromArray(matrix(newest));
    uAround.value.fromArray(matrix(around));
    uGap.value.set(seats[round] + around.lead.place.x, this.lead.x);
    uRound.value = round;
  }

  // 지나온 길에서 지금 카메라보다 x m 앞(뒤면 -)이었던 자리. 남긴 것보다 뒤면 가장 오래된 자리다.
  passedAt(x) {
    const now = this.motion.odometry.now, poses = [...this.edges.map((e) => e.pose), now], xs = poses.map((pose) => placeOf(pose, now)[0]);
    let i = poses.length - 1;
    while (i > 1 && xs[i - 1] > x) i--;
    const a = poses[i - 1], b = poses[i], u = clamp((x - xs[i - 1]) / (xs[i] - xs[i - 1]), 0, 1) || 0;
    const mix = (p, q) => p.map((v, k) => v + u * (q[k] - v));
    return {at: mix(a.at, b.at), axes: a.axes.map((axis, k) => mix(axis, b.axes[k]))};
  }
}

// STATIONS마다 가로 정점 2·BOWL개(왼쪽 바깥에서 오른쪽 바깥으로)인 면.
function surfaceGeometry() {
  const across = 2 * BOWL.length, count = STATIONS.length * across, index = [];
  for (let i = 0; i + 1 < STATIONS.length; i++) {
    for (let j = 0; j + 1 < across; j++) {
      const a = i * across + j;
      index.push(a, a + across, a + 1, a + 1, a + across, a + across + 1);
    }
  }
  const geometry = new THREE.BufferGeometry();
  for (const [name, size] of [["position", 3], ["aAcross", 1], ["aRise", 1]]) {
    geometry.setAttribute(name, new THREE.BufferAttribute(new Float32Array(size * count), size).setUsage(THREE.DynamicDrawUsage));
  }
  geometry.setIndex(index);
  return geometry;
}

// 점 [[x, y, ...], ...](x가 커지는 순서)을 이은 꺾은선의 x에서의 y, 범위 밖이면 가까운 끝의 값, 점이 없으면 NaN.
function lineAt(points, x) {
  if (!points.length) return NaN;
  if (x <= points[0][0]) return points[0][1];
  for (let i = 1; i < points.length; i++) {
    const [x0, y0] = points[i - 1], [x1, y1] = points[i];
    if (x <= x1) return x1 > x0 ? y0 + (y1 - y0) * (x - x0) / (x1 - x0) : y1;
  }
  return points[points.length - 1][1];
}

// 카메라 스트림(/api/bev/camera). 켜져 있는 동안 스스로 다시 연결하고, 영상마다 onImage(머리, ImageBitmap), 자이로 표본마다
// onGyro(시각 s, 칩 축의 각속도 [x, y, z] rad/s), 알릴 것이 바뀌면 onStatus(문구, 없으면 빈 문자열)를 부른다. 푸는 동안 온
// 영상은 버린다: 늘 가장 새것을 그린다.
export class CameraStream {
  constructor({onImage, onGyro, onStatus}) {
    Object.assign(this, {onImage, onGyro, onStatus});
    this.run = 0;
    this.abort = null;
    this.decoding = false;
    this.imageAt = 0;
    this.said = "";
  }

  status(text) {
    if (text === this.said) return;
    this.said = text;
    this.onStatus(text);
  }

  start() {
    if (this.abort) return;
    this.imageAt = performance.now();
    this.loop(++this.run);
  }

  stop() {
    this.run++;
    if (this.abort) this.abort.abort();
    this.abort = null;
    this.status("");
  }

  async loop(run) {
    let wait = RETRY_MS[0];
    while (run === this.run) {
      const abort = this.abort = new AbortController();
      try {
        const response = await fetch("/api/bev/camera", {cache: "no-store", signal: abort.signal});
        if (!response.ok || !response.body) throw new Error(`HTTP ${response.status}`);
        wait = RETRY_MS[0];
        await this.read(response.body.getReader(), run);
      } catch (error) {
        if (run !== this.run) return;
        this.status(t("bev.camera_disconnected", {error: error.message || error}));
      } finally {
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
      pending = pending.length ? concat(pending, value) : value;
      while (pending.length >= CHUNK) {
        const head = new DataView(pending.buffer, pending.byteOffset, CHUNK), magic = head.getUint32(0, true), size = head.getUint32(4, true);
        if (magic !== IMAGE_MAGIC && magic !== GYRO_MAGIC) throw new Error(t("bev.bad_frame"));
        if (pending.length < CHUNK + size) break;
        if (magic === GYRO_MAGIC) this.gyro(pending.subarray(CHUNK, CHUNK + size));
        else if (size) this.image(pending.slice(CHUNK, CHUNK + size), run);
        pending = pending.subarray(CHUNK + size);
      }
      if (performance.now() - this.imageAt > NO_IMAGE_S * 1000) this.status(t("bev.camera_none"));
    }
  }

  // 자이로 묶음 하나(ImuBatch 원본 바이트).
  gyro(bytes) {
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength), count = view.getUint32(GYRO.count, true);
    for (let i = 0, at = GYRO.first; i < count && at + GYRO.stride <= bytes.byteLength; i++, at += GYRO.stride) {
      this.onGyro(Number(view.getBigUint64(at, true)) * 1e-9, [0, 4, 8].map((k) => view.getFloat32(at + GYRO.rate + k, true)));
    }
  }

  async image(bytes, run) {
    if (this.decoding) return;
    this.decoding = true;
    try {
      const view = new DataView(bytes.buffer), f32 = (at) => view.getFloat32(at, true), u32 = (at) => view.getUint32(at, true);
      const header = {t: Number(view.getBigUint64(8, true)) * 1e-9, width: u32(16), height: u32(20),
                      fx: f32(24), fy: f32(28), cx: f32(32), cy: f32(36)};
      const bitmap = await createImageBitmap(new Blob([bytes.subarray(HEADER, HEADER + u32(40))], {type: "image/jpeg"}));
      if (run === this.run) {
        this.imageAt = performance.now();
        this.status("");
        this.onImage(header, bitmap);
      }
      bitmap.close();
    } finally {
      this.decoding = false;
    }
  }
}
