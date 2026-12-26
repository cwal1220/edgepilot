// BEV(bev.js)의 자차. BEV가 이 차에 대해 아는 것은 EGO_SIZE와 makeEgo(renderer)가 주는 Ego(setLamps, move, reflect, show, dark, shine)
// 뿐이라, 다른 차는 같은 것을 갖춘 다른 모델을 두면 된다. 이것은 지금 edgepilot이 모는 차, Aurora Black Pearl 색의 2017 Kia K7
// 하이브리드(YG)다.
//   bev_ego_shape.js  사진에서 잰 차체 곡면(그 표는 bev_ego_table.js)
//   bev_ego_body.js   그 곡면을 나눈 메시
//   bev_ego_skin.js   차체에 입히는 그림: 창, 크롬, 문틈, 램프
//   bev_ego_parts.js  바퀴, 미러, 손잡이, 번호판, 엠블럼
//   bev_ego_paint.js  주변이 비치는 도장과 유리의 셰이더
// 차는 실제로 움직이는 대로 움직인다: 바퀴는 차속만큼 구르고 앞바퀴는 도는 만큼 꺾이며, 차체는 서스펜션이 기운 만큼(bev_attitude.js) 기운다.
import * as THREE from "three";
import {AXLES, body, EGO_SIZE, Soup, TRACK, TYRE} from "./bev_ego_body.js";
import {glare, paint, shade, Surroundings} from "./bev_ego_paint.js";
import {blurredWheel, parts, wheel} from "./bev_ego_parts.js";
import {skin} from "./bev_ego_skin.js";
import {clamp} from "./bev_math.js";

export {EGO_SIZE};
const WHEELBASE = AXLES[0] - AXLES[1];
const ROLL_CENTRE = 0.45;                         // 차체가 이 높이를 축으로 기운다, m
const LEAN_S = 0.12;                              // 차체가 기울기를 따라가는 시상수: 자이로는 0.1 s씩 묶여 와, 그대로 쓰면 계단처럼 움직인다
const BLUR_MPS = 3;                               // 이보다 빠르면 휠의 날이 번져 보인다: 장면은 초당 20장이라 날이 거꾸로 도는 것처럼 보인다
const STEER_MAX = 0.6;                            // 앞바퀴가 꺾이는 한계, rad

function geometryOf(...makers) {
  const soup = new Soup(...makers), geometry = new THREE.BufferGeometry();
  for (const [name, size] of [["position", 3], ["normal", 3], ["uv", 2], ["tint", 4], ["surface", 4]]) {
    geometry.setAttribute(name, new THREE.Float32BufferAttribute(soup[name], size));
  }
  geometry.setIndex(soup.index);
  return geometry;
}

class Ego extends THREE.Group {
  constructor(renderer) {
    super();
    const width = matchMedia("(pointer: coarse)").matches ? 2048 : 4096;             // 도장 그림의 크기: 휴대폰은 절반
    this.material = paint(skin(width, renderer.capabilities.getMaxAnisotropy()));
    const {uniforms} = this.material;
    uniforms.uCar.value = this.position;
    this.surroundings = new Surroundings(uniforms);
    this.shell = new THREE.Group();
    this.shell.add(new THREE.Mesh(geometryOf(body, parts), this.material), glare(uniforms));
    // 바퀴 하나는 [꺾는 틀 hub > 구르는 메시 spin]이다. 오른쪽은 반 바퀴 돌려(facing) 바깥이 바깥을 보게 한다
    this.sharp = geometryOf(wheel);
    this.blurred = geometryOf(blurredWheel);
    this.wheels = AXLES.flatMap((x) => [1, -1].map((side) => {
      const hub = new THREE.Group(), spin = new THREE.Mesh(this.sharp, this.material), facing = side > 0 ? 0 : Math.PI;
      hub.position.set(x, side * TRACK, TYRE.radius);
      hub.rotation.z = facing;
      hub.add(spin);
      return {hub, spin, side, facing, front: x > 0};
    }));
    const ground = shade(uniforms);
    ground.position.z = 0.006;
    this.add(this.shell, ...this.wheels.map(({hub}) => hub), ground);
    this.time = NaN;
    this.angle = 0;
    this.lean = {roll: 0, pitch: 0};
    this.show(false);
  }

  // 켜는 등: 방향지시등(깜빡임은 부르는 쪽이), 브레이크등, 후진등. 미등은 어두우면 스스로 켠다(show).
  setLamps({left, right, brake, reverse}) {
    this.material.uniforms.uLamps.value.set(...[brake, left, right, reverse].map(Number));
  }

  // 시각 time(s)까지 speed m/s(뒤로 가면 -)로 갔고, 곡률 curvature(왼쪽 +, 1/m)로 돌며, 차체는 tilt {roll, pitch}(bev_attitude.js)만큼
  // 기울었다. 같은 시각을 다시 그리거나 앞의 시각을 모르면 그대로 있는다.
  move({time, speed, curvature, tilt}) {
    const dt = clamp(time - this.time, 0, 1) || 0, steer = clamp(Math.atan(curvature * WHEELBASE), -STEER_MAX, STEER_MAX);
    this.time = time;
    this.angle = (this.angle + speed * dt / TYRE.radius) % (2 * Math.PI);
    for (const {hub, spin, side, facing, front} of this.wheels) {
      hub.rotation.z = facing + (front ? steer : 0);
      spin.rotation.y = side * this.angle;
      spin.geometry = Math.abs(speed) > BLUR_MPS ? this.blurred : this.sharp;
    }
    const {lean} = this, share = 1 - Math.exp(-dt / LEAN_S);
    for (const axis of ["roll", "pitch"]) lean[axis] += share * (tilt[axis] - lean[axis]);
    this.shell.rotation.set(-lean.roll, lean.pitch, 0);
    this.shell.position.set(-ROLL_CENTRE * Math.sin(lean.pitch), -ROLL_CENTRE * Math.sin(lean.roll), 0);
  }

  // 차에 비칠 카메라 영상 하나.
  reflect(bitmap, header) { this.surroundings.take(bitmap, header); }

  // 카메라 영상 속에(real) 그릴지, 쇼룸 조명 아래에 그릴지. 쇼룸에서는 미등을 늘 켠다. dark(0~1)는 미등을 켤 만큼 어두운지, shine(0~1)은
  // 켠 등이 길을 얼마나 비추는지다: 낮에는 거의 비추지 않는다.
  show(real) {
    const u = this.material.uniforms;
    this.dark = real ? this.surroundings.dark : 0;
    this.shine = real ? 0.08 + 0.92 * this.dark : 1;
    u.uReal.value = real;
    u.uNight.value = real ? 1.7 * this.dark : 1;
  }
}

export const makeEgo = (renderer) => new Ego(renderer);
