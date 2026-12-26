// 자차(bev_ego.js)의 재질 셰이더. 검은 차는 제 색이 거의 없고 주변이 비쳐 보이는 것이라, 무엇을 비추느냐가 곧 모습이다.
//   원래 BEV      쇼룸: 천장을 덮은 조명 하나, 그 아래는 어둡다. 후드와 어깨선 위만 또렷이 밝고 옆구리는 검게 남는다.
//   실제 영상     카메라 영상(bev_camera.js): 하늘과 건물, 길이 도장과 유리에 그대로 비친다. 카메라는 앞만 보므로 옆과 뒤는 거울로
//                 뒤집어 잇고, 바닥은 길의 색에 차 밑의 그늘을 더한다.
// 겉모습(bev_ego_body.js)은 도장 그림(bev_ego_skin.js)에서 읽거나, 바퀴처럼 그림이 없는 곳은 점에 단 값(tint, surface)을 쓴다.
import * as THREE from "three";
import {BONNET_ROW} from "./bev_camera.js";
import {AXLES, GLASSY, strip, TRACK} from "./bev_ego_body.js";
import {side} from "./bev_ego_shape.js";
import {LAMPS, LID} from "./bev_ego_skin.js";
import {smoothstep} from "./bev_math.js";
import {el} from "./ui.js";

const vec2 = (v) => `vec2(${v.map((c) => c.toFixed(5)).join()})`;

// 차가 길에 드리우는 그늘. 길의 한 점에서 하늘이 차에 가리지 않고 보이는 몫으로, 차 옆에서는 긴 벽 하나, 차 밑에서는 낮은 천장으로 본다.
const OPEN = `
  float outside(vec2 p, vec2 size, float corner) {                          // metres outside a rounded rectangle, < 0 inside
    vec2 q = abs(p) - size + corner;
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - corner;
  }
  float beyond(vec2 p) { return outside(p, vec2(2.40, 0.89), 0.42); }       // metres outside the car, p from its middle
  float open(vec2 p) {
    float d = beyond(p), sky = 0.5 + 0.5 * d / sqrt(d * d + (d > 0.0 ? 0.45 : 0.05));
    float axle = min(abs(p.x - ${AXLES[0].toFixed(3)}), abs(p.x - ${AXLES[1].toFixed(3)}));
    float tyre = outside(vec2(axle, abs(p.y) - ${TRACK.toFixed(3)}), vec2(0.07, 0.105), 0.03);
    return sky * (1.0 - 0.85 * exp(-max(tyre, 0.0) / 0.07));
  }`;

// 주유구 뚜껑의 그림 속 자리와, 그 둘레에서 그림의 폭과 높이가 몇 m인지
const NEAR = 0.05, LID_AT = strip(LID);
const LID_SCALE = strip(LID.map((c) => c + NEAR)).map((c, i) => NEAR / (c - LID_AT[i]));

// 카메라 영상을 줄인 크기: 차에 비칠 것, 그리고 하늘과 길의 밝기를 잴 것
const SMALL = [256, 144], TINY = [64, 36];
// 카메라는 밝은 곳을 눌러 찍고, 빛이 번져 가장 어두운 곳도 떠 있다(uFloor). scene은 영상의 색을 그렇게 되기 전의 밝기로, filmed는 차에서
// 셈한 밝기를 다시 영상의 색으로 바꾼다. 둘은 서로 거꾸로라, 거울이라면 영상 그대로가 비친다
const SCENE = `
  float brightness(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
  vec3 scene(vec3 c) { c = max(c - uFloor, 0.0); return c / (1.0 - min(brightness(c), 0.93)); }
  vec3 filmed(vec3 light) { return light / (1.0 + brightness(light)) + uFloor; }`;

const VERTEX = `
  attribute vec4 tint;                                                      // colour, turn signal
  attribute vec4 surface;                                                   // rough, metal, up, 1 to read the skin instead
  varying vec3 vPlace; varying vec3 vCar; varying vec3 vNormal; varying vec2 vUv; varying vec4 vTint; varying vec4 vSurface;
  void main() {
    vec4 world = modelMatrix * vec4(position, 1.0);
    vPlace = world.xyz;                                                     // in the scene
    vCar = position;                                                        // on the car, before it leans
    vNormal = mat3(modelMatrix) * normal; vUv = uv; vTint = tint; vSurface = surface;
    gl_Position = projectionMatrix * viewMatrix * world;
  }`;

const FRAGMENT = `
  uniform sampler2D uColour; uniform sampler2D uSurface; uniform sampler2D uGlow;
  uniform vec4 uLamps;                                                      // brake, left, right, reversing
  uniform float uNight;                                                     // how bright the lamps that burn at night are
  uniform bool uReal; uniform vec3 uCar;
  uniform sampler2D uScene; uniform vec2 uView; uniform vec3 uSky; uniform vec3 uRoad;
  uniform float uFloor;                                                     // how bright the darkest things in the image are
  varying vec3 vPlace; varying vec3 vCar; varying vec3 vNormal; varying vec2 vUv; varying vec4 vTint; varying vec4 vSurface;
  ${OPEN}
  ${SCENE}

  // The show room of the plain view, as seen in direction d: one wide light over the whole ceiling, brightest right overhead, that
  // ends at a sharp edge 36 degrees up; below it dark walls and floor. rough also holds how much of it one pixel takes in
  vec3 studio(vec3 d, float rough) {
    float soft = 0.03 + 0.8 * rough, high = clamp(d.z, 0.0, 1.0);
    float lamp = 13.4 * mix(pow(high, 2.3), 0.35, min(1.0, 1.5 * rough)) * smoothstep(0.595 - soft, 0.595 + soft, d.z);
    float wall = 0.035 + 0.30 * high * high + 0.06 * (1.0 - smoothstep(-0.35, 0.0, d.z));
    return (lamp + wall) * vec3(0.97, 0.99, 1.02);
  }

  // The camera image all the way round: mirrored at its sides again and again, the sky drawn on above it and the road below it.
  // wide is the angle it is averaged over
  vec3 surroundings(vec3 d, float wide) {
    float level = length(d.xy), rise = atan(d.z, level);
    float turn = atan(d.y, d.x) * 1.2732;                                   // 1 is 45 degrees: the mirrored images meet behind
    float across = abs(mod(turn + 1.0, 4.0) - 2.0) - 1.0;                   // -1..1 over the image's width
    float high = uView.x + uView.y * d.z / max(level, 0.05);
    high = clamp(high, ${(1 - BONNET_ROW[0]).toFixed(3)}, 0.97);                                        // above the bonnet
    float blur = log2(1.0 + ${(SMALL[0] / (Math.PI / 2)).toFixed(1)} * wide) + 4.0 * smoothstep(0.30, 0.60, rise);
    vec3 c = scene(textureLod(uScene, vec2(0.5 + 0.5 * across, high), blur).rgb);
    return mix(mix(c, scene(uSky), smoothstep(0.36, 0.75, rise)), scene(uRoad), 1.0 - smoothstep(-0.24, -0.10, rise));
  }

  // What this point sees in direction d, spread over spread radians by the pixel. Downwards that is the road, dark under the car
  vec3 seenIn(vec3 d, float rough, float spread) {
    vec3 c = uReal ? surroundings(d, 1.5 * rough * rough + spread) : studio(d, rough + spread);
    if (d.z < -0.01) c *= mix(1.0, open(vPlace.xy - uCar.xy + d.xy * (vPlace.z / -d.z)), 1.0 - smoothstep(-0.12, -0.01, d.z));
    return c;
  }

  // The gap round the fuel lid: how much of a pixel (its size in metres) it covers
  float lidGap(float pixel) {
    vec2 p = (vUv - ${vec2(LID_AT)}) * ${vec2(LID_SCALE)};
    float line = abs(outside(p - vec2(0.14 * p.y, 0.0), vec2(0.1155, 0.0745), 0.028));      // it leans forward a little
    return clamp((0.0022 - line) / pixel + 0.5, 0.0, 1.0) * min(1.0, 0.0045 / pixel);
  }

  // The lamps that are lit. In the skin's glow red is what the night lights (at the rear the tail lamps, which brake too; the lamp on
  // top of the rear window only brakes; at the front the head lamps), green the turn signals, blue the running lights at the front
  // and the reversing lamps
  vec3 lamps(vec3 glow) {
    bool front = vCar.x > 0.0;
    float tail = vCar.z > 1.1 ? 0.0 : uNight;
    float core = glow.r * glow.r * glow.r;                                  // the light guides burn towards white
    vec3 rear = (vec3(0.80, 0.030, 0.018) + core * vec3(0.9, 0.30, 0.14)) * tail
              + (vec3(2.4, 0.14, 0.07) + core * vec3(1.0, 0.7, 0.45)) * uLamps.x;
    vec3 light = glow.r * (front ? vec3(1.6, 1.62, 1.6) * uNight : rear);
    light += glow.g * (vCar.y > 0.0 ? uLamps.y : uLamps.z) * vec3(2.3, 0.46, 0.02);
    return light + glow.b * (front ? 1.0 : uLamps.w) * vec3(1.0, 0.98, 0.94);
  }

  void main() {
    // Some GPUs know no derivatives inside a branch, so what needs them comes first
    float pixel = max(length(dFdx(vPlace)), length(dFdy(vPlace)));
    vec3 skin = texture2D(uColour, vUv).rgb, look = texture2D(uSurface, vUv).rgb, lit = texture2D(uGlow, vUv).rgb;
    vec3 colour = vTint.rgb, glow = vec3(0.0, vTint.a, 0.0);
    float rough = vSurface.x, metal = vSurface.y, up = vSurface.z;
    if (vSurface.w > 0.5) {
      float gap = vCar.y > 0.0 ? lidGap(pixel) : 0.0;
      colour = pow(skin, vec3(2.2)) * (1.0 - gap); glow = lit;
      rough = look.r; metal = mix(look.g, 1.0, gap); up = look.b;
    }

    vec3 toEye = normalize(cameraPosition - vPlace);
    vec3 n = normalize(normalize(vNormal) + 1.3 * up * vec3(0.0, 0.0, 1.0));
    if (dot(n, toEye) < 0.0) n = normalize(n - 1.02 * dot(n, toEye) * toEye);
    vec3 d = reflect(-toEye, n);
    vec3 seen = seenIn(d, rough, 0.7 * max(length(dFdx(d)), length(dFdy(d))));
    vec3 above = uReal ? scene(uSky) : vec3(1.20, 1.23, 1.29), below = uReal ? scene(uRoad) : vec3(0.24);
    // Chrome: a round moulding mixes what is all around it, so it is never quite dark nor quite coloured, and a lamp only burns out
    vec3 around = max(seen, 0.4 * below);
    around = mix(around, vec3(brightness(around)), 0.5);
    seen = mix(seen, uReal ? around : min(around, 0.62 + 0.03 * around), min(1.0, 4.0 * metal));

    // Glass (both faces of a pane reflect; in the show room it stays dark), paint or metal
    vec3 f0 = mix(vec3(rough < ${GLASSY} ? (uReal ? 0.075 : 0.012) : 0.045), colour, metal);
    vec3 fresnel = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - clamp(dot(n, toEye), 0.0, 1.0), 5.0);
    vec3 light = seen * fresnel * (1.0 - 0.8 * smoothstep(0.5, 0.8, rough));
    light += colour * (1.0 - metal) * mix(below * smoothstep(0.0, 0.9, vPlace.z), above, 0.5 + 0.5 * n.z);
    light += lamps(glow);
    gl_FragColor = vec4(uReal ? filmed(light) : light, 1.0);
    #include <colorspace_fragment>
  }`;

export function paint({colour, surface, glow}) {
  const values = {
    uColour: colour, uSurface: surface, uGlow: glow,
    uLamps: new THREE.Vector4(0, 0, 0, 0), uNight: 1, uReal: false, uCar: new THREE.Vector3(),              // Ego가 바꾼다
    // Surroundings가 채운다
    uScene: null, uView: new THREE.Vector2(), uSky: new THREE.Vector3(), uRoad: new THREE.Vector3(), uFloor: 0,
  };
  const uniforms = Object.fromEntries(Object.entries(values).map(([name, value]) => [name, {value}]));
  return new THREE.ShaderMaterial({vertexShader: VERTEX, fragmentShader: FRAGMENT, side: THREE.DoubleSide, uniforms});
}

// 차 밑과 둘레의 길에 드리우는 그늘(OPEN). 화면 색(sRGB)에 바로 섞이므로 그만큼 고친 투명도로 그린다.
export function shade({uReal, uFloor}) {
  const material = new THREE.ShaderMaterial({uniforms: {uReal, uFloor}, transparent: true, depthWrite: false, vertexShader: `
  varying vec2 vPlace;
  void main() { vPlace = position.xy; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`, fragmentShader: `
  uniform bool uReal; uniform float uFloor;
  varying vec2 vPlace;
  ${OPEN}
  void main() {
    float dark = 1.0 - pow(open(vPlace), 1.0 / 2.2);
    gl_FragColor = vec4(vec3(uReal ? pow(uFloor, 1.0 / 2.2) : 0.0), dark * (1.0 - smoothstep(0.6, 2.0, beyond(vPlace))));
  }`});
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(9, 6), material);
  mesh.renderOrder = 4;
  return mesh;
}

// 켜진 등 둘레로 번지는 빛: 등마다 카메라를 보는 네모 하나. 등이 카메라를 등지면 사라진다. 세기는 도장과 같은 유니폼을 따른다.
const SQUARE = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
export function glare({uLamps, uNight}) {
  const position = [], facing = [], corner = [], index = [];
  for (const [s, z] of LAMPS) {
    for (const sign of [1, -1]) {
      const {p, n} = side(s, z), first = position.length / 3;
      for (const c of SQUARE) {
        position.push(p[0], sign * p[1], p[2]);
        facing.push(n[0], sign * n[1], n[2]);
        corner.push(...c);
      }
      index.push(first, first + 1, first + 2, first, first + 2, first + 3);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setAttribute("facing", new THREE.Float32BufferAttribute(facing, 3));
  geometry.setAttribute("corner", new THREE.Float32BufferAttribute(corner, 2));
  geometry.setIndex(index);
  const material = new THREE.ShaderMaterial({uniforms: {uLamps, uNight}, transparent: true, depthTest: false, depthWrite: false,
                                             blending: THREE.AdditiveBlending, vertexShader: `
  uniform vec4 uLamps; uniform float uNight;
  attribute vec2 corner; attribute vec3 facing;
  varying vec2 vCorner; varying vec3 vLight;
  void main() {
    vec4 world = modelMatrix * vec4(position, 1.0);
    vec3 rear = vec3(1.0, 0.07, 0.03) * (0.13 * uNight + 0.32 * uLamps.x), front = vec3(0.22, 0.23, 0.25);
    vLight = (position.x < 0.0 ? rear : front) + vec3(1.0, 0.45, 0.05) * 0.40 * (position.y > 0.0 ? uLamps.y : uLamps.z);
    vLight *= smoothstep(0.05, 0.6, dot(normalize(mat3(modelMatrix) * facing), normalize(cameraPosition - world.xyz)));
    vCorner = corner;
    gl_Position = projectionMatrix * (viewMatrix * world + vec4(corner * vec2(0.62, 0.42), 0.0, 0.0));
  }`, fragmentShader: `
  varying vec2 vCorner; varying vec3 vLight;
  void main() { gl_FragColor = vec4(vLight * pow(max(1.0 - length(vCorner), 0.0), 2.2), 1.0); }`});
  return Object.assign(new THREE.Mesh(geometry, material), {frustumCulled: false, renderOrder: 5});
}

// -- 카메라 영상에서 ------------------------------------------------------------------------------------
// TINY에서 재는 네모 [x, y, 폭, 높이]: 맨 위의 하늘, 보닛 바로 앞의 길, 보닛 위 전체
const BONNET = Math.floor(TINY[1] * BONNET_ROW[0]);
const SKY = [0, 0, TINY[0], 8], ROAD = [16, BONNET - 6, 32, 6], ALL = [0, 0, TINY[0], BONNET];
const canvas = ([width, height]) => el("canvas", {width, height}).getContext("2d", {willReadFrequently: true});

// 그림 c의 네모에서 색마다 어두운 쪽부터 part(0~1)만큼 간 값, 선형. 가운데(0.5)는 나무나 차선이 조금 섞여도 하늘과 길의 색이다
function level(c, box, part) {
  const {data} = c.getImageData(...box);
  return new THREE.Vector3(...[0, 1, 2].map((q) => {
    const values = data.filter((_, i) => i % 4 === q).sort();
    return (values[Math.floor(part * (values.length - 1))] / 255) ** 2.2;
  }));
}

// 차에 비칠 주변: 작게 줄인 영상 하나와, 하늘과 길의 색, 영상의 가장 어두운 색. 얼마나 어두운지(dark, 밤이면 1)도 하늘 밝기로 안다.
export class Surroundings {
  constructor(uniforms) {
    this.uniforms = uniforms;
    this.small = canvas(SMALL);
    this.tiny = canvas(TINY);
    this.tiny.imageSmoothingEnabled = false;          // 평균하지 않고 뽑는다: 가장 어두운 곳을 찾아야 한다
    // 셰이더는 선형으로 바꾼 색을 읽는다(sRGB 텍스처는 밉맵도 선형에서 만든다)
    this.texture = new THREE.CanvasTexture(this.small.canvas);
    this.texture.colorSpace = THREE.SRGBColorSpace;
    this.uniforms.uScene.value = this.texture;
    this.fresh = true;
    this.dark = 0;
  }

  // 영상 하나. header에는 그 높이와 초점 fy, 주점 cy가 있다.
  take(bitmap, {height, fy, cy}) {
    this.small.drawImage(bitmap, 0, 0, ...SMALL);
    this.texture.needsUpdate = true;
    this.tiny.drawImage(this.small.canvas, 0, 0, ...TINY);
    const {uSky, uRoad, uFloor, uView} = this.uniforms, sky = level(this.tiny, SKY, 0.5);
    const share = (slow) => (this.fresh ? 1 : slow);  // 첫 영상은 그대로, 그다음부터는 천천히 따라간다
    uSky.value.lerp(sky, share(0.15));
    uRoad.value.lerp(level(this.tiny, ROAD, 0.5), share(0.15));
    // 빛 번짐에는 색이 없으므로 가장 어두운 색으로 잰다. 어두운 것이 드나들어도 흔들리지 않게 더 천천히
    uFloor.value += share(0.03) * (Math.min(...level(this.tiny, ALL, 0.01)) - uFloor.value);
    uView.value.set(1 - cy / height, fy / height);
    this.dark += share(0.15) * (smoothstep(0.22, 0.06, Math.max(...sky)) - this.dark);
    this.fresh = false;
  }
}
