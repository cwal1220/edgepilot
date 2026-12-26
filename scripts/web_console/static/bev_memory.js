// 지나온 길의 기억: 차 바로 앞과 옆의 차선선·도로 경계를, 앞에서 잘 보였을 때의 자리로 고친다(bev.js가 그리기 전에). three.js
// 없이.
//
// 카메라는 범퍼 앞 5 m쯤부터 노면을 보고(그 안쪽은 보닛과 화면 아래에 가린다), 옆으로 먼 선은 더 앞에서야 화면에 든다. 모델은
// 그 안쪽도 점을 내지만 추측이라 차 쪽으로 굽는다: 범퍼 옆에서 자차 차선선은 3~6 cm(급한 램프는 20 cm), 바깥 차선선은 25~40 cm
// 안쪽이고 프레임마다 흔들린다. 같은 자리가 화면에 막 들어왔을 때 본 선은 굽지 않는다(2026-11~12 주행 6개, 그 자리를 찍은
// 영상 속 흰 선과 견줌: 치우침 0~3 cm, 바깥 차선선은 10 cm 안).
// 그래서 선마다 그 거리에서 본 점(bev_data.js SEEN)을 남겨 두고, 그보다 가까운 곳은 그사이 차가 움직인 만큼
// (bev_odometry.js) 옮긴 값들의 무게 평균으로 그린다. 차 옆과 뒤(BEHIND)로도 이어진다. 모델 자체의 선은 원시 차선 층에 그대로
// 남는다.
import {carried, placeOf} from "./bev_odometry.js";

const EVERY_M = 0.5;                                // 이만큼 갈 때마다 하나씩 남긴다(가장 새것은 늘 있다)
const KEEP_M = 24;                                  // 이보다 뒤에서 본 것은 버린다: SEEN의 가장 먼 점이 BEHIND의 끝까지 가는 거리
const BEHIND = [-2, -4, -6, -8, -10];               // 차 옆과 뒤에 더하는 점, 앞 거리 m
const SAME_M = 0.6;                                 // 앞 프레임의 선과 옆으로 이보다 벌어졌으면 다른 선이다
const ENOUGH = 0.05;                                // 무게의 합이 이보다 작으면 본 적이 없다

const apart = (a, b) => Math.hypot(...placeOf(a, b));

// 꺾은선 [[x, y], ...]에서 x가 든 조각 {i, u(그 조각 안의 0~1), y}, 없으면 null.
function pieceAt(points, x) {
  for (let i = 0; i + 1 < points.length; i++) {
    const [x0, y0] = points[i], [x1, y1] = points[i + 1];
    if (x0 <= x && x < x1) return {i, u: (x - x0) / (x1 - x0), y: y0 + (y1 - y0) * (x - x0) / (x1 - x0)};
  }
  return null;
}

// 두 꺾은선이 함께 있는 구간의 가운데에서 옆으로 벌어진 거리, 겹치지 않으면 무한대.
function between(a, b) {
  const x = (Math.max(a[0][0], b[0][0]) + Math.min(a[a.length - 1][0], b[b.length - 1][0])) / 2, p = pieceAt(a, x), q = pieceAt(b, x);
  return p && q ? Math.abs(p.y - q.y) : Infinity;
}

export class RoadMemory {
  constructor() { this.restart(); }

  restart() {
    this.places = [];        // 지나온 자리 {pose, lines: [{id, kind, seen, trust}]}, 오래된 것부터
    this.ids = 0;
  }

  // 새 프레임의 선 lines [{kind, points, seen, trust}]마다 고친 points. seen은 그 선이 잘 보이는 거리의 점 셋 [[x, y], ...],
  // trust는 믿는 정도(0~1)고, kind가 다른 선끼리는 잇지 않는다.
  next(odometry, lines) {
    const {now, epoch} = odometry;
    if (epoch !== this.epoch) this.restart();
    this.epoch = epoch;
    const places = this.places, last = places[places.length - 1], before = places[places.length - 2];
    const place = {pose: now, lines: this.named(lines, last, now)};
    if (before && apart(before.pose, last.pose) < EVERY_M) places.pop();
    places.push(place);
    while (apart(places[0].pose, now) > KEEP_M) places.shift();
    const moved = places.map(({pose, lines}) => new Map(lines.map(({id, seen, trust}) => [id, {trust, points: seen.map((p) => carried(pose, now, p))}])));
    return lines.map(({points, seen}, k) => {
      if (!points.length) return points;
      const at = (x) => recalled(moved, place.lines[k].id, x), far = seen[seen.length - 1][0], past = [];
      for (const x of BEHIND) {
        const y = at(x);
        if (y === null) break;
        past.unshift([x, y]);
      }
      return [...past, ...points.map(([x, y]) => [x, x < far ? at(x) ?? y : y])];
    });
  }

  // 선마다의 이름: 앞 프레임에서 같은 자리에 있던 선의 것. 차로를 바꾸면 모델의 선 번호가 한 칸씩 밀리므로 번호로 잇지 않는다.
  named(lines, last, now) {
    const known = last ? last.lines.map((line) => ({...line, seen: line.seen.map((p) => carried(last.pose, now, p))})) : [];
    return lines.map(({kind, seen, trust}) => {
      const off = (line) => (line.kind === kind ? between(line.seen, seen) : Infinity);
      const best = known.reduce((a, b) => (off(b) < (a ? off(a) : SAME_M) ? b : a), null);
      if (best) known.splice(known.indexOf(best), 1);
      return {id: best ? best.id : ++this.ids, kind, seen, trust};
    });
  }
}

// 지나온 자리들의 선(지금 좌표로 옮긴 것) 가운데 이름이 id인 것의 x에서의 y: 잘 보이는 거리의 가운데에 가까울 때 본 것일수록
// 무겁다. 본 적이 없으면 null.
function recalled(moved, id, x) {
  let sum = 0, total = 0;
  for (const lines of moved) {
    const line = lines.get(id), piece = line && pieceAt(line.points, x);
    if (!piece) continue;
    const w = line.trust * (piece.i ? 1 - piece.u : piece.u);
    sum += w * piece.y;
    total += w;
  }
  return total > ENOUGH ? sum / total : null;
}
