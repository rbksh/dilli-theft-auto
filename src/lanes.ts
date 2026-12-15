// The lane graph traffic drives on: one polyline per direction of every drivable
// road, offset to keep left, and linked to the lanes it can continue onto.
import type { Road } from './map';
import { ROAD_TYPE } from './map';
import { offsetPolyline } from './geom';

export interface Lane { x: number[]; z: number[]; cum: number[]; len: number; next: number[]; speed: number }

/** Index of the polyline segment containing distance s. */
export function laneIndexAt(l: { cum: number[] }, s: number) {
  let lo = 0, hi = l.cum.length - 1;
  while (lo < hi - 1) { const m = (lo + hi) >> 1; if (l.cum[m] <= s) lo = m; else hi = m; }
  return lo;
}

function reversed(p: number[]) {
  const o: number[] = [];
  for (let i = p.length - 2; i >= 0; i -= 2) o.push(p[i], p[i + 1]);
  return o;
}

export function buildLanes(roads: Road[]): Lane[] {
  const lanes: Lane[] = [];
  for (const r of roads) {
    if (r.t > ROAD_TYPE.minor || r.b) continue;
    if (r.p.length < 4) continue;
    const speed = r.t <= 2 ? 13 : r.t === 3 ? 11 : 8;
    const add = (p: number[], off: number) => {
      const q = off ? offsetPolyline(p, off) : p;
      const x: number[] = [], z: number[] = [], cum: number[] = [0];
      for (let i = 0; i < q.length; i += 2) { x.push(q[i]); z.push(q[i + 1]); }
      for (let i = 1; i < x.length; i++) cum.push(cum[i - 1] + Math.hypot(x[i] - x[i - 1], z[i] - z[i - 1]));
      if (cum[cum.length - 1] < 8) return;
      lanes.push({ x, z, cum, len: cum[cum.length - 1], next: [], speed });
    };
    // Keep left: offset to the left of travel (negative = left).
    if (r.o === 1) add(r.p, r.w > 9 ? -r.w / 4 : 0);
    else if (r.o === -1) add(reversed(r.p), r.w > 9 ? -r.w / 4 : 0);
    else { add(r.p, -r.w / 4); add(reversed(r.p), -r.w / 4); }
  }
  linkLanes(lanes);
  return lanes;
}

/** Connects lane ends to lane starts. */
function linkLanes(lanes: Lane[]) {
  const starts = new Map<string, number[]>();
  const key = (x: number, z: number) => `${Math.round(x / 8)},${Math.round(z / 8)}`;
  lanes.forEach((l, i) => {
    const k = key(l.x[0], l.z[0]);
    if (!starts.has(k)) starts.set(k, []);
    starts.get(k)!.push(i);
  });
  lanes.forEach((l, i) => {
    const ex = l.x[l.x.length - 1], ez = l.z[l.z.length - 1];
    const cx = Math.round(ex / 8), cz = Math.round(ez / 8);
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) {
      for (const j of starts.get(`${cx + a},${cz + b}`) || []) {
        if (j === i) continue;
        const o = lanes[j];
        if (Math.hypot(o.x[0] - ex, o.z[0] - ez) > 9) continue;
        // Skip immediate U-turns.
        const d1x = l.x[l.x.length - 1] - l.x[l.x.length - 2], d1z = l.z[l.z.length - 1] - l.z[l.z.length - 2];
        const d2x = o.x[1] - o.x[0], d2z = o.z[1] - o.z[0];
        if ((d1x * d2x + d1z * d2z) / (Math.hypot(d1x, d1z) * Math.hypot(d2x, d2z) || 1) < -0.6) continue;
        l.next.push(j);
      }
    }
  });
}
