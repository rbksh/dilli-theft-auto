// The lane graph traffic drives on: one polyline per direction of every drivable
// road, offset to keep left, and linked to the lanes it can continue onto.
import type { Road } from './map';
import { ROAD_TYPE, SegmentIndex, distToSeg, segParam } from './map';
import { offsetPolyline } from './geom';

/** Where a lane can be joined: the lane and the distance along it. */
export interface LaneLink { lane: number; s: number }
export interface Lane { x: number[]; z: number[]; cum: number[]; len: number; next: LaneLink[]; speed: number }

/** Road centrelines that meet do so within this distance (metres). */
const JOIN = 1.5;

/** Index of the polyline segment containing distance s. */
export function laneIndexAt(l: { cum: number[] }, s: number) {
  let lo = 0, hi = l.cum.length - 1;
  while (lo < hi - 1) { const m = (lo + hi) >> 1; if (l.cum[m] <= s) lo = m; else hi = m; }
  return lo;
}

/** Unit direction of travel at distance s. */
export function laneDir(l: Lane, s: number): [number, number] {
  const i = laneIndexAt(l, s);
  const dx = l.x[i + 1] - l.x[i], dz = l.z[i + 1] - l.z[i];
  const L = Math.hypot(dx, dz) || 1;
  return [dx / L, dz / L];
}

function reversed(p: number[]) {
  const o: number[] = [];
  for (let i = p.length - 2; i >= 0; i -= 2) o.push(p[i], p[i + 1]);
  return o;
}

/** A lane together with the centreline it was offset from (vertex for vertex). */
interface Source { lane: Lane; centre: number[] }

export function buildLanes(roads: Road[]): Lane[] {
  const sources: Source[] = [];
  for (const r of roads) {
    if (r.t > ROAD_TYPE.minor || r.b) continue;
    if (r.p.length < 4) continue;
    const speed = r.t <= 2 ? 13 : r.t === 3 ? 11 : 8;
    const add = (centre: number[], off: number) => {
      const q = off ? offsetPolyline(centre, off) : centre;
      const x: number[] = [], z: number[] = [], cum: number[] = [0];
      for (let i = 0; i < q.length; i += 2) { x.push(q[i]); z.push(q[i + 1]); }
      for (let i = 1; i < x.length; i++) cum.push(cum[i - 1] + Math.hypot(x[i] - x[i - 1], z[i] - z[i - 1]));
      // Short pieces stay in: they are often the link between two junctions.
      if (cum[cum.length - 1] < 1) return;
      sources.push({ lane: { x, z, cum, len: cum[cum.length - 1], next: [], speed }, centre });
    };
    // Keep left: offset to the left of travel (negative = left).
    if (r.o === 1) add(r.p, r.w > 9 ? -r.w / 4 : 0);
    else if (r.o === -1) add(reversed(r.p), r.w > 9 ? -r.w / 4 : 0);
    else { add(r.p, -r.w / 4); add(reversed(r.p), -r.w / 4); }
  }
  linkLanes(sources);
  return sources.map((s) => s.lane);
}

/**
 * Links each lane's end to every lane whose road passes through the same point.
 * At a T-junction the stem ends partway along the through road, so a link can
 * join another lane at any distance, not only at its start.
 */
function linkLanes(sources: Source[]) {
  const index = new SegmentIndex(24);
  const owner: { lane: number; seg: number }[] = [];
  sources.forEach(({ centre }, lane) => {
    for (let i = 0; i + 3 < centre.length; i += 2) {
      index.add(centre[i], centre[i + 1], centre[i + 2], centre[i + 3]);
      owner.push({ lane, seg: i / 2 });
    }
  });
  for (const { lane: from, centre } of sources) {
    const ex = centre[centre.length - 2], ez = centre[centre.length - 1];
    const [d1x, d1z] = laneDir(from, from.len);
    index.query(ex, ez, JOIN, (id) => {
      const ax = index.ax[id], az = index.az[id], bx = index.bx[id], bz = index.bz[id];
      if (distToSeg(ex, ez, ax, az, bx, bz) > JOIN) return;
      const { lane, seg } = owner[id];
      const to = sources[lane].lane;
      const s = to.cum[seg] + (to.cum[seg + 1] - to.cum[seg]) * segParam(ex, ez, ax, az, bx, bz);
      // Nothing left to drive: this is the lane's own far end.
      if (to.len - s < JOIN * 2 && s > 0) return;
      // The same spot can match through both segments either side of a vertex, or through several cells.
      if (from.next.some((n) => n.lane === lane && Math.abs(n.s - s) < JOIN * 2)) return;
      // Skip immediate U-turns.
      const [d2x, d2z] = laneDir(to, s);
      if (d1x * d2x + d1z * d2z < -0.6) return;
      from.next.push({ lane, s });
    });
  }
}
