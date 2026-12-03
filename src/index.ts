/**
 * scroll-saw-bridge-audit
 *
 * Zero-dependency pure TypeScript geometry & topology engine for scroll saw
 * fretwork, stencil sheets, and laser/CNC wood cutouts:
 *
 *  1. 4-Connected 2D BFS Wood Continuity & Floating-Island (Dropout) Auditor
 *  2. Iterative Multi-Hop Distance-Transform Auto-Bridge Connector
 *  3. 4-Connected Marching Squares + Antipodal Closed-Loop RDP + Bounded Chaikin
 *  4. Exact Half-Pixel Felzenszwalb-Huttenlocher Squared EDT & Smoothed-Polygon
 *     Pole-of-Inaccessibility Pilot Drill Placement + Micro-Pinhole Sealing
 *  5. Scroll Saw Blade (#2/0–#12) & Wire-Gauge Pilot Drill Bit Recommender
 *
 * Zero DOM, Canvas, or Node runtime dependencies — runs identically in
 * Node.js, Bun, Deno, Web Workers, and browsers.
 *
 * Reference implementation powering https://scrollsawpatterngenerator.com/
 */

/* ============================================================================
 * 1. CORE TYPES
 * ============================================================================ */

export interface Pt {
  x: number;
  y: number;
}

export type StudioMode = "fretwork" | "stencil" | "pyrography";

/**
 * Cell states in `cellState`:
 *  0 = Cut waste (interior pocket or open background)
 *  1 = Anchored connected wood / stencil sheet
 *  2 = Outside frame clipping area
 *  3 = Floating dropout island (not 4-connected to anchored wood)
 */
export type CellStateCode = 0 | 1 | 2 | 3;

export type AnchorMode = "frame-and-edges" | "largest-component";

export interface FloatingIslandInfo {
  id: number;
  pixelCount: number;
  areaSqMm: number;
  centroidX: number;
  centroidY: number;
}

export interface PilotDrillPoint {
  id: number;
  x: number;
  y: number;
  pixelCount: number;
  clearanceMm: number;
}

export interface BridgeSegment {
  fromX: number;
  fromY: number;
  toX: number;
  toY: number;
  lengthPx: number;
  lengthMm: number;
  radiusPx: number;
}

export interface WoodAuditOptions {
  /** Pixels per millimeter (default: 1.0) */
  pxPerMm?: number;
  /** Optional mask where 1 marks pixels clipped outside the workpiece boundary */
  outsideMask?: Uint8Array | null;
  /** Optional mask where 1 marks locked structural perimeter/frame wood */
  frameLockMask?: Uint8Array | null;
  /**
   * How anchored wood is seeded:
   * - `"frame-and-edges"` (default): `frameLockMask` wood + any wood touching grid borders
   * - `"largest-component"`: largest 4-connected wood body (for freestanding name plaques)
   */
  anchorMode?: AnchorMode;
  /** Minimum island pixel count reported in `floatingIslands` (default: 3, matching production) */
  minIslandPixels?: number;
}

export interface WoodAuditResult {
  gridW: number;
  gridH: number;
  pxPerMm: number;
  /** 0 = cut waste, 1 = anchored wood, 2 = outside frame, 3 = floating island */
  cellState: Uint8Array;
  anchoredPixelCount: number;
  floatingPixelCount: number;
  floatingIslands: FloatingIslandInfo[];
  /** True when zero floating wood pixels and zero floating islands remain */
  isFullyConnected: boolean;
  /** Total count of distinct 4-connected active wood components across the grid */
  woodComponentCount: number;
}

export interface AutoBridgeInput {
  gridW: number;
  gridH: number;
  pxPerMm: number;
  cellState: Uint8Array;
}

export interface AutoBridgeMaskResult {
  updatedBridgeMask: Uint8Array;
  updatedCutMask: Uint8Array;
  bridgesAdded: number;
  bridges: BridgeSegment[];
}

export interface AutoBridgeGridOptions extends WoodAuditOptions {
  /** Desired physical bridge tab width in millimeters (default: 3.0mm) */
  bridgeWidthMm?: number;
  /** Maximum bridge solver iterations (default: 80) */
  maxIterations?: number;
}

export interface AutoBridgeGridResult {
  binaryWood: Uint8Array;
  updatedBridgeMask: Uint8Array;
  updatedCutMask: Uint8Array;
  bridgesAdded: number;
  bridges: BridgeSegment[];
  initialAudit: WoodAuditResult;
  finalAudit: WoodAuditResult;
}

export interface HalfPixelEdtResult {
  sw: number;
  sh: number;
  /** Squared Euclidean distance in half-pixel lattice units (0.5 px per step) */
  distSq: Float32Array;
}

export interface DrillPointSearchOptions {
  /** Pixels per millimeter (default: 1.0) */
  pxPerMm?: number;
  /** Minimum required clear hole diameter in mm; smaller pockets are auto-sealed (default: 1.21 for #58 drill + 0.14mm) */
  minClearDiameterMm?: number;
  /** Optional outside frame clipping mask (1 = outside) */
  outsideMask?: Uint8Array | null;
  /** Optional precomputed cellState (0/1/2/3); computed via `auditWoodConnectivity` if omitted */
  cellState?: Uint8Array;
}

export interface DrillPointSearchResult {
  drillPoints: PilotDrillPoint[];
  sealedWood: Uint8Array;
  sealedCellState: Uint8Array;
  sealedPinholePixels: number;
}

export interface AsciiGrid {
  binaryWood: Uint8Array;
  gridW: number;
  gridH: number;
}

/* ============================================================================
 * 2. 4-CONNECTED 2D BFS WOOD CONTINUITY & FLOATING-ISLAND AUDITOR
 * ============================================================================ */

function assertValidGrid(mask: Uint8Array, gridW: number, gridH: number, name: string): void {
  if (!Number.isInteger(gridW) || gridW <= 0 || !Number.isInteger(gridH) || gridH <= 0) {
    throw new RangeError(`${name}: gridW (${gridW}) and gridH (${gridH}) must be positive integers.`);
  }
  if (mask.length !== gridW * gridH) {
    throw new RangeError(
      `${name}: expected length ${gridW * gridH} (${gridW}x${gridH}), got ${mask.length}.`
    );
  }
}

/**
 * Counts distinct 4-connected active wood components (`binaryWood[i] === 1 && !outsideMask[i]`).
 */
export function countWoodComponents4(
  binaryWood: Uint8Array,
  gridW: number,
  gridH: number,
  outsideMask?: Uint8Array | null
): number {
  assertValidGrid(binaryWood, gridW, gridH, "countWoodComponents4");
  const total = gridW * gridH;
  const visited = new Uint8Array(total);
  const queue = new Int32Array(total);
  let components = 0;

  for (let i = 0; i < total; i++) {
    if (!binaryWood[i] || (outsideMask && outsideMask[i]) || visited[i]) continue;
    components++;
    let head = 0;
    let tail = 0;
    visited[i] = 1;
    queue[tail++] = i;

    while (head < tail) {
      const cur = queue[head++];
      const cx = cur % gridW;
      const cy = (cur - cx) / gridW;

      if (cx > 0) {
        const nb = cur - 1;
        if (binaryWood[nb] && !(outsideMask && outsideMask[nb]) && !visited[nb]) {
          visited[nb] = 1;
          queue[tail++] = nb;
        }
      }
      if (cx < gridW - 1) {
        const nb = cur + 1;
        if (binaryWood[nb] && !(outsideMask && outsideMask[nb]) && !visited[nb]) {
          visited[nb] = 1;
          queue[tail++] = nb;
        }
      }
      if (cy > 0) {
        const nb = cur - gridW;
        if (binaryWood[nb] && !(outsideMask && outsideMask[nb]) && !visited[nb]) {
          visited[nb] = 1;
          queue[tail++] = nb;
        }
      }
      if (cy < gridH - 1) {
        const nb = cur + gridW;
        if (binaryWood[nb] && !(outsideMask && outsideMask[nb]) && !visited[nb]) {
          visited[nb] = 1;
          queue[tail++] = nb;
        }
      }
    }
  }

  return components;
}

/**
 * 2D BFS Connected-Component Floating-Island Auditor (4-connected structural wood integrity).
 *
 * Strictly uses 4-connectivity (N/S/E/W) because two wood pixels touching only across
 * a diagonal corner have zero physical wood cross-section and snap apart on the scroll saw.
 */
export function auditWoodConnectivity(
  binaryWood: Uint8Array,
  gridW: number,
  gridH: number,
  options: WoodAuditOptions = {}
): WoodAuditResult {
  assertValidGrid(binaryWood, gridW, gridH, "auditWoodConnectivity");
  const total = gridW * gridH;
  const pxPerMm = options.pxPerMm ?? 1;
  if (!(pxPerMm > 0)) {
    throw new RangeError(`auditWoodConnectivity: pxPerMm (${pxPerMm}) must be > 0.`);
  }
  const pxAreaSqMm = 1 / (pxPerMm * pxPerMm);
  const outsideMask = options.outsideMask ?? null;
  const frameLockMask = options.frameLockMask ?? null;
  const anchorMode = options.anchorMode ?? "frame-and-edges";
  const minIslandPixels = options.minIslandPixels ?? 3;

  if (outsideMask) assertValidGrid(outsideMask, gridW, gridH, "outsideMask");
  if (frameLockMask) assertValidGrid(frameLockMask, gridW, gridH, "frameLockMask");

  const cellState = new Uint8Array(total);
  const queue = new Int32Array(total);
  const floatingIslands: FloatingIslandInfo[] = [];

  if (anchorMode === "largest-component") {
    const compId = new Int32Array(total).fill(-1);
    const sizes: number[] = [];
    let cid = 0;

    for (let i = 0; i < total; i++) {
      if (outsideMask && outsideMask[i]) {
        cellState[i] = 2;
        continue;
      }
      if (!binaryWood[i] || compId[i] !== -1) continue;
      let head = 0;
      let tail = 0;
      compId[i] = cid;
      queue[tail++] = i;

      while (head < tail) {
        const cur = queue[head++];
        const cx = cur % gridW;
        const cy = (cur - cx) / gridW;
        if (cx > 0 && binaryWood[cur - 1] && !(outsideMask && outsideMask[cur - 1]) && compId[cur - 1] === -1) {
          compId[cur - 1] = cid;
          queue[tail++] = cur - 1;
        }
        if (cx < gridW - 1 && binaryWood[cur + 1] && !(outsideMask && outsideMask[cur + 1]) && compId[cur + 1] === -1) {
          compId[cur + 1] = cid;
          queue[tail++] = cur + 1;
        }
        if (cy > 0 && binaryWood[cur - gridW] && !(outsideMask && outsideMask[cur - gridW]) && compId[cur - gridW] === -1) {
          compId[cur - gridW] = cid;
          queue[tail++] = cur - gridW;
        }
        if (cy < gridH - 1 && binaryWood[cur + gridW] && !(outsideMask && outsideMask[cur + gridW]) && compId[cur + gridW] === -1) {
          compId[cur + gridW] = cid;
          queue[tail++] = cur + gridW;
        }
      }
      sizes.push(tail);
      cid++;
    }

    let mainCid = 0;
    let maxSz = -1;
    for (let c = 0; c < sizes.length; c++) {
      if (sizes[c] > maxSz) {
        maxSz = sizes[c];
        mainCid = c;
      }
    }

    let anchoredPixelCount = 0;
    let floatingPixelCount = 0;
    for (let i = 0; i < total; i++) {
      if (outsideMask && outsideMask[i]) {
        cellState[i] = 2;
      } else if (!binaryWood[i]) {
        cellState[i] = 0;
      } else if (compId[i] === mainCid) {
        cellState[i] = 1;
        anchoredPixelCount++;
      } else {
        cellState[i] = 3;
        floatingPixelCount++;
      }
    }

    for (let c = 0; c < cid; c++) {
      if (c === mainCid || sizes[c] < minIslandPixels) continue;
      let sx = 0;
      let sy = 0;
      for (let i = 0; i < total; i++) {
        if (compId[i] === c) {
          const x = i % gridW;
          sx += x;
          sy += (i - x) / gridW;
        }
      }
      floatingIslands.push({
        id: floatingIslands.length + 1,
        pixelCount: sizes[c],
        areaSqMm: Number((sizes[c] / (pxPerMm * pxPerMm)).toFixed(1)),
        centroidX: sx / sizes[c],
        centroidY: sy / sizes[c],
      });
    }

    return {
      gridW,
      gridH,
      pxPerMm,
      cellState,
      anchoredPixelCount,
      floatingPixelCount,
      floatingIslands,
      isFullyConnected: floatingIslands.length === 0 && floatingPixelCount === 0,
      woodComponentCount: cid,
    };
  }

  // Default: "frame-and-edges" anchor mode (exact match to production processScrollSawPattern)
  const visitedWood = new Uint8Array(total);
  let head = 0;
  let tail = 0;

  for (let i = 0; i < total; i++) {
    if (outsideMask && outsideMask[i]) {
      cellState[i] = 2;
      continue;
    }
    if (binaryWood[i] && frameLockMask && frameLockMask[i]) {
      visitedWood[i] = 1;
      cellState[i] = 1;
      queue[tail++] = i;
    }
  }

  // Treat any active wood touching the grid perimeter as anchored
  for (let x = 0; x < gridW; x++) {
    const topIdx = x;
    const botIdx = (gridH - 1) * gridW + x;
    if (!(outsideMask && outsideMask[topIdx]) && binaryWood[topIdx] && !visitedWood[topIdx]) {
      visitedWood[topIdx] = 1;
      cellState[topIdx] = 1;
      queue[tail++] = topIdx;
    }
    if (!(outsideMask && outsideMask[botIdx]) && binaryWood[botIdx] && !visitedWood[botIdx]) {
      visitedWood[botIdx] = 1;
      cellState[botIdx] = 1;
      queue[tail++] = botIdx;
    }
  }
  for (let y = 0; y < gridH; y++) {
    const lIdx = y * gridW;
    const rIdx = y * gridW + (gridW - 1);
    if (!(outsideMask && outsideMask[lIdx]) && binaryWood[lIdx] && !visitedWood[lIdx]) {
      visitedWood[lIdx] = 1;
      cellState[lIdx] = 1;
      queue[tail++] = lIdx;
    }
    if (!(outsideMask && outsideMask[rIdx]) && binaryWood[rIdx] && !visitedWood[rIdx]) {
      visitedWood[rIdx] = 1;
      cellState[rIdx] = 1;
      queue[tail++] = rIdx;
    }
  }

  // Flood-fill all anchored safe wood (4-connected structural integrity)
  while (head < tail) {
    const cur = queue[head++];
    const cx = cur % gridW;
    const cy = (cur - cx) / gridW;

    if (cx > 0) {
      const nb = cur - 1;
      if (!(outsideMask && outsideMask[nb]) && binaryWood[nb] && !visitedWood[nb]) {
        visitedWood[nb] = 1;
        cellState[nb] = 1;
        queue[tail++] = nb;
      }
    }
    if (cx < gridW - 1) {
      const nb = cur + 1;
      if (!(outsideMask && outsideMask[nb]) && binaryWood[nb] && !visitedWood[nb]) {
        visitedWood[nb] = 1;
        cellState[nb] = 1;
        queue[tail++] = nb;
      }
    }
    if (cy > 0) {
      const nb = cur - gridW;
      if (!(outsideMask && outsideMask[nb]) && binaryWood[nb] && !visitedWood[nb]) {
        visitedWood[nb] = 1;
        cellState[nb] = 1;
        queue[tail++] = nb;
      }
    }
    if (cy < gridH - 1) {
      const nb = cur + gridW;
      if (!(outsideMask && outsideMask[nb]) && binaryWood[nb] && !visitedWood[nb]) {
        visitedWood[nb] = 1;
        cellState[nb] = 1;
        queue[tail++] = nb;
      }
    }
  }

  const anchoredPixelCount = tail;
  let floatingPixelCount = 0;

  // Collect every unvisited active wood region as a Floating Dropout Island
  let islandId = 1;
  for (let i = 0; i < total; i++) {
    if ((outsideMask && outsideMask[i]) || !binaryWood[i] || visitedWood[i]) continue;
    let iHead = 0;
    let iTail = 0;
    visitedWood[i] = 1;
    cellState[i] = 3;
    queue[iTail++] = i;

    let sumX = 0;
    let sumY = 0;

    while (iHead < iTail) {
      const cur = queue[iHead++];
      const cx = cur % gridW;
      const cy = (cur - cx) / gridW;
      sumX += cx;
      sumY += cy;

      const nbs = [
        cx > 0 ? cur - 1 : -1,
        cx < gridW - 1 ? cur + 1 : -1,
        cy > 0 ? cur - gridW : -1,
        cy < gridH - 1 ? cur + gridW : -1,
      ];
      for (let k = 0; k < 4; k++) {
        const nb = nbs[k];
        if (nb >= 0 && !(outsideMask && outsideMask[nb]) && binaryWood[nb] && !visitedWood[nb]) {
          visitedWood[nb] = 1;
          cellState[nb] = 3;
          queue[iTail++] = nb;
        }
      }
    }

    floatingPixelCount += iTail;
    if (iTail >= minIslandPixels) {
      floatingIslands.push({
        id: islandId++,
        pixelCount: iTail,
        areaSqMm: Number((iTail * pxAreaSqMm).toFixed(1)),
        centroidX: sumX / iTail,
        centroidY: sumY / iTail,
      });
    }
  }

  const woodComponentCount = countWoodComponents4(binaryWood, gridW, gridH, outsideMask);

  return {
    gridW,
    gridH,
    pxPerMm,
    cellState,
    anchoredPixelCount,
    floatingPixelCount,
    floatingIslands,
    isFullyConnected: floatingIslands.length === 0 && floatingPixelCount === 0,
    woodComponentCount,
  };
}

/* ============================================================================
 * 3. CAPSULE BRIDGE STAMPER & ITERATIVE MULTI-HOP AUTO-BRIDGE SOLVER
 * ============================================================================ */

/**
 * Stamps a solid capsule wood bridge between `(x0, y0)` and `(x1, y1)`
 * with radius `radiusPx` onto `mask`.
 */
export function stampCapsuleStroke(
  mask: Uint8Array,
  gridW: number,
  gridH: number,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  radiusPx: number,
  val = 1
): void {
  const r = Math.max(0.9, radiusPx);
  const rSq = r * r;
  const minX = Math.max(0, Math.floor(Math.min(x0, x1) - r - 1));
  const maxX = Math.min(gridW - 1, Math.ceil(Math.max(x0, x1) + r + 1));
  const minY = Math.max(0, Math.floor(Math.min(y0, y1) - r - 1));
  const maxY = Math.min(gridH - 1, Math.ceil(Math.max(y0, y1) + r + 1));

  const dx = x1 - x0;
  const dy = y1 - y0;
  const lenSq = dx * dx + dy * dy;

  for (let y = minY; y <= maxY; y++) {
    const row = y * gridW;
    for (let x = minX; x <= maxX; x++) {
      let t = 0;
      if (lenSq > 0.0001) {
        t = Math.max(0, Math.min(1, ((x - x0) * dx + (y - y0) * dy) / lenSq));
      }
      const px = x0 + t * dx;
      const py = y0 + t * dy;
      const dSq = (x - px) * (x - px) + (y - py) * (y - py);
      if (dSq <= rSq) {
        mask[row + x] = val;
      }
    }
  }
}

/**
 * 1-Click Auto-Bridge Solver:
 * Iteratively attaches the closest Floating Island to the currently anchored wood network
 * via shortest Euclidean structural wood tabs (`bridgeWidthMm`, e.g. 2.5mm–4.0mm)
 * until 0 floating islands remain — naturally handling concentric rings & nested islands.
 */
export function autoBridgeFloatingIslands(
  currentResult: AutoBridgeInput,
  existingBridgeMask?: Uint8Array,
  existingCutMask?: Uint8Array,
  bridgeWidthMm = 3.0,
  maxIterations = 80
): AutoBridgeMaskResult {
  const { gridW, gridH, pxPerMm, cellState } = currentResult;
  assertValidGrid(cellState, gridW, gridH, "autoBridgeFloatingIslands.cellState");
  const total = gridW * gridH;

  const updatedBridge = existingBridgeMask
    ? new Uint8Array(existingBridgeMask)
    : new Uint8Array(total);
  const updatedCut = existingCutMask
    ? new Uint8Array(existingCutMask)
    : new Uint8Array(total);

  // Working arrays:
  // anchored[i] = 1 for safe connected wood, floating[i] = 1 for unanchored island wood
  const anchored = new Uint8Array(total);
  const floating = new Uint8Array(total);
  const outside = new Uint8Array(total);

  let remainingFloatingPx = 0;
  for (let i = 0; i < total; i++) {
    if (cellState[i] === 2) outside[i] = 1;
    else if (cellState[i] === 1) anchored[i] = 1;
    else if (cellState[i] === 3) {
      floating[i] = 1;
      remainingFloatingPx++;
    }
  }

  const bridges: BridgeSegment[] = [];

  if (remainingFloatingPx === 0) {
    return {
      updatedBridgeMask: updatedBridge,
      updatedCutMask: updatedCut,
      bridgesAdded: 0,
      bridges,
    };
  }

  const radiusPx = Math.max(1.35, bridgeWidthMm * pxPerMm * 0.5);
  const dist = new Int32Array(total);
  const nearestAnchor = new Int32Array(total);
  const queue = new Int32Array(total);
  let bridgesAdded = 0;

  // 8-neighbor offsets for smooth shortest-path propagation
  const dxs = [-1, 1, 0, 0, -1, 1, -1, 1];
  const dys = [0, 0, -1, 1, -1, -1, 1, 1];

  for (let iter = 0; iter < maxIterations && remainingFloatingPx > 0; iter++) {
    dist.fill(-1);
    nearestAnchor.fill(-1);
    let head = 0;
    let tail = 0;

    // Seed only boundary anchored pixels (adjacent to non-anchored) for speed
    for (let i = 0; i < total; i++) {
      if (!anchored[i]) continue;
      const x = i % gridW;
      const y = (i - x) / gridW;
      const isBoundary =
        (x > 0 && !anchored[i - 1]) ||
        (x < gridW - 1 && !anchored[i + 1]) ||
        (y > 0 && !anchored[i - gridW]) ||
        (y < gridH - 1 && !anchored[i + gridW]);
      if (isBoundary) {
        dist[i] = 0;
        nearestAnchor[i] = i;
        queue[tail++] = i;
      }
    }

    let bestFloatIdx = -1;
    let bestAnchorIdx = -1;
    let bestEuclidSq = Infinity;

    while (head < tail) {
      const cur = queue[head++];
      const curSteps = dist[cur];
      // Early stop once BFS wave goes well past found shortest bridge
      if (bestFloatIdx !== -1 && curSteps * curSteps > bestEuclidSq + 16) {
        break;
      }

      const cx = cur % gridW;
      const cy = (cur - cx) / gridW;
      const srcAnchor = nearestAnchor[cur];
      const ax = srcAnchor % gridW;
      const ay = (srcAnchor - ax) / gridW;

      for (let k = 0; k < 8; k++) {
        const nx = cx + dxs[k];
        const ny = cy + dys[k];
        if (nx < 0 || nx >= gridW || ny < 0 || ny >= gridH) continue;
        const nb = ny * gridW + nx;
        if (outside[nb] || dist[nb] !== -1) continue;

        dist[nb] = curSteps + 1;
        nearestAnchor[nb] = srcAnchor;

        if (floating[nb]) {
          const dSq = (nx - ax) * (nx - ax) + (ny - ay) * (ny - ay);
          if (dSq < bestEuclidSq) {
            bestEuclidSq = dSq;
            bestFloatIdx = nb;
            bestAnchorIdx = srcAnchor;
          }
        }
        queue[tail++] = nb;
      }
    }

    if (bestFloatIdx === -1 || bestAnchorIdx === -1) break;

    const fx = bestFloatIdx % gridW;
    const fy = (bestFloatIdx - fx) / gridW;
    const ax = bestAnchorIdx % gridW;
    const ay = (bestAnchorIdx - ax) / gridW;

    // Extend 1.2px slightly into both ends so 4-connectivity is rock-solid
    const rawLen = Math.hypot(fx - ax, fy - ay);
    const len = Math.max(1, rawLen);
    const ux = (fx - ax) / len;
    const uy = (fy - ay) / len;

    stampCapsuleStroke(
      updatedBridge,
      gridW,
      gridH,
      ax - ux * 1.2,
      ay - uy * 1.2,
      fx + ux * 1.2,
      fy + uy * 1.2,
      radiusPx,
      1
    );
    // Clear any manual cut overrides under the new bridge
    stampCapsuleStroke(
      updatedCut,
      gridW,
      gridH,
      ax - ux * 1.2,
      ay - uy * 1.2,
      fx + ux * 1.2,
      fy + uy * 1.2,
      radiusPx,
      0
    );

    // Stamp bridge onto `anchored` and flood-fill newly connected floating island(s)
    const bridgeTemp = new Uint8Array(total);
    stampCapsuleStroke(
      bridgeTemp,
      gridW,
      gridH,
      ax - ux * 1.2,
      ay - uy * 1.2,
      fx + ux * 1.2,
      fy + uy * 1.2,
      radiusPx,
      1
    );

    let fHead = 0;
    let fTail = 0;
    for (let i = 0; i < total; i++) {
      if (bridgeTemp[i] && !outside[i]) {
        if (floating[i]) {
          floating[i] = 0;
          remainingFloatingPx--;
        }
        if (!anchored[i]) {
          anchored[i] = 1;
          queue[fTail++] = i;
        }
      }
    }
    // Also seed from bestFloatIdx explicitly
    if (floating[bestFloatIdx]) {
      floating[bestFloatIdx] = 0;
      remainingFloatingPx--;
      anchored[bestFloatIdx] = 1;
      queue[fTail++] = bestFloatIdx;
    }

    while (fHead < fTail) {
      const cur = queue[fHead++];
      const cx = cur % gridW;
      const cy = (cur - cx) / gridW;
      const nbs = [
        cx > 0 ? cur - 1 : -1,
        cx < gridW - 1 ? cur + 1 : -1,
        cy > 0 ? cur - gridW : -1,
        cy < gridH - 1 ? cur + gridW : -1,
      ];
      for (let k = 0; k < 4; k++) {
        const nb = nbs[k];
        if (nb >= 0 && floating[nb]) {
          floating[nb] = 0;
          remainingFloatingPx--;
          anchored[nb] = 1;
          queue[fTail++] = nb;
        }
      }
    }

    bridges.push({
      fromX: ax,
      fromY: ay,
      toX: fx,
      toY: fy,
      lengthPx: Number(rawLen.toFixed(2)),
      lengthMm: Number((rawLen / pxPerMm).toFixed(2)),
      radiusPx: Number(radiusPx.toFixed(2)),
    });
    bridgesAdded++;
  }

  return {
    updatedBridgeMask: updatedBridge,
    updatedCutMask: updatedCut,
    bridgesAdded,
    bridges,
  };
}

/**
 * High-level non-mutating helper: audits a binary wood grid, connects all floating
 * islands with shortest-path structural wood bridges, and returns the bridged wood
 * mask together with before/after connectivity audits.
 */
export function autoBridgeGrid(
  binaryWood: Uint8Array,
  gridW: number,
  gridH: number,
  options: AutoBridgeGridOptions = {}
): AutoBridgeGridResult {
  const initialAudit = auditWoodConnectivity(binaryWood, gridW, gridH, options);
  const nextWood = new Uint8Array(binaryWood);
  const total = gridW * gridH;

  if (initialAudit.floatingPixelCount === 0) {
    return {
      binaryWood: nextWood,
      updatedBridgeMask: new Uint8Array(total),
      updatedCutMask: new Uint8Array(total),
      bridgesAdded: 0,
      bridges: [],
      initialAudit,
      finalAudit: initialAudit,
    };
  }

  const bridgeWidthMm = options.bridgeWidthMm ?? 3.0;
  const maxIterations = options.maxIterations ?? 80;
  const bridgeOut = autoBridgeFloatingIslands(
    initialAudit,
    new Uint8Array(total),
    new Uint8Array(total),
    bridgeWidthMm,
    maxIterations
  );

  const outsideMask = options.outsideMask ?? null;
  for (let i = 0; i < total; i++) {
    if (!(outsideMask && outsideMask[i]) && bridgeOut.updatedBridgeMask[i]) {
      nextWood[i] = 1;
    }
  }

  const finalAudit = auditWoodConnectivity(nextWood, gridW, gridH, options);

  return {
    binaryWood: nextWood,
    updatedBridgeMask: bridgeOut.updatedBridgeMask,
    updatedCutMask: bridgeOut.updatedCutMask,
    bridgesAdded: bridgeOut.bridgesAdded,
    bridges: bridgeOut.bridges,
    initialAudit,
    finalAudit,
  };
}

/* ============================================================================
 * 4. 4-CONNECTED MARCHING SQUARES + ANTIPODAL RDP + BOUNDED CHAIKIN SMOOTHING
 * ============================================================================ */

export function perpendicularDistance(pt: Pt, a: Pt, b: Pt): number {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-6) return Math.hypot(pt.x - a.x, pt.y - a.y);
  const t = Math.max(0, Math.min(1, ((pt.x - a.x) * dx + (pt.y - a.y) * dy) / lenSq));
  return Math.hypot(pt.x - (a.x + t * dx), pt.y - (a.y + t * dy));
}

export function rdpSimplify(points: Pt[], epsilon: number): Pt[] {
  if (points.length <= 3) return points;
  let maxDist = 0;
  let index = 0;
  const end = points.length - 1;
  for (let i = 1; i < end; i++) {
    const d = perpendicularDistance(points[i], points[0], points[end]);
    if (d > maxDist) {
      index = i;
      maxDist = d;
    }
  }
  if (maxDist > epsilon) {
    const left = rdpSimplify(points.slice(0, index + 1), epsilon);
    const right = rdpSimplify(points.slice(index), epsilon);
    return left.slice(0, left.length - 1).concat(right);
  }
  return [points[0], points[end]];
}

export function chaikinSmoothClosed(
  pts: Pt[],
  iterations = 1,
  maxCutPx = 0.75
): Pt[] {
  let cur = pts;
  for (let it = 0; it < iterations; it++) {
    if (cur.length < 4) break;
    const next: Pt[] = [];
    for (let i = 0; i < cur.length; i++) {
      const p0 = cur[i];
      const p1 = cur[(i + 1) % cur.length];
      const len = Math.hypot(p1.x - p0.x, p1.y - p0.y);
      if (len < 1e-6) continue;
      const t = Math.min(0.25, maxCutPx / len);
      next.push({
        x: (1 - t) * p0.x + t * p1.x,
        y: (1 - t) * p0.y + t * p1.y,
      });
      next.push({
        x: t * p0.x + (1 - t) * p1.x,
        y: t * p0.y + (1 - t) * p1.y,
      });
    }
    cur = next;
  }
  return cur;
}

export function resolveContourSmoothingParams(
  mode: StudioMode,
  smoothing?: number
): { simplifyEpsilon: number; smoothPasses: number } {
  const s = smoothing === undefined ? 1 : Math.max(0, Math.min(5, smoothing));
  if (s === 0) {
    return { simplifyEpsilon: 0, smoothPasses: 0 };
  }
  const baseEps = mode === "pyrography" ? 0.16 + s * 0.06 : 0.18 + s * 0.07;
  return {
    simplifyEpsilon: Number(baseEps.toFixed(3)),
    smoothPasses: 1,
  };
}

function coalesceColinearClosedRing(rawRing: Pt[]): Pt[] {
  if (rawRing.length <= 3) return rawRing;
  let ring = rawRing.filter((pt, idx, arr) => {
    const prev = arr[(idx - 1 + arr.length) % arr.length];
    return Math.hypot(pt.x - prev.x, pt.y - prev.y) > 1e-6;
  });
  let changed = true;
  while (changed && ring.length > 3) {
    changed = false;
    const nextRing: Pt[] = [];
    const m = ring.length;
    for (let i = 0; i < m; i++) {
      const prev =
        nextRing.length > 0
          ? nextRing[nextRing.length - 1]
          : ring[(i - 1 + m) % m];
      const curr = ring[i];
      const next = ring[(i + 1) % m];
      const dx1 = curr.x - prev.x;
      const dy1 = curr.y - prev.y;
      const dx2 = next.x - curr.x;
      const dy2 = next.y - curr.y;
      const remaining = m - i + nextRing.length;
      if (
        remaining > 3 &&
        Math.abs(dx1 * dy2 - dy1 * dx2) <= 1e-6 &&
        dx1 * dx2 + dy1 * dy2 >= 0
      ) {
        changed = true;
        continue;
      }
      nextRing.push(curr);
    }
    ring = nextRing;
  }
  return ring;
}

/**
 * 4-Connected Marching Squares + Antipodal Split RDP + Bounded Chaikin Vector Contour Tracer.
 *
 * Saddle cases 5 and 10 deliberately keep diagonally touching 1-pixels separated
 * so vector contours match 4-connected physical wood topology.
 * Positive signed area = outer wood boundary (CW in screen Y-down);
 * Negative signed area = enclosed cutout waste hole (CCW in screen Y-down).
 */
export function traceBinaryMaskToContourLoops(
  mask: Uint8Array,
  w: number,
  h: number,
  simplifyEpsilon = 0.35,
  smoothPasses = 1
): Pt[][] {
  assertValidGrid(mask, w, h, "traceBinaryMaskToContourLoops");

  // Pad by 1 pixel of 0s around perimeter so every boundary closes cleanly
  const pw = w + 2;
  const ph = h + 2;
  const padded = new Uint8Array(pw * ph);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      padded[(y + 1) * pw + (x + 1)] = mask[y * w + x] ? 1 : 0;
    }
  }

  // Directed boundary half-edges keeping 1-pixels on the interior right-hand side (-dy, dx)
  const adj = new Map<string, string[]>();
  const addSeg = (x1: number, y1: number, x2: number, y2: number) => {
    const k1 = `${x1.toFixed(1)},${y1.toFixed(1)}`;
    const k2 = `${x2.toFixed(1)},${y2.toFixed(1)}`;
    const list = adj.get(k1);
    if (list) list.push(k2);
    else adj.set(k1, [k2]);
  };

  for (let y = 0; y < ph - 1; y++) {
    for (let x = 0; x < pw - 1; x++) {
      const tl = padded[y * pw + x];
      const tr = padded[y * pw + (x + 1)];
      const br = padded[(y + 1) * pw + (x + 1)];
      const bl = padded[(y + 1) * pw + x];
      const code = (tl << 3) | (tr << 2) | (br << 1) | bl;
      if (code === 0 || code === 15) continue;

      const cx = x - 0.5;
      const cy = y - 0.5;
      const top = [cx + 0.5, cy] as const;
      const right = [cx + 1, cy + 0.5] as const;
      const bottom = [cx + 0.5, cy + 1] as const;
      const left = [cx, cy + 0.5] as const;

      switch (code) {
        case 1:
          addSeg(left[0], left[1], bottom[0], bottom[1]);
          break;
        case 2:
          addSeg(bottom[0], bottom[1], right[0], right[1]);
          break;
        case 3:
          addSeg(left[0], left[1], right[0], right[1]);
          break;
        case 4:
          addSeg(right[0], right[1], top[0], top[1]);
          break;
        case 5:
          // 4-connected saddle (tr=1, bl=1 separated across empty diagonal)
          addSeg(left[0], left[1], bottom[0], bottom[1]);
          addSeg(right[0], right[1], top[0], top[1]);
          break;
        case 6:
          addSeg(bottom[0], bottom[1], top[0], top[1]);
          break;
        case 7:
          addSeg(left[0], left[1], top[0], top[1]);
          break;
        case 8:
          addSeg(top[0], top[1], left[0], left[1]);
          break;
        case 9:
          addSeg(top[0], top[1], bottom[0], bottom[1]);
          break;
        case 10:
          // 4-connected saddle (tl=1, br=1 separated across empty diagonal)
          addSeg(top[0], top[1], left[0], left[1]);
          addSeg(bottom[0], bottom[1], right[0], right[1]);
          break;
        case 11:
          addSeg(top[0], top[1], right[0], right[1]);
          break;
        case 12:
          addSeg(right[0], right[1], left[0], left[1]);
          break;
        case 13:
          addSeg(right[0], right[1], bottom[0], bottom[1]);
          break;
        case 14:
          addSeg(bottom[0], bottom[1], left[0], left[1]);
          break;
      }
    }
  }

  // Stitch closed loops
  const loops: Pt[][] = [];
  for (const [startKey, startList] of adj.entries()) {
    while (startList.length > 0) {
      const rawRing: Pt[] = [];
      let curKey = startKey;
      let closedCleanly = false;

      while (true) {
        const [sx, sy] = curKey.split(",").map(Number);
        rawRing.push({ x: sx, y: sy });
        const nextList = adj.get(curKey);
        if (!nextList || nextList.length === 0) break;

        let pickIdx = nextList.length - 1;
        if (nextList.length > 1 && rawRing.length >= 2) {
          const prevPt = rawRing[rawRing.length - 2];
          const curPt = rawRing[rawRing.length - 1];
          const inDx = curPt.x - prevPt.x;
          const inDy = curPt.y - prevPt.y;
          for (let i = 0; i < nextList.length; i++) {
            const [nx, ny] = nextList[i].split(",").map(Number);
            const outDx = nx - curPt.x;
            const outDy = ny - curPt.y;
            if (inDx * outDy - inDy * outDx > 0) {
              pickIdx = i;
              break;
            }
          }
        }

        const nextKey = nextList.splice(pickIdx, 1)[0];
        if (nextKey === undefined) break;
        if (nextKey === startKey) {
          closedCleanly = true;
          break;
        }
        curKey = nextKey;
      }

      if (!closedCleanly || rawRing.length < 3) continue;

      let ring = coalesceColinearClosedRing(rawRing);
      if (ring.length < 3) continue;

      // Antipodal split closed-loop RDP simplification (never collapses symmetric loops)
      if (simplifyEpsilon > 0 && ring.length >= 8) {
        const pA = ring[0];
        let idxB = 1;
        let maxDistSq = -1;
        for (let i = 1; i < ring.length; i++) {
          const dx = ring[i].x - pA.x;
          const dy = ring[i].y - pA.y;
          const dSq = dx * dx + dy * dy;
          if (dSq > maxDistSq) {
            maxDistSq = dSq;
            idxB = i;
          }
        }
        if (idxB > 0 && idxB < ring.length) {
          const half1 = rdpSimplify(ring.slice(0, idxB + 1), simplifyEpsilon);
          const half2 = rdpSimplify([...ring.slice(idxB), ring[0]], simplifyEpsilon);
          const recombined = [...half1.slice(0, -1), ...half2.slice(0, -1)];
          if (recombined.length >= 3) {
            ring = recombined;
          }
        }
      }

      const finalLoop =
        smoothPasses > 0 && ring.length >= 8
          ? chaikinSmoothClosed(ring, smoothPasses, 0.75)
          : ring;

      if (finalLoop.length >= 3) {
        loops.push(finalLoop);
      }
    }
  }

  return loops;
}

export function traceBinaryMaskToSvgPath(
  mask: Uint8Array,
  w: number,
  h: number,
  simplifyEpsilon = 0.35,
  smoothPasses = 1
): string {
  const loops = traceBinaryMaskToContourLoops(mask, w, h, simplifyEpsilon, smoothPasses);
  return loops
    .map((smoothed) => {
      const cmds = smoothed
        .map(
          (pt, idx) =>
            `${idx === 0 ? "M" : "L"}${pt.x.toFixed(2)} ${pt.y.toFixed(2)}`
        )
        .join(" ");
      return `${cmds} Z`;
    })
    .join(" ");
}

export function polygonSignedArea2D(pts: Pt[]): number {
  let area2 = 0;
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i];
    const b = pts[(i + 1) % pts.length];
    area2 += a.x * b.y - b.x * a.y;
  }
  return area2 * 0.5;
}

export function pointInPolygon2D(px: number, py: number, pts: Pt[]): boolean {
  let inside = false;
  for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
    const xi = pts[i].x;
    const yi = pts[i].y;
    const xj = pts[j].x;
    const yj = pts[j].y;
    const intersect =
      yi > py !== yj > py &&
      px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

export function maxInscribedCircleInContourHole(
  holePts: Pt[],
  nestedIslands: Pt[][] = []
): { radiusPx: number; x: number; y: number } {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of holePts) {
    if (p.x < minX) minX = p.x;
    if (p.x > maxX) maxX = p.x;
    if (p.y < minY) minY = p.y;
    if (p.y > maxY) maxY = p.y;
  }

  const evalClearance = (px: number, py: number): number => {
    if (!pointInPolygon2D(px, py, holePts)) return -1;
    for (const isl of nestedIslands) {
      if (pointInPolygon2D(px, py, isl)) return -1;
    }
    let minD = Infinity;
    for (let i = 0; i < holePts.length; i++) {
      const d = perpendicularDistance(
        { x: px, y: py },
        holePts[i],
        holePts[(i + 1) % holePts.length]
      );
      if (d < minD) minD = d;
    }
    for (const isl of nestedIslands) {
      for (let i = 0; i < isl.length; i++) {
        const d = perpendicularDistance(
          { x: px, y: py },
          isl[i],
          isl[(i + 1) % isl.length]
        );
        if (d < minD) minD = d;
      }
    }
    return minD;
  };

  let bestR = 0;
  let bestX = (minX + maxX) * 0.5;
  let bestY = (minY + maxY) * 0.5;
  const coarseStep = Math.max(0.35, Math.min(maxX - minX, maxY - minY) / 26);

  for (let y = minY; y <= maxY; y += coarseStep) {
    for (let x = minX; x <= maxX; x += coarseStep) {
      const r = evalClearance(x, y);
      if (r > bestR) {
        bestR = r;
        bestX = x;
        bestY = y;
      }
    }
  }

  const fineStep = 0.08;
  const fMinX = Math.max(minX, bestX - coarseStep);
  const fMaxX = Math.min(maxX, bestX + coarseStep);
  const fMinY = Math.max(minY, bestY - coarseStep);
  const fMaxY = Math.min(maxY, bestY + coarseStep);
  for (let y = fMinY; y <= fMaxY; y += fineStep) {
    for (let x = fMinX; x <= fMaxX; x += fineStep) {
      const r = evalClearance(x, y);
      if (r > bestR) {
        bestR = r;
        bestX = x;
        bestY = y;
      }
    }
  }

  return { radiusPx: bestR, x: bestX, y: bestY };
}

/* ============================================================================
 * 5. HALF-PIXEL FELZENSZWALB-HUTTENLOCHER EDT & PILOT DRILL PLACEMENT
 * ============================================================================ */

/**
 * Exact 2D Felzenszwalb-Huttenlocher Squared Euclidean Distance Transform
 * on the `(2 * gridW + 1) x (2 * gridH + 1)` half-pixel lattice.
 *
 * A lattice point `(ix, iy)` sits at physical grid coordinate `(ix * 0.5, iy * 0.5)`.
 * Because every half-step equals `0.5 px`, the maximum inscribed circle diameter
 * in grid pixels at `(ix, iy)` is exactly `Math.sqrt(distSq[iy * sw + ix])`
 * (and its clearance radius in pixels is `Math.sqrt(distSq[iy * sw + ix]) * 0.5`).
 */
export function computeHalfPixelSquaredEdt(
  wood: Uint8Array,
  gridW: number,
  gridH: number,
  outsideMask: Uint8Array | null = null
): HalfPixelEdtResult {
  assertValidGrid(wood, gridW, gridH, "computeHalfPixelSquaredEdt");
  const sw = gridW * 2 + 1;
  const sh = gridH * 2 + 1;
  const INF = 1e9;
  const dt = new Float32Array(sw * sh);

  for (let iy = 0; iy < sh; iy++) {
    const y0 = Math.max(0, (iy - 1) >> 1);
    const y1 = Math.min(gridH - 1, iy >> 1);
    const onBorderY = iy === 0 || iy === sh - 1;
    const rowOff = iy * sw;
    for (let ix = 0; ix < sw; ix++) {
      if (onBorderY || ix === 0 || ix === sw - 1) {
        dt[rowOff + ix] = 0;
        continue;
      }
      const x0 = Math.max(0, (ix - 1) >> 1);
      const x1 = Math.min(gridW - 1, ix >> 1);
      let touchesSolid = false;
      for (let py = y0; py <= y1 && !touchesSolid; py++) {
        const gRow = py * gridW;
        for (let px = x0; px <= x1; px++) {
          const gIdx = gRow + px;
          if (wood[gIdx] === 1 || (outsideMask && outsideMask[gIdx] === 1)) {
            touchesSolid = true;
            break;
          }
        }
      }
      dt[rowOff + ix] = touchesSolid ? 0 : INF;
    }
  }

  const maxDim = Math.max(sw, sh);
  const vBuf = new Int32Array(maxDim);
  const zBuf = new Float64Array(maxDim + 1);
  const fBuf = new Float64Array(maxDim);

  const edt1D = (n: number) => {
    let k = 0;
    vBuf[0] = 0;
    zBuf[0] = -1e12;
    zBuf[1] = 1e12;
    for (let q = 1; q < n; q++) {
      let s =
        (fBuf[q] + q * q - (fBuf[vBuf[k]] + vBuf[k] * vBuf[k])) /
        (2 * q - 2 * vBuf[k]);
      while (s <= zBuf[k]) {
        k--;
        s =
          (fBuf[q] + q * q - (fBuf[vBuf[k]] + vBuf[k] * vBuf[k])) /
          (2 * q - 2 * vBuf[k]);
      }
      k++;
      vBuf[k] = q;
      zBuf[k] = s;
      zBuf[k + 1] = 1e12;
    }
    k = 0;
    for (let q = 0; q < n; q++) {
      while (zBuf[k + 1] < q) k++;
      const dv = q - vBuf[k];
      fBuf[q] = dv * dv + fBuf[vBuf[k]];
    }
  };

  for (let ix = 0; ix < sw; ix++) {
    for (let iy = 0; iy < sh; iy++) fBuf[iy] = dt[iy * sw + ix];
    edt1D(sh);
    for (let iy = 0; iy < sh; iy++) dt[iy * sw + ix] = fBuf[iy];
  }
  for (let iy = 0; iy < sh; iy++) {
    const rowOff = iy * sw;
    for (let ix = 0; ix < sw; ix++) fBuf[ix] = dt[rowOff + ix];
    edt1D(sw);
    for (let ix = 0; ix < sw; ix++) dt[rowOff + ix] = fBuf[ix];
  }

  return { sw, sh, distSq: dt };
}

/**
 * Resolves all enclosed interior waste pockets, seals un-drillable micro-pinholes
 * in-place on `wood` and `cellState`, and computes exact pilot drill entry points
 * centered inside each surviving smoothed vector cutout contour.
 *
 * Guarantees:
 *  1. `enclosedHoleLoops === drillPoints.length` (zero unmarked interior cutouts)
 *  2. Every surviving enclosed hole physically accepts `minClearDiameterMm`
 *  3. Every `PilotDrillPoint` sits strictly inside its smoothed vector contour
 */
export function resolveInteriorCutoutsAndSealPinholes(
  wood: Uint8Array,
  cellState: Uint8Array,
  outsideMask: Uint8Array | null,
  gridW: number,
  gridH: number,
  pxPerMm: number,
  minClearDiameterMm: number
): PilotDrillPoint[] {
  assertValidGrid(wood, gridW, gridH, "resolveInteriorCutoutsAndSealPinholes.wood");
  assertValidGrid(cellState, gridW, gridH, "resolveInteriorCutoutsAndSealPinholes.cellState");

  const total = gridW * gridH;
  const visitedWaste = new Uint8Array(total);
  const queue = new Int32Array(total);

  for (let pass = 0; pass < 2; pass++) {
    visitedWaste.fill(0);
    let head = 0;
    let tail = 0;

    // Flood-fill exterior open waste from grid borders and outsideMask
    for (let i = 0; i < total; i++) {
      const x = i % gridW;
      const y = (i - x) / gridW;
      const isEdge = x === 0 || x === gridW - 1 || y === 0 || y === gridH - 1;
      const isOut = outsideMask ? outsideMask[i] === 1 : false;
      if (isOut || (isEdge && wood[i] === 0)) {
        visitedWaste[i] = 1;
        queue[tail++] = i;
      }
    }

    while (head < tail) {
      const cur = queue[head++];
      const cx = cur % gridW;
      const cy = (cur - cx) / gridW;
      if (cx > 0 && !visitedWaste[cur - 1] && wood[cur - 1] === 0) {
        visitedWaste[cur - 1] = 1;
        queue[tail++] = cur - 1;
      }
      if (cx < gridW - 1 && !visitedWaste[cur + 1] && wood[cur + 1] === 0) {
        visitedWaste[cur + 1] = 1;
        queue[tail++] = cur + 1;
      }
      if (cy > 0 && !visitedWaste[cur - gridW] && wood[cur - gridW] === 0) {
        visitedWaste[cur - gridW] = 1;
        queue[tail++] = cur - gridW;
      }
      if (cy < gridH - 1 && !visitedWaste[cur + gridW] && wood[cur + gridW] === 0) {
        visitedWaste[cur + gridW] = 1;
        queue[tail++] = cur + gridW;
      }
    }

    let hasInteriorWaste = false;
    for (let i = 0; i < total; i++) {
      if (!visitedWaste[i] && wood[i] === 0) {
        hasInteriorWaste = true;
        break;
      }
    }
    if (!hasInteriorWaste) return [];

    const { sw, distSq: dt } = computeHalfPixelSquaredEdt(wood, gridW, gridH, outsideMask);

    const candidates: Array<{
      x: number;
      y: number;
      pixels: Int32Array;
      neighborState: number;
      clearanceMm: number;
    }> = [];

    for (let i = 0; i < total; i++) {
      if (visitedWaste[i] || wood[i] !== 0) continue;
      let cHead = 0;
      let cTail = 0;
      visitedWaste[i] = 1;
      queue[cTail++] = i;

      let bestDtSq = -1;
      let bestIx = (i % gridW) * 2 + 1;
      let bestIy = Math.floor(i / gridW) * 2 + 1;
      let neighborWoodState = 1;

      while (cHead < cTail) {
        const cur = queue[cHead++];
        const cx = cur % gridW;
        const cy = (cur - cx) / gridW;

        if (cx > 0 && wood[cur - 1] === 1 && cellState[cur - 1] === 3) {
          neighborWoodState = 3;
        }

        const baseIx = cx * 2;
        const baseIy = cy * 2;
        for (let dy = 0; dy <= 2; dy++) {
          const sRow = (baseIy + dy) * sw;
          for (let dx = 0; dx <= 2; dx++) {
            const valSq = dt[sRow + baseIx + dx];
            if (valSq > bestDtSq) {
              bestDtSq = valSq;
              bestIx = baseIx + dx;
              bestIy = baseIy + dy;
            }
          }
        }

        if (cx > 0 && !visitedWaste[cur - 1] && wood[cur - 1] === 0) {
          visitedWaste[cur - 1] = 1;
          queue[cTail++] = cur - 1;
        }
        if (cx < gridW - 1 && !visitedWaste[cur + 1] && wood[cur + 1] === 0) {
          visitedWaste[cur + 1] = 1;
          queue[cTail++] = cur + 1;
        }
        if (cy > 0 && !visitedWaste[cur - gridW] && wood[cur - gridW] === 0) {
          visitedWaste[cur - gridW] = 1;
          queue[cTail++] = cur - gridW;
        }
        if (cy < gridH - 1 && !visitedWaste[cur + gridW] && wood[cur + gridW] === 0) {
          visitedWaste[cur + gridW] = 1;
          queue[cTail++] = cur + gridW;
        }
      }

      const rawDiameterPx = bestDtSq > 0 ? Math.sqrt(bestDtSq) : 0;
      const effectiveDiameterMm = Math.max(0, rawDiameterPx / pxPerMm - 0.14);

      if (effectiveDiameterMm < minClearDiameterMm) {
        for (let k = 0; k < cTail; k++) {
          const pIdx = queue[k];
          wood[pIdx] = 1;
          cellState[pIdx] = neighborWoodState;
        }
      } else {
        candidates.push({
          x: bestIx * 0.5,
          y: bestIy * 0.5,
          pixels: queue.slice(0, cTail),
          neighborState: neighborWoodState,
          clearanceMm: Number((effectiveDiameterMm * 0.5).toFixed(2)),
        });
      }
    }

    if (candidates.length === 0) return [];

    // Refine every surviving cutout against the actual smoothed vector contour loops (`smoothing = 1`)
    const { simplifyEpsilon, smoothPasses } = resolveContourSmoothingParams("fretwork", 1);
    const loops = traceBinaryMaskToContourLoops(
      wood,
      gridW,
      gridH,
      simplifyEpsilon,
      smoothPasses
    );
    const holeLoops: Array<{
      pts: Pt[];
      area: number;
      minX: number;
      maxX: number;
      minY: number;
      maxY: number;
    }> = [];
    const islandLoops: Array<{
      pts: Pt[];
      minX: number;
      maxX: number;
      minY: number;
      maxY: number;
    }> = [];

    for (const pts of loops) {
      const area = polygonSignedArea2D(pts);
      let minX = Infinity;
      let maxX = -Infinity;
      let minY = Infinity;
      let maxY = -Infinity;
      for (const p of pts) {
        if (p.x < minX) minX = p.x;
        if (p.x > maxX) maxX = p.x;
        if (p.y < minY) minY = p.y;
        if (p.y > maxY) maxY = p.y;
      }
      if (area < 0) {
        holeLoops.push({ pts, area: -area, minX, maxX, minY, maxY });
      } else if (area > 0) {
        islandLoops.push({ pts, minX, maxX, minY, maxY });
      }
    }

    const polyMinDiaMm = Math.max(0.4, minClearDiameterMm - 0.1);
    let sealedInPolyPass = false;
    const finalPoints: PilotDrillPoint[] = [];

    for (const cand of candidates) {
      let matchedHole = holeLoops.find(
        (hl) =>
          cand.x >= hl.minX &&
          cand.x <= hl.maxX &&
          cand.y >= hl.minY &&
          cand.y <= hl.maxY &&
          pointInPolygon2D(cand.x, cand.y, hl.pts)
      );
      if (!matchedHole && cand.pixels.length > 0) {
        const p0 = cand.pixels[0];
        const px = (p0 % gridW) + 0.5;
        const py = Math.floor(p0 / gridW) + 0.5;
        matchedHole = holeLoops.find(
          (hl) =>
            px >= hl.minX &&
            px <= hl.maxX &&
            py >= hl.minY &&
            py <= hl.maxY &&
            pointInPolygon2D(px, py, hl.pts)
        );
      }

      if (!matchedHole) {
        for (let k = 0; k < cand.pixels.length; k++) {
          const pIdx = cand.pixels[k];
          wood[pIdx] = 1;
          cellState[pIdx] = cand.neighborState;
        }
        sealedInPolyPass = true;
        continue;
      }

      const hole = matchedHole;
      const nested = islandLoops
        .filter(
          (il) =>
            il.minX > hole.minX &&
            il.maxX < hole.maxX &&
            il.minY > hole.minY &&
            il.maxY < hole.maxY &&
            pointInPolygon2D(il.pts[0].x, il.pts[0].y, hole.pts)
        )
        .map((il) => il.pts);

      const insc = maxInscribedCircleInContourHole(hole.pts, nested);
      const polyDiaMm = (insc.radiusPx * 2) / pxPerMm;

      if (polyDiaMm < polyMinDiaMm) {
        for (let k = 0; k < cand.pixels.length; k++) {
          const pIdx = cand.pixels[k];
          wood[pIdx] = 1;
          cellState[pIdx] = cand.neighborState;
        }
        sealedInPolyPass = true;
      } else {
        finalPoints.push({
          id: finalPoints.length + 1,
          x: Number(insc.x.toFixed(2)),
          y: Number(insc.y.toFixed(2)),
          pixelCount: cand.pixels.length,
          clearanceMm: Number((insc.radiusPx / pxPerMm).toFixed(2)),
        });
      }
    }

    if (!sealedInPolyPass || pass === 1) {
      return finalPoints;
    }
  }

  return [];
}

/**
 * Non-mutating wrapper around `resolveInteriorCutoutsAndSealPinholes`.
 */
export function findInteriorDrillPoints(
  binaryWood: Uint8Array,
  gridW: number,
  gridH: number,
  options: DrillPointSearchOptions = {}
): DrillPointSearchResult {
  const pxPerMm = options.pxPerMm ?? 1;
  const minClearDiameterMm = options.minClearDiameterMm ?? 1.21; // #58 drill (1.07mm) + 0.14mm margin
  const outsideMask = options.outsideMask ?? null;

  const sealedWood = new Uint8Array(binaryWood);
  const sealedCellState = options.cellState
    ? new Uint8Array(options.cellState)
    : auditWoodConnectivity(binaryWood, gridW, gridH, { pxPerMm, outsideMask }).cellState;

  const drillPoints = resolveInteriorCutoutsAndSealPinholes(
    sealedWood,
    sealedCellState,
    outsideMask,
    gridW,
    gridH,
    pxPerMm,
    minClearDiameterMm
  );

  let sealedPinholePixels = 0;
  for (let i = 0; i < binaryWood.length; i++) {
    if (binaryWood[i] === 0 && sealedWood[i] === 1) sealedPinholePixels++;
  }

  return {
    drillPoints,
    sealedWood,
    sealedCellState,
    sealedPinholePixels,
  };
}

/* ============================================================================
 * 6. SCROLL SAW BLADE (#2/0–#12) & WIRE-GAUGE PILOT DRILL BIT LOOKUP
 * ============================================================================ */

export type SawMaterialType =
  | "hardwood"
  | "softwood"
  | "plywood"
  | "stack-cutting"
  | "acrylic"
  | "metal";

export type CutIntricacy =
  | "tight-fretwork"
  | "general-curves"
  | "smooth-exterior";

export interface BladeSpecRow {
  size: string;
  widthIn: number;
  widthMm: number;
  thicknessIn: number;
  thicknessMm: number;
  tpi: number;
  reverseTeeth: number;
  minDrillGauge: string;
  minDrillIn: number;
  minDrillMm: number;
  fractionalDrill: string;
  typicalThicknessRange: string;
}

export const STANDARD_BLADE_CHART: readonly BladeSpecRow[] = [
  {
    size: "#2/0",
    widthIn: 0.022,
    widthMm: 0.56,
    thicknessIn: 0.01,
    thicknessMm: 0.25,
    tpi: 28,
    reverseTeeth: 0,
    minDrillGauge: "#65",
    minDrillIn: 0.035,
    minDrillMm: 0.89,
    fractionalDrill: '1/32" (0.79mm)',
    typicalThicknessRange: '1/16" – 1/8" Veneer & Micro Marquetry',
  },
  {
    size: "#0",
    widthIn: 0.024,
    widthMm: 0.61,
    thicknessIn: 0.011,
    thicknessMm: 0.28,
    tpi: 25,
    reverseTeeth: 6,
    minDrillGauge: "#63",
    minDrillIn: 0.037,
    minDrillMm: 0.94,
    fractionalDrill: '3/64" (1.19mm)',
    typicalThicknessRange: '1/16" – 3/16" Delicate Fretwork Veining',
  },
  {
    size: "#1",
    widthIn: 0.029,
    widthMm: 0.74,
    thicknessIn: 0.012,
    thicknessMm: 0.3,
    tpi: 20,
    reverseTeeth: 7,
    minDrillGauge: "#60",
    minDrillIn: 0.04,
    minDrillMm: 1.02,
    fractionalDrill: '3/64" (1.19mm)',
    typicalThicknessRange: '1/8" – 1/4" Portrait Fretwork & Stack Cutting',
  },
  {
    size: "#3",
    widthIn: 0.034,
    widthMm: 0.86,
    thicknessIn: 0.014,
    thicknessMm: 0.36,
    tpi: 16,
    reverseTeeth: 5,
    minDrillGauge: "#58",
    minDrillIn: 0.042,
    minDrillMm: 1.07,
    fractionalDrill: '3/64" (1.19mm)',
    typicalThicknessRange: '1/4" – 3/8" Baltic Birch & Ornaments (Shop Go-To)',
  },
  {
    size: "#5",
    widthIn: 0.041,
    widthMm: 1.04,
    thicknessIn: 0.016,
    thicknessMm: 0.41,
    tpi: 12.5,
    reverseTeeth: 4,
    minDrillGauge: "#55",
    minDrillIn: 0.052,
    minDrillMm: 1.32,
    fractionalDrill: '1/16" (1.59mm)',
    typicalThicknessRange: '3/8" – 3/4" Hardwood Signs, Puzzles & Plaques',
  },
  {
    size: "#7",
    widthIn: 0.045,
    widthMm: 1.14,
    thicknessIn: 0.018,
    thicknessMm: 0.46,
    tpi: 11.5,
    reverseTeeth: 4,
    minDrillGauge: "#53",
    minDrillIn: 0.0595,
    minDrillMm: 1.51,
    fractionalDrill: '1/16" (1.59mm)',
    typicalThicknessRange: '1/2" – 1" Hard Maple, Walnut & Pine Plaques',
  },
  {
    size: "#9",
    widthIn: 0.053,
    widthMm: 1.35,
    thicknessIn: 0.019,
    thicknessMm: 0.48,
    tpi: 11,
    reverseTeeth: 3,
    minDrillGauge: "#50",
    minDrillIn: 0.07,
    minDrillMm: 1.78,
    fractionalDrill: '5/64" (1.98mm)',
    typicalThicknessRange: '3/4" – 1.5" Dense Hardwood, Toys & Intarsia',
  },
  {
    size: "#12",
    widthIn: 0.062,
    widthMm: 1.57,
    thicknessIn: 0.024,
    thicknessMm: 0.61,
    tpi: 9.5,
    reverseTeeth: 3,
    minDrillGauge: "#44",
    minDrillIn: 0.086,
    minDrillMm: 2.18,
    fractionalDrill: '3/32" (2.38mm)',
    typicalThicknessRange: '1.25" – 2.0" Thick Hardwood Compound Cuts',
  },
];

export interface PilotDrillLookup {
  bladeSize: string;
  minDrillGauge: string;
  minDrillIn: number;
  minDrillMm: number;
  fractionalDrill: string;
  /** Minimum clear hole diameter (mm) including standard 0.14mm fretwork safety margin */
  recommendedClearanceDiameterMm: number;
}

/**
 * Looks up a standard scroll saw blade specification by size (e.g. `"#3"`, `"3"`, `"#2/0"`, `"2/0"`).
 */
export function lookupBladeSpec(bladeSize: string): BladeSpecRow | undefined {
  const normalized = bladeSize.trim().replace(/^#/, "");
  return STANDARD_BLADE_CHART.find(
    (row) => row.size.slice(1).toLowerCase() === normalized.toLowerCase()
  );
}

/**
 * Returns the exact minimum wire-gauge pilot drill bit and clear hole diameter
 * for threading a given scroll saw blade size (`#2/0` through `#12`).
 */
export function getPilotDrillForBlade(bladeSize: string): PilotDrillLookup | undefined {
  const spec = lookupBladeSpec(bladeSize);
  if (!spec) return undefined;
  return {
    bladeSize: spec.size,
    minDrillGauge: spec.minDrillGauge,
    minDrillIn: spec.minDrillIn,
    minDrillMm: spec.minDrillMm,
    fractionalDrill: spec.fractionalDrill,
    recommendedClearanceDiameterMm: Number((spec.minDrillMm + 0.14).toFixed(2)),
  };
}

export interface BladeRecommendation {
  primaryBlade: BladeSpecRow;
  alternateBlade: BladeSpecRow;
  toothGeometry: string;
  geometryReason: string;
  spmMin: number;
  spmMax: number;
  spmGuidance: string;
  teethInMaterial: number;
  engagementStatus: "optimal" | "fine-kerf" | "coarse-clear";
  workshopTip: string;
}

/**
 * Computes optimal scroll saw blade size, tooth geometry, wire-gauge pilot drill bit,
 * stroke speed (SPM), and active teeth-in-material engagement for a workpiece setup.
 */
export function calculateScrollSawSetup(
  material: SawMaterialType,
  thicknessIn: number,
  intricacy: CutIntricacy
): BladeRecommendation {
  // Base index into STANDARD_BLADE_CHART [0..7]
  let idx = 3; // #3 default
  if (thicknessIn <= 0.09) idx = 0; // 1/16" -> #2/0
  else if (thicknessIn <= 0.2) idx = 2; // 1/8"-3/16" -> #1 (#0 when tight-fretwork)
  else if (thicknessIn <= 0.42) idx = 3; // 1/4"-3/8" -> #3 (#1 when tight-fretwork)
  else if (thicknessIn <= 0.62) idx = 4; // 1/2" -> #5
  else if (thicknessIn <= 0.85) idx = 5; // 3/4" -> #7
  else if (thicknessIn <= 1.35) idx = 6; // 1.0"-1.25" -> #9
  else idx = 7; // 1.5"-2.0" -> #12

  if (material === "hardwood" && thicknessIn > 0.55) {
    idx += 1;
  }
  if (material === "metal") {
    idx = thicknessIn <= 0.08 ? 0 : thicknessIn <= 0.15 ? 1 : 2;
  }

  if (intricacy === "tight-fretwork") {
    idx -= 1;
  } else if (intricacy === "smooth-exterior") {
    idx += 1;
  }

  idx = Math.max(0, Math.min(7, idx));

  const primaryBlade = STANDARD_BLADE_CHART[idx];
  let altIdx =
    intricacy === "tight-fretwork"
      ? Math.min(7, idx + 1)
      : Math.max(0, idx - 1);
  if (altIdx === idx) {
    altIdx = idx === 7 ? 6 : 1;
  }
  const alternateBlade = STANDARD_BLADE_CHART[altIdx];

  let toothGeometry = "Ultra-Reverse (Every 3rd Tooth Reversed)";
  let geometryReason =
    "Downward top teeth cut briskly while every 3rd up-pointing tooth shears bottom-face fibers cleanly, eliminating underside sanding on fretwork.";
  let spmMin = 1150;
  let spmMax = 1450;
  let spmGuidance =
    "Medium-high speed with relaxed forward feed pressure—let the teeth clear sawdust without forcing the blade.";
  let workshopTip =
    "Apply clear packing tape over your spray-mounted paper pattern; the polypropylene film lubricates the blade to prevent cherry and maple scorch marks.";

  if (material === "plywood") {
    toothGeometry =
      intricacy === "tight-fretwork" && thicknessIn <= 0.25
        ? "Spiral (360° Portrait) or Ultra-Reverse"
        : "Ultra-Reverse / Flying Dutchman UR";
    geometryReason =
      "Baltic birch face veneers splinter easily on the exit stroke. Ultra-Reverse teeth slice cleanly upward on the upstroke so delicate bridges stay intact.";
    spmMin = 1100;
    spmMax = 1400;
    workshopTip =
      "Inspect Baltic birch edges under bright light before adhering your pattern so hidden core voids never fall across narrow 2.5mm fretwork bridges.";
  } else if (material === "stack-cutting") {
    toothGeometry = "Ultra-Reverse or Precision Ground (PGT)";
    geometryReason =
      "Stacking 2–4 sheets multiplies total thickness and sawdust volume. Wide gullets clear packed dust between taped layers while keeping cuts dead plumb (90°).";
    spmMin = 1200;
    spmMax = 1550;
    workshopTip =
      "Wrap stack edges tightly with blue painter's tape (or hot-melt glue dabs in waste corners) and measure total combined stack height as your true thickness.";
  } else if (material === "softwood") {
    toothGeometry = "Skip-Tooth or Reverse Skip-Tooth";
    geometryReason =
      "Fibrous softwoods like pine, basswood, and western red cedar produce fluffy sawdust that clogs fine teeth. Skip-tooth wide gullets eject chips rapidly.";
    spmMin = 1250;
    spmMax = 1600;
    workshopTip =
      "Softwood earlywood/latewood grain rings vary in density—relax fingertip pressure so the blade does not drift along hard winter grain lines.";
  } else if (material === "acrylic") {
    toothGeometry = "Crown-Tooth (2-Way Symmetrical)";
    geometryReason =
      "Crown teeth cut gently on both up and down strokes with zero hook angle, preventing brittle cast acrylic from chipping or friction-welding behind the kerf.";
    spmMin = 550;
    spmMax = 800;
    spmGuidance =
      "Run SLOW (550–800 SPM)! High blade speed melts extruded Plexiglass right back together behind the blade.";
    workshopTip =
      "Leave the factory protective masking film on both sides of the acrylic sheet and apply a strip of clear packing tape on top to prevent kerf re-welding.";
  } else if (material === "metal") {
    toothGeometry = "Jeweler's Metal Piercing (Hardened Skip/Regular)";
    geometryReason =
      "Non-ferrous brass, copper, and aluminum sheet require hardened, closely pitched teeth (24–36 TPI) so thin sheet stock never snags between gullets.";
    spmMin = 500;
    spmMax = 750;
    spmGuidance =
      "Low speed (500–750 SPM) with beeswax or stick blade lubricant; clamp thin sheet metal onto a 1/4\" sacrificial plywood backer.";
    workshopTip =
      "Sandwich thin brass or aluminum onto 1/8\"–1/4\" Baltic birch sacrificial plywood using double-sided tape so the metal never chatters or bends on the upstroke.";
  } else if (thicknessIn >= 1.0) {
    toothGeometry = "Skip-Tooth or Precision-Ground Double-Tooth";
    geometryReason =
      "Thick 1\"–2\" hardwood requires deep chip-clearing gullets and a stiff spine (#9 or #12) to prevent heat buildup and vertical blade bow.";
    spmMin = 1350;
    spmMax = 1700;
    spmGuidance =
      "High blade speed (1,350–1,700 SPM) paired with a patient, slow feed rate so gullets evacuate hardwood chips cleanly.";
  }

  const teethInMaterial = Number((thicknessIn * primaryBlade.tpi).toFixed(1));
  const engagementStatus =
    teethInMaterial >= 3 && teethInMaterial <= 9
      ? "optimal"
      : teethInMaterial < 3
      ? "coarse-clear"
      : "fine-kerf";

  return {
    primaryBlade,
    alternateBlade,
    toothGeometry,
    geometryReason,
    spmMin,
    spmMax,
    spmGuidance,
    teethInMaterial,
    engagementStatus,
    workshopTip,
  };
}

/* ============================================================================
 * 7. ZERO-DEPENDENCY ASCII GRID UTILITIES
 * ============================================================================ */

/**
 * Parses a multi-line ASCII pattern into a binary wood `Uint8Array`.
 * Characters `#`, `X`, `x`, `1`, `@` are wood (1); `.`, `0`, space are waste (0).
 */
export function parseAsciiGrid(ascii: string): AsciiGrid {
  const lines = ascii
    .split(/\r?\n/)
    .map((line) => line.trim())
    .filter((line) => line.length > 0);
  if (lines.length === 0) {
    throw new RangeError("parseAsciiGrid: input contains no non-empty rows.");
  }
  const gridW = lines[0].length;
  const gridH = lines.length;
  const binaryWood = new Uint8Array(gridW * gridH);

  for (let y = 0; y < gridH; y++) {
    const row = lines[y];
    if (row.length !== gridW) {
      throw new RangeError(
        `parseAsciiGrid: row ${y} has length ${row.length}, expected ${gridW}.`
      );
    }
    for (let x = 0; x < gridW; x++) {
      const ch = row[x];
      binaryWood[y * gridW + x] =
        ch === "#" || ch === "X" || ch === "x" || ch === "1" || ch === "@" ? 1 : 0;
    }
  }
  return { binaryWood, gridW, gridH };
}

/**
 * Renders a `cellState` grid into readable ASCII (`#` anchored wood, `!` floating island,
 * `.` cut waste, ` ` outside frame, `+` optional pilot drill point).
 */
export function renderAsciiGrid(
  cellState: Uint8Array,
  gridW: number,
  gridH: number,
  drillPoints?: readonly PilotDrillPoint[]
): string {
  assertValidGrid(cellState, gridW, gridH, "renderAsciiGrid");
  const drillSet = new Set<number>();
  if (drillPoints) {
    for (const pt of drillPoints) {
      const gx = Math.max(0, Math.min(gridW - 1, Math.floor(pt.x)));
      const gy = Math.max(0, Math.min(gridH - 1, Math.floor(pt.y)));
      drillSet.add(gy * gridW + gx);
    }
  }

  const rows: string[] = [];
  for (let y = 0; y < gridH; y++) {
    let line = "";
    for (let x = 0; x < gridW; x++) {
      const idx = y * gridW + x;
      if (drillSet.has(idx)) {
        line += "+";
      } else {
        const st = cellState[idx];
        line += st === 1 ? "#" : st === 3 ? "!" : st === 2 ? " " : ".";
      }
    }
    rows.push(line);
  }
  return rows.join("\n");
}
