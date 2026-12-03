import { describe, it } from "node:test";
import assert from "node:assert/strict";
import { pathToFileURL } from "node:url";

import {
  STANDARD_BLADE_CHART,
  auditWoodConnectivity,
  autoBridgeFloatingIslands,
  autoBridgeGrid,
  calculateScrollSawSetup,
  computeHalfPixelSquaredEdt,
  countWoodComponents4,
  findInteriorDrillPoints,
  getPilotDrillForBlade,
  lookupBladeSpec,
  maxInscribedCircleInContourHole,
  parseAsciiGrid,
  pointInPolygon2D,
  polygonSignedArea2D,
  renderAsciiGrid,
  resolveContourSmoothingParams,
  resolveInteriorCutoutsAndSealPinholes,
  stampCapsuleStroke,
  traceBinaryMaskToContourLoops,
  traceBinaryMaskToSvgPath,
} from "../src/index.ts";

/* ============================================================================
 * Helpers to construct realistic synthetic fretwork / stencil grids
 * ============================================================================ */

function makeFramedGrid(w, h, border = 3) {
  const wood = new Uint8Array(w * h);
  const frameLock = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      if (x < border || x >= w - border || y < border || y >= h - border) {
        wood[y * w + x] = 1;
        frameLock[y * w + x] = 1;
      }
    }
  }
  return { wood, frameLock };
}

function fillRect(mask, w, x0, y0, x1, y1, val) {
  for (let y = y0; y <= y1; y++) {
    for (let x = x0; x <= x1; x++) {
      mask[y * w + x] = val;
    }
  }
}

function fillCircle(mask, w, h, cx, cy, r, val) {
  const rSq = r * r;
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      const dx = x - cx;
      const dy = y - cy;
      if (dx * dx + dy * dy <= rSq) {
        mask[y * w + x] = val;
      }
    }
  }
}

/**
 * Stencil letter grids where wood (1) is the stencil sheet / plaque frame and
 * waste (0) is the letter cutout, leaving the classic counter dropouts ("O", "A", "B").
 */
const STENCIL_LETTER_O = parseAsciiGrid(`
####################
####################
######........######
####............####
###....######....###
###...########...###
###...########...###
###...########...###
###...########...###
###....######....###
####............####
######........######
####################
####################
`);

const STENCIL_LETTER_A = parseAsciiGrid(`
####################
####################
########....########
#######......#######
######...##...######
#####...####...#####
#####..######..#####
####............####
####............####
####...######...####
####...######...####
####...######...####
####################
####################
`);

const STENCIL_LETTER_B = parseAsciiGrid(`
####################
####################
####..........######
####...####....#####
####...####....#####
####..........######
####..........######
####...#####....####
####...#####....####
####...#####....####
####...........#####
####################
####################
`);

/* ============================================================================
 * 1. Floating Island Detection (4-Connected BFS)
 * ============================================================================ */

describe("Floating Island Detection (4-connected 2D BFS)", () => {
  it("detects nested concentric ring islands (2-tier and 3-tier bullseyes)", () => {
    const w = 60;
    const h = 60;
    const { wood, frameLock } = makeFramedGrid(w, h, 3);

    // Outer floating ring (r=18..22) and inner bullseye (r=0..6)
    fillCircle(wood, w, h, 30, 30, 20, 1);
    fillCircle(wood, w, h, 30, 30, 14, 0);
    fillCircle(wood, w, h, 30, 30, 6, 1);

    const audit = auditWoodConnectivity(wood, w, h, {
      pxPerMm: 2,
      frameLockMask: frameLock,
    });

    assert.equal(audit.isFullyConnected, false);
    assert.equal(audit.floatingIslands.length, 2);
    assert.equal(audit.woodComponentCount, 3); // frame + ring + bullseye

    // Both concentric islands share the center centroid ~(30, 30)
    for (const isl of audit.floatingIslands) {
      assert.ok(Math.abs(isl.centroidX - 30) < 0.01);
      assert.ok(Math.abs(isl.centroidY - 30) < 0.01);
      assert.ok(isl.pixelCount > 100);
      assert.equal(isl.areaSqMm, Number((isl.pixelCount / 4).toFixed(1)));
    }

    // 3-tier concentric rings (frame + 3 floating concentric rings)
    const w3 = 84;
    const h3 = 84;
    const g3 = makeFramedGrid(w3, h3, 3);
    fillCircle(g3.wood, w3, h3, 42, 42, 34, 1);
    fillCircle(g3.wood, w3, h3, 42, 42, 28, 0);
    fillCircle(g3.wood, w3, h3, 42, 42, 22, 1);
    fillCircle(g3.wood, w3, h3, 42, 42, 15, 0);
    fillCircle(g3.wood, w3, h3, 42, 42, 8, 1);

    const audit3 = auditWoodConnectivity(g3.wood, w3, h3, {
      pxPerMm: 1,
      frameLockMask: g3.frameLock,
    });
    assert.equal(audit3.floatingIslands.length, 3);
    assert.equal(audit3.woodComponentCount, 4);
  });

  it("detects classic stencil letter dropouts on O (1 island), A (1 island), and B (2 islands)", () => {
    const auditO = auditWoodConnectivity(
      STENCIL_LETTER_O.binaryWood,
      STENCIL_LETTER_O.gridW,
      STENCIL_LETTER_O.gridH,
      { pxPerMm: 1 }
    );
    assert.equal(auditO.floatingIslands.length, 1);
    assert.equal(auditO.floatingIslands[0].pixelCount, 44);
    assert.equal(auditO.woodComponentCount, 2);

    const auditA = auditWoodConnectivity(
      STENCIL_LETTER_A.binaryWood,
      STENCIL_LETTER_A.gridW,
      STENCIL_LETTER_A.gridH,
      { pxPerMm: 1 }
    );
    assert.equal(auditA.floatingIslands.length, 1);
    assert.equal(auditA.floatingIslands[0].pixelCount, 12);
    assert.equal(auditA.woodComponentCount, 2);

    const auditB = auditWoodConnectivity(
      STENCIL_LETTER_B.binaryWood,
      STENCIL_LETTER_B.gridW,
      STENCIL_LETTER_B.gridH,
      { pxPerMm: 1 }
    );
    assert.equal(auditB.floatingIslands.length, 2);
    assert.equal(auditB.floatingIslands[0].pixelCount, 8);
    assert.equal(auditB.floatingIslands[1].pixelCount, 15);
    assert.equal(auditB.woodComponentCount, 3);
  });

  it("enforces strict 4-connectivity (diagonal-only corner touch is flagged as floating)", () => {
    const diag = parseAsciiGrid(`
##########
#........#
#........#
#..##....#
#..##....#
#....##..#
#....##..#
#........#
#........#
##########
`);
    // Attach top-left 2x2 block to the frame so only the lower-right 2x2 touches diagonally
    diag.binaryWood[1 * diag.gridW + 3] = 1;
    diag.binaryWood[2 * diag.gridW + 3] = 1;

    const audit = auditWoodConnectivity(diag.binaryWood, diag.gridW, diag.gridH, {
      pxPerMm: 1,
    });
    assert.equal(audit.floatingIslands.length, 1);
    assert.equal(audit.floatingIslands[0].pixelCount, 4);
    assert.equal(audit.cellState[5 * diag.gridW + 5], 3);
  });

  it("detects multiple scattered islands and supports largest-component anchor mode for freestanding plaques", () => {
    const w = 48;
    const h = 48;
    const wood = new Uint8Array(w * h);

    // Freestanding main base bar (not touching grid edges)
    fillRect(wood, w, 6, 30, 41, 40, 1);
    // 4 floating islands above the base bar
    fillRect(wood, w, 8, 8, 13, 13, 1);
    fillRect(wood, w, 20, 8, 25, 13, 1);
    fillRect(wood, w, 32, 8, 37, 13, 1);
    fillRect(wood, w, 20, 20, 25, 24, 1);

    const audit = auditWoodConnectivity(wood, w, h, {
      pxPerMm: 1,
      anchorMode: "largest-component",
    });

    assert.equal(audit.floatingIslands.length, 4);
    assert.equal(audit.woodComponentCount, 5);
    assert.equal(audit.anchoredPixelCount, 36 * 11);
  });
});

/* ============================================================================
 * 2. Auto-Bridge Solver (100% Floating Island Elimination + Single Component)
 * ============================================================================ */

describe("Auto-Bridge Solver (Shortest Euclidean Structural Tabs)", () => {
  it("eliminates 100% of floating islands on stencil letters O, A, and B into a single 4-connected component", () => {
    for (const [label, grid, expectedBridges] of [
      ["O", STENCIL_LETTER_O, 1],
      ["A", STENCIL_LETTER_A, 1],
      ["B", STENCIL_LETTER_B, 2],
    ]) {
      const bridged = autoBridgeGrid(grid.binaryWood, grid.gridW, grid.gridH, {
        pxPerMm: 1,
        bridgeWidthMm: 2.8,
      });

      assert.equal(
        bridged.finalAudit.floatingIslands.length,
        0,
        `letter ${label} must have 0 floating islands`
      );
      assert.equal(
        bridged.finalAudit.floatingPixelCount,
        0,
        `letter ${label} must have 0 floating pixels`
      );
      assert.equal(
        bridged.finalAudit.isFullyConnected,
        true,
        `letter ${label} must be fully connected`
      );
      assert.equal(
        bridged.finalAudit.woodComponentCount,
        1,
        `letter ${label} must collapse into 1 single 4-connected wood component`
      );
      assert.equal(bridged.bridgesAdded, expectedBridges);
      assert.equal(bridged.bridges.length, expectedBridges);
    }
  });

  it("chains multi-hop bridges across 3-tier nested concentric rings to restore 100% single-component connectivity", () => {
    const w = 84;
    const h = 84;
    const { wood, frameLock } = makeFramedGrid(w, h, 3);
    fillCircle(wood, w, h, 42, 42, 34, 1);
    fillCircle(wood, w, h, 42, 42, 28, 0);
    fillCircle(wood, w, h, 42, 42, 22, 1);
    fillCircle(wood, w, h, 42, 42, 15, 0);
    fillCircle(wood, w, h, 42, 42, 8, 1);

    const res = autoBridgeGrid(wood, w, h, {
      pxPerMm: 1.5,
      frameLockMask: frameLock,
      bridgeWidthMm: 3.0,
    });

    assert.equal(res.initialAudit.floatingIslands.length, 3);
    assert.equal(res.bridgesAdded, 3);
    assert.equal(res.finalAudit.floatingIslands.length, 0);
    assert.equal(res.finalAudit.floatingPixelCount, 0);
    assert.equal(res.finalAudit.isFullyConnected, true);
    assert.equal(res.finalAudit.woodComponentCount, 1);
    assert.equal(countWoodComponents4(res.binaryWood, w, h), 1);
  });

  it("bridges a 4-island freestanding plaque in largest-component mode and clears manual cut overrides under bridges", () => {
    const w = 48;
    const h = 48;
    const wood = new Uint8Array(w * h);
    fillRect(wood, w, 6, 30, 41, 40, 1);
    fillRect(wood, w, 8, 8, 13, 13, 1);
    fillRect(wood, w, 20, 8, 25, 13, 1);
    fillRect(wood, w, 32, 8, 37, 13, 1);
    fillRect(wood, w, 20, 20, 25, 24, 1);

    const initial = auditWoodConnectivity(wood, w, h, {
      pxPerMm: 1,
      anchorMode: "largest-component",
    });
    const existingCut = new Uint8Array(w * h).fill(1);
    const out = autoBridgeFloatingIslands(
      initial,
      new Uint8Array(w * h),
      existingCut,
      3.0
    );

    assert.equal(out.bridgesAdded, 4);
    for (let i = 0; i < w * h; i++) {
      if (out.updatedBridgeMask[i] === 1) {
        assert.equal(out.updatedCutMask[i], 0, "bridge must clear manual cut mask");
        wood[i] = 1;
      }
    }

    const finalAudit = auditWoodConnectivity(wood, w, h, {
      pxPerMm: 1,
      anchorMode: "largest-component",
    });
    assert.equal(finalAudit.floatingIslands.length, 0);
    assert.equal(finalAudit.woodComponentCount, 1);
  });

  it("never stamps bridge wood into outsideMask pixels", () => {
    const w = 40;
    const h = 40;
    const wood = new Uint8Array(w * h);
    const outside = new Uint8Array(w * h);
    const frameLock = new Uint8Array(w * h);

    // Circular medallion with outside corners clipped
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const d = Math.hypot(x - 19.5, y - 19.5);
        const idx = y * w + x;
        if (d > 18) outside[idx] = 1;
        else if (d >= 15) {
          wood[idx] = 1;
          frameLock[idx] = 1;
        }
      }
    }
    // Floating center disk
    fillCircle(wood, w, h, 19.5, 19.5, 5, 1);

    const res = autoBridgeGrid(wood, w, h, {
      pxPerMm: 1,
      outsideMask: outside,
      frameLockMask: frameLock,
      bridgeWidthMm: 3.0,
    });

    assert.equal(res.finalAudit.floatingIslands.length, 0);
    assert.equal(res.finalAudit.woodComponentCount, 1);
    for (let i = 0; i < w * h; i++) {
      if (outside[i] === 1) {
        assert.equal(res.binaryWood[i], 0, "outside pixels must remain 0");
      }
    }
  });
});

/* ============================================================================
 * 3. Half-Pixel Felzenszwalb-Huttenlocher EDT & Interior Drill Clearance
 * ============================================================================ */

describe("Half-Pixel EDT & Enclosed Waste Pilot Drill Placement", () => {
  it("computes exact squared half-pixel Euclidean inscribed diameters for 1x1, 2x2, 5x5, and 10x10 pockets", () => {
    for (const side of [1, 2, 5, 10]) {
      const w = 24;
      const h = 24;
      const wood = new Uint8Array(w * h).fill(1);
      fillRect(wood, w, 6, 6, 6 + side - 1, 6 + side - 1, 0);

      const { sw, distSq } = computeHalfPixelSquaredEdt(wood, w, h);
      // Center of [6 .. 6+side] in half-pixel coordinates is (6*2 + side, 6*2 + side)
      const centerIx = 12 + side;
      const centerIy = 12 + side;
      const centerValSq = distSq[centerIy * sw + centerIx];

      assert.equal(
        centerValSq,
        side * side,
        `${side}x${side} square pocket center distSq must equal ${side * side}`
      );
      const exactDiameterPx = Math.sqrt(centerValSq);
      assert.equal(exactDiameterPx, side);
    }
  });

  it("places drill marks strictly inside enclosed pockets with exact clearance radius and auto-seals un-drillable pinholes", () => {
    const w = 64;
    const h = 48;
    const wood = new Uint8Array(w * h).fill(1);

    // Pocket 1: 10x10 square (x=8..17, y=8..17) -> center (13, 13), radius ~5.0 px
    fillRect(wood, w, 8, 8, 17, 17, 0);
    // Pocket 2: 16x12 rectangle (x=32..47, y=12..23) -> inscribed radius ~6.0 px
    fillRect(wood, w, 32, 12, 47, 23, 0);
    // Pocket 3: 1x1 un-drillable micro-pinhole at (26, 36) -> diameter 1.0mm < 1.21mm (#58 + 0.14mm)
    wood[36 * w + 26] = 0;

    const pxPerMm = 1.0;
    const drillSpec = getPilotDrillForBlade("#3");
    assert.ok(drillSpec);

    const res = findInteriorDrillPoints(wood, w, h, {
      pxPerMm,
      minClearDiameterMm: drillSpec.recommendedClearanceDiameterMm,
    });

    // Pinhole was sealed to solid wood
    assert.equal(res.sealedPinholePixels, 1);
    assert.equal(res.sealedWood[36 * w + 26], 1);

    // Exactly 2 surviving enclosed pockets
    assert.equal(res.drillPoints.length, 2);

    // Verify 1:1 correspondence with traced smoothed contour hole loops
    const { simplifyEpsilon, smoothPasses } = resolveContourSmoothingParams("fretwork", 1);
    const loops = traceBinaryMaskToContourLoops(
      res.sealedWood,
      w,
      h,
      simplifyEpsilon,
      smoothPasses
    );
    const holeLoops = loops.filter((loop) => polygonSignedArea2D(loop) < 0);
    assert.equal(holeLoops.length, res.drillPoints.length);

    for (const pt of res.drillPoints) {
      const gx = Math.floor(pt.x);
      const gy = Math.floor(pt.y);
      assert.equal(
        res.sealedWood[gy * w + gx],
        0,
        `drill point #${pt.id} (${pt.x}, ${pt.y}) must lie on strictly interior waste pixel`
      );
      const insideAnyHole = holeLoops.some((hl) => pointInPolygon2D(pt.x, pt.y, hl));
      assert.equal(insideAnyHole, true);
    }

    // Pocket 1: 10x10 square => center ~(13.0, 13.0), clearance radius ~5.0mm
    const p1 = res.drillPoints.find((p) => p.pixelCount === 100);
    assert.ok(p1);
    assert.ok(Math.abs(p1.x - 13) <= 0.15);
    assert.ok(Math.abs(p1.y - 13) <= 0.15);
    assert.ok(Math.abs(p1.clearanceMm - 5.0) <= 0.08);

    // Direct in-place resolveInteriorCutoutsAndSealPinholes verification
    const inPlaceWood = new Uint8Array(wood);
    const inPlaceState = auditWoodConnectivity(inPlaceWood, w, h, { pxPerMm }).cellState;
    const inPlacePoints = resolveInteriorCutoutsAndSealPinholes(
      inPlaceWood,
      inPlaceState,
      null,
      w,
      h,
      pxPerMm,
      drillSpec.recommendedClearanceDiameterMm
    );
    assert.deepEqual(inPlacePoints, res.drillPoints);
    assert.deepEqual(inPlaceWood, res.sealedWood);

    // Pocket 2: 16x12 rectangle => vertical half-span is 6.0mm (inscribed radius = 6.0mm)
    const p2 = res.drillPoints.find((p) => p.pixelCount === 192);
    assert.ok(p2);
    assert.ok(p2.x >= 37.5 && p2.x <= 42.5);
    assert.ok(Math.abs(p2.y - 18) <= 0.15);
    assert.ok(Math.abs(p2.clearanceMm - 6.0) <= 0.08);
  });

  it("places drill point strictly inside an annular channel (avoiding the center wood island where a naive centroid would fail)", () => {
    const w = 64;
    const h = 64;
    const wood = new Uint8Array(w * h).fill(1);

    // Outer circular waste pocket r=22 around (32, 32)
    fillCircle(wood, w, h, 32, 32, 22, 0);
    // Center wood island r=10 around (32, 32) bridged to the top rim so it's 100% anchored
    fillCircle(wood, w, h, 32, 32, 10, 1);
    fillRect(wood, w, 30, 8, 34, 24, 1);

    const res = findInteriorDrillPoints(wood, w, h, {
      pxPerMm: 1,
      minClearDiameterMm: 1.21,
    });

    assert.equal(res.drillPoints.length, 1);
    const pt = res.drillPoints[0];

    // Naive centroid (32, 32) is solid wood; EDT Pole-of-Inaccessibility must land in the channel!
    assert.equal(wood[32 * w + 32], 1);
    assert.equal(res.sealedWood[Math.floor(pt.y) * w + Math.floor(pt.x)], 0);
    // Radial channel width is 22 - 10 = 12 px => inscribed radius is ~6.0 px (~6mm at 1 px/mm)
    assert.ok(pt.clearanceMm >= 5.2 && pt.clearanceMm <= 6.3);
  });
});

/* ============================================================================
 * 4. 4-Connected Marching Squares Contour Tracer
 * ============================================================================ */

describe("4-Connected Marching Squares & Vector Contour Loops", () => {
  it("separates diagonal saddle cases (codes 5 and 10) into distinct closed wood loops", () => {
    // Code 10: tl=1, br=1
    const saddle10 = parseAsciiGrid(`
....
.#..
..#.
....
`);
    const loops10 = traceBinaryMaskToContourLoops(saddle10.binaryWood, 4, 4, 0, 0);
    assert.equal(loops10.length, 2);
    for (const loop of loops10) {
      assert.ok(polygonSignedArea2D(loop) > 0, "outer wood loops must have positive signed area");
    }

    // Code 5: tr=1, bl=1
    const saddle5 = parseAsciiGrid(`
....
..#.
.#..
....
`);
    const loops5 = traceBinaryMaskToContourLoops(saddle5.binaryWood, 4, 4, 0, 0);
    assert.equal(loops5.length, 2);
    for (const loop of loops5) {
      assert.ok(polygonSignedArea2D(loop) > 0);
    }
  });

  it("emits valid closed SVG path commands with opposite winding for outer perimeter vs interior hole", () => {
    const frame = parseAsciiGrid(`
############
############
##........##
##........##
##........##
##........##
############
############
`);
    const loops = traceBinaryMaskToContourLoops(
      frame.binaryWood,
      frame.gridW,
      frame.gridH,
      0.25,
      1
    );
    assert.equal(loops.length, 2);
    const areas = loops.map((l) => polygonSignedArea2D(l)).sort((a, b) => a - b);
    assert.ok(areas[0] < 0, "interior waste cutout must have negative signed area");
    assert.ok(areas[1] > 0, "outer wood boundary must have positive signed area");

    const svgPath = traceBinaryMaskToSvgPath(
      frame.binaryWood,
      frame.gridW,
      frame.gridH,
      0.25,
      1
    );
    assert.ok(svgPath.startsWith("M"));
    assert.equal((svgPath.match(/Z/g) || []).length, 2);

    // Direct maxInscribedCircleInContourHole check on the traced hole loop
    const holeLoop = loops.find((l) => polygonSignedArea2D(l) < 0);
    assert.ok(holeLoop);
    const insc = maxInscribedCircleInContourHole(holeLoop);
    assert.ok(Math.abs(insc.radiusPx - 2.0) < 0.15);
  });
});

/* ============================================================================
 * 5. Scroll Saw Blade (#2/0–#12) & Wire-Gauge Pilot Drill Chart
 * ============================================================================ */

describe("Scroll Saw Blade (#2/0–#12) & Pilot Drill Lookup", () => {
  it("contains all 8 standard blade sizes with monotonically increasing blade width & drill diameter", () => {
    assert.deepEqual(
      STANDARD_BLADE_CHART.map((b) => b.size),
      ["#2/0", "#0", "#1", "#3", "#5", "#7", "#9", "#12"]
    );
    for (let i = 1; i < STANDARD_BLADE_CHART.length; i++) {
      assert.ok(STANDARD_BLADE_CHART[i].widthMm > STANDARD_BLADE_CHART[i - 1].widthMm);
      assert.ok(STANDARD_BLADE_CHART[i].minDrillMm > STANDARD_BLADE_CHART[i - 1].minDrillMm);
      assert.ok(STANDARD_BLADE_CHART[i].tpi < STANDARD_BLADE_CHART[i - 1].tpi);
    }
  });

  it("looks up wire-gauge pilot drills cleanly with or without leading #", () => {
    const b3 = getPilotDrillForBlade("#3");
    assert.deepEqual(b3, {
      bladeSize: "#3",
      minDrillGauge: "#58",
      minDrillIn: 0.042,
      minDrillMm: 1.07,
      fractionalDrill: '3/64" (1.19mm)',
      recommendedClearanceDiameterMm: 1.21,
    });

    assert.equal(lookupBladeSpec("2/0")?.minDrillGauge, "#65");
    assert.equal(lookupBladeSpec("#5")?.minDrillGauge, "#55");
    assert.equal(lookupBladeSpec("12")?.minDrillGauge, "#44");
    assert.equal(lookupBladeSpec("#99"), undefined);
  });

  it("computes material-aware blade, tooth geometry, SPM, and teeth-in-material recommendations", () => {
    const birchPortrait = calculateScrollSawSetup("plywood", 0.25, "tight-fretwork");
    assert.equal(birchPortrait.primaryBlade.size, "#1");
    assert.equal(birchPortrait.primaryBlade.minDrillGauge, "#60");
    assert.equal(birchPortrait.teethInMaterial, 5.0);
    assert.equal(birchPortrait.engagementStatus, "optimal");
    assert.match(birchPortrait.toothGeometry, /Spiral/);

    const walnutPlaque = calculateScrollSawSetup("hardwood", 0.75, "general-curves");
    assert.equal(walnutPlaque.primaryBlade.size, "#9");
    assert.equal(walnutPlaque.primaryBlade.minDrillGauge, "#50");

    const acrylicSign = calculateScrollSawSetup("acrylic", 0.25, "general-curves");
    assert.equal(acrylicSign.spmMin, 550);
    assert.equal(acrylicSign.spmMax, 800);
    assert.match(acrylicSign.toothGeometry, /Crown-Tooth/);

    const brassInlay = calculateScrollSawSetup("metal", 0.0625, "tight-fretwork");
    assert.equal(brassInlay.primaryBlade.size, "#2/0");
    assert.equal(brassInlay.spmMax, 750);
  });
});

/* ============================================================================
 * 6. Production Engine Golden Benchmark & Live Side-by-Side Parity Check
 * ============================================================================ */

describe("Exact Numerical Parity with ScrollDraft Studio Production Engine", () => {
  function buildProductionBenchmarkFixture() {
    const W = 64;
    const H = 64;
    const pxPerMm = 1;
    const { wood, frameLock } = makeFramedGrid(W, H, 4);

    // Floating outer ring + nested bullseye island
    fillRect(wood, W, 14, 14, 34, 34, 1);
    fillRect(wood, W, 18, 18, 30, 30, 0);
    fillRect(wood, W, 22, 22, 26, 26, 1);

    // Anchored wood block touching right border with a 9x9 drillable pocket & 1x1 pinhole
    fillRect(wood, W, 40, 14, 63, 52, 1);
    fillRect(wood, W, 45, 20, 53, 28, 0);
    wood[40 * W + 49] = 0;

    return { W, H, pxPerMm, wood, frameLock };
  }

  it("matches exact golden outputs from production scrollSawEngine.ts on the 64x64 nested-island benchmark", () => {
    const { W, H, pxPerMm, wood, frameLock } = buildProductionBenchmarkFixture();

    const preAudit = auditWoodConnectivity(wood, W, H, {
      pxPerMm,
      frameLockMask: frameLock,
    });
    assert.deepEqual(preAudit.floatingIslands, [
      { id: 1, pixelCount: 272, areaSqMm: 272, centroidX: 24, centroidY: 24 },
      { id: 2, pixelCount: 25, areaSqMm: 25, centroidX: 24, centroidY: 24 },
    ]);

    const bridged = autoBridgeGrid(wood, W, H, {
      pxPerMm,
      frameLockMask: frameLock,
      bridgeWidthMm: 3.0,
    });
    assert.equal(bridged.bridgesAdded, 2);
    assert.deepEqual(bridged.bridges, [
      { fromX: 40, fromY: 14, toX: 34, toY: 14, lengthPx: 6, lengthMm: 6, radiusPx: 1.5 },
      { fromX: 18, fromY: 17, toX: 22, toY: 22, lengthPx: 6.4, lengthMm: 6.4, radiusPx: 1.5 },
    ]);
    assert.equal(bridged.finalAudit.floatingIslands.length, 0);
    assert.equal(bridged.finalAudit.woodComponentCount, 1);

    const drills = findInteriorDrillPoints(bridged.binaryWood, W, H, {
      pxPerMm,
      minClearDiameterMm: 1.07 + 0.14,
      cellState: bridged.finalAudit.cellState,
    });
    assert.equal(drills.sealedPinholePixels, 1);
    assert.deepEqual(drills.drillPoints, [
      { id: 1, x: 16.53, y: 47.48, pixelCount: 1894, clearanceMm: 12.48 },
      { id: 2, x: 28.5, y: 20.5, pixelCount: 127, clearanceMm: 2.47 },
      { id: 3, x: 49.52, y: 24.52, pixelCount: 81, clearanceMm: 4.48 },
    ]);

    // Sanity check renderAsciiGrid utility
    const asciiOut = renderAsciiGrid(
      bridged.finalAudit.cellState,
      W,
      H,
      drills.drillPoints
    );
    assert.equal(asciiOut.split("\n").length, H);
    assert.equal((asciiOut.match(/\+/g) || []).length, 3);
    assert.equal(asciiOut.includes("!"), false);
  });

  if (process.env.SCROLL_SAW_ENGINE_PATH) {
    it("matches live production scrollSawEngine.ts bit-for-bit", async () => {
      const prod = await import(pathToFileURL(process.env.SCROLL_SAW_ENGINE_PATH).href);

      // 1. All 180 blade setup combinations
      assert.deepEqual(STANDARD_BLADE_CHART, prod.STANDARD_BLADE_CHART);
      const materials = ["hardwood", "softwood", "plywood", "stack-cutting", "acrylic", "metal"];
      const thicknesses = [0.0625, 0.125, 0.25, 0.375, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0];
      const intricacies = ["tight-fretwork", "general-curves", "smooth-exterior"];
      for (const m of materials) {
        for (const th of thicknesses) {
          for (const intr of intricacies) {
            assert.deepEqual(
              calculateScrollSawSetup(m, th, intr),
              prod.calculateScrollSawSetup(m, th, intr)
            );
          }
        }
      }

      // 2. Full pipeline parity on 64x64 nested-island + pinhole fixture
      const { W, H, wood, frameLock } = buildProductionBenchmarkFixture();
      const lum = new Uint8Array(W * H);
      for (let i = 0; i < W * H; i++) lum[i] = wood[i] ? 0 : 255;

      const prodOpts = {
        mode: "fretwork",
        threshold: 128,
        adaptiveStrength: 0,
        smoothing: 0,
        despecklePx: 0,
        invert: false,
        frameShape: "rectangle",
        borderWidthMm: 4,
        widthInches: W / 25.4,
        heightInches: H / 25.4,
        pyrographyStyle: "outline",
        mirrorHorizontal: false,
        minDrillMm: 1.07,
      };

      const prodBefore = prod.processScrollSawPattern(lum, W, H, prodOpts);
      const prodBridge = prod.autoBridgeFloatingIslands(
        prodBefore,
        new Uint8Array(W * H),
        new Uint8Array(W * H),
        3.0
      );
      const prodAfter = prod.processScrollSawPattern(
        lum,
        W,
        H,
        prodOpts,
        prodBridge.updatedBridgeMask,
        prodBridge.updatedCutMask
      );

      const libBridged = autoBridgeGrid(wood, W, H, {
        pxPerMm: prodBefore.pxPerMm,
        frameLockMask: frameLock,
        bridgeWidthMm: 3.0,
      });
      const libDrills = findInteriorDrillPoints(libBridged.binaryWood, W, H, {
        pxPerMm: prodBefore.pxPerMm,
        minClearDiameterMm: 1.07 + 0.14,
        cellState: libBridged.finalAudit.cellState,
      });

      assert.deepEqual(libBridged.initialAudit.floatingIslands, prodBefore.floatingIslands);
      assert.equal(libBridged.bridgesAdded, prodBridge.bridgesAdded);
      assert.deepEqual(libBridged.updatedBridgeMask, prodBridge.updatedBridgeMask);
      assert.deepEqual(libDrills.drillPoints, prodAfter.drillPoints);
      assert.deepEqual(libDrills.sealedWood, prodAfter.binaryWood);
      assert.equal(
        traceBinaryMaskToSvgPath(libDrills.sealedWood, W, H, 0.25, 1),
        prod.traceBinaryMaskToSvgPath(prodAfter.binaryWood, W, H, 0.25, 1)
      );
    });
  }
});

/* ============================================================================
 * 7. Low-Level Capsule Stroke & Input Validation Guards
 * ============================================================================ */

describe("Capsule Stroke Stamper & Input Guards", () => {
  it("stamps symmetric capsule strokes cleanly within grid bounds", () => {
    const mask = new Uint8Array(20 * 20);
    stampCapsuleStroke(mask, 20, 20, 4, 10, 15, 10, 1.5, 1);
    assert.equal(mask[10 * 20 + 4], 1);
    assert.equal(mask[10 * 20 + 10], 1);
    assert.equal(mask[10 * 20 + 15], 1);
    assert.equal(mask[9 * 20 + 10], 1);
    assert.equal(mask[11 * 20 + 10], 1);
    assert.equal(mask[7 * 20 + 10], 0);
  });

  it("throws RangeError on mismatched grid dimensions or invalid pxPerMm", () => {
    assert.throws(
      () => auditWoodConnectivity(new Uint8Array(10), 4, 4),
      RangeError
    );
    assert.throws(
      () => auditWoodConnectivity(new Uint8Array(16), 4, 4, { pxPerMm: 0 }),
      RangeError
    );
    assert.throws(() => parseAsciiGrid("####\n###"), RangeError);
  });
});
