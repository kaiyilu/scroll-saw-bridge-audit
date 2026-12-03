# scroll-saw-bridge-audit

Zero-dependency TypeScript geometry and topology library for **scroll saw fretwork**, **stencil sheets**, and **laser/CNC wood cutouts**.

Built to run identically in **Node.js, Bun, Deno, Web Workers, and browsers** with zero DOM, Canvas, or external package dependencies. Extracted directly from the pure-geometry engine powering [ScrollDraft Studio (Scroll Saw Pattern Generator)](https://scrollsawpatterngenerator.com/).

## Why This Exists

Turning a raster image, silhouette, or custom lettering into a cuttable scroll saw or stencil pattern requires solving four physical workshop constraints simultaneously:

1. **Strict 4-Connected Structural Wood Continuity (Floating-Island Audit)** — Wood pixels touching only at a diagonal corner (`8-connected`) have zero physical cross-section and snap apart on the saw. A 4-connected 2D BFS from the structural frame or main plaque body flags every unsupported dropout island (`cellState === 3`).
2. **Iterative Multi-Hop Auto-Bridging** — Standard single-pass heuristics miss nested islands (such as a bullseye inside a floating ring). Multi-source distance-transform BFS iteratively attaches the globally closest floating island to the anchored wood network with a configurable physical capsule tab (`2.5 mm–4.5 mm`) until `floatingIslands.length === 0`.
3. **Half-Pixel Exact Euclidean Distance Transform (EDT) Pilot Drill Placement** — Naive centroids fail on C-shaped or annular cutouts by landing on solid wood. Computing the exact Felzenszwalb-Huttenlocher squared EDT on the `(2W + 1) × (2H + 1)` half-pixel lattice — followed by smoothed-contour Pole-of-Inaccessibility verification — places every pilot entry hole strictly inside its cutout with guaranteed bit clearance and seals un-drillable micro-pinholes.
4. **4-Connected Marching Squares Vector Tracing** — Resolving diagonal saddles (`case 5` and `case 10`) for 4-connectivity ensures exported SVG cut paths match physical wood topology, paired with antipodal closed-loop Ramer-Douglas-Peucker simplification and bounded Chaikin smoothing.

## Floating Island → Auto-Bridge + Pilot Drill (`ASCII`)

Generated directly by `auditWoodConnectivity`, `autoBridgeGrid`, and `findInteriorDrillPoints` on a stencil letter `O` (`#` = anchored wood, `!` = floating dropout island, `.` = cut waste, `+` = verified `#58` pilot drill entry):

```text
BEFORE (1 floating island)          AFTER (0 islands, 1 component, + drill)
####################                ####################
####################                ####################
######........######                #######.......######
####............####                ####.###........####
###....!!!!!!....###      ===>      ###...#######....###
###...!!!!!!!!...###   Auto-Bridge  ###...########.+.###
###...!!!!!!!!...###     + EDT      ###...########...###
###...!!!!!!!!...###                ###...########...###
###...!!!!!!!!...###                ###...########...###
###....!!!!!!....###                ###....######....###
####............####                ####............####
######........######                ######........######
####################                ####################
####################                ####################
```

## Quick Start

Requires Node.js `>= 22.6` (built-in TypeScript type stripping), Bun, Deno, or any TS bundler. Zero `npm install` dependencies required.

```ts
import {
  auditWoodConnectivity,
  autoBridgeGrid,
  calculateScrollSawSetup,
  findInteriorDrillPoints,
  getPilotDrillForBlade,
  parseAsciiGrid,
  renderAsciiGrid,
  traceBinaryMaskToSvgPath,
} from "./src/index.ts";

const { binaryWood, gridW, gridH } = parseAsciiGrid(`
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

// 1. Audit 4-connected wood continuity
const before = auditWoodConnectivity(binaryWood, gridW, gridH, { pxPerMm: 1 });
console.log("Floating islands before:", before.floatingIslands.length); // 1

// 2. Auto-bridge all dropouts with a 2.8 mm structural tab
const bridged = autoBridgeGrid(binaryWood, gridW, gridH, {
  pxPerMm: 1,
  bridgeWidthMm: 2.8,
});
console.log("Bridges added:", bridged.bridgesAdded); // 1
console.log("Floating islands after:", bridged.finalAudit.floatingIslands.length); // 0
console.log("Wood components:", bridged.finalAudit.woodComponentCount); // 1

// 3. Look up #3 blade pilot drill clearance (#58 bit = 1.07 mm + 0.14 mm margin)
const drill = getPilotDrillForBlade("#3")!;
const holes = findInteriorDrillPoints(bridged.binaryWood, gridW, gridH, {
  pxPerMm: 1,
  minClearDiameterMm: drill.recommendedClearanceDiameterMm,
});
console.log("Pilot drill points:", holes.drillPoints);
// [ { id: 1, x: 15.24, y: 5.01, pixelCount: 75, clearanceMm: 1.57 } ]

// 4. Trace 4-connected vector SVG contours
const svgPathD = traceBinaryMaskToSvgPath(holes.sealedWood, gridW, gridH, 0.25, 1);
console.log("SVG path bytes:", svgPathD.length);

// 5. Compute workshop blade + tooth geometry + SPM recommendation
const setup = calculateScrollSawSetup("plywood", 0.25, "tight-fretwork");
console.log(setup.primaryBlade.size, setup.primaryBlade.minDrillGauge, setup.toothGeometry);
// #1 #60 Spiral (360° Portrait) or Ultra-Reverse

console.log(renderAsciiGrid(bridged.finalAudit.cellState, gridW, gridH, holes.drillPoints));
```

## API Overview

| Export | Purpose |
| --- | --- |
| `auditWoodConnectivity(wood, w, h, opts?)` | 4-connected 2D BFS dropout detector (`"frame-and-edges"` or `"largest-component"` anchor mode) returning `cellState`, `floatingIslands`, and `woodComponentCount`. |
| `autoBridgeGrid(wood, w, h, opts?)` | Non-mutating one-call solver returning bridged `binaryWood`, `BridgeSegment[]`, and before/after audits guaranteed to eliminate floating islands. |
| `autoBridgeFloatingIslands(audit, bridgeMask?, cutMask?, widthMm?)` | Low-level iterative multi-hop distance-transform solver writing capsule tabs directly to bridge/cut masks. |
| `stampCapsuleStroke(mask, w, h, x0, y0, x1, y1, r, val?)` | Rasterizes a solid capsule stroke onto a `Uint8Array` mask. |
| `computeHalfPixelSquaredEdt(wood, w, h, outsideMask?)` | Exact `(2W + 1) × (2H + 1)` half-pixel Felzenszwalb-Huttenlocher squared Euclidean distance transform. |
| `findInteriorDrillPoints(wood, w, h, opts?)` | Non-mutating enclosed waste pocket drill-point solver with automatic micro-pinhole sealing. |
| `resolveInteriorCutoutsAndSealPinholes(...)` | Low-level in-place pinhole sealer + smoothed contour Pole-of-Inaccessibility drill finder. |
| `traceBinaryMaskToContourLoops(mask, w, h, eps?, passes?)` | 4-connected Marching Squares (saddles `5` & `10`) + antipodal RDP + bounded Chaikin closed contour loops. |
| `traceBinaryMaskToSvgPath(mask, w, h, eps?, passes?)` | Formats traced contour loops into an SVG `<path d="...">` string (`fill-rule="evenodd"`). |
| `STANDARD_BLADE_CHART` | Standard scroll saw blade `#2/0`–`#12` dimensions, TPI, reverse teeth, wire-gauge pilot drill (`#65`–`#44`), and fractional equivalents. |
| `lookupBladeSpec(size)` / `getPilotDrillForBlade(size)` | Fast lookup for blade geometry and recommended minimum clear drill diameter. |
| `calculateScrollSawSetup(material, thicknessIn, intricacy)` | Recommends primary/alternate blade size, tooth geometry, SPM range, and active teeth-in-material engagement. |
| `parseAsciiGrid(ascii)` / `renderAsciiGrid(cellState, w, h, drills?)` | Zero-dependency ASCII grid helpers for tests, CLI diagnostics, and documentation. |

## Measured Performance Benchmarks

Measured on Node.js `v24.3.0` (Apple Silicon, single-threaded, zero native addons) on concentric multi-island 8" plaque grids (`pxPerMm = grid / 203.2`, 2 nested floating rings → 2 multi-hop bridges → 0 islands):

| Grid Size | 4-Connected BFS Audit | 2-Hop Auto-Bridge | Half-Pixel EDT (`(2W+1)×(2H+1)`) | 4-Connected Marching Squares |
| --- | ---: | ---: | ---: | ---: |
| `128 × 128` (`16k` px) | `1.0 ms` | `12.1 ms` | `9.3 ms` (`66k` nodes) | `5.5 ms` |
| `256 × 256` (`65k` px) | `1.4 ms` | `15.8 ms` | `7.5 ms` (`263k` nodes) | `3.8 ms` |
| `384 × 384` (`147k` px) | `1.8 ms` | `13.9 ms` | `25.8 ms` (`591k` nodes) | `6.5 ms` |
| `512 × 512` (`262k` px) | `3.6 ms` | `31.2 ms` | `27.9 ms` (`1.05M` nodes) | `7.1 ms` |

## Standard Scroll Saw Blade & Wire-Gauge Pilot Drill Table

| Blade | Width | Thickness | TPI | Min Pilot Drill | Fractional Alt |
| --- | --- | --- | ---: | --- | --- |
| `#2/0` | `0.56 mm` (`0.022"`) | `0.25 mm` | `28` | `#65` (`0.89 mm`) | `1/32"` |
| `#0` | `0.61 mm` (`0.024"`) | `0.28 mm` | `25` | `#63` (`0.94 mm`) | `3/64"` |
| `#1` | `0.74 mm` (`0.029"`) | `0.30 mm` | `20` | `#60` (`1.02 mm`) | `3/64"` |
| `#3` | `0.86 mm` (`0.034"`) | `0.36 mm` | `16` | `#58` (`1.07 mm`) | `3/64"` |
| `#5` | `1.04 mm` (`0.041"`) | `0.41 mm` | `12.5` | `#55` (`1.32 mm`) | `1/16"` |
| `#7` | `1.14 mm` (`0.045"`) | `0.46 mm` | `11.5` | `#53` (`1.51 mm`) | `1/16"` |
| `#9` | `1.35 mm` (`0.053"`) | `0.48 mm` | `11` | `#50` (`1.78 mm`) | `5/64"` |
| `#12` | `1.57 mm` (`0.062"`) | `0.61 mm` | `9.5` | `#44` (`2.18 mm`) | `3/32"` |

## Running Tests & Type Checks

```bash
# Run full unit & golden parity test suite (zero dependencies)
node --experimental-strip-types test/audit.test.mjs

# Strict TypeScript check (lib: ES2022, zero DOM types)
tsc -p tsconfig.json --noEmit --strict
```

## Live Zero-Login Tools Powered by This Engine

Explore these algorithms interactively in the browser (100% client-side, no signup required, with 1:1 printable US Letter / A4 PDF and vector SVG export):

- **[Scroll Saw Pattern Generator](https://scrollsawpatterngenerator.com/)** — Live zero-login studio for photo-to-fretwork, stencils, floating-island red alerts, 1-click Auto-Bridge, and `#58` pilot drill crosshairs.
- **[Heart Scroll Saw Patterns](https://scrollsawpatterngenerator.com/heart-scroll-saw-patterns/)** — Parametric layered, fretwork, and interlocking heart pattern generator with instant structural bridge verification.
- **[Interactive Scroll Saw Blade & Drill Chart](https://scrollsawpatterngenerator.com/scroll-saw-blade-chart/)** — Material thickness, tooth geometry, SPM, and wire-gauge pilot drill calculator.
- **[Custom Scroll Saw Name Pattern Generator](https://scrollsawpatterngenerator.com/scroll-saw-name-pattern-generator/)** — Welded freestanding name plaques and ornament medallions with automatic descender relief coves and island welding.
- **[SVG to Scroll Saw Pattern Converter](https://scrollsawpatterngenerator.com/svg-to-scroll-saw-pattern/)** — Import clean SVG silhouettes for 4-connected dropout auditing, auto-bridging, and 1:1 tiled workshop PDF export.

## License

MIT © 2026 Kaiyi Lu / ScrollDraft Studio
