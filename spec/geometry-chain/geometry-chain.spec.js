/**
 * Integration tests for the complete geometry chain:
 *
 *   same batch of vertices rotating about a pivot
 *     -> model matrix (pivot hinge + placement)
 *     -> camera view (lookAt basis)
 *     -> projection, in BOTH clip conventions:
 *          NO : OpenGL/WebGL  ndcZ in [-1, 1], depth buffer = 0.5*ndcZ + 0.5
 *          ZO : WebGPU/Vulkan/D3D/Metal  ndcZ in [0, 1], depth = ndcZ
 *     -> shared viewport convention -> screen geometry
 *     -> depth ordering
 *     -> editor unprojection (screen + depth) back to model coordinates
 *
 * The expected values are NOT produced by cross-calling gl-matrix. They come
 * from `./reference.js`, a dependency-free oracle that evaluates the defining
 * geometry (Rodrigues pivot rotation, orthonormal look-at basis, the
 * projection equations, the affine viewport map and their analytic
 * inverses), plus a set of hand-derived literal golden fractions below.
 * `./chain.js` is the gl-matrix-driven pipeline and the convention-aware
 * editor unproject helper that is actually under test.
 *
 * Everything is numeric CPU work; no WebGL, DOM or GPU is required.
 *
 * Run:  npm test            (whole repository suite)
 *   or:  npx mocha --require @babel/register --recursive spec/geometry-chain
 */

import assert from 'assert';
import * as mat4 from '../../src/mat4.js';
import * as chain from './chain.js';
import * as ref from './reference.js';

/* ------------------------------------------------------------------ */
/* Tolerances (chosen from measured Float32-vs-float64 gaps; all are   */
/* far tighter than any geometric ambiguity)                          */
/* ------------------------------------------------------------------ */

const EPS = {
  matrix: 2e-6, // gl-matrix matrices are Float32 storage vs float64 reference
  point: 2e-5, // world / eye coordinates through Float32 matrices
  clip: 2e-5, // raw clip coordinates
  ndc: 2e-6, // normalized device coordinates
  depth: 2e-6, // normalized depth-buffer values
  screen: 2e-3, // pixels (observed max forward screen gap ~7e-5)
  crossScreen: 1e-7, // NO vs ZO screen geometry (expected bit-identical xy)
  recover: 1e-3, // editor matrix-inverse recovery of model coordinates
  goldenRecover: 2e-5, // tight golden-case recovery
  analytic: 1e-9, // independent analytic unproject vs ground-truth vertices
  mono: 1e-6, // allowed Float32 wiggle in monotone depth ordering
  // A recovered point carries the Float32 matrix-inversion residual; re-projecting
  // it amplifies that residual by the projection's pixel-per-unit scale, so the
  // round-trip screen check uses a sub-pixel bound looser than the forward match.
  roundTripScreen: 0.05, // px (observed worst case ~0.02 on the extreme-ratio case)
  roundTripDepth: 1e-5,
  orthoVector: 1e-4, // screen-vector equality after Float32 viewport mapping
};

function assertClose(actual, expected, eps, message) {
  const a = Array.isArray(actual) ? actual : [actual];
  const e = Array.isArray(expected) ? expected : [expected];
  assert.strictEqual(a.length, e.length, `${message}: vector length mismatch`);
  for (let i = 0; i < e.length; i++) {
    const diff = Math.abs(a[i] - e[i]);
    assert.ok(
      Number.isFinite(a[i]) && diff <= eps,
      `${message}: component [${i}] expected ${e[i]} (±${eps}), got ${a[i]} (diff ${diff})`,
    );
  }
}

function assertMatrixClose(actual, expected, eps, message) {
  assert.strictEqual(actual.length, expected.length, `${message}: matrix length`);
  for (let i = 0; i < expected.length; i++) {
    const diff = Math.abs(actual[i] - expected[i]);
    assert.ok(
      diff <= eps,
      `${message}: entry [${i}] expected ${expected[i]} (±${eps}), got ${actual[i]} (diff ${diff})`,
    );
  }
}

/** Depth must be a strictly monotone function of view-axis distance. */
function assertMonotoneDepth(entries, label) {
  const sorted = [...entries].sort((a, b) => a.d - b.d);
  for (let i = 1; i < sorted.length; i++) {
    assert.ok(
      sorted[i].depth >= sorted[i - 1].depth - EPS.mono,
      `${label}: depth order contradicts distance order between d=${sorted[i - 1].d} and d=${sorted[i].d}: ` +
        `depth ${sorted[i - 1].depth} -> ${sorted[i].depth}`,
    );
  }
}

/* ------------------------------------------------------------------ */
/* The shared rotating vertex batch (asymmetric 3D cloud)               */
/* ------------------------------------------------------------------ */

const VERTICES = [
  [0.0, 0.0, 0.0],
  [1.6, 0.2, 0.0],
  [-1.2, 0.9, 0.3],
  [0.4, -1.1, 0.6],
  [0.2, 0.5, -1.4],
  [-0.7, -0.6, -0.8],
  [1.1, -0.8, 0.9],
  [-1.5, -0.2, 1.1],
  [0.9, 1.3, -0.5],
  [-0.3, 1.0, 1.2],
  [0.0, -0.3, 1.7],
  [0.8, 0.7, 1.5],
];

const MAIN_PIVOT = [0.35, 0.15, -0.25]; // hinge inside the cloud, off origin

const AXES = [
  { name: 'Z', axis: [0, 0, 1] },
  { name: 'X', axis: [1, 0, 0] },
  { name: 'Y', axis: [0, 1, 0] },
  { name: 'diag(1,1,1)', axis: ref.normalize3([1, 1, 1]) },
  { name: 'oblique(0.3,-0.7,0.6)', axis: ref.normalize3([0.3, -0.7, 0.6]) },
  { name: 'oblique(-0.8,0.2,0.55)', axis: ref.normalize3([-0.8, 0.2, 0.55]) },
];

const DENSE_ANGLES = [
  0, Math.PI / 12, Math.PI / 6, Math.PI / 4, Math.PI / 3, Math.PI / 2,
  (2 * Math.PI) / 3, (3 * Math.PI) / 4, Math.PI, (5 * Math.PI) / 4,
  (3 * Math.PI) / 2, (7 * Math.PI) / 4, 2 * Math.PI,
];

const SWEEP_ANGLES = Array.from({ length: 16 }, (_, k) => (k * 2 * Math.PI) / 16);

const VIEWPORTS = {
  v43: { name: 'vp-800x600', x: 0, y: 0, width: 800, height: 600 },
  v43Offset: { name: 'vp-1024x768-offset(12,20)', x: 12, y: 20, width: 1024, height: 768 },
  v169: { name: 'vp-1280x720', x: 0, y: 0, width: 1280, height: 720 },
  square: { name: 'vp-512x512-offset(8,8)', x: 8, y: 8, width: 512, height: 512 },
};

const CAMERAS = {
  front: { name: 'front', dir: [0, 0, 1], dist: 12, up: [0, 1, 0], off: [0, 0, 0] },
  obliqueA: {
    name: 'oblique-A', dir: ref.normalize3([0.35, 0.25, 0.9]), dist: 12.5,
    up: [0, 1, 0], off: [0, 0, 0],
  },
  obliqueB: {
    name: 'oblique-B', dir: ref.normalize3([-0.6, 0.35, 0.72]), dist: 13.5,
    up: [0, 1, 0], off: [0.15, -0.1, 0.05],
  },
  lowRight: {
    name: 'low-right', dir: ref.normalize3([0.8, -0.3, 0.5]), dist: 11.5,
    up: [0, 1, 0], off: [0, 0, 0],
  },
  high: {
    name: 'high-angle', dir: ref.normalize3([0.1, 0.95, 0.3]), dist: 14,
    up: [0, 0, 1], off: [-0.1, 0.05, 0],
  },
};

const PLANES = {
  standard: { name: 'near1-far40', near: 1, far: 40 },
  close: { name: 'near0.5-far25', near: 0.5, far: 25 },
  tight: { name: 'near6-far20', near: 6, far: 20 },
  wideRatio: { name: 'near0.1-far1000', near: 0.1, far: 1000 },
};

const PIVOTS = [MAIN_PIVOT, [0, 0, 0], [1.1, -0.7, 0.6]];
const PLACES = [[0, 0, 0], [0.9, -0.5, 0.3], [-0.8, 0.9, -0.3]];

/** Camera framing the world hinge H = pivot + place. */
function cameraFor(cameraDef, worldHinge) {
  const center = ref.add3(worldHinge, cameraDef.off);
  const eye = ref.add3(center, ref.scale3(cameraDef.dir, cameraDef.dist));
  return { eye, center, up: cameraDef.up };
}

function projectionParams(scenario) {
  const aspect = scenario.vp.width / scenario.vp.height;
  const p = { near: scenario.planes.near, far: scenario.planes.far };
  if (scenario.kind === ref.KIND_PERSPECTIVE) {
    return { ...p, fovy: scenario.fovy, aspect };
  }
  const halfW = scenario.halfH * aspect;
  const shiftX = scenario.shiftX || 0;
  const shiftY = scenario.shiftY || 0;
  return {
    ...p,
    left: shiftX - halfW,
    right: shiftX + halfW,
    bottom: shiftY - scenario.halfH,
    top: shiftY + scenario.halfH,
  };
}

/* ------------------------------------------------------------------ */
/* Core per-case verification: one scenario + one rotation angle, all   */
/* rotation axes and every shared vertex, both backend conventions.    */
/* ------------------------------------------------------------------ */

function checkChainCase(scenario, angle) {
  const worldHinge = ref.add3(scenario.pivot, scenario.place);
  const camera = cameraFor(scenario.camera, worldHinge);
  const params = projectionParams(scenario);
  const projectionDef = { kind: scenario.kind, params };
  const viewport = scenario.vp;
  const origin = scenario.origin || ref.ORIGIN_TOP_LEFT;
  const label =
    `${scenario.name} θ=${((angle * 180) / Math.PI).toFixed(1)}° ` +
    `origin=${origin}`;

  const view = chain.buildView(camera);
  const projections = {
    [ref.CONVENTION_NO]: chain.buildProjection(scenario.kind, ref.CONVENTION_NO, params),
    [ref.CONVENTION_ZO]: chain.buildProjection(scenario.kind, ref.CONVENTION_ZO, params),
  };

  for (const axisDef of AXES.slice(0, 4)) {
    const model = { pivot: scenario.pivot, axis: axisDef.axis, angle, place: scenario.place };
    const modelLabel = `${label} axis=${axisDef.name}`;
    const modelMatrix = chain.buildPivotModel(new Float32Array(16), model);

    const orderEntries = { [ref.CONVENTION_NO]: [], [ref.CONVENTION_ZO]: [] };

    VERTICES.forEach((local, index) => {
      const perConvention = {};

      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        const bundle = {
          model: modelMatrix, view, projection: projections[convention],
          convention, viewport, origin,
        };
        const sut = chain.evaluateVertex(bundle, local);
        const expected = ref.evaluateVertex({
          local, model, camera, projection: projectionDef,
          viewport, origin, convention,
        });
        perConvention[convention] = { sut, expected };

        // --- stage-by-stage agreement with the independent derivation ---
        assertClose(sut.world, expected.world, EPS.point, `${modelLabel} v${index} world`);
        assertClose(sut.eye, expected.eye, EPS.point, `${modelLabel} v${index} eye`);
        assertClose(sut.clip, expected.clip, EPS.clip, `${modelLabel} v${index} clip`);
        assertClose(sut.ndc, expected.ndc, EPS.ndc, `${modelLabel} v${index} ndc`);
        assertClose(sut.screen, expected.screen, EPS.screen, `${modelLabel} v${index} screen`);
        assertClose([sut.depth], [expected.depth], EPS.depth, `${modelLabel} v${index} depth`);

        // --- every swept configuration must keep the batch inside planes ---
        const d = expected.viewAxisDistance;
        assert.ok(
          d > params.near && d < params.far,
          `${modelLabel} v${index}: view distance d=${d} outside [${params.near}, ${params.far}]`,
        );

        // --- depth must equal the canonical physical mapping for the kind ---
        const physical = ref.physicalDepth(scenario.kind, d, params.near, params.far);
        assertClose([sut.depth], [physical], EPS.depth, `${modelLabel} v${index} physical depth`);

        // --- convention-specific clip-space definition ---
        if (convention === ref.CONVENTION_NO) {
          assert.ok(
            expected.ndc[2] >= -1 - 1e-6 && expected.ndc[2] <= 1 + 1e-6,
            `${modelLabel} v${index}: NO ndcZ ${expected.ndc[2]} outside [-1,1]`,
          );
        } else {
          assert.ok(
            expected.ndc[2] >= -1e-6 && expected.ndc[2] <= 1 + 1e-6,
            `${modelLabel} v${index}: ZO ndcZ ${expected.ndc[2]} outside [0,1]`,
          );
        }

        // --- editor recovery: consume the SUT screen+depth, recover model ---
        const recovered = chain.unprojectToModel({
          screen: sut.screen, depth: sut.depth, convention, viewport, origin,
          projection: projections[convention], view, model: modelMatrix,
        });
        assertClose(recovered, local, EPS.recover, `${modelLabel} v${index} editor recovery`);

        // --- independent analytic inversion must recover the ground truth ---
        const analytic = ref.unprojectModelReference({
          screen: expected.screen, depth: expected.depth, convention,
          projection: projectionDef, viewport, origin, camera, model,
        });
        assertClose(analytic.model, local, EPS.analytic, `${modelLabel} v${index} analytic unproject`);
        assertClose(recovered, analytic.model, EPS.recover, `${modelLabel} v${index} matrix-vs-analytic unproject`);

        // --- round trip: recovered model point re-projects to same screen/depth ---
        const again = chain.reprojection(bundle, recovered);
        assertClose(again.screen, sut.screen, EPS.roundTripScreen, `${modelLabel} v${index} reprojection screen`);
        assertClose([again.depth], [sut.depth], EPS.roundTripDepth, `${modelLabel} v${index} reprojection depth`);

        orderEntries[convention].push({ d, depth: sut.depth, index });
      }

      const no = perConvention[ref.CONVENTION_NO].sut;
      const zo = perConvention[ref.CONVENTION_ZO].sut;

      // --- two backends, same viewport convention => same screen geometry ---
      assertClose(no.screen, zo.screen, EPS.crossScreen, `${modelLabel} v${index} NO-vs-ZO screen`);

      // --- stored depth is the same physical [0,1] quantity in both backends ---
      assertClose([no.depth], [zo.depth], EPS.depth, `${modelLabel} v${index} NO-vs-ZO depth`);

      // --- the clip z definitions are affine-related: ndcZ_NO = 2*ndcZ_ZO - 1 ---
      assertClose(
        [no.ndc[2]], [2 * zo.ndc[2] - 1], EPS.ndc * 2,
        `${modelLabel} v${index} NO/ZO ndcZ relation`,
      );
    });

    // --- depth ordering never contradicts view-axis distance ---
    assertMonotoneDepth(orderEntries[ref.CONVENTION_NO], `${modelLabel} NO`);
    assertMonotoneDepth(orderEntries[ref.CONVENTION_ZO], `${modelLabel} ZO`);
  }
}

/* ------------------------------------------------------------------ */
/* Canonical hand-derived golden setup shared by the literal golden    */
/* tests and the convention-wiring negative controls.                  */
/*                                                                     */
/*   viewport 400x300, editor top-left origin;                         */
/*   camera eye (0,0,10) looking at origin with up +Y;                 */
/*   model = Rz(+90deg) about the ORIGIN pivot: (x,y,z) -> (-y,x,z);   */
/*   perspective fovy=90deg => f=1, aspect=4/3, near=1, far=100;      */
/*   ortho bounds l=-4,r=4,b=-3,t=3 (aspect 4/3), near=1, far=100.    */
/* ------------------------------------------------------------------ */

function goldenSetup() {
  const model = { pivot: [0, 0, 0], axis: [0, 0, 1], angle: Math.PI / 2, place: [0, 0, 0] };
  const camera = { eye: [0, 0, 10], center: [0, 0, 0], up: [0, 1, 0] };
  const viewport = { x: 0, y: 0, width: 400, height: 300 };
  const perspParams = { fovy: Math.PI / 2, aspect: 4 / 3, near: 1, far: 100 };
  const orthoParams = { left: -4, right: 4, bottom: -3, top: 3, near: 1, far: 100 };
  return {
    model, camera, viewport, perspParams, orthoParams,
    M: chain.buildPivotModel(new Float32Array(16), model),
    V: chain.buildView(camera),
    P: {
      perspNO: chain.buildProjection('perspective', ref.CONVENTION_NO, perspParams),
      perspZO: chain.buildProjection('perspective', ref.CONVENTION_ZO, perspParams),
      orthoNO: chain.buildProjection('ortho', ref.CONVENTION_NO, orthoParams),
      orthoZO: chain.buildProjection('ortho', ref.CONVENTION_ZO, orthoParams),
    },
  };
}

function goldenRun(g, matrixKey, convention, v) {
  const bundle = {
    model: g.M, view: g.V, projection: g.P[matrixKey], convention,
    viewport: g.viewport, origin: ref.ORIGIN_TOP_LEFT,
  };
  const sut = chain.evaluateVertex(bundle, v);
  const recovered = chain.unprojectToModel({
    screen: sut.screen, depth: sut.depth, convention, viewport: g.viewport,
    origin: ref.ORIGIN_TOP_LEFT, projection: g.P[matrixKey], view: g.V, model: g.M,
  });
  return { sut, recovered };
}

/* ------------------------------------------------------------------ */
/* Scenario table: projection kind x camera x viewport x planes x      */
/* placement/pivot, covering perspective and orthographic meanings.   */
/* ------------------------------------------------------------------ */

const SWEEP_SCENARIOS = [
  { name: 'P1 persp front 4:3 standard', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.front, vp: VIEWPORTS.v43, planes: PLANES.standard, pivot: MAIN_PIVOT, place: [0, 0, 0], fovy: 0.7 },
  { name: 'P2 persp oblique-A offset-4:3 wide-fov placed', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.obliqueA, vp: VIEWPORTS.v43Offset, planes: PLANES.standard, pivot: MAIN_PIVOT, place: [0.9, -0.5, 0.3], fovy: 0.95 },
  { name: 'P3 persp oblique-B 16:9 close-planes', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.obliqueB, vp: VIEWPORTS.v169, planes: PLANES.close, pivot: [0, 0, 0], place: [0, 0, 0], fovy: 0.7 },
  { name: 'P4 persp low-right square tight-planes far-pivot', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.lowRight, vp: VIEWPORTS.square, planes: PLANES.tight, pivot: [1.1, -0.7, 0.6], place: [0, 0, 0], fovy: 0.95 },
  { name: 'P5 persp high-angle wide-ratio planes placed', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.high, vp: VIEWPORTS.v43, planes: PLANES.wideRatio, pivot: MAIN_PIVOT, place: [-0.8, 0.9, -0.3], fovy: 0.7 },
  { name: 'P6 persp front 16:9 tight placed-hinge', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.front, vp: VIEWPORTS.v169, planes: PLANES.tight, pivot: MAIN_PIVOT, place: [0.4, 0.2, -0.2], fovy: 0.95 },
  { name: 'P7 persp oblique-A square close-planes', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.obliqueA, vp: VIEWPORTS.square, planes: PLANES.close, pivot: [0, 0, 0], place: [0.2, -0.3, 0.1], fovy: 0.7 },
  { name: 'P8 persp oblique-B offset far-pivot', kind: ref.KIND_PERSPECTIVE, camera: CAMERAS.obliqueB, vp: VIEWPORTS.v43Offset, planes: PLANES.standard, pivot: [1.1, -0.7, 0.6], place: [0, 0, 0], fovy: 0.95 },
  { name: 'O1 ortho front 4:3 standard', kind: ref.KIND_ORTHO, camera: CAMERAS.front, vp: VIEWPORTS.v43, planes: PLANES.standard, pivot: MAIN_PIVOT, place: [0, 0, 0], halfH: 2.6 },
  { name: 'O2 ortho oblique-A offset close', kind: ref.KIND_ORTHO, camera: CAMERAS.obliqueA, vp: VIEWPORTS.v43Offset, planes: PLANES.close, pivot: MAIN_PIVOT, place: [0, 0, 0], halfH: 3.0 },
  { name: 'O3 ortho oblique-B 16:9 tight placed', kind: ref.KIND_ORTHO, camera: CAMERAS.obliqueB, vp: VIEWPORTS.v169, planes: PLANES.tight, pivot: [0, 0, 0], place: [0.9, -0.5, 0.3], halfH: 2.4 },
  { name: 'O4 ortho low-right square standard far-pivot', kind: ref.KIND_ORTHO, camera: CAMERAS.lowRight, vp: VIEWPORTS.square, planes: PLANES.standard, pivot: [1.1, -0.7, 0.6], place: [0, 0, 0], halfH: 2.8 },
  { name: 'O5 ortho high-angle wide-ratio', kind: ref.KIND_ORTHO, camera: CAMERAS.high, vp: VIEWPORTS.v43, planes: PLANES.wideRatio, pivot: MAIN_PIVOT, place: [0, 0, 0], halfH: 3.2 },
  { name: 'O6 ortho front offset asymmetric-frustum placed', kind: ref.KIND_ORTHO, camera: CAMERAS.front, vp: VIEWPORTS.v43Offset, planes: PLANES.close, pivot: MAIN_PIVOT, place: [0.2, -0.3, 0.1], halfH: 2.6, shiftX: 0.5, shiftY: -0.3 },
];

/* ================================================================== */
/* Test suite                                                          */
/* ================================================================== */

describe('geometry chain: pivot rotation / projection / unprojection', function () {
  /* -------------------------------------------------------------- */
  describe('1. rotation about an off-origin pivot (Rodrigues reference)', function () {
    for (const axisDef of AXES) {
      describe(`axis ${axisDef.name}`, function () {
        for (const angle of DENSE_ANGLES) {
          const deg = (angle * 180) / Math.PI;
          it(`rotates the shared batch by ${deg.toFixed(0)}° around every pivot/placement`, function () {
            this.timeout(15000);
            for (const pivot of PIVOTS) {
              for (const place of PLACES) {
                const model = { pivot, axis: axisDef.axis, angle, place };
                const modelMatrix = chain.buildPivotModel(new Float32Array(16), model);
                const referenceMatrix = ref.referencePivotModelMatrix(model);
                assertMatrixClose(
                  Array.from(modelMatrix), referenceMatrix, EPS.matrix,
                  `pivot model matrix pivot=${JSON.stringify(pivot)} place=${JSON.stringify(place)}`,
                );
                for (let i = 0; i < VERTICES.length; i++) {
                  const got = Array.from(chain.transformVec3(modelMatrix, VERTICES[i]));
                  const want = ref.pivotWorldPoint(VERTICES[i], model);
                  assertClose(got, want, EPS.point, `pivot world v${i}`);
                }
                // The hinge itself is fixed by the rotation and only moved by placement.
                const hingeGot = Array.from(chain.transformVec3(modelMatrix, pivot));
                assertClose(hingeGot, ref.add3(pivot, place), EPS.point, 'pivot hinge invariance');
              }
            }
          });
        }
      });
    }
  });

  /* -------------------------------------------------------------- */
  describe('2. projection and view matrices encode the independent definitions', function () {
    const matrixCases = [
      { kind: ref.KIND_PERSPECTIVE, convention: ref.CONVENTION_NO, params: { fovy: Math.PI / 3, aspect: 16 / 9, near: 0.5, far: 100 } },
      { kind: ref.KIND_PERSPECTIVE, convention: ref.CONVENTION_ZO, params: { fovy: Math.PI / 3, aspect: 16 / 9, near: 0.5, far: 100 } },
      { kind: ref.KIND_PERSPECTIVE, convention: ref.CONVENTION_NO, params: { fovy: Math.PI / 4, aspect: 1, near: 2, far: 50 } },
      { kind: ref.KIND_PERSPECTIVE, convention: ref.CONVENTION_ZO, params: { fovy: Math.PI / 4, aspect: 1, near: 2, far: 50 } },
      { kind: ref.KIND_ORTHO, convention: ref.CONVENTION_NO, params: { left: -6, right: 6, bottom: -4, top: 4, near: 1, far: 30 } },
      { kind: ref.KIND_ORTHO, convention: ref.CONVENTION_ZO, params: { left: -6, right: 6, bottom: -4, top: 4, near: 1, far: 30 } },
      { kind: ref.KIND_ORTHO, convention: ref.CONVENTION_NO, params: { left: -3.5, right: 2.5, bottom: -2.8, top: 2.2, near: 0.2, far: 12 } },
      { kind: ref.KIND_ORTHO, convention: ref.CONVENTION_ZO, params: { left: -3.5, right: 2.5, bottom: -2.8, top: 2.2, near: 0.2, far: 12 } },
    ];

    for (const c of matrixCases) {
      it(`${c.kind} ${c.convention} matrix entries match the derived projection`, function () {
        const actual = chain.buildProjection(c.kind, c.convention, c.params);
        const expected = ref.referenceProjectionMatrix(c.kind, c.convention, c.params);
        assertMatrixClose(Array.from(actual), expected, EPS.matrix, `${c.kind} ${c.convention}`);
      });
    }

    for (const camDef of Object.values(CAMERAS)) {
      it(`lookAt matrix for camera "${camDef.name}" matches the derived camera basis`, function () {
        const camera = cameraFor(camDef, MAIN_PIVOT);
        const actual = chain.buildView(camera);
        const expected = ref.referenceViewMatrix(camera);
        assertMatrixClose(Array.from(actual), expected, EPS.matrix, `view ${camDef.name}`);
      });
    }

    it('ZO projection is the NO projection composed with the [-1,1]->[0,1] z remap', function () {
      const params = { fovy: Math.PI / 3, aspect: 16 / 9, near: 1, far: 80 };
      const pNo = chain.buildProjection(ref.KIND_PERSPECTIVE, ref.CONVENTION_NO, params);
      const pZo = chain.buildProjection(ref.KIND_PERSPECTIVE, ref.CONVENTION_ZO, params);
      // Rz maps clip z: cz' = 0.5*cz + 0.5*cw  =>  column-major entries [10]=0.5, [14]=0.5.
      const remap = new Float32Array([
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 0.5, 0,
        0, 0, 0.5, 1,
      ]);
      const composed = mat4.create();
      mat4.multiply(composed, remap, pNo);
      assertMatrixClose(Array.from(composed), Array.from(pZo), EPS.matrix, 'Rz * P_NO == P_ZO');
      assertMatrixClose(Array.from(composed), ref.referenceProjectionMatrix(ref.KIND_PERSPECTIVE, ref.CONVENTION_ZO, params), EPS.matrix, 'Rz*P_NO vs derived P_ZO');
    });
  });

  /* -------------------------------------------------------------- */
  describe('3. full chain under continuous rotation and changing camera/projection', function () {
    for (const scenario of SWEEP_SCENARIOS) {
      describe(scenario.name, function () {
        for (const angle of SWEEP_ANGLES) {
          const deg = (angle * 180) / Math.PI;
          it(`θ=${deg.toFixed(1)}°: all vertices × axes × both backends + recovery`, function () {
            this.timeout(20000);
            checkChainCase(scenario, angle);
          });
        }
      });
    }
  });

  /* -------------------------------------------------------------- */
  describe('4. hand-derived golden literals (canonical case, exact fractions)', function () {
    // The canonical setup and runner are the module-scope goldenSetup() /
    // goldenRun() helpers above; the literal expectations below were derived
    // by hand from the projection definitions (see the fraction comments).
    it('perspective NO: Rz90 maps (1,0,0)->world(0,1,0)->eye(0,1,-10); screen (200,135), depth 10/11, ndcZ 9/11', function () {
      const g = goldenSetup();
      const { sut, recovered } = goldenRun(g, 'perspNO', ref.CONVENTION_NO, [1, 0, 0]);
      assertClose(sut.world, [0, 1, 0], EPS.goldenRecover, 'golden world');
      assertClose(sut.eye, [0, 1, -10], EPS.goldenRecover, 'golden eye');
      assertClose(sut.screen, [200, 135], 1e-4, 'golden screen');
      assertClose([sut.depth], [10 / 11], 1e-6, 'golden depth');
      assertClose([sut.ndc[2]], [9 / 11], 1e-6, 'golden NO ndcZ');
      assertClose(recovered, [1, 0, 0], EPS.goldenRecover, 'golden recovery');
    });

    it('perspective NO: (0,1,0)->world(-1,0,0) gives screen (185,150); (0,0,-5)->d=15 gives screen (200,150), depth 280/297', function () {
      const g = goldenSetup();
      let r = goldenRun(g, 'perspNO', ref.CONVENTION_NO, [0, 1, 0]);
      assertClose(r.sut.screen, [185, 150], 1e-4, 'golden screen v2');
      assertClose([r.sut.depth], [10 / 11], 1e-6, 'golden depth v2');
      assertClose(r.recovered, [0, 1, 0], EPS.goldenRecover, 'golden recovery v2');

      r = goldenRun(g, 'perspNO', ref.CONVENTION_NO, [0, 0, -5]);
      assertClose(r.sut.screen, [200, 150], 1e-4, 'golden screen v3');
      assertClose([r.sut.depth], [280 / 297], 1e-6, 'golden depth v3');
      assertClose([r.sut.ndc[2]], [263 / 297], 1e-6, 'golden NO ndcZ v3');
      assertClose(r.recovered, [0, 0, -5], EPS.goldenRecover, 'golden recovery v3');
    });

    it('perspective ZO: identical screen geometry; ndcZ equals the [0,1] depth fractions 10/11 and 280/297', function () {
      const g = goldenSetup();
      let r = goldenRun(g, 'perspZO', ref.CONVENTION_ZO, [1, 0, 0]);
      assertClose(r.sut.screen, [200, 135], 1e-4, 'ZO golden screen v1');
      assertClose([r.sut.depth], [10 / 11], 1e-6, 'ZO golden depth v1');
      assertClose([r.sut.ndc[2]], [10 / 11], 1e-6, 'ZO golden ndcZ v1');
      assertClose(r.recovered, [1, 0, 0], EPS.goldenRecover, 'ZO golden recovery v1');

      r = goldenRun(g, 'perspZO', ref.CONVENTION_ZO, [0, 0, -5]);
      assertClose(r.sut.screen, [200, 150], 1e-4, 'ZO golden screen v3');
      assertClose([r.sut.ndc[2]], [280 / 297], 1e-6, 'ZO golden ndcZ v3');
      assertClose(r.recovered, [0, 0, -5], EPS.goldenRecover, 'ZO golden recovery v3');
    });

    it('orthographic NO: linear depth (d-N)/(F-N); v1 screen (200,100) depth 1/11 ndcZ -9/11; v3 depth 14/99 ndcZ -71/99', function () {
      const g = goldenSetup();
      let r = goldenRun(g, 'orthoNO', ref.CONVENTION_NO, [1, 0, 0]);
      assertClose(r.sut.screen, [200, 100], 1e-4, 'ortho NO screen v1');
      assertClose([r.sut.depth], [1 / 11], 1e-6, 'ortho NO depth v1');
      assertClose([r.sut.ndc[1]], [1 / 3], 1e-6, 'ortho NO ndcY v1');
      assertClose([r.sut.ndc[2]], [-9 / 11], 1e-6, 'ortho NO ndcZ v1');
      assertClose(r.recovered, [1, 0, 0], EPS.goldenRecover, 'ortho NO recovery v1');

      r = goldenRun(g, 'orthoNO', ref.CONVENTION_NO, [0, 1, 0]);
      assertClose(r.sut.screen, [150, 150], 1e-4, 'ortho NO screen v2');
      assertClose(r.recovered, [0, 1, 0], EPS.goldenRecover, 'ortho NO recovery v2');

      r = goldenRun(g, 'orthoNO', ref.CONVENTION_NO, [0, 0, -5]);
      assertClose(r.sut.screen, [200, 150], 1e-4, 'ortho NO screen v3');
      assertClose([r.sut.depth], [14 / 99], 1e-6, 'ortho NO depth v3');
      assertClose([r.sut.ndc[2]], [-71 / 99], 1e-6, 'ortho NO ndcZ v3');
      assertClose(r.recovered, [0, 0, -5], EPS.goldenRecover, 'ortho NO recovery v3');
    });

    it('orthographic ZO: same screens; ndcZ is the linear [0,1] depth 1/11 and 14/99', function () {
      const g = goldenSetup();
      let r = goldenRun(g, 'orthoZO', ref.CONVENTION_ZO, [1, 0, 0]);
      assertClose(r.sut.screen, [200, 100], 1e-4, 'ortho ZO screen v1');
      assertClose([r.sut.ndc[2]], [1 / 11], 1e-6, 'ortho ZO ndcZ v1');
      assertClose(r.recovered, [1, 0, 0], EPS.goldenRecover, 'ortho ZO recovery v1');

      r = goldenRun(g, 'orthoZO', ref.CONVENTION_ZO, [0, 0, -5]);
      assertClose([r.sut.ndc[2]], [14 / 99], 1e-6, 'ortho ZO ndcZ v3');
      assertClose(r.recovered, [0, 0, -5], EPS.goldenRecover, 'ortho ZO recovery v3');
    });
  });

  /* -------------------------------------------------------------- */
  describe('5. depth conventions, ordering and editor wiring', function () {
    it('near/far planes map exactly to the canonical clip/depth endpoints', function () {
      const vp = { x: 0, y: 0, width: 200, height: 200 };
      const cases = [
        { kind: ref.KIND_PERSPECTIVE, params: { fovy: Math.PI / 2, aspect: 1, near: 2, far: 20 } },
        { kind: ref.KIND_ORTHO, params: { left: -4, right: 4, bottom: -4, top: 4, near: 2, far: 20 } },
      ];
      for (const c of cases) {
        for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
          const P = chain.buildProjection(c.kind, convention, c.params);
          // At the near plane: NO ndcZ = -1 / depth 0 ; ZO ndcZ = 0 / depth 0.
          let out = chain.projectEyePoint(P, [0, 0, -c.params.near], convention, vp, ref.ORIGIN_BOTTOM_LEFT);
          assertClose([out.ndc[2]], [convention === ref.CONVENTION_NO ? -1 : 0], 1e-5, `${c.kind} ${convention} near ndcZ`);
          assertClose([out.depth], [0], 1e-6, `${c.kind} ${convention} near depth`);
          // At the far plane: both conventions reach ndcZ/depth = 1.
          out = chain.projectEyePoint(P, [0, 0, -c.params.far], convention, vp, ref.ORIGIN_BOTTOM_LEFT);
          assertClose([out.ndc[2]], [1], 1e-5, `${c.kind} ${convention} far ndcZ`);
          assertClose([out.depth], [1], 1e-6, `${c.kind} ${convention} far depth`);
        }
      }
    });

    it('depth-buffer<->ndc-z conversion is the convention definition and round-trips', function () {
      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        for (const depth of [0, 0.25, 0.5, 0.75, 1]) {
          const nz = chain.ndcZFromDepth(depth, convention);
          const back = chain.depthBufferValue(nz, convention);
          assertClose([back], [depth], 1e-12, `depth round-trip ${convention} ${depth}`);
        }
      }
      assertClose([chain.ndcZFromDepth(0, ref.CONVENTION_NO)], [-1], 1e-12, 'NO depth 0 -> ndcZ -1');
      assertClose([chain.ndcZFromDepth(1, ref.CONVENTION_NO)], [1], 1e-12, 'NO depth 1 -> ndcZ +1');
      assertClose([chain.ndcZFromDepth(0.5, ref.CONVENTION_NO)], [0], 1e-12, 'NO depth 0.5 -> ndcZ 0');
      assertClose([chain.ndcZFromDepth(0.3, ref.CONVENTION_ZO)], [0.3], 1e-12, 'ZO depth is ndcZ');
    });

    it('depth ordering equals view-axis distance ordering on the shared batch (canonical front case)', function () {
      const scenario = SWEEP_SCENARIOS[0]; // P1 front camera, angle 0, Z axis, pivot MAIN
      const worldHinge = ref.add3(scenario.pivot, scenario.place);
      const camera = cameraFor(scenario.camera, worldHinge);
      const params = projectionParams(scenario);
      const model = { pivot: scenario.pivot, axis: AXES[0].axis, angle: 0, place: scenario.place };
      const M = chain.buildPivotModel(new Float32Array(16), model);
      const V = chain.buildView(camera);
      const vp = scenario.vp;
      const entries = [];
      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        const P = chain.buildProjection(scenario.kind, convention, params);
        const convEntries = VERTICES.map((v, index) => {
          const sut = chain.evaluateVertex({ model: M, view: V, projection: P, convention, viewport: vp, origin: 'top-left' }, v);
          const r = ref.evaluateVertex({ local: v, model, camera, projection: { kind: scenario.kind, params }, viewport: vp, origin: 'top-left', convention });
          return { d: r.viewAxisDistance, depth: sut.depth, index };
        });
        assertMonotoneDepth(convEntries, `canonical order ${convention}`);
        // Exact permutation agreement with index tie-break (this front/angle-0 case has one d tie).
        const byDepth = [...convEntries].sort((a, b) => (a.depth === b.depth ? a.index - b.index : a.depth - b.depth)).map((e) => e.index);
        const byDistance = [...convEntries].sort((a, b) => (a.d === b.d ? a.index - b.index : a.d - b.d)).map((e) => e.index);
        assert.deepStrictEqual(byDepth, byDistance, `depth/distance permutation for ${convention}`);
        entries.push(...convEntries);
      }
      assert.ok(entries.length === VERTICES.length * 2);
    });

    it('mis-wired convention or y-origin makes recovery contradict the true model position', function () {
      // Golden sample: NO backend, vertex (1,0,0) -> screen (200,135), depth 10/11.
      const g = goldenSetup();
      const sample = chain.evaluateVertex({
        model: g.M, view: g.V, projection: g.P.perspNO, convention: ref.CONVENTION_NO,
        viewport: g.viewport, origin: ref.ORIGIN_TOP_LEFT,
      }, [1, 0, 0]);

      const good = chain.unprojectToModel({
        screen: sample.screen, depth: sample.depth, convention: ref.CONVENTION_NO,
        viewport: g.viewport, origin: ref.ORIGIN_TOP_LEFT, projection: g.P.perspNO, view: g.V, model: g.M,
      });
      assertClose(good, [1, 0, 0], 1e-4, 'correctly wired editor recovers');

      const wrongConventionRemap = chain.unprojectToModel({
        screen: sample.screen, depth: sample.depth, convention: ref.CONVENTION_ZO,
        viewport: g.viewport, origin: ref.ORIGIN_TOP_LEFT, projection: g.P.perspNO, view: g.V, model: g.M,
      });
      assert.ok(
        Math.hypot(wrongConventionRemap[0] - 1, wrongConventionRemap[1], wrongConventionRemap[2]) > 0.5,
        'ZO remap fed to NO projection must not recover the point',
      );

      const wrongProjection = chain.unprojectToModel({
        screen: sample.screen, depth: sample.depth, convention: ref.CONVENTION_NO,
        viewport: g.viewport, origin: ref.ORIGIN_TOP_LEFT, projection: g.P.perspZO, view: g.V, model: g.M,
      });
      assert.ok(
        Math.hypot(wrongProjection[0] - 1, wrongProjection[1], wrongProjection[2]) > 0.5,
        'NO depth remap paired with ZO projection must not recover the point',
      );

      const wrongYOrigin = chain.unprojectToModel({
        screen: sample.screen, depth: sample.depth, convention: ref.CONVENTION_NO,
        viewport: g.viewport, origin: ref.ORIGIN_BOTTOM_LEFT, projection: g.P.perspNO, view: g.V, model: g.M,
      });
      assert.ok(
        Math.hypot(wrongYOrigin[0] - 1, wrongYOrigin[1], wrongYOrigin[2]) > 0.5,
        'flipped screen y origin must not recover the point',
      );
    });
  });

  /* -------------------------------------------------------------- */
  describe('6. near/far plane configuration consistency', function () {
    // Axis probe scene: camera at (0,0,D) looking down -Z, identity model,
    // so a model point [0,0,D-d] sits at eye-axis distance d exactly.
    function axisProbeScene(D, near, far, kind = ref.KIND_PERSPECTIVE) {
      const camera = { eye: [0, 0, D], center: [0, 0, 0], up: [0, 1, 0] };
      const viewport = { x: 0, y: 0, width: 400, height: 400 };
      const params = kind === ref.KIND_PERSPECTIVE
        ? { fovy: Math.PI / 2, aspect: 1, near, far }
        : { left: -4, right: 4, bottom: -4, top: 4, near, far };
      const model = { pivot: [0, 0, 0], axis: [0, 0, 1], angle: 0, place: [0, 0, 0] };
      const M = chain.buildPivotModel(new Float32Array(16), model);
      const V = chain.buildView(camera);
      const pointForDistance = (d) => [0, 0, D - d];
      return { camera, viewport, params, model, M, V, pointForDistance };
    }

    it('near-straddling planes: sub-near probes fall outside the depth interval; visible probes recover; order holds', function () {
      const scene = axisProbeScene(12, 10.5, 30);
      const distances = [8, 9, 10, 10.5, 11, 12, 16, 20];
      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        const P = chain.buildProjection(ref.KIND_PERSPECTIVE, convention, scene.params);
        const entries = [];
        for (const d of distances) {
          const v = scene.pointForDistance(d);
          const sut = chain.evaluateVertex({
            model: scene.M, view: scene.V, projection: P, convention,
            viewport: scene.viewport, origin: ref.ORIGIN_TOP_LEFT,
          }, v);
          entries.push({ d, depth: sut.depth });
          if (d > scene.params.near && d < scene.params.far) {
            assert.ok(sut.ndc[2] > -1 - 1e-6 && sut.ndc[2] < 1 + 1e-6, 'visible probe ndc range');
            const recovered = chain.unprojectToModel({
              screen: sut.screen, depth: sut.depth, convention, viewport: scene.viewport,
              origin: ref.ORIGIN_TOP_LEFT, projection: P, view: scene.V, model: scene.M,
            });
            assertClose(recovered, v, 1e-4, `near-straddle recovery d=${d}`);
          } else if (d < scene.params.near) {
            assert.ok(
              convention === ref.CONVENTION_NO ? sut.ndc[2] < -1 - 1e-3 : sut.ndc[2] < -1e-3,
              `sub-near probe d=${d} must be outside ${convention} clip range (ndcZ=${sut.ndc[2]})`,
            );
            assert.ok(sut.depth < -1e-3, `sub-near depth ${sut.depth} outside [0,1]`);
          }
        }
        assertMonotoneDepth(entries, `near-straddle ${convention}`);
      }
    });

    it('far-straddling planes: super-far probes exceed the depth interval; visible probes recover; order holds', function () {
      const scene = axisProbeScene(12, 2, 14);
      const distances = [8, 10, 12, 14, 16, 20];
      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        const P = chain.buildProjection(ref.KIND_PERSPECTIVE, convention, scene.params);
        const entries = [];
        for (const d of distances) {
          const v = scene.pointForDistance(d);
          const sut = chain.evaluateVertex({
            model: scene.M, view: scene.V, projection: P, convention,
            viewport: scene.viewport, origin: ref.ORIGIN_TOP_LEFT,
          }, v);
          entries.push({ d, depth: sut.depth });
          if (d > scene.params.near && d < scene.params.far) {
            const recovered = chain.unprojectToModel({
              screen: sut.screen, depth: sut.depth, convention, viewport: scene.viewport,
              origin: ref.ORIGIN_TOP_LEFT, projection: P, view: scene.V, model: scene.M,
            });
            assertClose(recovered, v, 1e-4, `far-straddle recovery d=${d}`);
          } else if (d > scene.params.far) {
            assert.ok(
              convention === ref.CONVENTION_NO ? sut.ndc[2] > 1 + 1e-3 : sut.ndc[2] > 1 + 1e-3,
              `super-far probe d=${d} must be outside ${convention} clip range (ndcZ=${sut.ndc[2]})`,
            );
            assert.ok(sut.depth > 1 + 1e-3, `super-far depth ${sut.depth} outside [0,1]`);
          }
        }
        assertMonotoneDepth(entries, `far-straddle ${convention}`);
      }
    });

    it('extreme near/far ratio (0.1..1000) keeps monotone depth and recoverable positions', function () {
      // Camera at origin looking toward -Z via a center one unit behind it, so a
      // model point [0,0,-d] is at view-axis distance d exactly.
      const camera = { eye: [0, 0, 0], center: [0, 0, -1], up: [0, 1, 0] };
      const viewport = { x: 0, y: 0, width: 400, height: 400 };
      const params = { fovy: Math.PI / 2, aspect: 1, near: 0.1, far: 1000 };
      const model = { pivot: [0, 0, 0], axis: [0, 0, 1], angle: 0, place: [0, 0, 0] };
      const M = chain.buildPivotModel(new Float32Array(16), model);
      const V = chain.buildView(camera);
      const projectionDef = { kind: ref.KIND_PERSPECTIVE, params };
      const distances = [0.2, 1, 10, 100, 500];

      for (const convention of [ref.CONVENTION_NO, ref.CONVENTION_ZO]) {
        const P = chain.buildProjection(ref.KIND_PERSPECTIVE, convention, params);
        const entries = [];
        for (const d of distances) {
          const v = [0, 0, -d];
          const sut = chain.evaluateVertex({
            model: M, view: V, projection: P, convention,
            viewport, origin: ref.ORIGIN_TOP_LEFT,
          }, v);
          const expected = ref.evaluateVertex({
            local: v, model, camera, projection: projectionDef,
            viewport, origin: ref.ORIGIN_TOP_LEFT, convention,
          });
          entries.push({ d, depth: sut.depth });

          // The defining (float64) inversion recovers the point to machine precision
          // even at the extreme ratio: the geometry never contradicts itself.
          const analytic = ref.unprojectModelReference({
            screen: expected.screen, depth: expected.depth, convention,
            projection: projectionDef, viewport, origin: ref.ORIGIN_TOP_LEFT, camera, model,
          });
          assertClose(analytic.model, v, EPS.analytic, `wide-ratio analytic recovery d=${d}`);

          // The Float32 matrix/depth route carries the expected perspective
          // depth-compression amplification at far distances (measured ~4.5e-4
          // relative at d=500); bound it at 1e-3 relative so the end-to-end
          // editor is still exercised at every distance. Exact geometric
          // recoverability is pinned by the float64 analytic assertion above.
          const recovered = chain.unprojectToModel({
            screen: sut.screen, depth: sut.depth, convention, viewport,
            origin: ref.ORIGIN_TOP_LEFT, projection: P, view: V, model: M,
          });
          const tol = Math.max(1e-3, 1e-3 * d);
          assertClose(recovered, v, tol, `wide-ratio Float32 editor recovery d=${d}`);
        }
        assertMonotoneDepth(entries, `wide-ratio ${convention}`);
        // Depth stays inside [0,1] for the enclosed probes.
        for (const e of entries) assert.ok(e.depth >= -1e-6 && e.depth <= 1 + 1e-6, 'wide-ratio depth range');
      }
    });
  });

  /* -------------------------------------------------------------- */
  describe('7. perspective and orthographic geometric meaning', function () {
    it('perspective: equal model-length segments shrink with distance by the inverse-distance law', function () {
      const vp = { x: 0, y: 0, width: 400, height: 400 };
      const params = { fovy: Math.PI / 2, aspect: 1, near: 1, far: 100 }; // f = 1
      const P = chain.buildProjection(ref.KIND_PERSPECTIVE, ref.CONVENTION_NO, params);
      const segmentLengthPx = (d) => {
        const a = chain.projectEyePoint(P, [0, 0, -d], ref.CONVENTION_NO, vp, ref.ORIGIN_BOTTOM_LEFT).screen;
        const b = chain.projectEyePoint(P, [1, 0, -d], ref.CONVENTION_NO, vp, ref.ORIGIN_BOTTOM_LEFT).screen;
        return Math.hypot(b[0] - a[0], b[1] - a[1]);
      };
      const lenNear = segmentLengthPx(5);
      const lenFar = segmentLengthPx(10);
      // Independent derivation: Δsx = vp.w · f · L / (2 · aspect · d).
      const expectedNear = (vp.width * 1 * 1) / (2 * 1 * 5); // 40 px
      const expectedFar = (vp.width * 1 * 1) / (2 * 1 * 10); // 20 px
      assertClose([lenNear], [expectedNear], 1e-4, 'perspective near segment length');
      assertClose([lenFar], [expectedFar], 1e-4, 'perspective far segment length');
      assertClose([lenNear / lenFar], [2], 1e-5, 'perspective inverse-distance ratio');
    });

    it('orthographic: equal segments project to equal pixel lengths at any depth (50 px)', function () {
      const vp = { x: 0, y: 0, width: 400, height: 400 };
      const params = { left: -4, right: 4, bottom: -4, top: 4, near: 1, far: 100 };
      const P = chain.buildProjection(ref.KIND_ORTHO, ref.CONVENTION_NO, params);
      const segmentLengthPx = (d) => {
        const a = chain.projectEyePoint(P, [0, 0, -d], ref.CONVENTION_NO, vp, ref.ORIGIN_BOTTOM_LEFT).screen;
        const b = chain.projectEyePoint(P, [1, 0, -d], ref.CONVENTION_NO, vp, ref.ORIGIN_BOTTOM_LEFT).screen;
        return Math.hypot(b[0] - a[0], b[1] - a[1]);
      };
      assertClose([segmentLengthPx(5)], [50], 1e-4, 'ortho segment at d=5');
      assertClose([segmentLengthPx(10)], [50], 1e-4, 'ortho segment at d=10');
      // The full screen position is invariant under changing eye z alone.
      const at5 = chain.projectEyePoint(P, [0.5, -0.2, -5], ref.CONVENTION_NO, vp, ref.ORIGIN_TOP_LEFT).screen;
      const at20 = chain.projectEyePoint(P, [0.5, -0.2, -20], ref.CONVENTION_NO, vp, ref.ORIGIN_TOP_LEFT).screen;
      assertClose(at5, at20, 1e-6, 'ortho screen invariant to depth');
      // Linear x mapping: ex = -2,0,2 -> sx = 100,200,300.
      for (const [ex, expectedX] of [[-2, 100], [0, 200], [2, 300]]) {
        const s = chain.projectEyePoint(P, [ex, 0, -10], ref.CONVENTION_NO, vp, ref.ORIGIN_TOP_LEFT).screen;
        assertClose([s[0]], [expectedX], 1e-4, `ortho linear x ex=${ex}`);
      }
    });

    it('depth mapping is linear for ortho and non-linear (compressing far spacing) for perspective', function () {
      const N = 1;
      const F = 10;
      const orthoDepths = [2, 4, 6].map((d) => ref.physicalDepth(ref.KIND_ORTHO, d, N, F));
      assertClose(orthoDepths, [1 / 9, 3 / 9, 5 / 9], 1e-12, 'ortho linear depth samples');
      assertClose([orthoDepths[1] - orthoDepths[0]], [orthoDepths[2] - orthoDepths[1]], 1e-12, 'ortho equal depth spacing');

      const perspDepths = [2, 4, 6].map((d) => ref.physicalDepth(ref.KIND_PERSPECTIVE, d, N, F));
      assertClose(perspDepths, [5 / 9, 5 / 6, 25 / 27], 1e-12, 'perspective depth samples');
      const nearGap = perspDepths[1] - perspDepths[0]; // 5/18
      const farGap = perspDepths[2] - perspDepths[1]; // 5/54
      assert.ok(farGap < nearGap, `perspective far depth spacing must shrink: ${nearGap} -> ${farGap}`);
    });

    it('perspective projection preserves collinearity of a 3D line on screen', function () {
      const model = { pivot: [0, 0, 0], axis: [0, 0, 1], angle: 0, place: [0, 0, 0] };
      const camera = cameraFor(CAMERAS.obliqueA, [0, 0, 0]);
      const viewport = VIEWPORTS.v43;
      const params = { fovy: 0.7, aspect: viewport.width / viewport.height, near: 1, far: 40 };
      const M = chain.buildPivotModel(new Float32Array(16), model);
      const V = chain.buildView(camera);
      const P = chain.buildProjection(ref.KIND_PERSPECTIVE, ref.CONVENTION_NO, params);
      const line = [[-2, -1, 0], [0, 0, 0], [2, 1, 0]]; // one straight model line
      const screens = line.map((v) => chain.evaluateVertex({
        model: M, view: V, projection: P, convention: ref.CONVENTION_NO, viewport, origin: ref.ORIGIN_TOP_LEFT,
      }, v).screen);
      const d1 = [screens[1][0] - screens[0][0], screens[1][1] - screens[0][1]];
      const d2 = [screens[2][0] - screens[1][0], screens[2][1] - screens[1][1]];
      const normalizedCross = Math.abs(d1[0] * d2[1] - d1[1] * d2[0]) /
        (Math.hypot(d1[0], d1[1]) * Math.hypot(d2[0], d2[1]));
      assert.ok(normalizedCross < 1e-8, `projected line must stay collinear, normalized cross=${normalizedCross}`);
    });

    it('orthographic projection preserves parallelism of equal-direction segments at different positions', function () {
      const vp = { x: 0, y: 0, width: 400, height: 400 };
      const params = { left: -6, right: 6, bottom: -6, top: 6, near: 1, far: 100 };
      const P = chain.buildProjection(ref.KIND_ORTHO, ref.CONVENTION_NO, params);
      const dir = [0.7, 0.4, 0];
      const project = (p) => chain.projectEyePoint(P, p, ref.CONVENTION_NO, vp, ref.ORIGIN_TOP_LEFT).screen;
      const seg1A = project([-3, -2, -10]);
      const seg1B = project([-3 + dir[0], -2 + dir[1], -10]);
      const seg2A = project([2, 1, -20]);
      const seg2B = project([2 + dir[0], 1 + dir[1], -20]);
      const v1 = [seg1B[0] - seg1A[0], seg1B[1] - seg1A[1]];
      const v2 = [seg2B[0] - seg2A[0], seg2B[1] - seg2A[1]];
      const cross = Math.abs(v1[0] * v2[1] - v1[1] * v2[0]) /
        (Math.hypot(v1[0], v1[1]) * Math.hypot(v2[0], v2[1]));
      assert.ok(cross < 1e-6, `ortho must preserve parallel directions, cross=${cross}`);
      assertClose(v1, v2, EPS.orthoVector, 'parallel ortho segments have identical screen vectors');
    });
  });
});
