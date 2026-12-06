/**
 * System-under-test adapters for the geometry-chain integration tests.
 *
 * This is the "auxiliary code" that wires gl-matrix's own transforms into the
 * complete rendering/editor pipeline described by the task:
 *
 *   model (rotation about a pivot) -> view (lookAt) -> projection
 *   (mat4.perspectiveNO / perspectiveZO / orthoNO / orthoZO)
 *   -> clip/NDC -> backend depth -> viewport screen pixel
 *
 * It also provides the editor-side unprojection: screen pixel + depth buffer
 * value -> NDC -> inverse(proj * view) -> world -> inverse(model) -> the
 * original model-local coordinate. gl-matrix 3.4 ships no vec3.unproject
 * (it was removed after the 2.x line), so the classic window-coordinate
 * unproject procedure is implemented here with the library's mat4.invert /
 * mat4.multiply / vec3.transformMat4 and made explicit about the two depth
 * conventions and the screen y origin.
 *
 * The expected numbers in the spec do NOT come from this module; they come
 * from the independent scalar reference in `./reference.js` plus hand-derived
 * golden literals.
 */

import * as mat4 from '../../src/mat4.js';
import * as vec3 from '../../src/vec3.js';
import * as vec4 from '../../src/vec4.js';
import {
  CONVENTION_NO,
  CONVENTION_ZO,
  ORIGIN_TOP_LEFT,
  ORIGIN_BOTTOM_LEFT,
} from './reference.js';

/**
 * Build the model matrix for a batch rotating about a pivot, with an optional
 * whole-assembly placement:
 *
 *   M = T(place) · T(pivot) · R(axis, angle) · T(−pivot)
 *
 * gl-matrix's translate/rotate right-multiply the current matrix, so the
 * sequential calls compose in exactly this order.
 */
export function buildPivotModel(out, model) {
  const { pivot, axis, angle, place = [0, 0, 0] } = model;
  mat4.identity(out);
  mat4.translate(out, out, place);
  mat4.translate(out, out, pivot);
  mat4.rotate(out, out, angle, axis);
  mat4.translate(out, out, [-pivot[0], -pivot[1], -pivot[2]]);
  return out;
}

export function buildView(camera) {
  const out = mat4.create();
  mat4.lookAt(out, camera.eye, camera.center, camera.up);
  return out;
}

/**
 * Build the projection matrix for the requested geometry kind and clip
 * convention. `NO` is the OpenGL/WebGL [-1,1] NDC convention; `ZO` is the
 * [0,1] convention used by WebGPU/Vulkan/DirectX/Metal-style backends.
 */
export function buildProjection(kind, convention, params) {
  const out = mat4.create();
  if (kind === 'perspective') {
    if (convention === CONVENTION_NO) {
      mat4.perspectiveNO(out, params.fovy, params.aspect, params.near, params.far);
    } else {
      mat4.perspectiveZO(out, params.fovy, params.aspect, params.near, params.far);
    }
  } else if (kind === 'ortho') {
    if (convention === CONVENTION_NO) {
      mat4.orthoNO(out, params.left, params.right, params.bottom, params.top, params.near, params.far);
    } else {
      mat4.orthoZO(out, params.left, params.right, params.bottom, params.top, params.near, params.far);
    }
  } else {
    throw new Error(`unknown projection kind: ${kind}`);
  }
  return out;
}

export function transformVec3(matrix, vector) {
  const out = vec3.create();
  vec3.transformMat4(out, vector, matrix);
  return out;
}

/**
 * Backend depth-buffer write rule for an NDC z coordinate:
 *  - NO (OpenGL, default glDepthRange [0,1]): depth = ndcZ * 0.5 + 0.5
 *  - ZO (depth range already [0,1]):           depth = ndcZ
 */
export function depthBufferValue(ndcZ, convention) {
  if (convention === CONVENTION_NO) return ndcZ * 0.5 + 0.5;
  if (convention === CONVENTION_ZO) return ndcZ;
  throw new Error(`unknown convention: ${convention}`);
}

/** Convert a normalized depth-buffer value back to the convention's NDC z. */
export function ndcZFromDepth(depth, convention) {
  if (convention === CONVENTION_NO) return depth * 2 - 1;
  if (convention === CONVENTION_ZO) return depth;
  throw new Error(`unknown convention: ${convention}`);
}

/**
 * Apply the viewport transform to an NDC point. Both backends share this exact
 * mapping, so identical NDC xy (the NO/ZO projections differ only in z) yield
 * identical screen geometry. `origin` selects GL bottom-left versus editor
 * top-left y orientation.
 */
export function viewportMap(ndc, viewport, origin = ORIGIN_TOP_LEFT) {
  const fx = ndc[0] * 0.5 + 0.5;
  const fy = ndc[1] * 0.5 + 0.5;
  const x = viewport.x + fx * viewport.width;
  if (origin === ORIGIN_BOTTOM_LEFT) {
    return [x, viewport.y + fy * viewport.height];
  }
  if (origin === ORIGIN_TOP_LEFT) {
    return [x, viewport.y + (1 - fy) * viewport.height];
  }
  throw new Error(`unknown screen origin: ${origin}`);
}

/**
 * Project one eye-space point with an already-built projection matrix and
 * apply the backend depth / viewport rules. Used by the geometric-meaning
 * tests that probe projection equations directly.
 */
export function projectEyePoint(projection, eye, convention, viewport, origin) {
  const clipOut = vec4.create();
  vec4.transformMat4(clipOut, [eye[0], eye[1], eye[2], 1], projection);
  const w = clipOut[3];
  const ndc = [clipOut[0] / w, clipOut[1] / w, clipOut[2] / w];
  const depth = depthBufferValue(ndc[2], convention);
  const screen = viewportMap(ndc, viewport, origin);
  return { clip: Array.from(clipOut), ndc, depth, screen };
}

/**
 * Run the full gl-matrix forward chain for one local vertex:
 * model -> world -> eye -> clip -> NDC -> depth -> screen.
 *
 * `bundle`: { model, view, projection, convention, viewport, origin }.
 */
export function evaluateVertex(bundle, local) {
  const { model, view, projection, convention, viewport, origin } = bundle;
  const world = Array.from(transformVec3(model, local));
  const eye = Array.from(transformVec3(view, world));
  const projected = projectEyePoint(projection, eye, convention, viewport, origin);
  return { world, eye, ...projected };
}

/**
 * Editor unprojection from a screen pixel plus the backend's normalized depth
 * value back to the original model-local coordinate.
 *
 * Procedure (the standard window-coordinate unproject, with the depth and y
 * conventions made explicit):
 *   1. pixel -> NDC x/y using the viewport rectangle and the y origin;
 *   2. depth buffer value -> convention NDC z;
 *   3. transform the NDC point by inverse(projection · view); the final
 *      perspective divide inside vec3.transformMat4 yields the world point
 *      (feeding NDC with homogeneous w = 1 is valid because the inverse
 *      transform's own w re-normalizes the ray point);
 *   4. transform by inverse(model) to recover the model coordinate.
 *
 * Returns a plain [x, y, z] array.
 */
export function unprojectToModel(args) {
  const {
    screen,
    depth,
    convention,
    viewport,
    origin = ORIGIN_TOP_LEFT,
    projection,
    view,
    model,
  } = args;

  const nx = ((screen[0] - viewport.x) / viewport.width) * 2 - 1;
  const fractionY = (screen[1] - viewport.y) / viewport.height;
  const ny =
    origin === ORIGIN_TOP_LEFT ? 1 - 2 * fractionY : 2 * fractionY - 1;
  const nz = ndcZFromDepth(depth, convention);

  const pv = mat4.create();
  mat4.multiply(pv, projection, view);
  const inversePV = mat4.create();
  if (mat4.invert(inversePV, pv) === null) {
    throw new Error('projection*view matrix is singular; cannot unproject');
  }

  const world = vec3.create();
  vec3.transformMat4(world, [nx, ny, nz], inversePV);

  const inverseModel = mat4.create();
  if (mat4.invert(inverseModel, model) === null) {
    throw new Error('model matrix is singular; cannot recover model coordinates');
  }

  const modelPoint = vec3.create();
  vec3.transformMat4(modelPoint, world, inverseModel);
  return Array.from(modelPoint);
}

/**
 * Round-trip helper used by tests: forward-project a recovered model point
 * through the same bundle and return the resulting screen/depth.
 */
export function reprojection(bundle, modelPoint) {
  return evaluateVertex(bundle, modelPoint);
}
