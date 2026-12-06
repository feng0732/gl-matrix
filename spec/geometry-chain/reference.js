/**
 * Independent geometric reference for the
 *
 *   pivot rotation  ->  view  ->  projection (OpenGL NO / depth[0,1] ZO)
 *   -> viewport (screen)  ->  depth  ->  unprojection back to model space
 *
 * chain exercised by `geometry-chain.spec.js`.
 *
 * This module deliberately does NOT import gl-matrix. Every expected value is
 * derived here directly from the geometric / projection definitions:
 *
 *   - rotation about an arbitrary hinge is Rodrigues' formula applied around the
 *     pivot point (the affine map  v -> pivot + R(axis, angle)(v - pivot),
 *     optionally followed by a model placement translation);
 *   - the camera frame is the orthonormal basis built from eye / center / up
 *     exactly as defined by a look-at camera (z points from target to eye, so
 *     visible eye-space points have negative z and distance d = -z_eye);
 *   - the NO projection is the OpenGL clip volume with NDC z in [-1, 1] and the
 *     default depth-range remap depth = 0.5*ndcZ + 0.5;
 *   - the ZO projection is the WebGPU/Vulkan/DirectX/Metal clip volume with
 *     NDC z in [0, 1], where the stored depth equals ndcZ directly;
 *   - the viewport map is the affine NDC -> pixel rectangle mapping, with an
 *     explicit bottom-left (OpenGL) or top-left (editor/DOM) y origin;
 *   - unprojection is the analytic inverse of all of the above (depth recovers
 *     the view-axis distance d, NDC xy recovers eye x/y, the camera basis
 *     rebuilds the world point and the inverse pivot map rebuilds the model
 *     point). It is an independent inversion route from the matrix-inverse
 *     editor helper in `chain.js`.
 *
 * All math is plain Number (float64) scalar arithmetic and runs on CPU.
 */

export const CONVENTION_NO = 'NO'; // OpenGL / WebGL clip: ndcZ in [-1, 1]
export const CONVENTION_ZO = 'ZO'; // WebGPU / Vulkan / D3D / Metal clip: ndcZ in [0, 1]

export const KIND_PERSPECTIVE = 'perspective';
export const KIND_ORTHO = 'ortho';

export const ORIGIN_BOTTOM_LEFT = 'bottom-left'; // glViewport / GL window coordinates
export const ORIGIN_TOP_LEFT = 'top-left'; // editor / DOM screen coordinates

/* ------------------------------------------------------------------ */
/* Tiny vector helpers (plain arrays, no library dependency)           */
/* ------------------------------------------------------------------ */

export function add3(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function sub3(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function scale3(a, s) {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function dot3(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function length3(a) {
  return Math.hypot(a[0], a[1], a[2]);
}

export function normalize3(a) {
  const len = length3(a);
  if (len === 0) return [0, 0, 0];
  return [a[0] / len, a[1] / len, a[2] / len];
}

/* ------------------------------------------------------------------ */
/* Model transform: rigid rotation about a pivot (hinge)               */
/* ------------------------------------------------------------------ */

/**
 * Right-handed rotation of `v` around the unit axis `axis` by `rad`
 * radians, via Rodrigues' rotation formula:
 *
 *   R v = v cosθ + (axis × v) sinθ + axis (axis·v) (1 − cosθ)
 */
export function rodrigues(v, axis, rad) {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  const [x, y, z] = v;
  const [ax, ay, az] = axis;
  const d = ax * x + ay * y + az * z;
  const cx = ay * z - az * y; // axis × v
  const cy = az * x - ax * z;
  const cz = ax * y - ay * x;
  const t = 1 - c;
  return [
    x * c + cx * s + ax * d * t,
    y * c + cy * s + ay * d * t,
    z * c + cz * s + az * d * t,
  ];
}

/**
 * The complete model transform for one rotating batch:
 *
 *   W = place + pivot + R(axis, angle) · (local − pivot)
 *
 * i.e. the vertex is rotated around the model-space hinge `pivot` and the
 * whole assembly is then placed at `place` in world space. The hinge point
 * itself is invariant (W(pivot) = place + pivot).
 */
export function pivotWorldPoint(local, model) {
  const { pivot, axis, angle, place = [0, 0, 0] } = model;
  const rotated = rodrigues(sub3(local, pivot), axis, angle);
  return add3(add3(pivot, rotated), place);
}

/**
 * Inverse of {@link pivotWorldPoint}: recover the original model-local
 * coordinate from a world point.
 *
 *   local = pivot + R(axis, −angle) · (W − place − pivot)
 */
export function inversePivotWorldPoint(world, model) {
  const { pivot, axis, angle, place = [0, 0, 0] } = model;
  const relative = sub3(sub3(world, place), pivot);
  const rotatedBack = rodrigues(relative, axis, -angle);
  return add3(pivot, rotatedBack);
}

/**
 * Independently derived column-major (gl-matrix layout) 4x4 model matrix for
 *  W = R·local + t,  t = place + pivot − R·pivot.
 *
 * The 3x3 block is the Rodrigues matrix; translation is the affine offset the
 * pivot definition requires. Stored column-major exactly like gl-matrix
 * (`out[col * 4 + row]`), so entries can be compared element-by-element.
 */
export function referencePivotModelMatrix(model) {
  const { pivot, axis, angle, place = [0, 0, 0] } = model;
  const [ax, ay, az] = normalize3(axis);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;

  // Standard row-major Rodrigues matrix R[row][col].
  const R = [
    [c + ax * ax * t, ax * ay * t - az * s, ax * az * t + ay * s],
    [ay * ax * t + az * s, c + ay * ay * t, ay * az * t - ax * s],
    [az * ax * t - ay * s, az * ay * t + ax * s, c + az * az * t],
  ];

  const Rp = [
    R[0][0] * pivot[0] + R[0][1] * pivot[1] + R[0][2] * pivot[2],
    R[1][0] * pivot[0] + R[1][1] * pivot[1] + R[1][2] * pivot[2],
    R[2][0] * pivot[0] + R[2][1] * pivot[1] + R[2][2] * pivot[2],
  ];
  const translation = [
    place[0] + pivot[0] - Rp[0],
    place[1] + pivot[1] - Rp[1],
    place[2] + pivot[2] - Rp[2],
  ];

  const out = new Array(16).fill(0);
  for (let col = 0; col < 3; col++) {
    for (let row = 0; row < 3; row++) {
      out[col * 4 + row] = R[row][col];
    }
  }
  out[12] = translation[0];
  out[13] = translation[1];
  out[14] = translation[2];
  out[15] = 1;
  return out;
}

/* ------------------------------------------------------------------ */
/* Camera / view transform                                             */
/* ------------------------------------------------------------------ */

/**
 * Look-at camera frame, matching the geometric definition used by
 * `mat4.lookAt`:
 *
 *   zAxis = normalize(eye − center)      // points out of the screen toward eye
 *   xAxis = normalize(cross(up, zAxis)) // camera right
 *   yAxis = cross(zAxis, xAxis)         // camera up
 *
 * A world point W has eye coordinates  e = ( (W−eye)·x, (W−eye)·y,
 * (W−eye)·z ); points in front of the camera have e[2] < 0.
 */
export function cameraBasis(eye, center, up) {
  const z = normalize3(sub3(eye, center));
  let x = cross3(up, z);
  if (length3(x) < 1e-12) {
    // Degenerate up parallel to view axis: same fallback as mat4.lookAt.
    x = [0, 0, 0];
  } else {
    x = normalize3(x);
  }
  const y = cross3(z, x);
  return { x, y, z };
}

export function worldToEye(world, eye, basis) {
  const q = sub3(world, eye);
  return [dot3(q, basis.x), dot3(q, basis.y), dot3(q, basis.z)];
}

export function eyeToWorld(eyePoint, eye, basis) {
  return add3(
    eye,
    add3(
      scale3(basis.x, eyePoint[0]),
      add3(scale3(basis.y, eyePoint[1]), scale3(basis.z, eyePoint[2])),
    ),
  );
}

/**
 * Independently derived column-major view matrix. The linear part rows are the
 * camera basis axes and the translation column is −axis·eye.
 */
export function referenceViewMatrix(camera) {
  const { eye, center, up } = camera;
  const b = cameraBasis(eye, center, up);
  const axes = [b.x, b.y, b.z]; // rows of the rotation part
  const out = new Array(16).fill(0);
  for (let row = 0; row < 3; row++) {
    const axis = axes[row];
    // Column-major: element [row][col] lives at col*4+row; the rotation block
    // is symmetric in storage placement here because we write each matrix
    // row's components across indices row, 4+row, 8+row.
    out[row] = axis[0];
    out[4 + row] = axis[1];
    out[8 + row] = axis[2];
    out[12 + row] = -(axis[0] * eye[0] + axis[1] * eye[1] + axis[2] * eye[2]);
  }
  out[15] = 1;
  return out;
}

/* ------------------------------------------------------------------ */
/* Projection definitions (clip space -> NDC -> backend depth)         */
/* ------------------------------------------------------------------ */

/**
 * Physical depth of an eye-space point at view-axis distance `d = -ez`
 * (d > 0 for points in front of the camera). These are the canonical
 * depth-buffer mappings for near N and far F:
 *
 *   perspective: depth = F (d − N) / ((F − N) d)   (non-linear, 0 at N, 1 at F)
 *   orthographic: depth = (d − N) / (F − N)        (linear, 0 at N, 1 at F)
 *
 * For the NO backend this value is `0.5*ndcZ + 0.5`; for the ZO backend it is
 * `ndcZ` itself. The stored depth is therefore the same physical quantity in
 * both backends when they share near/far planes.
 */
export function physicalDepth(kind, d, near, far) {
  if (kind === KIND_PERSPECTIVE) {
    return (far * (d - near)) / ((far - near) * d);
  }
  return (d - near) / (far - near);
}

/**
 * Project one eye-space point through the independently written projection
 * equations. Returns clip coordinates, NDC and the backend depth value.
 *
 * The equations below are the defining clip-space maps (not read from the
 * library):
 *
 * Perspective, with f = 1/tan(fovy/2), aspect = w/h and cw = −ez = d:
 *   cx = f/aspect · ex ;  cy = f · ey
 *   NO: cz = (F+N)/(N−F) · ez + 2FN/(N−F)
 *       -> ndcZ runs −1 (at d=N) .. +1 (at d=F)
 *   ZO: cz = F/(N−F) · ez + FN/(N−F)
 *       -> ndcZ runs 0 (at d=N) .. 1 (at d=F)
 *
 * Orthographic, bounds l/r/b/t:
 *   cx = (2ex − l − r)/(r − l) ;  cy = (2ey − b − t)/(t − b) ; cw = 1
 *   NO: cz = (2ez + F + N)/(N − F)
 *   ZO: cz = (ez + N)/(N − F)
 */
export function projectEye(eye, projection, convention) {
  const { kind, params } = projection;
  const [ex, ey, ez] = eye;

  let cx;
  let cy;
  let cz;
  let cw;

  if (kind === KIND_PERSPECTIVE) {
    const { fovy, aspect, near: N, far: F } = params;
    const f = 1 / Math.tan(fovy / 2);
    const nf = 1 / (N - F); // = −1/(F−N)
    cx = (f / aspect) * ex;
    cy = f * ey;
    cw = -ez; // projection row 3 is (0,0,−1,0)
    if (convention === CONVENTION_NO) {
      cz = (F + N) * nf * ez + 2 * F * N * nf;
    } else {
      cz = F * nf * ez + F * N * nf;
    }
  } else {
    const { left: l, right: r, bottom: b, top: t, near: N, far: F } = params;
    const nf = 1 / (N - F);
    cx = (2 * ex - l - r) / (r - l);
    cy = (2 * ey - b - t) / (t - b);
    cw = 1;
    if (convention === CONVENTION_NO) {
      cz = (2 * ez + F + N) * nf;
    } else {
      cz = (ez + N) * nf;
    }
  }

  const clip = [cx, cy, cz, cw];
  const ndc = [cx / cw, cy / cw, cz / cw];
  const depth =
    convention === CONVENTION_NO ? ndc[2] * 0.5 + 0.5 : ndc[2];
  return { clip, ndc, depth };
}

/**
 * Reference projection matrix in column-major layout, built directly from the
 * same defining coefficients as {@link projectEye}. Used to assert that the
 * gl-matrix projection functions encode exactly these definitions.
 */
export function referenceProjectionMatrix(kind, convention, params) {
  const out = new Array(16).fill(0);
  if (kind === KIND_PERSPECTIVE) {
    const { fovy, aspect, near: N, far: F } = params;
    const f = 1 / Math.tan(fovy / 2);
    const nf = 1 / (N - F);
    out[0] = f / aspect;
    out[5] = f;
    out[11] = -1; // w = −ez
    if (convention === CONVENTION_NO) {
      out[10] = (F + N) * nf;
      out[14] = 2 * F * N * nf;
    } else {
      out[10] = F * nf;
      out[14] = F * N * nf;
    }
    out[15] = 0;
  } else {
    const { left: l, right: r, bottom: b, top: t, near: N, far: F } = params;
    const lr = 1 / (l - r);
    const bt = 1 / (b - t);
    const nf = 1 / (N - F);
    out[0] = -2 * lr; // 2/(r−l)
    out[5] = -2 * bt; // 2/(t−b)
    out[12] = (l + r) * lr;
    out[13] = (b + t) * bt;
    if (convention === CONVENTION_NO) {
      out[10] = 2 * nf;
      out[14] = (F + N) * nf;
    } else {
      out[10] = nf;
      out[14] = N * nf;
    }
    out[15] = 1;
  }
  return out;
}

/* ------------------------------------------------------------------ */
/* Viewport mapping                                                    */
/* ------------------------------------------------------------------ */

/** NDC x [-1,1] -> pixel x inside the viewport rectangle. */
export function ndcXToScreenX(nx, vp) {
  return vp.x + (nx * 0.5 + 0.5) * vp.width;
}

/**
 * NDC y [-1,1] -> pixel y. `bottom-left` is the GL convention where vp.y is
 * the bottom edge; `top-left` is the editor/DOM convention where vp.y is the
 * top edge and y grows downward.
 */
export function ndcYToScreenY(ny, vp, origin) {
  const fractionFromBottom = ny * 0.5 + 0.5;
  if (origin === ORIGIN_TOP_LEFT) {
    return vp.y + (1 - fractionFromBottom) * vp.height;
  }
  return vp.y + fractionFromBottom * vp.height;
}

export function ndcToScreen(ndc, viewport, origin) {
  return [
    ndcXToScreenX(ndc[0], viewport),
    ndcYToScreenY(ndc[1], viewport, origin),
  ];
}

export function screenXToNdcX(sx, vp) {
  return ((sx - vp.x) / vp.width) * 2 - 1;
}

export function screenYToNdcY(sy, vp, origin) {
  const fraction = (sy - vp.y) / vp.height;
  if (origin === ORIGIN_TOP_LEFT) return 1 - 2 * fraction;
  return 2 * fraction - 1;
}

/* ------------------------------------------------------------------ */
/* Whole forward chain (reference)                                     */
/* ------------------------------------------------------------------ */

/**
 * Run one local model vertex through every stage using only the independent
 * definitions. `input`:
 *   { local, model, camera, projection: {kind, params}, viewport, origin,
 *     convention }
 */
export function evaluateVertex(input) {
  const {
    local,
    model,
    camera,
    projection,
    viewport,
    origin = ORIGIN_TOP_LEFT,
    convention = CONVENTION_NO,
  } = input;

  const world = pivotWorldPoint(local, model);
  const basis = cameraBasis(camera.eye, camera.center, camera.up);
  const eye = worldToEye(world, camera.eye, basis);
  const projected = projectEye(eye, projection, convention);
  const screen = ndcToScreen(projected.ndc, viewport, origin);

  return {
    world,
    eye,
    clip: projected.clip,
    ndc: projected.ndc,
    depth: projected.depth,
    screen,
    viewAxisDistance: -eye[2],
  };
}

/* ------------------------------------------------------------------ */
/* Analytic unprojection (independent inversion route)                 */
/* ------------------------------------------------------------------ */

/**
 * Recover the model-local coordinate from an editor screen pixel and the
 * backend depth value, using the inverse of the defining equations rather
 * than a matrix inverse.
 *
 * The depth value is the normalized [0,1] depth-buffer quantity for BOTH
 * backends: for NO it equals 0.5*ndcZ+0.5 and for ZO it equals ndcZ, and in
 * both cases it is the {@link physicalDepth} mapping of the view-axis
 * distance d. The convention only changes the reported NDC z.
 *
 * Perspective depth inversion:
 *   depth = F(d−N)/((F−N)d)  =>  d = F N / (F − depth (F−N))
 * Orthographic:
 *   depth = (d−N)/(F−N)       =>  d = N + depth (F−N)
 *
 * NDC xy then gives eye x/y; the camera basis rebuilds world; the inverse
 * pivot map rebuilds the original model coordinate.
 */
export function unprojectModelReference(input) {
  const {
    screen,
    depth,
    convention = CONVENTION_NO,
    projection,
    viewport,
    origin = ORIGIN_TOP_LEFT,
    camera,
    model,
  } = input;

  const nx = screenXToNdcX(screen[0], viewport);
  const ny = screenYToNdcY(screen[1], viewport, origin);
  const nz = convention === CONVENTION_NO ? depth * 2 - 1 : depth;

  const { kind, params } = projection;
  const { near: N, far: F } = params;

  let distance;
  let ex;
  let ey;

  if (kind === KIND_PERSPECTIVE) {
    const f = 1 / Math.tan(params.fovy / 2);
    distance = (F * N) / (F - depth * (F - N));
    ex = (nx * params.aspect * distance) / f;
    ey = (ny * distance) / f;
  } else {
    distance = N + depth * (F - N);
    ex = (nx * (params.right - params.left) + params.right + params.left) / 2;
    ey = (ny * (params.top - params.bottom) + params.top + params.bottom) / 2;
  }

  const eyePoint = [ex, ey, -distance];
  const basis = cameraBasis(camera.eye, camera.center, camera.up);
  const world = eyeToWorld(eyePoint, camera.eye, basis);
  const local = inversePivotWorldPoint(world, model);

  return {
    model: local,
    world,
    eye: eyePoint,
    ndc: [nx, ny, nz],
    viewAxisDistance: distance,
  };
}
