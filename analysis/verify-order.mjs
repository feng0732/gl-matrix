// Numerical verification for dual-quaternion transform-order analysis.
// Runs against the actual library source (src/quat2.js, src/quat.js, src/mat4.js).
// Run: node analysis/verify-order.mjs
import * as common from "../src/common.js";
import * as quat from "../src/quat.js";
import * as quat2 from "../src/quat2.js";
import * as mat4 from "../src/mat4.js";
import * as vec3 from "../src/vec3.js";

// Use Float64 plain arrays so printed digits match hand calculations.
common.setMatrixArrayType(Array);

const f = (x, n = 6) => {
  const v = typeof x === "number" ? x : x;
  return Array.isArray(v) ? `[${v.map((d) => (Math.abs(d) < 1e-12 ? "0" : d.toFixed(n))).join(", ")}]` : v.toFixed(n);
};
const line = (label, v) => console.log(`${label.padEnd(34)} ${Array.isArray(v) ? f(v) : v}`);

console.log("=== 0. Convention sanity: quat setAxisAngle ===");
const qp = quat.setAxisAngle([], [0, 1, 0], Math.PI / 2); // parent: +90deg about Y
const qc = quat.setAxisAngle([], [0, 0, 1], Math.PI / 2); // child:  +90deg about Z
line("qp (parent Ry90 xyzw)", qp);
line("qc (child  Rz90 xyzw)", qc);
const Mp0 = mat4.fromQuat([], qp);
const Mc0 = mat4.fromQuat([], qc);
line("Ry90 maps +X ->", vec3.transformMat4([], [1, 0, 0], Mp0).slice(0, 3));
line("Rz90 maps +X ->", vec3.transformMat4([], [1, 0, 0], Mc0).slice(0, 3));

console.log("\n=== 1. Build local DQs exactly as a skeleton loader would ===");
// Each node stores LOCAL transform M_local = T(t) * R(q) (gl-matrix column-major,
// translation column at indices 12..14), t expressed in the PARENT frame.
const tp = [0, 0, 2]; // parent origin sits 2 units along world/root +Z
const tc = [1, 0, 0]; // child origin 1 unit along parent +X (parent axes)
const DpRaw = quat2.fromRotationTranslation([], qp, tp);
const DcRaw = quat2.fromRotationTranslation([], qc, tc);
line("Dp raw [real|dual]", DpRaw);
line("Dc raw [real|dual]", DcRaw);
const Dp = quat2.normalize([], DpRaw);
const Dc = quat2.normalize([], DcRaw);
line("Dp normalized", Dp);
line("Dc normalized", Dc);
line("Dp getTranslation", quat2.getTranslation([], Dp));
line("Dc getTranslation", quat2.getTranslation([], Dc));

// Show the internal t/q ordering inside the dual part: d == 0.5 * t_quat * q
const tQuatP = [tp[0] * 0.5, tp[1] * 0.5, tp[2] * 0.5, 0];
line("0.5*tP (pure quat)", tQuatP);
line("(0.5*tP) ⊗ qp == dual(Dp)", quat.multiply([], tQuatP, qp));

console.log("\n=== 2. Hierarchy composition: TWO orders ===");
// Correct gl-matrix hierarchy rule (column vectors, world = parentWorld * local):
const Wcorrect = quat2.multiply([], Dp, Dc);          // parent FIRST (left), child local SECOND
// Reversed order (the buggy alternative):
const Wrev = quat2.multiply([], Dc, Dp);              // child FIRST, parent SECOND
line("W = Dp ⊗ Dc  (parent*local)", Wcorrect);
line("Wrev = Dc ⊗ Dp (local*parent)", Wrev);
line("W correct translation", quat2.getTranslation([], Wcorrect));
line("W reversed translation", quat2.getTranslation([], Wrev));

// Cross-check against the matrix chain (the quat2 spec asserts this identity).
const Mp = mat4.fromQuat2([], Dp);
const Mc = mat4.fromQuat2([], Dc);
const Wm = mat4.multiply([], Mp, Mc);                 // mat4.mul(A,B) == A*B
const WmRev = mat4.multiply([], Mc, Mp);
line("mat4 mul(Mp,Mc) translation", mat4.getTranslation([], Wm));
line("mat4 mul(Mc,Mp) translation", mat4.getTranslation([], WmRev));
line("DQ-correct == mat4 chain ?", quat2.equals(quat2.fromMat4([], Wm), Wcorrect));
line("DQ-rev     == mat4 rev chain ?", quat2.equals(quat2.fromMat4([], WmRev), Wrev));

// Rotation-only comparison
line("qCorrect = qp ⊗ qc", quat.multiply([], qp, qc));
line("qRev     = qc ⊗ qp", quat.multiply([], qc, qp));

console.log("\n=== 3. End-to-end point test (child-local tip p=(0,0,1)) ===");
const pLocal = [0, 0, 1];
line("tip via matrix W= Mp*Mc", vec3.transformMat4([], pLocal, Wm).slice(0, 3));
line("tip via matrix Wrev=Mc*Mp", vec3.transformMat4([], pLocal, WmRev).slice(0, 3));
// Child origin itself
line("child origin via W correct", vec3.transformMat4([], [0, 0, 0], Wm).slice(0, 3));
line("child origin via W reversed", vec3.transformMat4([], [0, 0, 0], WmRev).slice(0, 3));

console.log("\n=== 4. Translation accumulation formulas ===");
const Rp_tc = vec3.transformMat4([], tc, Mp0).slice(0, 3); // R(qp) * tc
const Rc_tp = vec3.transformMat4([], tp, Mc0).slice(0, 3); // R(qc) * tp
line("Rp * tc", Rp_tc);
line("tp + Rp*tc  (correct tW)", [tp[0] + Rp_tc[0], tp[1] + Rp_tc[1], tp[2] + Rp_tc[2]]);
line("Rc * tp", Rc_tp);
line("tc + Rc*tp  (reversed tW)", [tc[0] + Rc_tp[0], tc[1] + Rc_tp[1], tc[2] + Rc_tp[2]]);

console.log("\n=== 5. Normalization / conjugate / inverse ===");
const Dconj = quat2.conjugate([], Dp);
const Dinv = quat2.invert([], Dp);
line("conjugate(Dp)", Dconj);
line("invert(Dp)", Dinv);
line("conj == inv for normalized ?", quat2.equals(Dconj, Dinv));
const roundtrip = quat2.multiply([], Dp, Dconj);
line("Dp ⊗ conjugate(Dp)", roundtrip);
const invRound = quat2.multiply([], Dp, Dinv);
line("Dp ⊗ invert(Dp)", invRound);

// Unnormalized rigid DQ: non-unit real quaternion [2,4,6,2] with translation [1,2,3]
const Dun = quat2.fromRotationTranslation([], [2, 4, 6, 2], [1, 2, 3]);
line("\nD_un (q=[2,4,6,2], t=[1,2,3])", Dun);
line("getTranslation WITHOUT normalize (quat2)", quat2.getTranslation([], Dun));
line("fromQuat2 translation (divides |q|^2)", mat4.getTranslation([], mat4.fromQuat2([], Dun)));
const Dn = quat2.normalize([], Dun);
line("after normalize", Dn);
line("getTranslation AFTER normalize", quat2.getTranslation([], Dn));
line("conjugate(Dun)", quat2.conjugate([], Dun));
line("invert(Dun)", quat2.invert([], Dun));
line("conj != inv while unnormalized ?", !quat2.equals(quat2.conjugate([], Dun), quat2.invert([], Dun)));
line("Dun ⊗ invert(Dun) (algebraic id)", quat2.multiply([], Dun, quat2.invert([], Dun)));

// Spec fixture normalize numeric check
const specIn = [1, 2, 3, 4, 2, 5, 6, -2];
line("\nspec normalize fixture", quat2.normalize([], specIn));

console.log("\n=== 6. Internal t/q ordering: d = 1/2 t⊗q (library) vs d = 1/2 q⊗t (alt) ===");
const q = qp;
const t = [1, 2, 3];
const dLib = quat.multiply([], [t[0] * 0.5, t[1] * 0.5, t[2] * 0.5, 0], q);
const dAlt = quat.multiply([], q, [t[0] * 0.5, t[1] * 0.5, t[2] * 0.5, 0]);
const Dlib = quat2.fromValues(q[0], q[1], q[2], q[3], dLib[0], dLib[1], dLib[2], dLib[3]);
const Dalt = quat2.fromValues(q[0], q[1], q[2], q[3], dAlt[0], dAlt[1], dAlt[2], dAlt[3]);
line("d_lib = 0.5 t ⊗ q", dLib);
line("d_alt = 0.5 q ⊗ t", dAlt);
line("getTranslation(Dlib)  (expect t)", quat2.getTranslation([], quat2.normalize([], Dlib)));
line("getTranslation(Dalt)  (expect R(q)t)", quat2.getTranslation([], quat2.normalize([], Dalt)));
line("R(q) * t", vec3.transformMat4([], t, mat4.fromQuat([], q)).slice(0, 3));

console.log("\n=== 7. translate()/rotateByQuat append semantics (right multiply) ===");
const Dt = quat2.translate([], Dp, [1, 0, 0]); // append local-frame +X
const DtMul = quat2.multiply([], Dp, quat2.fromTranslation([], [1, 0, 0]));
line("translate(Dp,[1,0,0]) == Dp ⊗ T(1,0,0) ?", quat2.equals(Dt, DtMul));
line("translation after translate", quat2.getTranslation([], Dt)); // tp + Rp*[1,0,0] = (0,0,1)
