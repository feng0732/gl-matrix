# 双四元数局部变换与乘法次序排查报告

- 项目：gl-matrix `3.4.4`（分支 `task/462`，工作区干净）
- 审计对象：`src/quat2.js`（双四元数模块），并交叉核对 `src/quat.js`、`src/mat4.js`、`src/vec3.js` 与 `spec/gl-matrix/quat2-spec.js`
- 复现脚本：[`analysis/verify-order.mjs`](analysis/verify-order.mjs)（直接 `node analysis/verify-order.mjs` 运行，所有数值均由库源码实际算出）
- 测试基线：`mocha --require @babel/register --require ./spec/helpers/spec-helper.js spec/gl-matrix/quat2-spec.js` → **160 passing**

> 结论先行：**`quat2` 模块自身的乘法次序是自洽的，并且被官方测试锁定为与 `mat4` 矩阵乘法同序**。骨骼链上最常见的错误不在库内部，而在使用侧把父子顺序传反，或混用了另一种双四元数平移约定（`d = ½·q·t`）/坐标约定（行向量、行主序、左手系）。下文给出代码级证据、代数推导和可直接区分两种次序的数值例子。

---

## 1. 代码实际采用的存储与坐标约定

### 1.1 数组布局

`src/quat2.js:6-9` 的模块注释明确：

```
Dual Quaternion
Format: [real, dual]
Quaternion format: XYZW
Make sure to have normalized dual quaternions, otherwise the functions may not work as intended.
```

即一个 `quat2` 是长度 8 的数组：

```
D = [ rx, ry, rz, rw,   dx, dy, dz, dw ]
      └── real 部分 q ──┘  └── dual 部分 d ──┘
```

实部和对偶部各自都是一个 **XYZW** 顺序的 Hamilton 四元数；对偶单位 `ε² = 0`，乘法按双数代数展开。默认数组类型是 `Float32Array`（`src/common.js:8-9`），数值只有 float32 精度，但不影响次序判定（例子中两种结果相差 O(1)）。

### 1.2 坐标约定（与 `mat4` 完全一致）

- `mat4` 是**列主序**数组：平移分量在 `out[12], out[13], out[14]`（`src/mat4.js:1084-1086`、`mat4.getTranslation` `src/mat4.js:1134-1140`）。
- 向量按**列向量**变换，齐次分量隐式为 1（`vec3.transformMat4`，`src/vec3.js:505-515`：`out = M·[x,y,z,1]`）。
- 数学上是标准右手系、Hamilton 四元数乘积、正角按右手定则。数值验证（脚本第 0 节）：
  - `quat.setAxisAngle([0,1,0], +90°)` = `(0, √2/2, 0, √2/2)`，对应 `R_y(+90°)` 把 `+X` 映到 `(0,0,-1)`；
  - `quat.setAxisAngle([0,0,1], +90°)` = `(0,0,√2/2,√2/2)`，对应 `R_z(+90°)` 把 `+X` 映到 `(0,1,0)`。
- `mat4.multiply(out, a, b)` 实现的是标准矩阵积 **`A · B`**（`src/mat4.js:457-512`）：对列向量而言 **B 先作用、A 后作用**。文档示例的构造顺序也是 `identity → translate(dest,dest,v) → multiply(dest,dest,quatMat)`，得到 `T(v)·R(q)`（`src/mat4.js:1040-1045`）。

因此 `mat4.fromRotationTranslation(out, q, v)`（`src/mat4.js:1052-1090`）构造的局部变换矩阵是：

```
M_local = T(t) · R(q)          // 列向量：p_parent = R(q)·p_local + t
```

其中 **`t` 是节点原点在父节点坐标系中的平移列**（不是节点自身局部轴下的偏移）。这正是 glTF / 多数骨骼运行时里节点局部 TRS 的约定。

### 1.3 双四元数内部的“旋转—平移次序”：`d = ½·t ⊗ q`

`quat2.fromRotationTranslation(out, q, t)`（`src/quat2.js:118-135`）的关键四行：

```js
let ax = t[0] * 0.5, ay = t[1] * 0.5, az = t[2] * 0.5;   // 纯四元数 τ = (t/2, w=0)
...
out[0..3] = q;                                            // real = q
out[4] = ax * bw + ay * bz - az * by;                    // d.x = τ⊗q 的 x
out[5] = ay * bw + az * bx - ax * bz;                    // d.y
out[6] = az * bw + ax * by - ay * bx;                    // d.z
out[7] = -ax * bx - ay * by - az * bz;                   // d.w
```

对照 `quat.multiply` 的展开式（`src/quat.js:120-123`），这四行正是 **`d = τ ⊗ q = (½ t) ⊗ q`**——**平移四元数在乘法左侧，旋转四元数在右侧**。`fromRotationTranslationValues`（`src/quat2.js:99-105`）和 `fromMat4`（`src/quat2.js:185-193`，先 `mat4.getRotation` + `mat4.getTranslation` 再调用本函数）走的是同一条约定。

对应的逆提取在 `quat2.getTranslation`（`src/quat2.js:315-328`）：

```js
bx=-a[0], by=-a[1], bz=-a[2], bw=a[3];   // q*（仅实部取 Hamilton 共轭）
out[i] = 2 · (d ⊗ q*) 的对应分量
```

即 `t = 2·(d ⊗ q*)`。代入 `d = ½ t₀ ⊗ q` 且 `q` 为单位四元数（`q⊗q* = 1`）：

```
2·(d⊗q*) = 2·(½ t₀ ⊗ q ⊗ q*) = t₀
```

所以构造与提取严格互逆，`spec` 中 `fromRotationTranslation → normalize → getTranslation` 应还原 `[1,2,3]`（`spec/gl-matrix/quat2-spec.js:462-468`）。

> ⚠️ 注意库内另一个入口 `quat2.translate(out, a, v)`（`src/quat2.js:338-359`）的对偶部增量是 `q ⊗ (v/2)`（`src/quat2.js:354-357`），即它等价于 **右乘**一个纯平移 DQ：
> `translate(a, v) === multiply(a, fromTranslation(v))`（脚本第 7 节验证为 `true`）。
> 因此 `translate` 的 `v` 是加在**当前变换的局部/源坐标系**下的偏移（世界增量为 `R(q)·v`），而 `fromRotationTranslation(q, t)` 的 `t` 是**父/目标坐标系**下的平移列。两者的“平移在旋转的哪一侧”不同，这是 API 语义差异，不是矛盾。

### 1.4 `multiply` 的展开与矩阵等价性（次序的铁证）

`quat2.multiply(out, a, b)`（`src/quat2.js:599-657`）的展开就是双四元数乘积 `D_a ⊗ D_b = (a_r + ε a_d)(b_r + ε b_d)`：

```
real:  q_out = a_r ⊗ b_r                         （src/quat2.js:616-619）
dual:  d_out = a_r ⊗ b_d + a_d ⊗ b_r             （src/quat2.js:620-655）
```

它不是 `b⊗a`。而且官方测试专门写了“same as matrix multiplication”组（`spec/gl-matrix/quat2-spec.js:374-404`）：

```js
quat2.fromRotationTranslation(quat2A, [1,2,3,4], [-5, 4, 10]); quat2.normalize(quat2A, quat2A);
mat4.fromQuat2(matrixA, quat2A);
quat2.fromRotationTranslation(quat2B, [5,6,7,8], [9, 8, 6]);  quat2.normalize(quat2B, quat2B);
mat4.fromQuat2(matrixB, quat2B);
...
quat2.multiply(out, quat2A, quat2B);
mat4.mul(matOut, matrixA, matrixB);
quat2.fromMat4(quatOut, matOut);
expect(out).toBeEqualishQuat2(quatOut);          // ← 通过
```

也就是说，**库自己锁定了恒等式**：

```
quat2.multiply(A, B)  ≡  mat4.mul( mat4.fromQuat2(A), mat4.fromQuat2(B) )
```

脚本第 2 节对本例同样验证：`quat2.equals(quat2.fromMat4(mat4.mul(Mp, Mc)), quat2.multiply(Dp, Dc)) === true`，反序亦然。

同文件中与次序相关的 API 语义也全部与“左参数 = 外层/父级，右参数 = 内层/局部”一致：

| API | 实现等价物 | 几何含义 | 代码位置 |
|---|---|---|---|
| `multiply(out,a,b)` / `mul` | `D_a ⊗ D_b` | `F_a ∘ F_b`（先 b 后 a） | `src/quat2.js:599-663` |
| `rotateByQuatAppend(out,a,q)` | `D_a ⊗ Q(q)` | 在**局部帧**右乘旋转 | `src/quat2.js:468-491`（注释 `a * q`，`:461`） |
| `rotateByQuatPrepend(out,q,a)` | `Q(q) ⊗ D_a` | 在**父/世界帧**左乘旋转 | `src/quat2.js:501-524`（注释 `q * a`，`:494`） |
| `rotateX/Y/Z(out,a,rad)` | `D_a ⊗ R_axis(rad)`（重建对偶部） | 绕骨骼**自身局部轴**转，父帧平移保持 | `src/quat2.js:369-458` |
| `rotateAroundAxis(out,a,axis,rad)` | 实部、对偶部都直接 `a_part ⊗ R_axis` | 右乘轴角旋转 | `src/quat2.js:535-568` |
| `translate(out,a,v)` | `D_a ⊗ T(v)` | 局部帧平移追加 | `src/quat2.js:338-359` |

---

## 2. 代数推导：骨骼链为什么必须“父在左、子在右”

设一个归一化刚性双四元数 `D = (q, d)` 由本库约定构造：

```
d = ½ t ⊗ q,   |q| = 1
```

它表示仿射变换 `F_D(p) = R(q)·p + t`。现计算 `D_a ⊗ D_b`：

```
q_c = q_a ⊗ q_b
d_c = q_a ⊗ d_b + d_a ⊗ q_b
    = q_a ⊗ (½ t_b ⊗ q_b) + (½ t_a ⊗ q_a) ⊗ q_b
    = ½ q_a ⊗ t_b ⊗ q_b + ½ t_a ⊗ q_a ⊗ q_b
```

利用 `q_a ⊗ t_b ⊗ q_b = (q_a ⊗ t_b ⊗ q_a*) ⊗ (q_a ⊗ q_b) = R(q_a)·t_b ⊗ q_c`（`q_a⊗q_a*=1`，纯四元数共轭 `q_a t_b q_a*` 就是旋转后的向量），得到：

```
d_c = ½ ( t_a + R(q_a)·t_b ) ⊗ q_c
```

由提取公式 `t_c = 2 d_c ⊗ q_c*`：

```
R_c = R_a · R_b
t_c = t_a + R_a · t_b
```

即：

```
D_a ⊗ D_b 表示  F_a ∘ F_b ：先把点用 b 的局部变换变换，再用 a 变换。
```

这与矩阵积 `M_a · M_b`（列向量）的复合次序完全相同。

### 2.1 映射到角色骨骼层级

每个骨骼节点保存的局部变换是 `L_i = T(t_i)·R(q_i)`，其中 `t_i` 是该关节原点相对**父关节坐标系**的位置。标准列向量层级规则是：

```
W_root = L_root
W_child = W_parent · L_child          // 父世界矩阵 左乘 子局部矩阵
```

代入双四元数等价恒等式，正确的 DQ 组合就是：

```js
// 自顶向下递归（parentWorld 已算出）
quat2.multiply(childWorldDQ, parentWorldDQ, childLocalDQ);
//                                  ^^^^^^^^^^^^^^^ 左：父；^^^^^^^^^^^^ 右：子局部
```

或自底向上累积（从叶子往根走，每一步把父级**左乘**到累计结果上）：

```js
let acc = quat2.clone(nodeLocalDQ);          // 叶子自身局部
for (let p = node.parent; p; p = p.parent) {
  quat2.multiply(acc, parentLocalOrWorldDQ, acc);  // acc = D_parent ⊗ acc
}
```

两级链的平移展开为：

```
t_world(child) = t_parent + R_parent · t_child
```

三级链继续：

```
t_world = t_0 + R_0·t_1 + R_0·R_1·t_2 + …
```

注意子节点自己的旋转 `q_child` **不会**旋转它自己的平移 `t_child`——因为 `t_child` 本来就是以父轴为参照的平移列（`T·R` 中平移列不受自身 `R` 影响）；`q_child` 只影响它的后代。这正是 `d = ½ t ⊗ q`（t 在左）这一内部次序的代数后果。

### 2.2 反序会得到什么

若误写成 `quat2.multiply(W, childLocal, parentWorld)`（即 `D_child ⊗ D_parent`），代数上得到的是：

```
q_wrong = q_child ⊗ q_parent                 （旋转次序反转，非交换时不同）
t_wrong = t_child + R(q_child)·t_parent     （平移被“子的旋转”去转“父的平移”）
```

它对应的矩阵链是 `M_child · M_parent`，几何上把层级关系整个颠倒：子的局部变换变成了外层。只要父子都有非零旋转和平移，两种结果在旋转、平移、点变换三个层面都会不同（见第 3 节数值例）。

双四元数乘法满足结合律，所以**链的分组方式无关紧要**（`(D0⊗D1)⊗D2 = D0⊗(D1⊗D2)`），但**每条边谁在左谁在右**是硬性的。

---

## 3. 区分两种次序的数值例子（可复现）

### 3.1 场景

一根两骨链（根父骨 P → 子骨 C，根的父节点为单位变换）：

| 节点 | 旋转（gl-matrix `setAxisAngle`） | 局部平移 `t`（父坐标系） |
|---|---|---|
| 父 P | `qP = +90° @ Y = (0, 0.707107, 0, 0.707107)` | `tP = (0, 0, 2)` |
| 子 C | `qC = +90° @ Z = (0, 0, 0.707107, 0.707107)` | `tC = (1, 0, 0)` |

选择这组参数的原因：两个旋转不交换，且 `R_y(+90°)` 恰好把父轴 `+X` 转到 `-Z`、`R_z(+90°)` 保持 `Z` 不变，使两种次序的平移差落到干净的整数坐标上。

按库代码构造并归一化（脚本第 1 节实际输出）：

```
DP = [ 0,        0.707107, 0,        0.707107,
      -0.707107, 0,        0.707107, 0       ]
DC = [ 0,        0,        0.707107, 0.707107,
       0.353553,-0.353553, 0,        0       ]
```

其中 `dual(DP) = ½·(0,0,2)⊗qP = (0,0,1,0)⊗qP = (-√2/2, 0, √2/2, 0)`，与源码公式逐分量一致。

### 3.2 两种乘法次序的结果

| 量 | ✅ 正确：`multiply(W, DP, DC)` = `DP⊗DC` | ❌ 反序：`multiply(W', DC, DP)` = `DC⊗DP` |
|---|---|---|
| 8 分量 DQ | `[0.5, 0.5, 0.5, 0.5, -0.25, 0.25, 0.25, -0.25]` | `[-0.5, 0.5, 0.5, 0.5, -0.25, -0.75, 0.75, -0.25]` |
| 实部旋转 | `qP⊗qC = (½,½,½,½)`，绕 `(1,1,1)/√3` 转 120° | `qC⊗qP = (-½,½,½,½)`，绕 `(-1,1,1)/√3` 转 120° |
| `getTranslation` | **`(0, 0, 1)`** | **`(1, 0, 2)`** |
| 矩阵链交叉验证 | `mat4.mul(MP, MC)` 平移列 = `(0,0,1)`，且 `fromMat4(链)` 与 W 近似相等 → `true` | `mat4.mul(MC, MP)` 平移列 = `(1,0,2)`，同样与 W' 相等 → `true` |

平移的手算核对：

```
正确：tW = tP + R_y(90°)·tC
      R_y(90°): (x,y,z) → (z, y, -x)
      R_y(90°)·(1,0,0) = (0,0,-1)
      tW = (0,0,2) + (0,0,-1) = (0,0,1)
反序：tW' = tC + R_z(90°)·tP
      R_z(90°): (x,y,z) → (-y, x, z)
      R_z(90°)·(0,0,2) = (0,0,2)
      tW' = (1,0,0) + (0,0,2) = (1,0,2)
```

### 3.3 端到端点变换（最直观的区分）

用 `vec3.transformMat4`（隐式 `w=1`）变换子骨骼上的点：

| 输入点（子局部坐标） | 正确链 `MP·MC` | 反序链 `MC·MP` |
|---|---|---|
| 子关节原点 `(0,0,0)` | **`(0, 0, 1)`** | **`(1, 0, 2)`** |
| 子骨尖端 `(0,0,1)`（沿子局部 +Z 1 单位） | **`(1, 0, 1)`** | **`(1, 1, 2)`** |

同一套局部数据、同一个库函数，仅交换 `multiply` 的两个参数，子关节世界位置相差 `(1,0,1)`、尖端相差 `(0,1,1)`——在角色骨架上表现为子骨整体飞到错误位置、朝向错误。该例子对“区分两种次序”是充分且可自动判定的：断言正确次序的子原点为 `(0,0,1)`、反序为 `(1,0,2)` 即可。

运行方式：

```bash
node analysis/verify-order.mjs
# 或只跑库自带的双四元数测试（160 个全过）：
node_modules/.bin/mocha --require @babel/register \
  --require ./spec/helpers/spec-helper.js spec/gl-matrix/quat2-spec.js
```

---

## 4. 归一化如何影响组合结果

### 4.1 `quat2.normalize` 不是“8 分量统一除以模”

`src/quat2.js:800-828` 的实际算法：

```js
let magnitude = squaredLength(a);          // = quat.squaredLength(a)，只累加 a[0..3]
magnitude = Math.sqrt(magnitude);          // m = |q_real|
let a0..a3 = a[0..3] / magnitude;          // u = q / |q| （单位实部）
let a_dot_b = u·d;                          // 单位实部与原始对偶部的点积
out.real = u;
out.dual_i = (d_i - u_i * a_dot_b) / magnitude;   // 对偶部先正交投影再除以 m
```

即 `normalize` 保证双四元数满足单位刚性 DQ 的两个条件：实部单位、`q·d = 0`（对偶范数条件）。注意 `length/squaredLength/dot` 全部直接复用 `quat` 的同名函数（`src/quat2.js:694,769-790`），**只作用于前 4 个实部分量**；这是双四元数“实部范数”的正确定义，但也意味着对一个 8 元数组做普通向量归一化是错误的。

对本库构造的合法刚性 DQ（即使 `q` 非单位，设 `q = m·u`，则 `d = ½ t·q = ½ m·t·u`，恒有 `q·d = 0`），投影项为 0，归一化退化为：

```
(q, d) = (m·u, ½ m·t·u)  →  (u, ½ t·u)
```

**归一化不改变提取出的平移 `t`**，只把实部旋转规整为单位四元数。

### 4.2 未归一化时 `getTranslation` 会给出错误（放大的）平移

`quat2.getTranslation`（`src/quat2.js:315-328`）**不做 `|q|²` 除法**，契约要求输入已归一化（模块头注释 `src/quat2.js:9`；spec 也专门断言未归一化时 `getTranslation` “should not return the same translation value”，`spec/gl-matrix/quat2-spec.js:499-515`）。

脚本第 5 节用 spec 同款非单位实部数据验证：

```
D_un = fromRotationTranslation([2,4,6,2], [1,2,3])
     = [2, 4, 6, 2, 1, 2, 3, -14]
|q|² = 2²+4²+6²+2² = 60
quat2.getTranslation(D_un)                 → [60, 120, 180]   (= t·|q|²，错误放大)
mat4.fromQuat2(mat, D_un) 的平移           → [1, 2, 3]        (内部除以 |q|²，src/mat4.js:1110-1115)
quat2.normalize(D_un) =
     [0.258199, 0.516398, 0.774597, 0.258199, 0.129099, 0.258199, 0.387298, -1.807392]
quat2.getTranslation(normalize(D_un))     → [1, 2, 3]        (正确)
```

也就是说：

- 走 `mat4.fromQuat2` 这条路径对未归一化 DQ 是鲁棒的（它自己除以实部模平方，`src/mat4.js:1110-1120`）；
- 直接用 `quat2.getTranslation` 前必须先 `normalize`；
- 骨骼流水线中建议对每个局部 DQ 构造后归一化，或在每一级 `multiply` 后归一化——两个归一化刚性 DQ 的乘积在代数上仍是归一化刚性 DQ（浮点误差除外），归一化可消除累积漂移。

### 4.3 插值后必须重新归一化

`quat2.lerp`（`src/quat2.js:706-720`）是 8 分量线性混合，文档明确警告 *“The resulting dual quaternions won't always be normalized (The error is most noticeable when t = 0.5)”*（`src/quat2.js:697-699`）。骨骼动画做 DQ 混合/蒙皮时，`lerp` 之后应再调用 `normalize`，否则 `getTranslation`、`conjugate===invert` 等前提都会失效。

另外 `rotateAroundAxis` 的 JSDoc 声称 “Does the normalisation automatically”（`src/quat2.js:527`），但实现里**并没有调用 `normalize`**（仅在 `|rad| < EPSILON` 时 `copy`，`src/quat2.js:537-539`）；它只是用单位轴角构造了单位旋转四元数并直接做 DQ 乘积，因此输入已归一化时输出才保持归一化。`rotateX/Y/Z` 同理依赖输入归一化（其平移重建 `d⊗q*` 路径在 `|q|≠1` 时会带 `|q|²` 偏差）。

---

## 5. 共轭（conjugate）与逆（invert）怎样影响组合

### 5.1 本库的 `conjugate` 是“两个四元数部分各自的 Hamilton 共轭”

`quat2.conjugate`（`src/quat2.js:750-760`）把实部和对偶部的 `x,y,z` 都取反、`w` 不变：

```
D† = q_r* + ε·q_d*
```

这与双四元数文献里的三种共轭要区分开：

1. **四元数共轭（本库实现）**：`(q_r + ε q_d)* = q_r* + ε q_d*`；
2. **对偶共轭（dual conjugate，只翻 ε 符号）**：`D̄ = q_r − ε q_d`；
3. **全共轭（total conjugate，两者都翻）**：`D̄* = q_r* − ε q_d*`。

本库的点变换并不走 `p' = D p D†` 这类直接 DQ 共轭乘法，而是统一经 `mat4.fromQuat2` 转成矩阵后用 `vec3.transformMat4` 变换；在平移提取内部只对**实部**取共轭（`getTranslation` 里的 `bx=-a[0]…bw=a[3]`）。

### 5.2 归一化时 `conjugate` 就是逆变换

对本库约定的单位刚性 DQ `D = q + ε·½ t q`：

```
d* = (½ t q)* = ½ q* t* = −½ q* t        （纯向量四元数 t* = −t）
D† = q* + ε·(−½ q* t)
```

而逆仿射变换 `F⁻¹(p) = R⁻¹ p − R⁻¹ t` 对应的 DQ 恰为 `q* + ε·½(−R⁻¹t)q* = q* + ε·(−½ q* t)`，与 `D†` 相同。脚本验证（第 5 节）：

```
conjugate(DP) === invert(DP)                       → true
DP ⊗ conjugate(DP) = [0,0,0,1, 0,0,0,0]            → 单位 DQ
DP ⊗ invert(DP)    = [0,0,0,1, 0,0,0,0]
```

因此在骨骼系统里需要“父→子/世界→局部”的逆变换（例如把世界坐标点换回骨骼局部、构造 inverse-bind）时，**归一化后用 `quat2.conjugate` 即可**（比 `invert` 便宜，`src/quat2.js:743-745` 的注释也是这个意思）。

### 5.3 未归一化时二者不等价，`invert` 带 `|q_real|²` 分母

`quat2.invert`（`src/quat2.js:729-740`）用 `sqlen = squaredLength(a) = |q_real|²`，把所有分量按 Hamilton 共轭符号处理后整体除以 `sqlen`：

```
D⁻¹ = (q* + ε d*) / |q|²
```

对刚性子空间内的任意尺度 DQ，`D⊗D⁻¹ = 1` 仍成立（脚本验证 `D_un ⊗ invert(D_un) = identity`，因为对偶交叉项 `q·d* + d·q* = 0` 抵消）；但裸 `conjugate` 不等于 `invert`：

```
conjugate(D_un) = [-2,-4,-6,2, -1,-2,-3,-14]
invert(D_un)    = [-0.033333,-0.066667,-0.1,0.033333,
                   -0.016667,-0.033333,-0.05,-0.233333]   （= conjugate / 60）
conj !== inv while unnormalized ? → true
```

**对组合结果的影响**：若在链上混用未归一化 DQ 与 `conjugate` 做求逆/反组合，尺度因子 `|q|²` 会让逆变换的平移和旋转缩放错误；统一先归一化即可让 `conjugate`、`invert`、`fromQuat2` 三条路径一致。

---

## 6. 坐标约定与另一种“平移—旋转次序”的互操作风险

乘法次序的正确性依赖一整套约定同时成立。换任何一条约定，同样的 `multiply(a,b)` 文本可能表达相反的几何复合。

### 6.1 内部 `d = ½ q ⊗ t` 变体（最常见的跨库分歧）

双四元数教材中另一种常见写法是 `D = q + ε·½ q t`（平移四元数在**右**），它对应矩阵 `R(q)·T(t)` 而不是本库的 `T(t)·R(q)`。用本库的 `getTranslation`（按 `d⊗q*` 提取）去解这种 DQ，得到的是 `R(q)·t` 而非 `t`。脚本第 6 节数值验证（`q = qP = Ry90`，`t=(1,2,3)`）：

```
本库约定 d_lib = ½ t ⊗ q = [-0.707107, 0.707107, 1.414214, -0.707107]
  getTranslation → [1, 2, 3]                       （原始 t）
变体     d_alt  = ½ q ⊗ t = [1.414214, 0.707107, 0.707107, -0.707107]
  getTranslation → [3, 2, -1] = R_y(90°)·(1,2,3)
```

如果骨骼数据来自采用 `d = ½ q t` 的实现（或自己手工 `setDual` 填错顺序），那么即使 `multiply` 参数顺序写对了，平移累积的语义也会错位；此时应：

- 要么在导入时改用本库的 `fromRotationTranslation(q, t)` 重新构造（不要手填对偶部）；
- 要么在组合前把约定换算过来（例如把平移替换为 `R(q)·t` 或调整乘法/共轭规则），并用第 3 节的矩阵等价测试做回归。

### 6.2 行向量 / 行主序 / 左手系 / Euler 顺序

- **行向量约定**（部分引擎与数学库用 `p' = p·M`）下，层级规则写成 `W = L·W_parent`，对应到 DQ 就是父子参数对调。判断方法：看该库 `mat4` 平移在 `[3],[7],[11]`（行主序）还是 `[12],[13],[14]`（本库列主序），以及向量乘法方向。
- **左手坐标系 / 反向正角**（部分 DCC 导出、DirectX 风格管线）会改变 `q` 的旋转矩阵符号，但只要 DQ 与矩阵来自同一约定，`quat2.multiply(A,B) ≡ mat4.mul(MA,MB)` 这条代数恒等式不变；需要保证导入的四元数已经按目标手性转换。
- **Euler 角顺序**是更上一层的约定：`common.js:11` 默认 `ANGLE_ORDER = "zyx"`。若骨骼动画数据是 Euler 角，应先用与导出工具一致的顺序转成四元数（`quat.fromEuler`），再交给 `fromRotationTranslation`；Euler 顺序错误同样会表现为“旋转次序不对”，但与 DQ 父子乘法次序是两个独立层次。
- **数组类型**：默认 `Float32Array`（`common.js:8-9`），跨边界比较请用 `quat2.equals`（容差 `EPSILON=1e-6` 相对误差，`src/quat2.js:885-920`）或测试里的 `toBeEqualishQuat2`（1e-5），不要用 `===` 比较计算结果。

### 6.3 用矩阵等价性作为自检锚点

无论对接什么数据源，都可以用库自带的恒等式验证自己的层级拼接是否正确（spec 用的就是这个方法）：

```js
const Ma = mat4.fromQuat2(mat4.create(), dqA);
const Mb = mat4.fromQuat2(mat4.create(), dqB);
const dqProduct = quat2.multiply(quat2.create(), dqA, dqB);
const matProduct = mat4.mul(mat4.create(), Ma, Mb);
const dqFromMat = quat2.fromMat4(quat2.create(), matProduct);
console.log(quat2.equals(dqProduct, dqFromMat)); // 必须为 true
```

再把整条骨骼链的 DQ 结果与逐节点 `mat4.fromRotationTranslation` + `mat4.mul` 的矩阵链对比；两者一致即说明次序、归一化、约定全部对齐。

---

## 7. 骨骼接入的推荐写法与常见错误对照

### 7.1 推荐写法（本库约定下）

```js
import * as quat2 from "gl-matrix/quat2.js";   // 或相对路径 src/quat2.js
import * as mat4  from "gl-matrix/mat4.js";

// 1) 每个骨骼节点：q/t 来自同一套列向量、右手系、T·R 约定
function makeLocal(node) {
  const dq = quat2.fromRotationTranslation(quat2.create(), node.q, node.t);
  return quat2.normalize(dq, dq);               // 满足契约，后续 getTranslation/conjugate 才可靠
}

// 2) 自顶向下构建世界 DQ：W_child = W_parent ⊗ L_child
function buildWorld(node, parentWorldDQ, out) {
  const local = makeLocal(node);
  if (!parentWorldDQ) {
    quat2.copy(out, local);                     // 根：世界 = 局部
  } else {
    quat2.multiply(out, parentWorldDQ, local);  // ★ 父在左、子局部在右
    quat2.normalize(out, out);                  // 可选：抑制浮点漂移/混合误差
  }
  for (const child of node.children) {
    buildWorld(child, out, child.worldDQ ??= quat2.create());
  }
  return out;
}

// 3) 需要世界平移时（输入已归一化）
const worldT = quat2.getTranslation(vec3.create(), worldDQ);

// 4) 需要逆变换（如 inverse-bind / 世界→局部）
const inv = quat2.conjugate(quat2.create(), worldDQ);  // 归一化时 == invert
```

若还要做 DQ 线性混合（如动画关键帧、DQ 蒙皮），`lerp` 后务必 `normalize`；混合后再按上述规则参与层级组合。

### 7.2 错误清单

| # | 错误写法/做法 | 后果 |
|---|---|---|
| 1 | `quat2.multiply(world, childLocal, parentWorld)`（父子参数反序） | 得到 `L_child·W_parent`：平移变成 `t_child + R_child·t_parent`，旋转变成 `q_child·q_parent`；见第 3 节数值例 `(0,0,1)→(1,0,2)` |
| 2 | 用 `fromValues` 手填 `dual = [qx*tx/2…]` 或 `d = ½ q t` 变体 | 与 `getTranslation`/`fromQuat2` 的 `d=½ t q` 约定不匹配，平移被额外旋转（`(1,2,3)→(3,2,-1)`） |
| 3 | 未归一化就直接 `quat2.getTranslation` | 平移按 `|q_real|²` 放大（例：`[1,2,3]` → `[60,120,180]`） |
| 4 | 未归一化时把 `conjugate` 当逆使用 | 缺少 `/|q|²` 尺度，`D⊗conj(D) ≠ 1`；应先 `normalize` 或用 `invert` |
| 5 | 把 `normalize` 当成 8 分量等模缩放，或自行对 8 元组做向量归一化 | 破坏 `q·d=0` 正交条件，刚性 DQ 退化为非刚体 |
| 6 | 行主序/行向量/左手系数据未转换就套用列向量层级顺序 | 同一次序调用对应相反的复合方向；用第 6.3 节矩阵等价测试定位 |
| 7 | `lerp` 结果不归一化直接组合/取平移 | 中间帧（t≈0.5）平移与旋转误差最明显（库文档已警告） |
| 8 | 对 `rotateAroundAxis` 期望它内部归一化（实际没有） | 输入非归一化时输出仍非归一化；调用前自行 `normalize` |

---

## 8. 排查结论

1. **代码事实**：`src/quat2.js` 的约定是 `D = q + ε·(½ t⊗q)`（`fromRotationTranslation`，`src/quat2.js:130-133`），对应列向量矩阵 `M = T(t)·R(q)`，`t` 为父坐标系平移列；`multiply(a,b)` 是标准双四元数积，且被 `spec/gl-matrix/quat2-spec.js:397-402` 锁定为与 `mat4.mul(fromQuat2(a), fromQuat2(b))` 同序。160 个 quat2 测试全部通过。
2. **骨骼组合规则**：在该约定下，层级世界变换必须按 **`quat2.multiply(parentWorld, childLocal)`**（父左子右）组合，展开平移为 `t_w = t_p + R_p·t_c`；反序 `multiply(child, parent)` 给出 `t_c + R_c·t_p` 与反转的旋转，第 3 节数值例中同一子关节世界位置从正确的 `(0,0,1)` 变成 `(1,0,2)`，尖端从 `(1,0,1)` 变成 `(1,1,2)`，足以区分两种次序。
3. **归一化**：库的 `normalize` 是“实部除模 + 对偶部正交投影再除模”的 DQ 专用归一化；未归一化时 `getTranslation` 不除 `|q|²`（例：`[1,2,3]` 被解成 `[60,120,180]`），`conjugate` 也不等于 `invert`；归一化后三条路径一致。
4. **共轭**：本库 `conjugate` 是实部、对偶部各自的 Hamilton 共轭 `q_r* + ε q_d*`，对归一化刚性 DQ 即逆变换（`D⊗D†=1` 已验证）；它不是仅翻 ε 符号的对偶共轭。
5. **坐标约定**：列主序、列向量、右手系、XYZW、Hamilton 乘积、正角右手定则共同决定了“父左子右”；跨库遇到 `d=½ q t`、行向量/行主序、左手系或不同 Euler 顺序时，不能照抄调用次序，应以 `quat2.multiply(A,B) ≡ mat4.mul(fromQuat2(A), fromQuat2(B))` 恒等式和第 3 节数值例做回归校验。
6. 本仓库中**没有**现成的骨骼/层级业务代码（全仓搜索 `skeleton/bone/joint/hierarchy/skinning` 仅命中 `adjoin**t**` 之类无关子串），因此上述骨骼用法是把 `quat2` 已验证的代数语义映射到标准 TRS 层级；配套的可执行核对脚本在 `analysis/verify-order.mjs`。
