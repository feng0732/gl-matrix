# 欧拉旋转通道顺序导入分析（euler-channel-order）

本文分析：当姿态编辑器按“用户选择的欧拉旋转通道顺序”（`quat.fromEuler` 的 `order` 参数）导入旋转时，
该通道顺序如何决定四元数/姿态矩阵，进而影响后续插值与采样；不同通道排列之间的变换关系；
奇异姿态（万向锁）边界；以及调用方必须自行承担的坐标约定。

分析对象：仓库 `gl-matrix` 3.4.4（唯一相关实现是 `src/quat.js` 的 `fromEuler` 与周边 `quat`/`mat3`/`mat4` 代码）。
本文所有数值结论均由对 `src/*.js` 的实测脚本得到（方法见第 8 节），并非来自外部文档。

---

## 0. 结论摘要

1. **通道顺序 = 内旋（intrinsic / body-fixed）顺序**。`quat.fromEuler(x, y, z, order)` 返回的四元数严格等价于
   `q_{order[0]} ⊗ q_{order[1]} ⊗ q_{order[2]}`（哈密顿积，逐轴角 `setAxisAngle`），也就是矩阵右乘序列
   `R_{order[0]} · R_{order[1]} · R_{order[2]}`；与 `mat4.rotateX/rotateY/rotateZ` 按 order 字母顺序依次调用完全一致。
   实测误差 ≤ 2e-16（双精度）。见 §2.1。
2. 同一个数字三元组 `(x,y,z)` 在 6 种 order 下给出 **6 个不同姿态**；角值本身是“order 相关”的，数据必须携带 order。见 §2.3。
3. 内旋 `order` 恰等于外旋（extrinsic / space-fixed）`reverse(order)`。`fromEuler` 输出**不是**“同一字母顺序的静轴旋转”。见 §3.1。
4. 逆旋转：`fromEuler(o, a)` 的逆 = `fromEuler(reverse(o), −a)`（对所有 6 种 order 成立）。见 §3.2。
5. 轴重标定（坐标系统转换，例如 Z-up→Y-up）有固定公式 `b_{σ(a)} = det(P)·ε_a·a_a`；`det(P)` 与各列符号 `ε_a` 共同决定每个角是否变号（纯置换且 `det=−1` 时全部变号，带镜像的组合需逐轴判断）。这是导入器坐标约定责任的来源。见 §3.3。
6. 奇异点只在**中间轴（`order[1]`）等于 ±90°**（Tait-Bryan 角）。奇异时两个外轴退化：姿态只依赖“两外角之和”或“两外角之差”中的一个组合，另一个自由组合使映射秩从 3 降到 2。哪个组合存活由 **order 的奇偶性（循环 vs 反循环）** 决定。见 §4。
7. 近奇异时，两个外组合的增益分别为 `sqrt(2 ∓ 2 sin m)`（谁大谁小由 order 奇偶决定，§4.3）；因此“小姿态变化需要大欧拉角变化”的反解放大，与“欧拉角小扰动给出近零姿态差”的塌缩同时存在。见 §4.3。
8. 后续插值：只有“先把每帧整键转成四元数再 slerp”是姿态一致（与 order 无关）的路径；欧拉角空间路径（整键角插值，或逐通道 slerp 后按 order 合成，二者等价）与整键 slerp 在中间帧差可到 **25°**（本文算例；若合成 order 与 `fromEuler` 不一致可达 **50.8°**）；等价分支会再放大角空间插值的偏移（可达 **175°**）。见 §5。
9. `ANGLE_ORDER` 默认 `"zyx"`，但**不是运行期可配置项**：源码是 `export let`，却没有 setter；ESM 命名空间赋值抛 `TypeError`，UMD 中 `common` 被 `Object.freeze`，赋值静默无效。调用方必须显式传 order。见 §6 附注、§7。
10. **本仓库没有任何“姿态编辑器 / 动画导入 / 通道采样”（channel/keyframe/clip/gltf/skeleton）代码**；上述关于“动画采样顺序”的结论全部是从 `fromEuler`+`slerp`+矩阵互转这些库原语推导的，不是导入器源码事实。见 §7。

---

## 1. 源码事实基线

存在的实现：

- `src/quat.js:460` `export function fromEuler(out, x, y, z, order = glMatrix.ANGLE_ORDER)`；JSDoc 声明
  `@param {'xyz'|'xzy'|'yxz'|'yzx'|'zxy'|'zyx'} order Intrinsic order for conversion, default is zyx.`（`src/quat.js:450,456`）。
- `src/quat.js:461-464` `halfToRad = Math.PI / 360; x,z,y *= halfToRad;` —— 入参是**角度**，内部按半角弧度使用。
- `src/quat.js:474-516` 六个 `case` 各给出一组闭式分量；`src/quat.js:517` 对未知 order `throw new Error('Unknown angle order ' + order)`。
- `src/common.js:11` `export let ANGLE_ORDER = "zyx";`
- 相关原语：`quat.setAxisAngle`（`src/quat.js:50`）、`quat.multiply`（`src/quat.js:110`）、`quat.slerp`（`src/quat.js:296`）、`quat.lerp = vec4.lerp`（`src/quat.js:625` / `src/vec4.js:424`）、`mat3.fromQuat`（`src/mat3.js:542`）、`mat4.fromQuat`（`src/mat4.js:1449`）、`mat4.rotateX/Y/Z`（`src/mat4.js:694/738/782`）、`vec3.transformQuat`（`src/vec3.js:544`）。
- 构建产物与源码一致：`dist/esm/quat.js:438`、`dist/esm/common.js:10`、UMD `dist/gl-matrix.js:44`。

不存在的实现（已全仓检索 `euler|gltf|fbx|keyframe|clip|channel|bone|skeleton|pose|sample|toEuler` 等）：

- 没有姿态/通道/关键帧/采样器/骨骼/文件格式导入代码；没有 `toEuler`/`getEuler` 反解；没有 `quat.compose`（只有 `mat4` 侧的 `fromRotationTranslation[Scale]`）。
- 没有针对奇异点、跨 ±180°、等价分支、逐通道采样或配置可变性的测试。

测试现状：`spec/gl-matrix/quat-spec.js:252-306` 的 `fromEuler` 仅覆盖 `(-30,30,30)` 一组固定值与 6 种 order 的固定期望（容差 `EPSILON = 1e-5`，`spec/helpers/spec-helper.js:2`）；全量 `npm test` 通过（1298 passing, 1 pending）。

---

## 2. 通道顺序如何进入四元数与姿态矩阵

### 2.1 闭式公式 ≡ 逐轴哈密顿积 ≡ 右乘矩阵序列

记 `q_a(θ) = setAxisAngle(e_a, θ_rad)`，`⊗ = quat.multiply`（`src/quat.js:110`，标准哈密顿积，四元数分量顺序 XYZW，见 `src/quat.js:7`）。实测（双精度）：

| order | `fromEuler` 与 `q_{o0}⊗q_{o1}⊗q_{o2}` 的 `dot` | 与 `mat4.rotate<axis>` 按字母顺序右乘的最大矩阵差 |
|---|---|---|
| xyz/xzy/yxz/yzx/zxy/zyx | 1.000000000000000（相等 ≤1e-15） | ≤ 2e-16 |

即：

```
fromEuler(out, x, y, z, "o0o1o2")  ==  q_o0 ⊗ q_o1 ⊗ q_o2
mat4.fromQuat(fromEuler(...))      ==  R_o0 · R_o1 · R_o2       (R_a = mat4.rotate 的轴旋转)
```

矩阵侧成立的原因：`mat4` 模块声明“column-major … The matrices are being post multiplied”（`src/mat4.js:4`），
且 `mat4.rotateX(out,a,rad)` 实测等于 `a · R_x`（右乘，即绕**局部/物体轴**旋转）。
`quat.rotateX(out,a,rad)` 亦实测等于 `a ⊗ q_x`（双精度分量完全一致）。因此“按 order 字母顺序依次调用 rotate”就是内旋定义本身。

补充：`M(q_a ⊗ q_b) = M(q_a) · M(q_b)` 实测 ≤ 2.2e-16（列向量 `M·v` 约定，`vec3.transformMat4` 与 `vec3.transformQuat` 结果一致）。这保证“通道顺序”在四元数域与矩阵域表达同一件事。

### 2.2 手性/正方向（调用方必须知道的坐标系隐含约定）

实测正角（度）在右手、主动、列向量约定下：

- 绕 +X 转 +90°：`(0,1,0) → (0,0,1)`
- 绕 +Y 转 +90°：`(0,0,1) → (1,0,0)`
- 绕 +Z 转 +90°：`(1,0,0) → (0,1,0)`

`det(mat4.fromQuat(fromEuler(...))) = 1`（纯旋转）。gl-matrix 本身不规定“上轴/前向”，只固定右手＋主动＋列向量；上轴由调用方约定（例：`mat4.lookAt` 测试用 `[0,1,0]` 作 up）。

### 2.3 同一数字三元组在不同 order 下是不同姿态（数值表）

角 `(23, −47, 61)`（度），float32（库默认 `ARRAY_TYPE`，`src/common.js:8-9`），分量 XYZW：

| order | q = (x, y, z, w) |
|---|---|
| xyz | (−0.040784, −0.429471, 0.387602, 0.814651) |
| xzy | ( 0.355851, −0.429471, 0.387602, 0.733955) |
| yxz | (−0.040784, −0.429471, 0.524587, 0.733955) |
| yzx | (−0.040784, −0.243882, 0.524587, 0.814651) |
| zxy | ( 0.355851, −0.243882, 0.387602, 0.814651) |
| zyx | ( 0.355851, −0.243882, 0.524587, 0.733955) |

`(−30,30,30)` 的 spec 固定值 `(−0.3061862, 0.1767767, 0.3061862, 0.8838835)`（`spec/gl-matrix/quat-spec.js:259`）
实测只对应 `zyx`，且默认调用（不传 order）等于 `zyx`（`dot=1.000000005`）。

**结论**：数值三元组离开 order 没有意义；导入时 order 必须与角值同生命周期保存，不能在读入后就丢弃/改写。

---

## 3. 不同通道排列之间的变换关系

### 3.1 内旋 order ≡ 外旋 reverse(order)

实测矩阵差（双精度）：

| order | `fromEuler` vs 内旋（按字母顺序右乘） | `fromEuler` vs 外旋（按字母顺序左乘） | `fromEuler` vs 外旋（字母反转左乘） |
|---|---|---|---|
| xyz/xzy/yxz/yzx/zxy/zyx | ≤ 2e-16 | 0.67 ~ 0.90（矩阵元素差；姿态角 53.88°） | ≤ 2e-16 |

即：`intrinsic(o)` 与 `extrinsic(reverse(o))` 是同一旋转；`extrinsic(o)`（同一字母顺序的静轴旋转）则不同。
**调用方若按“外旋”语义解读文件里的 order 字符串，必须反转字母（或对同序结果取逆），否则姿态错误约 53.88°。**

### 3.2 逆旋转公式

```
invert(fromEuler(o, (x,y,z)))  ==  fromEuler(reverse(o), (−x,−y,−z))
```

6 种 order 实测 `dot = 1.000000000000000`。用途：把“子空间姿态”转成“父空间抵消姿态”时，不能只取负角（会漏掉 order 反转）。

### 3.3 轴重标定（坐标系统转换）与行列式符号

设 `P` 为带符号置换矩阵（正交，元素 0/±1），`P e_a = ε_a e_{σ(a)}`，`ε_a ∈ {±1}`，`det(P)=d`。实测恒等式（双精度）：

```
R_{σ(x)σ(y)σ(z)}(b) = P · R_xyz(a) · Pᵀ
其中  b_{σ(a)} = d · ε_a · a_a
```

验证用例（均双精度、最大差 ≤ 6e-17）：恒等（det +1）；`x↔z` 交换（det −1、无符号项，三个角全变号，`(23,−47,61)→(−61,47,−23)`）；Z-up→Y-up（`(x,y,z)→(x,z,−y)`，det **+1**，但 `ε_y=−1`，因此来自 y 轴的角以反号进入 `b_z`，`(23,−47,61)→(23,61,47)`）；单轴取反 x（det −1 且 `ε_x=−1`，x 角不变、其余两角变号）；三轴全取反（`P=−I`，det −1 且 `ε` 全为 −1，三个角值都不变、旋转也不变）。
**注意**：`det=−1` 不等于“角值一定变号”——每个角的新值由 `det(P)·ε_a·a_a` 逐轴决定（`P=−I` 就是反例）。

**调用方责任**：跨坐标系导入时，“通道顺序”改写的同时角值符号必须随 `d·ε_a` 变换；只换 order 字符串或只重排数组都会改变姿态。

### 3.4 等价表示（同一姿态的第二组角值）

对每个 order，外两轴 +180°、中间轴取 `180° − m`、外两轴再 +180° 的组合给出**同一姿态**：
`(a_outer+180, 180−a_mid, a_outer+180)`。例：`(23,−47,61)` 在 xyz 下等价于 `(203,227,241)`；`(10,0,20)`（xyz）等价于 `(190,180,200)`。

但其四元数与原始**不一定逐分量相同**，而是差一个全局符号，且这个符号由 order 的奇偶性决定（双精度实测，4 组不同角值一致）：

| order | 奇偶 | `q(等价分支)` 与 `q(原角值)` 的关系 |
|---|---|---|
| xyz, yzx, zxy（偶/循环） | 偶 | `q_twin = −q` |
| xzy, yxz, zyx（奇/反循环） | 奇 | `q_twin = +q` |

因为 `q` 与 `−q` 表示同一旋转，两者姿态都正确；但数据/插值代码若做逐分量比较（`max|Δ|`、分量均值）或把 `w` 当成“同一常量”，符号差会带来 1.63 量级的分量差。
源代码没有做任何规范化；因此同一姿态在数据里可能有两套差异巨大的角值（见 §5.2 对插值的影响）。

### 3.5 奇偶性（循环 vs 反循环）与奇异行为绑定

6 种顺序分两类：

- 偶/循环：`xyz, yzx, zxy`（`(x→y→z→x)` 循环）
- 奇/反循环：`xzy, yxz, zyx`

这两类的差别不只在于合成次序：**它决定中间轴 ±90° 时哪一个外轴组合变成冗余**（§4）。
所以“用户选择通道顺序”不是纯书写习惯，它会改变奇异姿态附近的可行自由度。

---

## 4. 奇异姿态边界

### 4.1 奇异位置

Tait-Bryan 角只有中间轴（`order[1]`）为 ±90° 时奇异；外轴（`order[0]`/`order[2]`）任意值不奇异。
实测：`order` 中间轴 = ±90° 时一对外轴组合的增益为 0（见 4.2）；其余中间角下两组合增益均非零。

### 4.2 奇异时哪个外组合存活（逐 order 实测，双精度）

中间轴 `m`，外轴记 `(a, b) = order[0], order[2]`。做法：取两组角，保持其中一个外组合（`a+b` 或 `a−b`）不变，只改变另一个，再比较姿态是否变化。

| order | 中间轴 | middle = +90° | middle = −90° |
|---|---|---|---|
| xyz | y | 姿态只依赖 **a+b**（a−b 冗余） | 姿态只依赖 **a−b** |
| yzx | z | 只依赖 **a+b** | 只依赖 **a−b** |
| zxy | x | 只依赖 **a+b** | 只依赖 **a−b** |
| xzy | z | 只依赖 **a−b** | 只依赖 **a+b** |
| yxz | x | 只依赖 **a−b** | 只依赖 **a+b** |
| zyx | y | 只依赖 **a−b** | 只依赖 **a+b** |

即：偶/循环 order 在 +90° 取“和”，在 −90° 取“差”；奇/反循环相反。
实测在 ±90°（6 种 order × 两种符号 × float32/double 全测）：“被丢弃组合”上的姿态残差为 0（double 最大 4.5e-15°），“存活组合”上的最小分离为 20.000°。两组姿态差恰好互斥，印证秩从 3 降到 2。

### 4.3 近奇异灵敏度（闭式，实测吻合）

记外轴为 `(a, b) = (order[0], order[2])`，中间角为 `m`。两个外组合分别是 `a+b` 与 `a−b`。实测闭式：

- **偶/循环 order**（xyz、yzx、zxy）：
  `gain(a+b) = sqrt(2 + 2 sin m)`，`gain(a−b) = sqrt(2 − 2 sin m)`
- **奇/反循环 order**（xzy、yxz、zyx）：两者对调
  `gain(a+b) = sqrt(2 − 2 sin m)`，`gain(a−b) = sqrt(2 + 2 sin m)`

当 `m ≥ 0` 时，上式等价于 `sqrt(2−2 sin m) = 2 sin((90°−m)/2)`、`sqrt(2+2 sin m) = 2 cos((90°−m)/2)`；
**m<0 时必须用 `sin m` 原式**（|90−m| 形式不再成立）。实测（xyz，`ε=1e-3` 度扰动，除以 `2ε`）：

| m(°) | gain(a+b) 实测 | sqrt(2+2sin m) | gain(a−b) 实测 | sqrt(2−2sin m) |
|---|---|---|---|---|
| 30 | 1.7321 | 1.7321 | 1.0000 | 1.0000 |
| 45 | 1.8478 | 1.8478 | 0.7654 | 0.7654 |
| 60 | 1.9319 | 1.9319 | 0.5176 | 0.5176 |
| 75 | 1.9829 | 1.9829 | 0.2611 | 0.2611 |
| 85 | 1.9981 | 1.9981 | 0.0872 | 0.0872 |
| 89 | 1.9999 | 1.9999 | 0.0175 | 0.0175 |
| −30 | 1.0000 | 1.0000 | 1.7321 | 1.7321 |

与 §4.2 一致：xyz 在 +90° 时 `gain(a+b)→2`、`gain(a−b)→0`（姿态只剩 a+b 方向可分辨）；在 −90° 时反过来。
含义（对调用方最重要的一条）：

- 增益→0 的那个组合是**信息塌缩**方向：近奇异处只改变它，姿态几乎不变 → 两组差异巨大的欧拉角映射到几乎相同的姿态。
- 反向解读：若要由姿态反解/重定向出欧拉角，近奇异处 `∂(组合)/∂姿态 ∝ 1/gain → ∞`，数值放大。库内**没有**反解 API，因此这个放大发生在调用方自己的反解器里。
- 奇异时映射的雅可比秩由 3 降为 2（3 个角只有 2 个独立方向），不是数值噪声，而是参数化本身的退化。
- 增益是“每度角 → 每度姿态角”；`m=±90°` 处存活组合增益恰为 2（两个外轴瞬时同轴叠加）。

有限差分注意事项：上述闭式是解析增益。用有限差分复测时 `ε` 不能过小（量化会吞掉差值）：实测 `ε=1e-6` 时 double 也开始出现 0 增益/异常值；`ε=1e-3` 与闭式吻合到 4 位。

### 4.4 精度与“奇异附近实际会不会翻车”

- 库默认 `ARRAY_TYPE = Float32Array`（`src/common.js:8-9`）。`fromEuler` 内部在 JS double 上算 `sin/cos`，最后落到 float32。
- 实测 `|q|−1`：float32 在全角度扫描下最大 ~4.5e-8，double ~2e-16；均远小于 `glMatrix.EPSILON = 1e-6`（`src/common.js:7`），所以 `fromEuler` 输出在浮点意义下是单位四元数。
- float32 量化并不会改变本文讨论的近奇异姿态差：xyz、m=89.9° 时 `(10,m,20)` 与 `(20,m,10)` 在 double 与 float32 下的相对姿态角都是 1.74e-2°（分量差 1.08e-4，远高于 float32 的 ~1e-7 分量分辨率）。真正把差值抹成 0 的是 **m 恰好 = 90°** 时的数学退化（两组角给逐位相同的 quaternion），不是存储精度。
- `fromEuler` 对非有限输入不做保护：`NaN`/`Infinity` 一路传播为 `[NaN,NaN,NaN,NaN]`（实测）。调用方需自行校验。

---

## 5. 对后续插值/采样的影响

### 5.1 三条可用路径与其差异

考虑同一组关键帧（按 order 声明的通道角值），中间帧可走：

- **A 整键→四元数→slerp**：每键 `fromEuler` 后 `quat.slerp`。在姿态空间沿最近路径插值，与 order 无关地正确。
- **B 欧拉角空间插值→再 `fromEuler`**：对整键三元组做分量 lerp（或逐通道角 lerp）后调用 `fromEuler`。
- **C 逐通道四元数 slerp→按 order 合成**（`q_o0 ⊗ q_o1 ⊗ q_o2`，每通道独立 slerp）。实测 C ≡ B（见下）。

实测算例（`order = zyx`，键 `(0,−10,20)`、`(60,80,100)`，t=0.4）：

| 路径 | 与整键 slerp 的姿态差 |
|---|---|
| C 按**声明** zyx 合成（≡ B） | 25.003° |
| C 误按 xyz 合成 | 50.761° |
| C 误按 yxz 合成 | 45.799° |
| C 误按 yzx 合成 | 44.884° |
| C 误按 xzy 合成 | 34.313° |
| C 误按 zxy 合成 | 33.096° |

即：**同一批关键帧，若“通道合成顺序”与 `fromEuler` 的 order 不一致，中间姿态就错**（本例 25° 甚至 50°）。

注意 C 与 B 的数值相同（都是 25.003°）不是巧合：单个通道的 `slerp(q_a(k0), q_a(k1), t)` 与“该通道角值按比例插值后 `setAxisAngle`”是同一个轴角，因此“逐通道 slerp 再按**声明** order 合成”≡“角空间插值再 `fromEuler`”（实测二者姿态差 ≤1.1e-14°）。两者都在欧拉角参数空间走直线，只是实现载体不同；所以逐通道 slerp **并不比 B 更稳**，它的正确性完全取决于“合成顺序与 `fromEuler` 的 order 一致”。
注意端点：逐通道 slerp 后按**错误的 order** 合成，端点也不再是声明的键姿态——实测按 `xyz` 合成时 t=0 偏 3.47°、t=1 偏 150.15°（该键 `(60,80,100)` 在 xyz 与 zyx 下本就不同，见 §2.3）；按声明 `zyx` 合成则端点精确一致（≤1e-6°）。
另一个算例（键 `(0,0,0)`→`(60,45,30)`，zyx，t=0.5；用相对旋转角度量）：A 得 `(0.188791,0.230305,0.011660,0.954558)`，B 得 `(0.227078,0.219964,0.073595,0.945852)`，相差 8.488°；且 A 与 B 在 `t=0/1` 端点相同，仅中间分岔。

### 5.2 等价分支与“绕远路”

- 两个角三元组若互为 §3.4 的等价表示，端点姿态相同，但端点外的路径取决于插值方式（实测参数为 `k0=(10,0,20)`、`k1=(40,50,70)`、t=0.5）：
  - **整键 slerp 稳健**：`slerp(q_twin, q(k1))` 与 `slerp(q(k0), q(k1))` 在 6 种 order 上均一致（≤1e-14°），因为 `slerp` 会自动处理 `q`/`−q` 全局符号（§5.3）。
  - **角空间插值不稳**：`angle-lerp(k0_twin, k1)` 与 `slerp(k0, k1)` 的差在 6 种 order 上为：xyz 170.884°、yzx 173.452°、zxy 175.035°、xzy 45.455°、yxz 60.487°、zyx 63.775°。端点同一姿态，仅因为数据里选了另一套等价角值，角空间插值就可能绕到几乎相反的方向。
  - 作为对照，同一个 `k0`（未换分支）直接角插值 vs slerp 的差只有 4.77°~8.48°（各 order），说明“等价分支”这一项才是主要风险。
- 结论：**只允许“整键转四元数 → slerp”**；一旦在欧拉角空间做插值/混合/平均值，等价分支的选择（数据里出现两套角值）会直接变成可见的运动异常。

### 5.3 符号、弧长与单位长度

- `quat.slerp` 在 `cosom<0` 时翻转 `b` 符号（`src/quat.js:313`），因此对 `q` 与 `−q` 是**等价的**：实测 `slerp(q0,q1)` 与 `slerp(q0,−q1)`（以及换成等价分支 `q_twin=±q`）姿态差 ≤1.8e-14°（§5.2 的等价分支因此被 slerp 自动吸收）。这一稳健性依赖“整键先转四元数”：它无法挽救在**角空间**发生分岔的情况（§5.2）。
- 跨 ±180° 的逐通道角插值会绕远路：`z:350°→10°` 在角空间线性插值的中点给 180°，距真实目标（同轴 0°，即 360°）180°；若该通道改用四元数 `slerp`，中点为 `q=(0,0,0,−1)`（编码 360°，等价 0°），可避免这次绕远。也就是说：**逐通道四元数 slerp 能修掉单个通道的 ±180° 绕远**（这一点它优于角 lerp），但修不掉“通道合成顺序错”（§5.1）与“等价分支”（§5.2）。
- `quat.slerp`、`mat4.fromQuat` 都**假设输入是单位四元数，且自身不做归一化**。实测把单位 q 放大 3 倍后喂 `mat4.fromQuat`，矩阵最大差 6.54、`det=90.81`；把非单位 `a=[0,0,0,2]` 喂 `slerp`，结果模长 1.4526（弧长/速度都错）。`fromMat3` 的 JSDoc 明确提示“结果未归一化，需自行重归”（`src/quat.js:408`）；**`fromEuler` 没有这句提示**，但调用方在长链乘、混合或反解前仍应自行 `quat.normalize`。
- `quat.lerp` 是 `vec4.lerp`（分量线性插值，`src/quat.js:625` / `src/vec4.js:424`），不是球面插值：它对 `t` 用线性参数而不是弧长参数，因此结果既非单位（本例 t=0.5 模长 0.954558），且即使归一化后，与 `slerp` 的姿态也随 t 偏离（本例最大 0.415°）。采样器不得以 `lerp` 冒充 slerp。

---

## 6. 调用方应承担的坐标约定

以下 9 条是导入/采样代码（不在本仓）必须自己保证的约定，库不会替你检查任何一条。

1. **角度单位**：`fromEuler` 入参为**度**（`src/quat.js:461`）；`mat4.rotateX/Y/Z`、`quat.setAxisAngle` 入参为**弧度**。混用会差 57.3 倍。
2. **内旋语义**：order 字符串 = 绕“随体轴”按该字母顺序依次转。等价表达是右乘 `R_o0·R_o1·R_o2` 与哈密顿积 `q_o0⊗q_o1⊗q_o2`；不是静轴（外旋）同序，外旋须用 `reverse(order)`（§3.1）。
3. **右手、主动、列向量、矩阵后乘**：`mat4` 列主序、调用 `a·b`（`b` 先作用，`src/mat4.js:4,457`）；`vec3.transformMat4` 使用 `M·v`。任何“行向量/被动/左手”的系统都必须在导入时做转置/取逆或改约定，库不提供开关。
4. **order 与角值绑定**：数字三元组离开 order 无意义（§2.3）。跨坐标系转换时按 §3.3 `b_{σ(a)} = det(P)·ε_a·a_a` 同时改 order 与角符号。
5. **奇异边界**：`order[1]` 为 ±90° 时自由度退化（§4.2）；数据若来自 IK/重定向，需在中间轴 |m|→90° 时钳制或换表示（四元数），否则两个外角组合的拆分会不唯一、且反解放大。近奇异灵敏度按 `sqrt(2±2 sin m)` 估算（哪一组合对应哪个由 order 奇偶决定，§4.3）。
6. **插值只走整键 slerp**：不得在欧拉角空间插值/平均；不得把逐通道 slerp 的结果按“与 order 不同”的顺序合成；端点等价分支必须在数据侧规范化（§3.4、§5.2）。
7. **单位长度**：使用 `slerp`/`mat4.fromQuat`/反解前先把 `fromEuler` 输出 `quat.normalize`；非单位或 `NaN/Infinity` 输入没有库内保护（§5.3、§4.4）。
8. **默认 order 不可改**：不要把 `glMatrix.ANGLE_ORDER` 当配置项（§6 附注/§7）；显式传 `"zyx"` 等字符串。字符串必须小写且属于 6 个 Tait-Bryan 之一；`XYZ`、`xyx`（proper Euler）、非字符串均抛错（实测 `Unknown angle order ...`）。等价的“二型欧拉角”（如 `xyx`）**不被支持**。
9. **角度周期性**：360° 周期性对**姿态**成立（`q(x,y,z)` 与 `q(x+360,y,z)` 姿态相同，实测 `|dot|=1`）。整键 slerp 自动吸收该差异；但**角空间插值不会**：把同一键写成 `(370,0,20)` 而非 `(10,0,20)`，角空间插值中点会让路径相差约 175°（实测 174.969° vs 未加 360 时的 8.133°）。等价分支（§3.4）同理。因此数据侧应把角值规范化到同一分支/同一圈。

### 附注：ANGLE_ORDER 的真实可用性

- `src/common.js:11` 是 `export let`，`quat.js` 通过 `import * as glMatrix` 在**调用时**读取 `glMatrix.ANGLE_ORDER`（`src/quat.js:460`），所以如果模块内部有代码重新赋值该绑定，默认值会变；但全仓检索**没有**这样的 setter（`common.js` 只暴露 `setMatrixArrayType`）。
- 对 ESM，外部 `import * as glMatrix` 后赋值实测 `TypeError: Cannot assign to read only property 'ANGLE_ORDER' of object '[object Module]'`，值仍 `"zyx"`。
- 对 UMD（`dist/gl-matrix.js:44,101,7787`），`common` 是 `Object.freeze` 后的对象（`ANGLE_ORDER` 为固定值属性）；实测 `gm.glMatrix.ANGLE_ORDER = "xyz"` 后仍读回 `"zyx"`，`fromEuler` 输出不变。
- 因此本构建下默认 order 实际被钉死为 `"zyx"`；唯一可靠做法是每次调用显式传 order。

---

## 7. 源码证据仍不足的部分

以下问题是“本仓库源码无法证明/未覆盖”，在依赖本文结论前需知悉：

1. **前提中的“姿态编辑器 / 动画导入 / 通道采样”没有源码**。本仓是纯数学库（`src/` 仅 common/mat2/mat2d/mat3/mat4/quat/quat2/vec2/vec3/vec4），无任何导入器、通道、关键帧、采样器、glTF/FBX 代码。本文对“动画采样顺序”的所有结论是**由库原语（`fromEuler`/`slerp`/`fromQuat`/`getRotation`）推导**，不是导入器实现事实；真正的调用方代码不在库内。
2. **没有反解与规范化**：`toEuler`/`getEuler` 不存在；§3.4 等价分支公式、§4.2 奇偶规则均是本文数值验证结果，源码 `switch` 中**没有任何注释说明系数符号或奇异性质**。
3. **奇异/插值未被测试覆盖**：`spec` 只测 `(-30,30,30)`（`quat-spec.js:252-306`），无 ±90°、无近奇异、无跨 ±180°、无等价分支、无逐通道 vs 整键比较、无默认配置不可变的测试；容差 1e-5，可能掩盖近奇异 ≤1e-2° 的差异。
4. **文档互相矛盾**：`docs/module-quat.html:2045,2204`（本代 jsdoc）写 “using the provided intrinsic order / Intrinsic order for conversion”；但 `docs/v4/classes/Quat.html:1846,1870` 是另一代 TypeScript API（链接指向 `src/quat.ts`），写成 “Creates a quaternion from the given euler angle x, y, z.”，且 `order: string = ANGLE_ORDER`（弱类型）。本仓源码是 `.js`，v4 文档不能作为本构建的约定证据；“intrinsic”一词只出现在 JSDoc 与生成的 doc，代码不校验。
5. **`dist/index.d.ts` 缺失**：`package.json:23` 的 `"types": "./dist/index.d.ts"` 指向的文件在仓库里不存在（`dist/` 只有 `esm/`、`gl-matrix.js`、`gl-matrix-min.js`）。用 `tsc --emitDeclarationOnly` 推断出的签名是
   `fromEuler(out: quat, x: number, y: number, z: number, order?: "xyz"|"xzy"|"yxz"|"yzx"|"zxy"|"zyx"): quat`，但发布包的真实类型面无法从本仓验证。
6. **版本历史不可追溯**：仓库是浅/嫁接历史（仅 1 个 commit `accefb6`，`.git/shallow` 存在），无法确认 `order` 参数、`ANGLE_ORDER` 默认值、`fromEuler` 公式的引入时点与设计意图（例如默认为何是 `zyx`：因为旧版无 order 参数时等价于 `zyx`，见 `spec/.../quat-spec.js:253-261` 的 legacy 用例）。
7. **`ANGLE_ORDER` 的可变语义无契约**：源码 `export let` 暗示“可变”，但没有 setter、没有文档说明该如何改；UMD 下被 freeze 成常量。属于源码与类型/文档不一致的模糊地带，本文只能断言“本构建外部无法改”。
8. **float32 与 double 的选用契约**：`ARRAY_TYPE` 默认 Float32Array，但 `fromEuler` 中间计算在 double。近奇异处可分辨灵敏度（§4.3）与 `EPSILON`、float32 存储精度的配合关系没有被源码或测试定义，调用方需自行设定精度预算。

---

## 8. 复现方法

验证脚本放在工作区外（`/tmp/euler-analysis/*.mjs`），通过绝对路径 `import * as quat from "<repo>/src/quat.js"`，用 Node 的 ESM 直接跑 `src`（无需构建）。
需要精确判断时可先 `glMatrix.setMatrixArrayType(Array)` 切到双精度；库默认即 float32。姿态差一律用“相对旋转角” `2·atan2(|v_rel|, |w_rel|)` 度量（`rel = b ⊗ a⁻¹`），不要用点积 `acos` 的裸误差（在近奇异/浮点噪声下不可靠）。代表性检查：

- **公式等价**：对 6 种 order，比较 `quat.fromEuler` 与逐轴 `setAxisAngle`+`multiply` 及 `mat4.fromQuat` 与 `rotateX/Y/Z` 序列。
- **内旋/外旋**：`R = 右乘序列` 与 `R = 左乘序列` 分别与 `mat4.fromQuat(fromEuler(...))` 比较。
- **奇异组合**：在中间轴 = ±90° 构造“外角和不变”和“外角差不变”两组角，比较 `|dot|`。
- **近奇异灵敏度**：对中间角 m 扫描，用 `ε` 扰动 a+b 与 a−b 两个组合，算 `sep/(2ε)`；与 `sqrt(2+2 sin m)`、`sqrt(2−2 sin m)` 对照（m<0 不能用 |90−m| 形式）。
- **采样差异**：整键 slerp vs 角空间 lerp vs 逐通道 slerp 后按不同 order 合成，比较端点与中间姿态。
- **配置不可变**：ESM 命名空间赋值、UMD `require(...).glMatrix.ANGLE_ORDER = ...` 后读取默认输出。
- **单位/非单位**：`|fromEuler` 输出模长−1；3 倍缩放 `q` 喂 `mat4.fromQuat` 后的 `det` 与矩阵差；非单位输入喂 `slerp` 的模长。

---

## 9. 引用清单（file:line）

- `src/quat.js:7` 四元数 XYZW；`:50` setAxisAngle；`:110` multiply；`:296,313,321` slerp 与符号/近端点分支；`:408` fromMat3 归一化提示；`:416` fromMat3；`:450-458` fromEuler JSDoc（intrinsic/degrees）；`:460-464` 默认 order 与半角弧度；`:474,481,488,495,502,509` 六个 case；`:517` 未知 order 抛错；`:625` lerp=vec4.lerp
- `src/common.js:7` EPSILON；`:8-9` ARRAY_TYPE 默认 Float32；`:11` ANGLE_ORDER="zyx"；`:31` setMatrixArrayType（无 setAngleOrder）
- `src/mat3.js:542` fromQuat（列主序）
- `src/mat4.js:4` 列主序+后乘声明；`:457` multiply；`:694,738,782` rotateX/Y/Z（右乘）；`:1052` fromRotationTranslation；`:1099` fromQuat2；`:1152` getScaling；`:1179` getRotation；`:1238` decompose；`:1320` fromRotationTranslationScale；`:1449` fromQuat（不做归一化）
- `src/vec3.js:505` transformMat4（M·v）；`:544` transformQuat
- `src/vec4.js:424` lerp（分量线性）
- `spec/gl-matrix/quat-spec.js:252-306` fromEuler 测试（legacy 只对应 zyx，order 仅固定夹具）；`:259` legacy 期望值
- `spec/helpers/spec-helper.js:2` 测试容差 1e-5
- `dist/esm/quat.js:438-443`、`dist/esm/common.js:10`、`dist/gl-matrix.js:44,101,7787` 构建产物与 UMD freeze
- `package.json:23` `types` 指向缺失的 `dist/index.d.ts`
- `docs/module-quat.html:2045,2204`（intrinsic 表述）vs `docs/v4/classes/Quat.html:1846,1870`（另一代 TS API，弱类型 order）
