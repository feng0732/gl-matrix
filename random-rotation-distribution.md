# `quat.random` 随机旋转采样：分布、归一化与四元数符号约定分析

- 分析对象：gl-matrix `3.4.4`（`VERSION` / `package.json` 一致），分支 `task/453`
- 核心代码：`src/quat.js:342-363`（`quat.random`）、`src/common.js:10`（`RANDOM` 绑定）
- 结论先行：**库内的 `quat.random(out)` 不是"独立随机三个欧拉角"的实现，而是教科书式的、在 `S³` 上均匀采样单位四元数（Hopf 坐标 / Shoemake–LaValle 公式）的正确实现。在输入 `u1,u2,u3` 为独立均匀 `[0,1)` 随机数时，它在数学上恰好给出 `SO(3)` 上的 Haar 均匀旋转，不存在任何旋转区域被系统性过度采样。** 输出经代数构造天然单位化（函数本身不调用 `normalize`），采用 gl-matrix 一贯的 XYZW / Hamilton 约定，`q` 与 `-q` 等概率出现且均代表同一旋转。需要可重复或可控随机性时，现有接口**没有种子参数、没有 `setRandom`**，调用方应自备种子 PRNG 并复用同一公式，或在库求值前替换 `Math.random`；运行时改写已发布 ESM/UMD 的 `RANDOM` 绑定在本版本中不可行（详见第 6 节实测）。

---

## 1. 实际代码与调用面

仓库 `src/` 中与"随机"有关的旋转采样只有一处，即 `quat.random`：

```js
// src/quat.js:342-363
/**
 * Generates a random unit quaternion
 * @param {quat} out the receiving quaternion
 * @returns {quat} out
 */
export function random(out) {
  // Implementation of http://planning.cs.uiuc.edu/node198.html
  // TODO: Calling random 3 times is probably not the fastest solution
  let u1 = glMatrix.RANDOM();
  let u2 = glMatrix.RANDOM();
  let u3 = glMatrix.RANDOM();

  let sqrt1MinusU1 = Math.sqrt(1 - u1);
  let sqrtU1 = Math.sqrt(u1);

  out[0] = sqrt1MinusU1 * Math.sin(2.0 * Math.PI * u2); // x
  out[1] = sqrt1MinusU1 * Math.cos(2.0 * Math.PI * u2); // y
  out[2] = sqrtU1 * Math.sin(2.0 * Math.PI * u3);        // z
  out[3] = sqrtU1 * Math.cos(2.0 * Math.PI * u3);        // w
  return out;
}
```

随机源是 `src/common.js:10` 的模块级绑定：

```js
export let RANDOM = Math.random;
```

`vec2.random` / `vec3.random` / `vec4.random`（`src/vec2.js:369`、`src/vec3.js:477`、`src/vec4.js:437`）采样的是随机向量，不是旋转；动画系统要"从随机姿态抽取旋转"，落到的就是 `quat.random` 这个原语（仓库内没有另一个动画/姿态模块）。

仓库自带测试对它的约束很弱，只验证两件事（`spec/gl-matrix/quat-spec.js:712-721`）：

```js
describe("random", function() {
    beforeEach(function() { result = quat.random(out); });
    it("should result in a normalized quaternion", function() {
        let copy = quat.clone(out);
        expect(quat.normalize(out, out)).toBeEqualish(copy);
    });
    it("should return out", function() { expect(result).toBe(out); });
});
```

匹配器容差 `EPSILON = 0.00001`（`spec/helpers/spec-helper.js:3`），即只要求"再归一化一次后每个分量变化小于 `1e-5`"。本环境完整测试套件 `npm test` 结果为 **1298 passing, 1 pending**。

---

## 2. 公式在做什么：三个均匀数 → 一个 `S³` 点

记输出四元数 `q = (x, y, z, w)`（XYZW 布局，`src/quat.js:7` 明确声明）。令

- `u1, u2, u3 ~ U[0,1)`，三者独立，每次调用各消耗一次 `RANDOM()`，顺序固定为 `u1 → u2 → u3`；
- `a = √(1−u1)`，`b = √u1`，则 `a² + b² = 1`；
- `θ₂ = 2πu2`，`θ₃ = 2πu3`。

则代码写成

```
(x, y) = a · (sin θ₂, cos θ₂)      # 半径 a 的平面圆（xy 平面）
(z, w) = b · (sin θ₃, cos θ₃)      # 半径 b 的平面圆（zw 平面）
```

这正是代码注释引用的 LaValle《Planning Algorithms》§5.2.4 / 网页 `planning.cs.uiuc.edu/node198.html` 的式 (5.15)（该旧 URL 现已 404，镜像 `https://lavalle.pl/planning/node198.html` 仍可访问，文字明确说明该方法取自 Shoemake 的工作、基于 `S³` 的 Hopf 纤维化、并提到 `q` 与 `-q` 的对径识别）。其经典出处是 K. Shoemake, *Uniform Random Rotations*, Graphics Gems III (1992), pp. 124–132。

与常见引用式（例如 `(√(1−u1)cos(2πu2), √(1−u1)sin(2πu2), √u1 sin(2πu3), √u1 cos(2πu3))`）相比，代码在第一对分量里把 `sin/cos` 互换了——这只是把该平面上的角度原点旋转 `π/2`（固定的圆周相位平移），不改变圆被均匀覆盖的事实；本次蒙特卡洛检验也证实了这一点（见第 4 节）。

---

## 3. 为什么输出代表一个合法旋转

合法性有三层保证：**模长为 1 → 单位四元数；单位四元数的共轭作用是 `SO(3)` 中的旋转；库内矩阵转换与乘法的符号约定和该构造完全一致。** 以下结论除代数论证外，均有本仓库构建产物 `dist/esm` 上的数值实验支撑（Node `v24.14.1`，样本量 10 万–40 万）。

### 3.1 归一化是参数化内置的，函数并不显式归一化

`quat.random` 没有调用 `quat.normalize`。但模长平方在实数运算下恒等：

```
‖q‖² = x²+y²+z²+w²
     = (1−u1)(sin²θ₂+cos²θ₂) + u1(sin²θ₃+cos²θ₃)
     = (1−u1) + u1 = 1.
```

所以"单位四元数"不是事后归一化出来的，而是采样映射本身的代数性质；`calculateW`/`normalize` 那类补救在这里不需要。

浮点层面的实测误差（`N=300,000`，默认 `Math.random`）：

| 输出存储 | `max |‖q‖−1|` | 说明 |
|---|---|---|
| 默认 `quat.create()` → `Float32Array(4)`（`src/common.js:8-9`） | `≈ 4.7×10⁻⁸`（多次运行 `4.7e-8 ~ 5.0e-8`） | 分量被舍入到 float32，量级与 float32 机器 ε `≈1.2×10⁻⁷` 一致 |
| 手工传入普通 `Array(4)`（float64 存储，`N=100,000`） | `3.3×10⁻¹⁶` | 仅剩 double 舍入 |

仓库测试的 `1e-5` 容差比实际误差宽约 200 倍，所以该测试稳定通过。需要注意 `mat4.fromQuat`（`src/mat4.js:1449`）同样**不做归一化**：若调用方把结果放进 `Float32Array` 并在意极端精度，可在使用前廉价地 `quat.normalize(q, q)` 一次；对动画用途（误差 `1e-7`）通常无必要。

另外，该公式对 RNG 取值域有隐含要求：自定义随机源必须返回 **`[0,1)` 内的有限数**。`u1` 恰好取到 `0` 或 `1` 是退化但安全的（分别退化为 `xy` 圆或 `zw` 圆上的点，仍为单位四元数，第三个/第二个角度被浪费）；但若注入的 RNG 返回负数或大于 1 的值，`Math.sqrt` 会产生 `NaN`，输出不再合法。

### 3.2 单位四元数 → 旋转，且与 gl-matrix 的约定一致

gl-matrix 采用标准 Hamilton 四元数约定，`quat.multiply`（`src/quat.js:110-125`）的展开式就是 `q₁q₂` 的标准公式（`w = aw·bw − ax·bx − ay·by − az·bz` 等）。单位四元数 `q=(x,y,z,w)` 通过三明治乘积

```
v′ = q ⊗ (0, vx, vy, vz) ⊗ q*      （q* = (−x,−y,−z,w)，单位时即逆）
```

把三维向量 `v` 旋转，这是一个保持长度、保持手性的线性变换，即 `SO(3)` 元素。

库内 `mat4.fromQuat`（`src/mat4.js:1449-1483`，列主序存储）写出的矩阵正是该共轭变换的 Rodrigues 形式：

```
R = ⎡ 1−2(y²+z²)   2(xy−wz)     2(xz+wy)  ⎤
    ⎢ 2(xy+wz)     1−2(x²+z²)   2(yz−wx)  ⎥
    ⎣ 2(xz−wy)     2(yz+wx)     1−2(x²+y²)⎦
```

数值端到端验证（`N=100,000` 个 `quat.random` 样本 → `mat4.fromQuat`，矩阵也是 `Float32Array`）：

- 三个列向量长度在 `[0.99999981, 1.00000018]`，列间点积/正交误差最大 `1.9×10⁻⁷`；
- `mat4.determinant` 落在 `[0.99999962, 1.00000039]`，`|det−1| > 1e-4` 的样本数为 **0**（即全部是行列式 +1 的正常旋转，而非反射）；
- `q → mat3.fromMat4 → quat.fromMat3` 往返后，`min |dot(q, q₂)| = 0.9999997955`，且 `q₂` 与 `+q` 或 `−q` 的最大分量差 `1.2×10⁻⁷`（符号由 `fromMat3` 的分支选择决定）；
- 直接对比 `mat4.fromQuat` 的矩阵作用与显式 Hamilton 三明治乘积（`quat.multiply` 两次）作用于 `(1,2,3)`，最大分量差 `7.2×10⁻⁸`（float32 矩阵存储所致）；
- 符号方向符合右手定则：`q = (0,0,sin45°,cos45°)`（绕 `+Z` 转 `+90°`）经 `mat4.fromQuat` 后 `R·e_x = (0,1,0)`、`R·e_y = (−1,0,0)`，与 `quat.setAxisAngle(out, [0,0,1], π/2)`（`src/quat.js:50-58`）的约定一致。

因此 `quat.random` 的输出喂给 `mat4.fromQuat` / `mat3.fromQuat` / `vec3.transformMat4` / `quat.slerp` 等任何库内旋转消费方，得到的都是约定自洽的合法旋转。

### 3.3 四元数符号约定：不强制 `w ≥ 0`，但 `q` 与 `−q` 等价

`S³ → SO(3)` 是二对一覆盖：`q` 与 `−q` 的共轭作用完全相同（三明治乘积中两个 `q` 因子同时变号，结果不变）。本采样器**不做**"把 `w` 翻成非负"之类的半球规范化：

```
w = √u1 · cos(2πu3)，cos 项符号由均匀的 u3 决定
```

实测 `N=300,000` 中 `w ≥ 0` 为 149,925、`w < 0` 为 150,075（`49.98%` vs `50.02%`），`q` 与 `−q` 等概率出现。由于整个 `S³` 被均匀覆盖，对径点成对出现，这恰好对应 `SO(3)` 的 Haar 均匀分布，不需要任何符号修正。LaValle 参考文字也指出：若想让每个旋转有唯一代表，可以把下半球的四元数取反，且该操作保测、不破坏均匀性——gl-matrix 选择不做这一步。

消费方需要理解这一约定的地方：

- `quat.equals(a,b)`（`src/quat.js:684-686`）用 `|dot(a,b)|` 判定"同一朝向"，天然把 `q/−q` 视为相等；
- `quat.slerp`（`src/quat.js:311-319`）在 `dot < 0` 时把 `b` 整体取反再插值，保证走短弧；
- 但 `quat.lerp`（直接复用 `vec4.lerp`，`src/quat.js:625`）是裸线性插值，**不做**符号校正；若调用方在两个随机姿态间手动 `lerp` 而未先对齐符号，可能得到偏离单位长度的中间结果（应使用 `slerp`）；
- 若业务代码要对四元数做哈希、去重、序列化作为"唯一姿态 ID"，或自行按 `w` 符号分桶，需要先做一次规范符号化（例如 `if (q[3] < 0) quat.scale(q, q, -1)`，或按首个非零分量定号）。走库的矩阵/插值 API 则无需关心。

---

## 4. 分布评估：`quat.random` 是 Haar 均匀的；过度采样的是"独立欧拉角"反例

### 4.1 解析证明：采样映射的 Jacobian 为常数

用 Hopf 坐标重写该映射。令

```
a = √(1−u1) = cos φ,   b = √u1 = sin φ,   φ ∈ [0, π/2]
θ₂ = 2πu2,             θ₃ = 2πu3
```

则 `q = (cosφ·sinθ₂, cosφ·cosθ₂, sinφ·sinθ₃, sinφ·cosθ₃)`（与第 2 节的分量排列等价）。`S³` 嵌入 `ℝ⁴` 的诱导度量为

```
ds² = dφ² + cos²φ · dθ₂² + sin²φ · dθ₃²
```

三个坐标方向两两正交，体积元

```
dS³ = cosφ · sinφ · dφ · dθ₂ · dθ₃
```

由 `u1 = sin²φ` 得 `du1 = 2 sinφ cosφ dφ`，又有 `dθ₂ = 2π du2`、`dθ₃ = 2π du3`，故

```
dS³ = ½ · du1 · (2π du2) · (2π du3) = 2π² · du1 du2 du3.
```

Jacobian 是常数 `2π²`，而单位 `S³` 的总面积正是 `2π²`。因此**单位立方体 `[0,1)³` 上的均匀测度被该映射等面积地搬到整个 `S³`**（`u1=0/1` 对应的退化圆周与坐标接缝是零测集）。`q` 在 `S³` 上均匀；再经二对一的群同态覆盖落到 `SO(3)`，所得概率测度在左/右复合任意固定旋转下不变——紧群上唯一的这种测度就是 **Haar 测度**。结论：

> 在 `RANDOM` 为理想 iid `U[0,1)` 的前提下，`quat.random` 对 `SO(3)` 的每个旋转区域给出相等的采样密度，**不存在"哪些区域被过度采样"的结构性偏差**。

### 4.2 蒙特卡洛复验（对照解析分布做卡方检验）

对 `dist/esm/quat.js` 的实际产物采样（默认 `Math.random`、默认 `Float32Array` 输出），与各坐标的理论边缘分布比较：

| 检验 | 理论分布 | 样本量 | 卡方统计量 | 自由度 | 结论 |
|---|---|---|---|---|---|
| `w = q[3]` 边缘 | `f(w)=2/π·√(1−w²)`，`w∈[−1,1]`，20 箱 | 300k | `χ²=17.6` | 19 | 拟合（`p≈0.55`） |
| 规范旋转角 `θ=2acos(|w|)` | `f(θ)=(1−cosθ)/π`，18 个 10° 箱 | 300k | `χ²=20.7` | 17 | 拟合（`p≈0.24`） |
| `R·e_z` 的 z 坐标（纬度） | `U[−1,1]`，20 箱 | 300k | `χ²=15.8` | 19 | 拟合（`p≈0.67`）；最大箱偏差 257 / 期望 15,000 |
| `R·e_z` 经度 `atan2(y,x)` | `U[0,2π)`，24 箱 | 300k | `χ²=16.1` | 23 | 拟合（`p≈0.85`） |
| 规范旋转轴 z 分量 | `U[−1,1]`，18 箱 | 300k | `χ²=11.2` | 17 | 拟合（`p≈0.85`） |
| 同一 Tait–Bryan 俯仰角 `β=asin(−R20)` | `f(β)=½cosβ`，36 个 5° 箱 | 400k | `χ²=38.2` | 35 | 拟合（`p≈0.33`） |

旋转角直方图（10° 箱，计数）与 Haar 密度的形状一致：`0–10°` 仅 82 个，而 `170–180°` 有 33,050 个。这不是偏差，而是坐标非线性：Haar 均匀是对**旋转群体积元**均匀，不是对"角度数值"均匀。由 CDF `F(θ)=(θ−sinθ)/π` 可得

- 角度中位数满足 `θ−sinθ = π/2`，即 **`θ ≈ 2.31 rad ≈ 132°`**；
- `P(θ > 90°) = 1 − (π/2−1)/π ≈ 81.8%`（实测 `0–90°` 各箱合计 54,797/300,000 = 18.3%，吻合）。

也就是说，每次 `quat.random` 抽到的**绝对朝向大多是大角度旋转**——这正适合"从随机姿态中抽取自然朝向变化"的场景；但若动画想要"围绕某个基础姿态的小幅扰动"，直接用 Haar 全空间采样会让大多数变化过大，应改用第 6.3 节的受限轴角采样。

### 4.3 对照：独立随机三个欧拉角确实会过度采样（任务背景中的偏差）

作为对照，用库自己的 `quat.fromEuler(q, x, y, z)`（角度为**度**，默认 `order="zyx"`），令 `x,y,z` 各自独立均匀 `[0,360)`，生成 `N=400,000` 个姿态。

**乘积顺序核对。** 把 `fromEuler` 的 `zyx` 分支（`src/quat.js:509-514`）与三个单轴四元数 `q_x,q_y,q_z` 展开比对，该分支数值上等于

```
q = q_z(γ) · q_y(β) · q_x(α)
```

其中 `α=x 角（绕 X）、β=y 角（绕 Y）、γ=z 角（绕 Z）`（弧度）；作用到向量时最右侧的 `q_x` 先生效。

**偏差的解析来源。** 对这组 Tait–Bryan（zyx）坐标，`SO(3)` 的 Haar 体积元在欧拉坐标下为

```
dμ_Haar = |cos β| · dα · dβ · dγ
```

（中间轴 Y 的俯仰角 `β` 出现在 Jacobian 中；`β=±π/2` 即万向锁/ Gimbal lock，此时 X 与 Z 轴重合、坐标映射退化。）朴素做法在参数立方体上取均匀测度 `dα dβ dγ`，于是其推前分布相对于 Haar 的密度为

```
dν/dμ_Haar ∝ 1/|cos β|,
```

即在旋转空间中**越靠近 `β=±90°` 的万向锁邻域，单位 Haar 体积内被塞入的样本越多**，局部密度比在 `β→±90°` 时发散（该奇点对输入测度可积，但有限箱内的过采样非常显著）。

**同一坐标系下的实测对比。** 对任意生成的旋转矩阵取 `R20`（列主序 `mat4.fromQuat` 的 `out[2] = 2(qz·qx − qw·qy)`），可反解俯仰坐标 `β = asin(clamp(−R20,−1,1)) ∈ [−90°,90°]`；对欧拉采样，解析上 `R20 = −sin β`，与 `α,γ` 无关。Haar 下 `β` 的边缘密度是 `½cosβ`。两种采样器在完全相同的坐标里的表现（`N=400,000`，5° 箱）：

| `β` 箱 | Haar 期望 | `quat.random` 实测 | 朴素欧拉实测 | 朴素/Haar 倍率 |
|---|---|---|---|---|
| `−90°..−85°` | 0.19% | 0.18% | 2.73% | **14.4×** |
| `−85°..−80°` | 0.57% | 0.57% | 2.78% | 4.9× |
| `−80°..−75°` | 0.94% | 0.93% | 2.78% | 2.9× |
| `0°..5°` | 4.36% | 4.40% | 2.74% | 0.63× |
| `80°..85°` | 0.57% | 0.56% | 2.79% | 4.9× |
| `85°..90°` | 0.19% | 0.19% | 2.81% | **14.7×** |

汇总区域：

| 区域 | Haar | `quat.random`（倍率） | 朴素欧拉（倍率） |
|---|---|---|---|
| `β ∈ [80°,90°]`（正万向锁边缘） | 0.76% | 0.75%（0.99×） | 5.59%（**7.36×**） |
| `β ∈ [−90°,−80°]`（负万向锁边缘） | 0.76% | 0.76%（0.99×） | 5.51%（**7.26×**） |
| `|β| ≤ 10°`（正中区域） | 17.36% | 17.43%（1.00×） | 11.08%（**0.64×**） |

整体卡方：`quat.random` 对 `cosβ` 为 `χ²=38.2/df35, p≈0.33`；朴素欧拉为 `χ²≈4.25×10⁵/df35`，彻底不拟合。

**"球面上的姿态分布"的直观证据。** 让两种采样的旋转作用于固定参考方向 `e_z=(0,0,1)`，统计像点在单位球上的纬度：

- `quat.random`：纬度 20 箱均匀（`χ²=15.8/df19, p≈0.67`），经度也均匀；
- 朴素欧拉：`R·e_z` 的 z 分量恰为 `cos α · cos β`（推导见上），两个余弦各服从 arcsine 分布，其乘积在 `0` 附近堆积。实测 `z∈[−0.1,0)` 与 `[0,0.1)` 两箱各约 **28,600 / 28,753** 个（期望 15,000，约 **1.9 倍**），而两极箱 `z∈[−1,−0.9]`、`z∈[0.9,1]` 仅约 **9,880 / 9,904** 个（约 **0.66 倍**）；纬度检验 `χ²≈39,700/df19`。对 `e_x` 的同类探针（其某坐标为 `cosγ·cosβ`）得到几乎相同的堆积形态（`χ²≈39,998`）。

一个容易误判的细节：直接把**生成时的中间角 `y`** 折叠到 `[−90°,90°]` 后画直方图，朴素欧拉看起来是"均匀"的（5° 箱稳定在 2.74–2.81%，即 `1/36`）。这是因为 `β=asin(−sin y)` 对 `y∈[0,2π)` 是保测折叠（每个 `β` 有两个原像、`|dβ/dy|=1`）。偏差不在参数坐标的边缘直方图里，而在**参数测度与 Haar 体积元之间的 Jacobian 失配**——只有放到旋转空间的不变坐标（或固定方向的球面分布）里才显现为边缘/极点过采样。这也正是任务描述所指的偏差，而 `quat.random` 的 Hopf 替换 `u1=sin²φ` 恰好把这个 Jacobian 补偿掉了（第 4.1 节）。

### 4.4 那么 `quat.random` 有没有"被过度采样的区域"？

理想算法下答案是**没有**。实际工程中可能引入非均匀性的途径只有以下几类，报告一并列出：

1. **随机源不达标**：公式只保证"输入立方体均匀 → 输出均匀"。若替换的 `RANDOM` 是质量差的 LCG（低位相关性强）、状态空间过小的 PRNG、或非 iid（例如与调用顺序相关），非线性映射会把输入的结构带进姿态分布；若返回域超出 `[0,1)` 还会产生 `NaN`。使用成熟种子 PRNG（mulberry32 / PCG / xoshiro）并取其 `[0,1)` 输出即可。
2. **Float32 量化**：默认 `ARRAY_TYPE=Float32Array` 把每个分量量化到约 `1e-7` 网格，输出是 `S³` 上的离散格点而非连续分布；对动画无可感知影响，且不系统性偏向某个旋转区域（实测各项均匀性检验仍通过）。
3. **调用方的二次筛选/变换**：例如只保留 `w>0` 的样本（注意：单纯按 `w` 符号取反是保测的，不破坏均匀；但"丢弃一半再补采"若实现不当会改变流结构）、对结果再做拒绝采样、或只用其中某个分量构造角度，都可能在应用层制造偏差——库函数本身不做这些事。
4. **坐标表象的浓度**（第 4.2 节的角度分布、轴角表示）是 Haar 测度在非线性坐标下的正常形状，不是过采样；做"小扰动动画"时应主动选择与目标分布匹配的采样参数。

---

## 5. 归一化相关结论汇总

- `quat.random` **输出即单位四元数**（代数恒等，实测模长误差 float64 `~3e-16`、Float32 `~5e-8`），函数内**没有** `normalize` 调用；仓库测试以 `1e-5` 容差验证"归一化前后一致"。
- 无需在每次调用后强制归一化；若要把结果送入对模长敏感的自定义代码、或长期在 `Float32Array` 上累积运算，可显式 `quat.normalize(out, out)`（`src/quat.js:664`，即 `vec4.normalize`），成本极低且不改变方向。
- 下游 `mat4.fromQuat` / `mat3.fromQuat` 假定输入单位长度且不做归一化；本函数的误差量级远低于图形管线容差。
- 对比之下，库中 `quat.fromMat3`（`src/quat.js:406-447`）的文档明确警告"结果未归一化，必要时自行归一化"——`quat.random` 不存在这个问题。

---

## 6. 调用方需要可重复 / 可控随机性时，应如何理解现有接口

### 6.1 接口契约（基于实际代码，而非文档想象）

- 签名只有 `quat.random(out)`：`out` 是接收数组（`quat`，通常 `Float32Array(4)` 或普通四元素数组），函数把 `x,y,z,w` 写入并**返回同一个 `out`**；没有 `seed`、`rng`、`options` 参数，JSDoc 也只有 `@param {quat} out`。
- 每次调用**固定消耗 3 次** `glMatrix.RANDOM()`，顺序为 `u1,u2,u3`；`RANDOM` 是 `src/common.js:10` 的模块级绑定，默认值是全局 `Math.random` 函数引用。`quat` 与 `vec2/vec3/vec4` 的随机函数共用这一个绑定。
- 库中**不存在** `setRandom` 之类的注入 API；配置类导出只有 `setMatrixArrayType`（`src/common.js:31-33`）。TypeScript 声明（`src/types.d.ts`）也不为 `RANDOM` 提供任何配置入口。
- 默认 `Math.random` 不提供种子，因此**直接调用 `quat.random` 天然不可复现**；三次抽签来自全局随机流，任何其他共享 `Math.random` 的代码都会推进同一序列。

### 6.2 已发布产物中"改写 RNG 绑定"的可行性（均经实测）

本仓库 `package.json` 为 `"type": "module"`，`main/module` 指向 `dist/esm/index.js`，同时提供 UMD 单文件 `dist/gl-matrix.js`。对三种加载方式分别做了注入实验（Node `v24.14.1`）：

1. **ESM（`dist/esm`，现代打包器/Node 的默认路径）**：`dist/esm/common.js:9` 是 `export var RANDOM = Math.random;`，`dist/esm/quat.js:334-336` 通过 `import * as glMatrix` 以命名空间方式调用。导入后执行
   ```js
   import { glMatrix } from "gl-matrix";
   glMatrix.RANDOM = seededRng;   // 或 import * as common from "gl-matrix/common"; common.RANDOM = ...
   ```
   在严格 ESM 中直接抛错：
   `TypeError: Cannot assign to read only property 'RANDOM' of object '[object Module]'`（命名空间对象的该属性 `configurable:false`）。**运行时替换不可行。**

2. **UMD（`dist/gl-matrix.js`，`<script>` 或 CJS 拷贝加载）**：打包后 `RANDOM` 是工厂闭包内的 `var RANDOM = Math.random;`（`dist/gl-matrix.js:43`），`quat.random` 内部直接调用这个闭包变量（`dist/gl-matrix.js:5787-5789`）；导出的配置对象是
   ```js
   var common = /*#__PURE__*/ Object.freeze({ ..., RANDOM: RANDOM, ... }); // dist/gl-matrix.js:99-107
   exports.glMatrix = common;                                              // :7787
   ```
   实测 `Object.isFrozen(glMatrix.glMatrix) === true`，对 `glMatrix.glMatrix.RANDOM` 赋值在严格模式抛错、在 sloppy CJS 中被静默忽略且引用不变；**即便能改导出对象上的属性，内部 `quat.random` 调用的也是闭包绑定，不会受影响。**

3. **仓库源码 + `mocha --require @babel/register`（即 `npm test` 的路径）**：在当前 Node 24 下，`src/*.js`（`"type":"module"`）实际以原生 ESM 执行；用一个临时 mocha 探针在测试内 `import * as common from "../src/common.js"` 后赋值 `common.RANDOM = ...`，同样得到 `TypeError: ... '[object Module]'`。也就是说，连仓库自己的测试管线在本环境下也没有运行时改写 `RANDOM` 的可用钩子（现有 random 测试也并未尝试注入）。

4. **绑定在模块/脚本求值时一次性捕获 `Math.random` 函数引用**。两个方向的实测：
   - 库加载**之后**再 `Math.random = constantRng`，然后调用 `quat.random`：ESM 与 UMD 输出都**不**等于"三次都取常数"的公式结果（探针返回 `false`）——事后打补丁无效；
   - 在**导入/require 库之前**先 `Math.random = mulberry32(seed)`（独立进程）：同一 seed 的两次运行产出**逐位相同**的三组四元数，不同 seed 产出不同序列（ESM 与 UMD 均验证）。

### 6.3 给动画系统的三种可控方案（按推荐度排序）

**方案 A（最推荐，隔离且可复现）：每个动画子系统持有自己的种子 PRNG，复用同一公式。** 公式只有 10 行，直接把抽签源换成你自己的 RNG，不触碰全局、不依赖库内部绑定：

```js
// 与 src/quat.js:348-363 完全相同的映射，只是 RNG 由调用方注入
function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296; // [0,1)
  };
}

function seededRandomQuat(rng, out) {
  const u1 = rng(), u2 = rng(), u3 = rng();
  const s1 = Math.sqrt(1 - u1), s2 = Math.sqrt(u1);
  out[0] = s1 * Math.sin(2 * Math.PI * u2);
  out[1] = s1 * Math.cos(2 * Math.PI * u2);
  out[2] = s2 * Math.sin(2 * Math.PI * u3);
  out[3] = s2 * Math.cos(2 * Math.PI * u3);
  return out;
}

const poseRng = mulberry32(20261206);      // 每个角色/每个状态机一个实例
const q = quat.create();
seededRandomQuat(poseRng, q);               // 同 seed 同调用顺序 => 逐位可复现
// 如担心 Float32 量化，可加 quat.normalize(q, q);
```

该模式已实测：同种子两次生成的 5 个四元数序列 `JSON` 完全一致（示例首项 `(0.059150, 0.515297, -0.816444, -0.253750)`，模长 `1.000000000000`）。需要"随机但受控"时，还可以把 `u1/u2/u3` 换成任意确定性来源（例如哈希状态），只要保持三者独立均匀即可维持 Haar 分布。

**方案 B（改动最小，进程级可复现）：在加载 gl-matrix 之前安装种子 `Math.random`。** 例如入口最前面 `import './seed-random.js'`（该模块先替换 `Math.random`），或在 ESM 中 `const { quat } = await import('gl-matrix')` 动态导入；UMD 页面则把种子脚本放在 gl-matrix `<script>` 之前。代价是影响进程内所有使用 `Math.random` 的代码，且必须保证补丁早于库求值（第 6.2 节第 4 点）。适合测试/回放环境，不适合作为多角色独立随机源。

**方案 C（要的是"可控朝向"而非均匀随机旋转）：直接使用确定性构造器，绕开 `RANDOM`。**

- 均匀随机轴 + 指定角度分布：用 `vec3.random(axis, 1)`（`src/vec3.js:483`，本身是 `S²` 均匀采样；若要种子化同样改为注入抽签）取轴，再 `quat.setAxisAngle(out, axis, angle)`；把 `angle` 取自你想要的分布（例如动画扰动取 `angle = θmax·U` 的小角度，或对角度做加权），比直接用 Haar 全姿态更符合"自然的小幅朝向变化"；
- 固定关键姿态 + 过渡：用 `quat.fromEuler`（注意避开第 4.3 节的欧拉偏差，例如限制中间角范围或改用轴角）、`quat.rotationTo`（`src/quat.js:699-727`）构造目标姿态，用 `quat.slerp` / `quat.sqlerp`（`src/quat.js:296、740`）做平滑；
- 时间序列上的连续朝向变化：每帧生成小增量轴角 `δq`，用 `quat.multiply(q, q, δq)` 积分并周期性 `quat.normalize`，可保证轨迹平滑且随机种子可回放。

### 6.4 对动画系统的落地建议

1. 把"随机姿态生成"封装成一个带种子的 `PoseSampler`，内部使用方案 A 的公式；这样 `quat.random` 仍可作为无种子场景的默认实现，但回放/测试走注入路径。
2. 若需求是"从随机姿态抽取旋转"作为初始朝向/散射姿态：直接用 `quat.random` 或方案 A 即可获得无偏 Haar 分布；注意其典型旋转角约 132°、82% 大于 90°，若美术期望的是"略有变化"，应改用方案 C 的受限角度。
3. 多角色不要共享一个种子 PRNG 后又在各处穿插其他随机调用——抽签顺序会耦合；每角色独立 PRNG 实例最稳妥。
4. 消费四元数做比较/哈希前确认是否需要规范符号（第 3.3 节）；插值一律用 `slerp` 而非裸 `lerp`。

---

## 7. 验证方法与复现说明

本分析的定量结论来自对仓库**已构建产物** `dist/esm/`（与 `src/` 同源、`npm test` 全绿）的独立蒙特卡洛脚本，要点：

- 直接 `import * as quat from "./dist/esm/quat.js"`，默认环境（Node `v24.14.1`，`Float32Array` 可用 → 默认 `ARRAY_TYPE=Float32Array`）；
- 分别统计模长误差、`w` 边缘、规范旋转角、`R·e_z` 经纬度、规范轴分量、统一俯仰坐标 `β` 的直方图，并用解析概率做卡方检验；
- 以相同样本量运行朴素三欧拉角方案（`quat.fromEuler` 默认 `zyx`，三个角度独立 `U[0,360)`）作对照；
- 端到端合法性检查：`mat4.fromQuat` 矩阵的列正交性/行列式、`mat3→quat.fromMat3` 往返、与 Hamilton 三明治乘积的数值一致性、`+90°@Z` 的方向；
- 接口实验：ESM 命名空间赋值、库加载前后替换 `Math.random`、UMD 副本以 CJS 加载检查冻结对象与闭包绑定、`mocha --require @babel/register` 探针；
- 基线：`npm test` → `1298 passing, 1 pending`。

报告中的所有倍率与卡方值均来自上述运行；随机实验使用系统 `Math.random`，具体计数会有统计涨落，但卡方结论（`quat.random` 各检验拟合、朴素欧拉被强烈拒绝）在 `N≥300,000` 下稳定。

---

## 8. 参考与代码索引

代码位置（本仓库）：

- 采样实现：`src/quat.js:348-363`（`quat.random`）；随机源绑定：`src/common.js:10`（`RANDOM = Math.random`）
- 四元数乘法/Hamilton 约定：`src/quat.js:110-125`；轴角构造：`src/quat.js:50-58`
- 四元数→矩阵（列主序）：`src/mat4.js:1449-1483`、`src/mat3.js` `fromQuat`
- 符号无关相等性：`src/quat.js:684-686`；`slerp` 符号对齐：`src/quat.js:311-319`
- 随机测试：`spec/gl-matrix/quat-spec.js:712-721`；匹配容差：`spec/helpers/spec-helper.js:3`
- 发布产物：`dist/esm/common.js:9`、`dist/esm/quat.js:331-344`；`dist/gl-matrix.js:43、99-108、5787-5789、7787-7796`

外部资料：

- K. Shoemake, *Uniform Random Rotations*, in D. Kirk (ed.), **Graphics Gems III**, Academic Press, 1992, pp. 124–132.
- S. M. LaValle, **Planning Algorithms**, Cambridge University Press, 2006, §5.2.4 "Random Sampling"（式 5.15；代码注释引用的 `http://planning.cs.uiuc.edu/node198.html` 旧页面现已 404，镜像：<https://lavalle.pl/planning/node198.html>）。
- 构造的现代推导与 Euler 偏差讨论：Robert Eisele, *Introduction to Uniform Random Rotations*, RAW Book（<https://raw.org/book/stochastics/uniform-random-rotations/>）。
