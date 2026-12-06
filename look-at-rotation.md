# Look-At 朝向旋转源码分析：由观察方向与上方向构造朝向

> **分析对象**：gl-matrix `3.4.4`（仓库当前提交 `accefb6 Update version to 3.4.4`，分支 `task/459`）
> **核心文件**：`src/mat4.js`、`src/quat.js`、`src/vec3.js`、`src/common.js`
> **验证方式**：使用 Node.js v24 以 ESM 直接导入 `src/*.js` 对全部边界情形做数值实验（默认 `ARRAY_TYPE = Float32Array`）；并运行仓库自带测试 `npm test`，结果 **1298 passing, 1 pending**（pending 为 `quat-spec.js:359` 一个历史遗留 `xit` 用例）。
> **本文回答三个问题**：① 两个方向如何构造朝向旋转、源码如何实现；② 右手/左手坐标使用时的差异；③ 不可定义输入的处理边界，以及调用方如何让矩阵与四元数共用同一手性约定。

---

## 1. 结论摘要（TL;DR）

1. **gl-matrix 里有三个"两个方向 → 朝向"的入口，约定并不同名同义，混用是矩阵/四元数不一致的根源**：
   - [`mat4.lookAt(out, eye, center, up)`](src/mat4.js#L1740) 产出的是**视图矩阵** `V`（世界坐标 → 相机坐标）。其 3×3 旋转块在列主序数组中按"**行 = 相机三轴**"写入：`z = normalize(eye − center)`（相机 +Z，朝后）、`x = normalize(up × z)`（右）、`y = z × x`（上）；平移为 `−(x·eye, y·eye, z·eye)`。这是标准 **右手 / OpenGL** 相机约定：相机局部 **−Z 为视线方向**。
   - [`mat4.targetTo(out, eye, target, up)`](src/mat4.js#L1829) 用**同一组基、相同的叉乘**，但把三轴按"**列 = 基轴**"写入并以 `eye` 为平移，产出的是**模型/世界变换矩阵** `M`（局部 → 世界），使物体局部 −Z 指向 target。数值上 `M` 的旋转块就是 `V` 旋转块的转置，且 **`V ≈ invert(M)`**（同一组参数实测最大元素差 `5.96e-8`，Float32 精度）。库文档自己也提示：要让"物体"看向目标应使用 `targetTo`（[`src/mat4.js:1731-1732`](src/mat4.js#L1731-L1732)）。
   - [`quat.setAxes(out, view, right, up)`](src/quat.js#L763) 把三个轴填入 `mat3` 的下标模式，与 `lookAt` 旋转块的扁平存储**完全同构**。实测 `quat.setAxes(...)` 经 `mat4.fromQuat` 重建的旋转块与 `mat4.lookAt` 旋转块最大差 `5.96e-8`，与 `targetTo` 旋转块差 `0.855`；该四元数约等于"由 `targetTo` 旋转块经 `quat.fromMat3` 得到的世界朝向四元数"的**共轭/逆**（点积 `0.99999996`）。即 **`setAxes` 给出的是 lookAt 视图约定的四元数，不是 targetTo 那种局部→世界朝向**（尽管 JSDoc 措辞像后者，文档未澄清这一点）。

2. **近共线输入下，当前实现没有"明确的退化结果"，存在静默翻转与奇异矩阵两类问题**：
   - `eye` 与 `center` 逐分量绝对差都 `< glMatrix.EPSILON`（`1e-6`，[`src/common.js:7`](src/common.js#L7)）时，`lookAt` 直接 `return identity(out)`（[`src/mat4.js:1752-1758`](src/mat4.js#L1752-L1758)）——**整体覆盖 `out`、丢弃 eye/up、不报错、不保留上一帧朝向**；且返回的是零平移单位阵，当 `eye` 远离原点时它并不是一个正确的视图矩阵。
   - 当 `up` 与视线**精确共线/反平行**（叉积为 0）时，`lookAt`/`targetTo` 把右轴、上轴**清零**（`if (!len) { x0=x1=x2=0 }`，[`src/mat4.js:1772-1798`](src/mat4.js#L1772-L1798)），得到 **3×3 旋转块全零、行列式为 0 的奇异矩阵**（实测 `det = 0`），平移仍写入；不抛异常、不告警。把它交给 [`mat4.invert`](src/mat4.js#L328) 时，`det === 0` 分支返回 `null`。
   - 当两向量**接近但不精确共线**时，叉积长度是一个很小的非零数，代码照常归一化，产出**合法旋转（det=+1）**，但绕视线的滚转角由叉积方向（进而由输入微小扰动与浮点舍入符号）决定。实测扫掠 `up = normalize(e, 0, 1)`、`z = (0,0,1)`：`e = +1e-10` 与 `e = −1e-10` 构造出的帧相差整整 **180° 滚转**（右轴 `(0,−1,0)` ↔ `(0,+1,0)`，上轴同步翻转），而 `e = 0` 时是零块奇异矩阵。真实 Float32 数据中近共线叉积还会发生灾难性相消，方向可能被舍入误差主导——这正是题述"**悄悄翻转整个场景**"的机制：矩阵始终合法、渲染不报错，但画面滚转突变。
   - 库内并非没有退化处理的正例：[`quat.rotationTo`](src/quat.js#L699-L727) 对平行（`dot > 0.999999` → 单位四元数）与反平行（`dot < −0.999999` → 选垂直备用轴、绕轴转 π，X 轴叉乘过短再换 Y 轴）都有显式阈值与确定性回退。但它只构造"两向量间最短旋转"，不含 `up` 约束，不能直接替代 look-at 帧构造。

3. **手性是整套约定而非某个参数**：gl-matrix 全链路（[`vec3.cross`](src/vec3.js#L369-L381) 的标准分量叉乘公式、lookAt 的 `−Z` 朝前、[`quat.fromMat3`](src/quat.js#L416) / [`mat4.fromQuat`](src/mat4.js#L1449) 的 Hamilton 右手四元数、[`vec3.transformQuat`](src/vec3.js#L544-L574) 的 `q v q*`）一致采用**右手约定**，库没有 handedness 开关。左手坐标（DirectX 传统 / Unity 类生态，相机常沿局部 **+Z** 看、投影常用 NDC Z∈[0,1]）的数据若原样混入，会与 gl-matrix 的视图/投影/四元数语义错配，表现为镜像、前后颠倒、旋转方向反转。**可靠做法是在边界用一次固定反射 `S = diag(1,1,−1)` 把全部向量/矩阵/四元数转换到右手约定，之后矩阵与四元数自然同手性**；或者在 LH 侧成套使用 LH 公式与投影，切勿把 `det = −1` 的反射帧直接喂给 `quat.fromMat3`/`setAxes`（实测反射帧会被静默转换成 `det = +1` 的四元数，重构矩阵与原矩阵最大差 `2.0`——四元数根本无法表示反射）。

4. **矩阵与四元数同约定的操作准则**：**同一组正交基只构造一次，矩阵和四元数都从同一个旋转矩阵派生**。推荐路径是 `mat4.targetTo` 得到模型矩阵 → `mat3.fromMat4` → `quat.fromMat3` → `quat.normalize`（`fromMat3` 文档明确不保证归一化）→ 需要矩阵时用 `mat4.fromRotationTranslation` 重建并做数值一致性校验。若手里只有 `mat4.lookAt` 的视图矩阵而需要"相机本体朝向"四元数，先对其 3×3 块转置（正交阵求逆即转置）再 `fromMat3`；若使用 `quat.setAxes`，要知道它与 `lookAt` 同属视图约定，当作世界朝向时取 `quat.invert`/`conjugate` 对齐。

---

## 2. 源码地图与调用关系

| 功能 | 位置 | 输出/约定 |
|---|---|---|
| 相机视图矩阵（eye + center + up） | [`mat4.lookAt`](src/mat4.js#L1740-L1818) | 列主序 mat4；**视图变换** world→camera；旋转块**行**为相机轴；RH，相机朝局部 −Z |
| 物体朝向矩阵（eye + target + up） | [`mat4.targetTo`](src/mat4.js#L1829-L1878) | 列主序 mat4；**模型变换** local→world；旋转块**列**为基轴；平移 = eye |
| 由三轴构造四元数 | [`quat.setAxes`](src/quat.js#L763-L781) | mat3 填法与 `lookAt` 旋转块同构 → **视图约定**四元数；要求轴单位且两两正交，无校验 |
| 旋转矩阵 → 四元数（Shoemake） | [`quat.fromMat3`](src/quat.js#L416-L447) | 假定输入为**正常（det=+1）列主序旋转矩阵**；结果不归一化 |
| 四元数 → 旋转矩阵 | [`mat4.fromQuat`](src/mat4.js#L1449-L1489) | 标准 RH Hamilton 旋转矩阵，与 `fromMat3` 互逆 |
| 四元数 + 平移 → 矩阵 | [`mat4.fromRotationTranslation`](src/mat4.js#L1052) | 旋转取 `fromQuat`，平移直接写入 |
| 向量叉乘 / 归一化 | [`vec3.cross`](src/vec3.js#L369-L381)、[`vec3.normalize`](src/vec3.js#L335-L348) | 标准 RH 分量公式；`normalize` 对零向量不报错（乘 0 得 0） |
| 四元数旋转向量 | [`vec3.transformQuat`](src/vec3.js#L544-L574) | 标准 `q ⊗ v ⊗ q*` 主动旋转 |
| 全局容差 | [`glMatrix.EPSILON = 1e-6`](src/common.js#L7) | 仅用于 lookAt 重合判断与少量近似比较 |
| RH OpenGL 投影 / Z=[0,1] 投影 | [`mat4.perspective`](src/mat4.js) / [`mat4.perspectiveZO`](src/mat4.js#L1707-L1728) | 注释明确 `perspectiveZO` 匹配 WebGPU/Vulkan/DirectX/Metal 裁剪体 |

调用关系（构造朝向这条链）：

```
eye, center, up
   │
   ├─ mat4.lookAt  ──► V (视图矩阵, 行=轴, t=−R·eye)
   │                     │
   │                     └─ mat3.fromMat4 → mat3.transpose/invert → quat.fromMat3 → quat.normalize
   │                        （若要相机"本体朝向"四元数：必须先转置）
   │
   └─ mat4.targetTo ──► M (模型矩阵, 列=轴, t=eye)
                         │
                         └─ mat3.fromMat4 → quat.fromMat3 → quat.normalize ──► q
                                                                              │
                                          mat4.fromRotationTranslation(q, eye) ◄┘ （同源重建）

方向向量路线：gaze = normalize(center−eye)；right = normalize(cross(gaze, up))；
            up' = cross(right, gaze)
   └─ quat.setAxes(q, gaze, right, up')  ──► q_view（≡ lookAt 旋转块对应的四元数）
```

仓库自带测试对这些约定有直接锁定：

- [`spec/gl-matrix/mat4-spec.js:798-868`](spec/gl-matrix/mat4-spec.js#L798-L868)：`lookAt` 把视线向量变换到局部 `[0,0,-1]`、up 到 `[0,1,0]`、right 到 `[1,0,0]`；基线 `eye=(0,0,1), center=(0,0,-1), up=(0,1,0)` 的输出扁平数组为 `[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,-1,1]`（[`mat4-spec.js:860-866`](spec/gl-matrix/mat4-spec.js#L860-L866)）。
- [`spec/gl-matrix/mat4-spec.js:870-968`](spec/gl-matrix/mat4-spec.js#L870-L968)：`targetTo` 同组参数输出 `[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,1,1]`（平移 = eye），并断言 `targetTo` 把视线变换到局部 **+Z**、up 到局部 **−Y**（[`mat4-spec.js:884-897`](spec/gl-matrix/mat4-spec.js#L884-L897)）——注意这正是"模型矩阵作用于向量"与"视图矩阵作用于向量"的方向差异。
- [`spec/gl-matrix/quat-spec.js:209-249`](spec/gl-matrix/quat-spec.js#L209-L249)：把 `lookAt` 矩阵经 `mat3.fromMat4 → mat3.invert → mat3.transpose` 后再 `quat.fromMat3`，并要求四元数变换与该 mat3 变换一致。
- [`spec/gl-matrix/quat-spec.js:308-363`](spec/gl-matrix/quat-spec.js#L308-L363)：`setAxes` 的两组用例（OpenGL 默认轴 → 单位四元数；"looking left" 给定 `view=[-1,0,0], right=[0,0,-1], up=[0,1,0]` 的变换断言）。
- [`spec/gl-matrix/quat-spec.js:365-428`](spec/gl-matrix/quat-spec.js#L365-L428)：`rotationTo` 对平行、三轴反平行的退化用例。

---

## 3. 由两个方向构造朝向旋转：数学与逐行分析

### 3.1 记号：观察方向与上方向如何张成正交基

设调用方给出视点 `eye`、注视点 `center`、上方向提示 `up`（不要求单位、不要求与视线垂直）。定义：

```
gaze = normalize(center − eye)      // 观察方向（相机"前向"），单位向量
z    = normalize(eye − center) = −gaze   // lookAt 的 z 轴：相机 +Z，指向观察者后方
u    = normalize(up)                // 上方向提示
x    = normalize(u × z)             // 相机右轴（gl-matrix 叉乘顺序：up × z）
y    = z × x                        // 由 z、x 闭合出的正交化上轴
```

利用叉乘反交换律，`x` 也可写成调用方更直观的形式：

```
x = normalize(up × (−gaze)) = normalize(gaze × up)
y = z × x = (−gaze) × x = x × gaze
```

在非退化情形下 `(x, y, z)` 构成**右手正交单位基**，满足 `x × y = z`、`y × z = x`、`z × x = y`，行列式 `+1`。这就是"由观察方向和上方向共同决定朝向"的全部几何：**观察方向确定一条轴（前后），上方向在垂直于视线的平面上的投影确定滚转（roll）**；当 `up` 在该平面上的投影为零时，滚转自由度丢失（见 §4）。

### 3.2 `mat4.lookAt` 逐段解读（视图矩阵）

源码 [`src/mat4.js:1740-1818`](src/mat4.js#L1740-L1818)：

**(a) 重合提前返回（[L1752-1758](src/mat4.js#L1752-L1758)）**

```js
if (
  Math.abs(eyex - centerx) < glMatrix.EPSILON &&
  Math.abs(eyey - centery) < glMatrix.EPSILON &&
  Math.abs(eyez - centerz) < glMatrix.EPSILON
) {
  return identity(out);
}
```

- 阈值是**逐分量绝对容差** `1e-6`，不是距离阈值；触发带约为欧氏距离 `< √3·1e-6 ≈ 1.73e-6`（且三分量都要满足）。
- `identity(out)` 写入全部 16 个元素，因此 `out` 中原有的内容（包括调用方复用的旧矩阵）会被**完全覆盖**。实测向 `out` 预填 9 后调用 `lookAt(eye==center)`，结果仍是标准单位阵。
- 返回的是**单位视图矩阵**（平移为 0），并非"位于 eye 处的相机"视图矩阵；因为此时代数上朝向已不可定义，库选择了一个无歧义但朴素的默认值。

**(b) 构造并归一化 z（[L1760-1767](src/mat4.js#L1760-L1767)）**

```js
z0 = eyex - centerx; z1 = eyey - centery; z2 = eyez - centerz;
len = 1 / Math.sqrt(z0*z0 + z1*z1 + z2*z2);
z0 *= len; z1 *= len; z2 *= len;
```

这里**没有** `len > 0` 保护（对比 `targetTo` 有），之所以通常安全，是因为 (a) 已拦截所有分量差都小于 `1e-6` 的情况——只要进入本段，至少一个分量 `|Δ| ≥ 1e-6`，模长不会为 0。但这也意味着：若输入含 `NaN`/`Infinity` 使 (a) 的比较为 `false`，本段会产生 `NaN`/`0·∞` 问题（见 §4.2 实测）。

**(c) 叉乘求右轴 + 精确零保护（[L1769-1782](src/mat4.js#L1769-L1782)）**

```js
x0 = upy * z2 - upz * z1;   // 即 vec3.cross 的 (up × z).x
x1 = upz * z0 - upx * z2;
x2 = upx * z1 - upy * z0;
len = Math.sqrt(x0*x0 + x1*x1 + x2*x2);
if (!len) { x0 = 0; x1 = 0; x2 = 0; }      // 仅当长度“精确为 0（或 NaN）”才走这里
else { len = 1 / len; x0 *= len; x1 *= len; x2 *= len; }
```

注意 `if (!len)` 的实际判定：`len === 0` 时成立；`len` 为 `NaN` 时 `!NaN === true` 也成立（所以 **NaN 叉积分量会被这段清零吞掉**，实测见 §4.2）；但对"极小非零叉积"（近共线）不做任何阈值处理，直接归一化。

**(d) 闭合上轴并再次归一化（[L1784-1798](src/mat4.js#L1784-L1798)）**

```js
y0 = z1 * x2 - z2 * x1;     // z × x
y1 = z2 * x0 - z0 * x2;
y2 = z0 * x1 - z1 * x0;
len = Math.sqrt(...);
if (!len) { y0 = y1 = y2 = 0; } else { /* normalize */ }
```

非退化时 `y` 已是单位正交向量，这次归一化主要是浮点保险；退化时 `x=0` 必然导致 `y=0`，于是两个分支都把轴清零。

**(e) 列主序写入——关键的布局语义（[L1800-1815](src/mat4.js#L1800-L1815)）**

```js
out[0] = x0; out[1] = y0; out[2] = z0; out[3] = 0;   // 第 0 列 = (x0, y0, z0)
out[4] = x1; out[5] = y1; out[6] = z1; out[7] = 0;   // 第 1 列 = (x1, y1, z1)
out[8] = x2; out[9] = y2; out[10] = z2; out[11] = 0; // 第 2 列 = (x2, y2, z2)
out[12] = -(x0*eyex + x1*eyey + x2*eyez);             // -x·eye
out[13] = -(y0*eyex + y1*eyey + y2*eyez);             // -y·eye
out[14] = -(z0*eyex + z1*eyey + z2*eyez);             // -z·eye
out[15] = 1;
```

gl-matrix 矩阵是**列主序**存储（[`src/mat4.js:4`](src/mat4.js#L4)："Format: column-major, when typed out it looks like row-major"）。把上面的扁平数组按数学矩阵行/列展开，线性部分是：

```
        ┌ x0  x1  x2 ┐
R_view =│ y0  y1  y2 │      ← 每一行正是一个相机基轴（x 轴=(x0,x1,x2)，余类推）
        └ z0  z1  z2 ┘
```

即 `V = [ R_view  t ; 0 0 0 1 ]`，其中 `t = −R_view·eye`。它对列向量的作用是 `v_cam = R_view·(v_world − eye)`：把世界坐标平移到相机视点后，用相机三轴的**分量（点积）**换到相机坐标系。测试锁定了这一语义：对 `eye=(0,0,0)`、视线 `view=(0,-1,0)`、`up=(0,0,-1)` 的用例，`vec3.transformMat4(view, V)` 得到 `[0,0,-1]`（[`mat4-spec.js:812-815`](spec/gl-matrix/mat4-spec.js#L812-L815)）——**观察方向被映射到相机局部 −Z**，这是右手 OpenGL 相机约定的标志性特征。

### 3.3 `mat4.targetTo`：同一基、列布局的模型矩阵

[`src/mat4.js:1829-1878`](src/mat4.js#L1829-L1878) 的前半段计算与 `lookAt` **逐式相同**（同样的 `z = eye − target`、同样的 `x = up × z`、同样的 `y = z × x`），但有两处差别：

1. 归一化用平方和 + `if (len > 0)` 保护（[L1841-1847](src/mat4.js#L1841-L1847)、[L1853-1859](src/mat4.js#L1853-L1859)）：零向量保持零，不会产生 `1/0` 或 NaN。
2. 写入布局改为**列 = 基轴**（[L1861-1876](src/mat4.js#L1861-L1876)）：

```js
out[0] = x0; out[1] = x1; out[2] = x2;     // 第 0 列 = x 轴（right）
out[4] = y0; out[5] = y1; out[6] = y2;     // 第 1 列 = y 轴（up'）
out[8] = z0; out[9] = z1; out[10] = z2;    // 第 2 列 = z 轴（= -gaze）
out[12] = eyex; out[13] = eyey; out[14] = eyez;   // 平移 = eye
```

展开为数学矩阵：

```
        ┌ x0  y0  z0 ┐
M_model =│ x1  y1  z1 │      ← 每一列正是一个世界空间基轴
        └ x2  y2  z2 ┘
```

这是 `M = [x y z eye; 0 0 0 1]` 的刚体变换，把局部坐标映射到世界：局部 `−Z = (0,0,−1)` 映射到 `eye − z = eye − normalize(eye−target)`，即沿视线指向 target。测试中 `targetTo` 把视线向量变换到局部 **+Z**、up 到局部 **−Y**（[`mat4-spec.js:884-897`](spec/gl-matrix/mat4-spec.js#L884-L897)），与视图矩阵恰好互为逆变换方向。

**二者的精确关系（本次实测）**：对任意非退化同一组参数，

```
R_model = R_viewᵀ          （正交矩阵的逆 = 转置）
M_model = V⁻¹
```

以 `eye=(2,3,4), target=(0,1,0), up=(0,1,0)` 实测：`mat4.lookAt` 与 `mat4.invert(mat4.targetTo(...))` 全部 16 个元素最大差 **`5.96e-8`**（Float32 存储精度量级；若调用 `glMatrix.setMatrixArrayType(Array)` 改用 Float64，差异降至 ~1e-16）。

> 实务含义：**"相机视图"和"物体朝向"是同一姿态的正反两面**。渲染相机用 `lookAt` 的 `V`；要驱动一个模型/节点（或产出动画用四元数）用 `targetTo` 的 `M`。对同一组 `eye/target/up`，不要把两个矩阵当成两个独立姿态分别构造后再混用。

### 3.4 四元数链路：`fromMat3`、`fromQuat`、`setAxes`、`rotationTo`

**`quat.fromMat3(out, m)`（[`src/quat.js:416-447`](src/quat.js#L416-L447)）** 是 Shoemake 1987 的矩阵→四元数算法，按迹 `m[0]+m[4]+m[8]` 分两支选数值最稳的分量。它读取的 `m` 是 gl-matrix 列主序、且必须是**正常旋转矩阵**（`det = +1`）：例如迹>0 分支 `out[0] = (m[5] − m[7]) * fRoot`，其中 `m[5] = M[2][1]`、`m[7] = M[1][2]`，二者之差正是 `4·qx·w`。文档明确警告"结果未归一化，必要时自行归一化"。

**`mat4.fromQuat(out, q)`（[`src/mat4.js:1449-1489`](src/mat4.js#L1449-L1489)）** 写出的是标准 Hamilton 右手旋转矩阵（`out[0]=1−yy−zz`、`out[1]=yx+wz` …），与 `vec3.transformQuat` 的 `q v q*`（[`src/vec3.js:544-574`](src/vec3.js#L544-L574)）是同一约定。实测 `fromMat3(targetTo 的旋转块) → normalize → fromQuat` 与原 `targetTo` 旋转块最大差 `5.96e-8`，闭环成立。

**`quat.setAxes(out, view, right, up)`（[`src/quat.js:763-781`](src/quat.js#L763-L781)）** 的填充代码是理解"矩阵与四元数是否同约定"的关键：

```js
matr[0] = right[0]; matr[3] = right[1]; matr[6] = right[2];
matr[1] = up[0];    matr[4] = up[1];    matr[7] = up[2];
matr[2] = -view[0]; matr[5] = -view[1]; matr[8] = -view[2];
return normalize(out, fromMat3(out, matr));
```

mat3 是列主序（扁平下标 `c*3+r`），所以这段填充在数学矩阵中形成的是：

```
matr (数学行矩阵) = ┌ right.x   right.y   right.z ┐
                    │ up.x      up.y      up.z    │
                    └ -view.x  -view.y  -view.z  ┘
```

即**行 = `(right, up, −view)`**——与 `lookAt` 旋转块的扁平布局逐格相同（`lookAt` 里 `z = −view`、行依次为 `x=right, y=up, z=−view`）。本次数值实验确认：

- 用 `gaze = normalize(target−eye)`、`right = normalize(cross(gaze, up))`、`up' = cross(right, gaze)` 调用 `setAxes`，其 `fromQuat` 旋转块与 `lookAt` 旋转块最大差 **`5.96e-8`**；
- 与 `targetTo` 旋转块最大差 **`0.855`**，但与 `targetTo` 旋转块的转置最大差 **`5.96e-8`**；
- `qSetAxes` 与 `quat.conjugate(qFromTargetTo)` 的点积为 **`0.99999996`**（单位四元数点积 ≈ 1 表示同一旋转；四元数 `q` 与 `−q` 等价）。

因此：**`setAxes` 是"lookAt 视图旋转"的四元数版本**。JSDoc 把参数称为"局部 right/up 方向"容易让人以为它产出局部→世界的本体朝向；仓库自己的 `setAxes` 用例（[`quat-spec.js:312-330`](spec/gl-matrix/quat-spec.js#L312-L330)）实际上也是按 `matr` 变换自洽来断言的。调用方若需要与 `targetTo` 同源的世界朝向四元数，应走 §6 的配方 A，或对 `setAxes` 的结果取逆。

**`quat.rotationTo(out, a, b)`（[`src/quat.js:699-727`](src/quat.js#L699-L727)）** 是库内处理方向退化的范例：

```js
let dot = vec3.dot(a, b);            // 假设 a、b 已单位化
if (dot < -0.999999) {               // 反平行：最短旋转轴不唯一
  vec3.cross(tmpvec3, xUnitVec3, a);
  if (vec3.len(tmpvec3) < 0.000001) vec3.cross(tmpvec3, yUnitVec3, a); // a≈±X 时换 Y
  vec3.normalize(tmpvec3, tmpvec3);
  setAxisAngle(out, tmpvec3, Math.PI);
} else if (dot > 0.999999) {         // 平行：单位四元数
  out[0]=out[1]=out[2]=0; out[3]=1;
} else {                             // 一般情形：q = (a×b, 1+a·b) 归一化
  vec3.cross(tmpvec3, a, b);
  out[0..2] = tmpvec3; out[3] = 1 + dot;
  return normalize(out, out);
}
```

它用**显式阈值带**把"平行/反平行"从病态公式中切出来，并给反平行指定了**确定性的备用轴**（优先世界 X，与 `a` 过平行则换世界 Y），保证任何输入都得到有限、单位、可复现的四元数。这正是 look-at 帧构造在共线时缺少的一层策略。

---

## 4. 退化与不可定义输入的处理边界

### 4.1 数学边界：哪些输入"不可定义"、哪些只是"欠定"

| 输入情形 | 代数现象 | 朝向定义状态 | 合理的退化语义 |
|---|---|---|---|
| `eye == center`（视线向量为零） | `gaze = 0`，无法归一化 | **前向完全不可定义** | 显式报错，或返回约定的默认姿态/上一有效姿态 |
| `up == 0` 或含非有限值 | 参考方向无效 | 上方向无定义 | 校验后抛错或替换为备用 up |
| `up ∥ gaze`（含同向、反向，`|dot|=1`） | `up × z = 0`，右轴叉积为零 | **滚转欠定**：绕视线的任意 roll 都是合法解，有无穷多正交基 | 选确定性备用参考轴（如世界 X/Y），或沿用上一帧 right 投影 |
| `up ≈ gaze`（夹角 θ 很小） | 叉积长度 `≈ sinθ`，归一化放大相对误差 | 数学可定义但**数值病态**，条件数 `~1/sinθ` | epsilon 带内走回退；动画中用连续性锚点 |
| `eye/center/up` 含 `NaN`/`Infinity` | 比较与归一化传播 | 结果未定义 | 入口 `Number.isFinite` 校验，快速失败 |
| `up` 非单位但非共线 | 叉积长度含 `|up|` 因子 | 可正常构造（归一化会消去模长） | 无需特殊处理（实测 `up=(0,2,0)` 结果正确） |
| 传入 `det = −1` 的反射帧/非正交轴给 `fromMat3`/`setAxes` | 不满足旋转矩阵前提 | 四元数无法表示反射，算法输出"最近似"的合法旋转 | 先校验正交性与 `det≈+1`，或先做手性转换 |

关键概念区分：**共线不是"无解"，而是"少一个约束"**。`lookAt` 的两个输入只确定了视线轴；当 `up` 退化为与视线平行时，`up` 对滚转不再提供任何信息。此时库的当前选择（清零轴 → 奇异矩阵）把"欠定"变成了"非法结果"，而近共线时又把"数值噪声决定的任意 roll"伪装成合法旋转——两者都没有给出**明确、可复现、连续**的退化结果。

### 4.2 源码现状的逐情形实测（默认 Float32Array，Node v24）

实验统一取 `eye=(0,0,1), center=(0,0,0)`（故 `z=(0,0,1)`），除特别说明外：

**(1) 精确共线 `up=(0,0,1)`（与 z 同向）与反平行 `up=(0,0,-1)`**

`mat4.lookAt` 输出扁平数组均为：

```
[ 0,0,0,0,  0,0,0,0,  0,0,1,0,  0,0,-1,1 ]
```

即旋转块 `[x y z]` 中 x、y 两行为零，仅 z 列保留 `(0,0,1)`；旋转块行列式 **`det = 0`**；平移 `(0,0,-1)` 仍正确写入。矩阵不是刚体变换（方向分量在变换中被吞掉），对其求逆时 [`mat4.invert`](src/mat4.js#L328) 因 `if (!det) return null` 返回 `null` 且不写 `out`。

**(2) `eye` 与 `center` 重合 / 亚 EPSILON 接近**

- 精确重合 `eye=center=(1,2,3)`：命中提前分支，`lookAt` 返回单位阵（预填垃圾值被覆盖）。
- 分量差 `5e-7`（`< 1e-6`）：`mat4.exactEquals(result, identity)` 为 `true`。
- 注意该分支返回的是**零平移单位阵**；若 `eye` 在远处（如 `(100,200,300)`）且与 center 差 `5e-7`，返回矩阵并不把相机置于 `eye`。

**(3) `targetTo` 在 `eye == target` 时行为不同**

`mat4.targetTo(out, [1,2,3], [1,2,3], [0,1,0])` 输出：

```
[ 0,0,0,0,  0,0,0,0,  0,0,0,0,  1,2,3,1 ]
```

旋转块**全零**（`len>0` 保护让 z/x 保持零向量，y 由零叉乘得零），平移 = eye，`det = 0`。也就是说，**同一个重合输入，`lookAt` 给单位阵、`targetTo` 给奇异零旋转块**——两个同族 API 的退化约定不一致，调用方不能假设它们对坏输入有统一行为。

**(4) 近共线扫掠：180° 静默翻转的直接证据**

`up = vec3.normalize([e, 0, 1])`，对一系列 `e` 调用 `lookAt`，读取构造出的相机右轴/上轴（旋转块行向量）与行列式：

| `e` | 右轴 x | 上轴 y | det |
|---|---|---|---|
| `+1e-3` | `(0, -1, 0)` | `(1, 0, 0)` | `+1.000` |
| `+1e-6` | `(0, -1, 0)` | `(1, 0, 0)` | `+1.000` |
| `+1e-8` | `(0, -1, 0)` | `(1, 0, 0)` | `+1.000` |
| `+1e-10` | `(0, -1, 0)` | `(1, 0, 0)` | `+1.000` |
| `0`（精确共线） | `(0, 0, 0)` | `(0, 0, 0)` | **`0`** |
| `-1e-10` | `(0, +1, 0)` | `(-1, 0, 0)` | `+1.000` |
| `-1e-8` | `(0, +1, 0)` | `(-1, 0, 0)` | `+1.000` |
| `-1e-6` | `(0, +1, 0)` | `(-1, 0, 0)` | `+1.000` |
| `-1e-3` | `(0, +1, 0)` | `(-1, 0, 0)` | `+1.000` |

在精确共线点两侧，合法帧的滚转相差 π；恰好在点上则退化为奇异矩阵。问题在真实管线中更严重：输入通常是 Float32 向量，`up × z` 两个近共线向量的叉积经历相消，有效位可能只剩几位，归一化后的方向会随舍入在两个分支间跳动；相机每帧重算时就可能出现**偶发的整画面翻滚 180°**，且没有任何异常或日志。

**(5) 零 up 与非有限输入**

- `up=(0,0,0)`：叉积为零 → 与精确共线相同的零旋转块（输出全有限但奇异）。
- `up=(NaN,0,1)`：叉积分量含 NaN，但 `len = NaN` 使 `if (!len)` 为真，x/y 被清零，最终输出与精确共线**完全相同的奇异块且 `Number.isFinite` 全为 true**——NaN 被静默吞没，调用方无法从输出察觉输入坏了。
- `eye=(Infinity,0,1)`：提前比较为 false → z 归一化出现 `Infinity × 0 = NaN`，最终 `out[2]`（z0）及平移 `out[12..14]` 为 NaN，输出矩阵含 NaN。
- `setAxes` 喂入非正交轴（`view=(0,0,-1), right=(0,0,1), up=(0,1,0)`，view 与 right 共线）：仍产出单位长度四元数 `(0, 0.3162, 0, 0.9487)`，`fromQuat` 得到一个"看起来正常"的旋转，但它不对应调用方给出的任何意图轴——GIGO 无校验。

**(6) 反射帧无法用四元数表达**

构造列基 `[(-1,0,0), (0,1,0), (0,0,1)]`（`det = -1` 的反射）喂给 `quat.fromMat3 → normalize → mat4.fromQuat`：重构矩阵行列式变为 `+1.000000`，与原反射矩阵逐元素最大差 **`2.0`**。四元数只编码正常旋转，`fromMat3` 对非旋转矩阵的输入没有任何检测或报错。

### 4.3 问题定性

- `lookAt` 的 `if (!len)` 防护只覆盖**精确零叉积**，把欠定情形降级为**奇异矩阵**（比"任选一个 roll"更糟：后续变换/求逆/法线矩阵全部出错）。
- 对**近共线带**没有 epsilon 阈值、没有备用轴、没有连续性策略，帧的 roll 由叉积符号/浮点噪声决定，造成**不连续的 180° 翻转**且静默。
- 两个 look-at API 的重合处理不一致；四元数入口对轴合法性零校验。
- 作为对照，`quat.rotationTo` 已示范了库认可的处理范式：阈值切分病态区 + 确定性备用轴 + 显式单位结果。

### 4.4 调用方的明确退化策略（含已验证参考实现）

建议在调用库之前/之外包一层**帧构造器**，原则是：**入口有限性校验 → 视线零长显式处理 → 共线 epsilon 带内启用确定性备用参考轴 → 重新正交化 → 输出后校验 finite/det**；动画场景携带上一帧 right 做切平面投影以保证连续性。下面实现与本文实验中验证过的版本一致（扫掠 `e ∈ {±1e-3, ±1e-6, ±1e-8, 0}` 时，回退带内恒定产出 `right=(0,-1,0), up=(1,0,0), det=+1`，矩阵与四元数重构差 `6e-8`；锚定投影策略在整个扫掠中帧完全不跳变）：

```js
// look-at-frame.js —— 与 gl-matrix 相同的 RH/OpenGL 基约定，但带显式退化边界
import * as mat4 from "gl-matrix/mat4";
import * as mat3 from "gl-matrix/mat3";
import * as quat from "gl-matrix/quat";
import * as vec3 from "gl-matrix/vec3";

const ROLL_EPS = 1e-6; // 叉积长度阈值；Float32 管线可考虑 1e-5~1e-4

/**
 * 构造确定性的 look-at 正交基。
 * 返回 { gaze, z, right, up, degraded }：
 *   gaze = normalize(center-eye)（视线/前向）
 *   z    = -gaze（相机 +Z，朝后，与 mat4.lookAt 一致）
 *   right/up 为正交单位轴；degraded=true 表示触发了共线回退。
 * @param {number[]} prevRight 可选，上一帧 right；传入时用其切平面投影保证滚转连续
 */
export function buildLookAtFrame(eye, center, upHint, prevRight = null) {
  const gaze = vec3.sub(vec3.create(), center, eye);
  const gazeLen = vec3.len(gaze);
  if (!Number.isFinite(gazeLen) || gazeLen === 0) {
    // 视线不可定义：按业务策略三选一——throw / 返回上次帧 / 返回约定默认帧
    throw new Error("lookAt: eye 与 center 重合或含非有限值，观察方向不可定义");
  }
  vec3.scale(gaze, gaze, 1 / gazeLen);
  const z = vec3.scale(vec3.create(), gaze, -1);

  let up = vec3.clone(upHint);
  const upLen = vec3.len(up);
  if (!Number.isFinite(upLen) || upLen === 0) {
    up = [0, 1, 0]; // 或直接 throw；零 up 无法提供参考
  }
  vec3.scale(up, up, 1 / upLen);

  // right = normalize(up × z) == normalize(gaze × up)
  let right = vec3.cross(vec3.create(), up, z);
  let crossLen = vec3.len(right);
  let degraded = !Number.isFinite(crossLen) || crossLen < ROLL_EPS;

  if (degraded) {
    if (prevRight) {
      // 连续性策略：把上一帧 right 投影到垂直于 gaze 的切平面（Gram-Schmidt）
      const proj = vec3.sub(
        vec3.create(), prevRight,
        vec3.scale(vec3.create(), gaze, vec3.dot(prevRight, gaze))
      );
      if (vec3.len(proj) > 1e-9) right = proj;
      else {
        const alt = Math.abs(z[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
        right = vec3.cross(vec3.create(), alt, z);
      }
    } else {
      // 确定性备用参考轴：选与 z 最不平行的世界轴，保证叉积长度 > ~0.43
      const alt = Math.abs(z[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
      right = vec3.cross(vec3.create(), alt, z);
    }
    crossLen = vec3.len(right);
  }
  vec3.scale(right, right, 1 / crossLen);

  // 闭合上轴：up' = z × right = right × gaze（与 mat4.lookAt 同一公式）
  const upFinal = vec3.normalize(vec3.create(), vec3.cross(vec3.create(), z, right));

  // 输出自检：闭合后的 (right, upFinal, z) 必须是有限、det≈+1 的右手正交基
  const det =
    right[0] * (upFinal[1] * z[2] - upFinal[2] * z[1]) -
    right[1] * (upFinal[0] * z[2] - upFinal[2] * z[0]) +
    right[2] * (upFinal[0] * z[1] - upFinal[1] * z[0]);
  if (!Number.isFinite(det) || Math.abs(det - 1) > 1e-4) {
    throw new Error(`lookAt: 帧构造校验失败 det=${det}`);
  }
  return { gaze, z, right, up: upFinal, degraded };
}

/** 由同一帧构造 targetTo 布局的模型矩阵（列 = right, up, z；平移 = eye） */
export function frameToModelMatrix(out, f, eye) {
  out[0] = f.right[0]; out[1] = f.right[1]; out[2] = f.right[2]; out[3] = 0;
  out[4] = f.up[0];    out[5] = f.up[1];    out[6] = f.up[2];    out[7] = 0;
  out[8] = f.z[0];      out[9] = f.z[1];      out[10] = f.z[2];    out[11] = 0;
  out[12] = eye[0];     out[13] = eye[1];     out[14] = eye[2];    out[15] = 1;
  return out;
}

/** 由同一帧同时得到矩阵与四元数，保证二者同源、同手性 */
export function frameToMatrixAndQuat(eye, center, upHint, prevRight = null) {
  const f = buildLookAtFrame(eye, center, upHint, prevRight);
  const M = frameToModelMatrix(mat4.create(), f, eye);
  const q = quat.normalize(
    quat.create(),
    quat.fromMat3(quat.create(), mat3.fromMat4(mat3.create(), M))
  );
  return { frame: f, matrix: M, quat: q };
}
```

如果只想做**最小防护**、继续直接用库函数，可包一层预检 + 备用 up（注意对 NaN 长度要用 `Number.isFinite` 判断，否则 `NaN < EPS` 为 false 会漏检）：

```js
export function safeLookAt(out, eye, center, up) {
  const d = vec3.sub(vec3.create(), eye, center);
  if (!Number.isFinite(vec3.len(d)) || vec3.len(d) === 0) {
    return mat4.identity(out); // 或 throw / 返回上一帧视图
  }
  const z = vec3.normalize(vec3.create(), d);
  const u = vec3.normalize(vec3.create(), up);
  const c = vec3.cross(vec3.create(), u, z);
  const cl = vec3.len(c);
  if (!Number.isFinite(cl) || cl < ROLL_EPS) {
    const alt = Math.abs(z[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    return mat4.lookAt(out, eye, center, alt); // 库内部会重新正交化
  }
  return mat4.lookAt(out, eye, center, up);
}
```

测试建议覆盖：① 标准姿态的矩阵/四元数轴变换断言（仓库 spec 已有）；② 精确共线、反平行、零 up、重合 eye 四种输入下输出 `finite && |det−1|<1e-5`（或显式 throw 的契约）；③ 共线点两侧输入的帧 roll 差不超过设定阈值（连续性回归，防止再出现 180° 翻转）；④ 矩阵与四元数互相重建的元素差阈值。

---

## 5. 右手与左手坐标使用时的差异

### 5.1 gl-matrix 内建的是哪一种手性

gl-matrix 没有任何 handedness 参数，其全部几何约定与**右手坐标系 / OpenGL 相机**一致，证据链完整：

- [`vec3.cross`](src/vec3.js#L377-L379) 使用标准行列式分量公式，且库内所有叉乘顺序都按右手基闭合；
- `lookAt` 令相机 **+Z = eye − center（朝后）**，视线（gaze）在相机空间被映射到 **−Z**（spec 实测断言 `gaze → [0,0,-1]`）；相机 +X 为右、+Y 为上，`(right, up, +Z_back)` 构成右手系；
- 四元数采用 Hamilton 约定，[`mat4.fromQuat`](src/mat4.js#L1468-L1480) 的矩阵与 [`vec3.transformQuat`](src/vec3.js#L559-L571) 的 `q v q*` 都是右手主动旋转（仓库 `fromEuler(-90,0,0)` 把 `(0,1,0)` 转到 `(0,0,-1)` 的断言，[`quat-spec.js:263-273`](spec/gl-matrix/quat-spec.js#L263-L273)，正是绕 +X 的右手 −90°）；
- [`mat4.perspective`](src/mat4.js) 是 OpenGL 风格投影，NDC 的 Z 范围为 `[−1, 1]`；而 [`mat4.perspectiveZO`](src/mat4.js#L1693-L1728) 的文档明确其 Z 范围为 `[0, 1]`，"matches WebGPU/Vulkan/DirectX/Metal's clip volume"。**Z 裁剪范围是深度约定差异，常与左手生态同时出现，但它和"坐标轴手性"是两件事**，不要混为一谈。
- 矩阵统一列主序、向量按列向量处理、矩阵相乘为后乘语义（[`src/mat4.js:4`](src/mat4.js#L4)）。

### 5.2 左手约定下的公式差异

叉乘的分量公式（`a_y b_z − a_z b_y, …`）在两种约定的代码里其实相同；手性差异体现在**前向轴的符号、基的闭合顺序、正旋转方向、矩阵/向量乘法布局与投影深度约定**上。以典型左手图形约定（相机沿局部 **+Z** 看、+Y 向上，类似 DirectX `LookAtLH` 风格）为例，同一组 `eye/target/up` 的构造应为：

```
f = normalize(target − eye)          // 前向 = +Z（注意与 gl-matrix 的 z = eye−center 反号）
r = normalize(cross(up, f))          // 右轴（canonical: eye=0, target=(0,0,1), up=(0,1,0) ⇒ r=(1,0,0)）
u = cross(f, r)                      // 闭合上轴 ⇒ (0,1,0)
```

与 gl-matrix 右手 `lookAt` 的对应关系是：

```
gl-matrix:  z_R = normalize(eye − target) = −f
            x_R = normalize(cross(up, z_R)) = −r
            y_R = cross(z_R, x_R) = u
            → 视图旋转块的行 = (x_R, y_R, z_R) = (−r, u, −f)
LH 风格:    视图旋转块的行 = (r, u, f)
```

即左手版本相对右手版本，**前后轴与右轴同时反号**（整体相当于一次坐标反射 `S = diag(1,1,−1)` 下的重表达，而不是简单地把某一个轴取反——只取反一个轴会得到 `det = −1` 的反射帧）。

其他需要同步切换的差异：

| 维度 | 右手 / gl-matrix / OpenGL 风格 | 左手 / DirectX 传统、部分引擎风格 | 混用后果 |
|---|---|---|---|
| 相机前向（相机空间） | 局部 **−Z** | 局部 **+Z** | 视线映射到相反轴，画面前后颠倒 |
| look-at 的 z 构造 | `normalize(eye − center)` | `normalize(center − eye)` | 基轴整体符号错配 |
| 正旋转方向 | 绕轴按右手拇指（Hamilton 四元数同） | 部分 API/数据按左手方向解释欧拉角/四元数 | 旋转方向反、slerp/动画走向异常 |
| 投影 NDC Z | `[−1, 1]`（`perspective`） | 常见 `[0, 1]`（`perspectiveZO`/LH 投影） | 深度测试/近远裁剪错误、物体被裁 |
| 矩阵存储与向量方向 | 列主序 + 列向量 `M·v` | 常见行主序 + 行向量 `v·M`（D3D 传统） | 跨库传矩阵需转置并核对乘法次序 |
| 正面缠绕/剔除 | OpenGL 默认 CCW 正面 | 部分 LH API 默认 CW | 背面剔除导致模型消失（与本主题相邻） |

### 5.3 混用的可观测故障（本次实测）

- 把一组"左手直觉"的数值 `eye=(0,0,-1), center=(0,0,0), up=(0,1,0)`（相机在 −Z、朝 +Z 看）直接喂给 gl-matrix `lookAt`，库并不会报错：它构造出一个 `det=+1` 的合法 RH 帧（等价于默认相机绕 Y 转 π），输出扁平旋转块含 `[-1,0,0, 0,1,0, 0,0,-1]`。**数学上自洽，但与左手管线的投影、引擎四元数、网格缠绕语义组合后，场景会镜像/前后反转**——问题不在 lookAt 函数本身，而在边界约定没有统一。
- 若构造出 `det = −1` 的反射帧（例如只交换一个叉乘顺序却不闭合第三轴、或把 LH 轴按 RH 列布局塞入），`quat.fromMat3`/`setAxes` 会静默产出 `det=+1` 的四元数，无法还原原变换（实测最大差 `2.0`）。
- 若把外部 LH 引擎的四元数（不同的旋转方向解释/乘法约定）直接与 gl-matrix 的 `mat4.fromQuat` 配对，矩阵与四元数即使数值同源也会代表相反的旋转。

### 5.4 推荐做法：边界一次反射，内部单一手性

最省事且最不容易出错的策略是**把所有外部数据在进入 gl-matrix 之前统一转换到右手约定**，对 Z 轴取反的固定反射 `S = diag(1, 1, −1)`（`S⁻¹ = S`）：

```js
const S = (v) => [v[0], v[1], -v[2]];

// 向量/点/方向：eye、target、up、相机前向、灯光方向等全部同一变换
const eyeR    = S(eyeLH);
const targetR = S(targetLH);
const upR     = S(upLH);

// 之后全程使用 gl-matrix（lookAt / targetTo / quat / perspective），
// 矩阵与四元数自然共享同一 RH 约定，无需任何额外符号处理。
const view = mat4.lookAt(mat4.create(), eyeR, targetR, upR);

// 若必须接收/输出矩阵：坐标基变换下 M' = S · M · S⁻¹ = S · M · S
function convertMatrixLHToRH(out, m) {
  // 对列主序 mat4：等价于把第 2 列(z 基)与平移 z 取反、
  // 以及第 2 行涉及 z 的元素取反——直接用通用 4x4 乘法更稳妥：
  const Sm = mat4.fromValues(1,0,0,0, 0,1,0,0, 0,0,-1,0, 0,0,0,1); // 列主序
  const tmp = mat4.multiply(mat4.create(), Sm, m);
  return mat4.multiply(out, tmp, Sm);
}

// 四元数：最稳妥是先转成矩阵做上述共轭、再 quat.fromMat3 + normalize。
// 对 S=diag(1,1,-1) 这一特定反射，等价的分量映射为：
//   (qx, qy, qz, qw) -> (-qx, -qy, qz, qw)  然后 normalize
```

实测同一 LH 直觉输入经 `S` 转换后再 `lookAt`，得到标准基线视图 `[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,-1,1]`（相机在 +Z、朝 −Z 看的经典 OpenGL 姿态）。

> 另一条路线是**全程 LH**：自己实现 LH 版 look-at（§5.2 公式）、配套 `perspectiveZO` 类 [0,1] 投影、并确保四元数/欧拉角按同一 LH 解释；但 gl-matrix 的矩阵与四元数内核是 RH 的，这意味着每条转换路径都要额外处理符号，维护成本高，通常不推荐。

---

## 6. 调用方如何让矩阵和四元数使用同一手性约定

### 6.1 先认准三个入口的约定对照（避免最常见的错配）

| 你手里的入口 | 它产出的旋转约定 | 旋转块里轴的位置 | 与 `quat.fromMat3`/`mat4.fromQuat` 的关系 |
|---|---|---|---|
| `mat4.lookAt` | **视图旋转** `R_view`（world→camera） | 数学矩阵的**行** = `(right, up, −gaze)` | 直接 `fromMat3` 得到的是视图旋转四元数；要"相机本体朝向"需先 `transpose`/`invert` |
| `mat4.targetTo` | **世界朝向旋转** `R_model = R_viewᵀ`（local→world） | 数学矩阵的**列** = `(right, up, −gaze)` | 直接 `fromMat3(mat3.fromMat4(M))` 即得同源世界四元数 |
| `quat.setAxes(q, view, right, up)` | **视图旋转**（与 `lookAt` 块同构，实测差 ~6e-8） | 填充后数学矩阵的**行** = `(right, up, −view)` | 与 `mat4.lookAt` 配对；要世界朝向取 `quat.invert/conjugate` |
| `quat.rotationTo` | 两方向间最短 RH 旋转 | — | 独立工具，不表达完整 look-at 帧（roll 任选） |
| `quat.fromMat3` ↔ `mat4.fromQuat` | 同一 RH 旋转矩阵约定，互逆 | 矩阵**列** = 局部基像 | 保证输入是 `det=+1` 正交矩阵且事后 normalize |

### 6.2 推荐配方

**配方 A（首选）：对象/相机本体朝向——矩阵与四元数从同一 `targetTo` 派生**

```js
import * as mat4 from "gl-matrix/mat4";
import * as mat3 from "gl-matrix/mat3";
import * as quat from "gl-matrix/quat";

// 单一事实源：同一组 eye/target/up 构造模型矩阵
const M = mat4.targetTo(mat4.create(), eye, target, up);

// 从 M 的旋转块派生四元数（fromMat3 不归一化，必须 normalize）
const R3 = mat3.fromMat4(mat3.create(), M);
const q  = quat.normalize(quat.create(), quat.fromMat3(quat.create(), R3));

// 需要矩阵时由 q + eye 重建；二者严格同源、同手性
const M2 = mat4.fromRotationTranslation(mat4.create(), q, eye);

// 一致性断言（Float32 下阈值可取 1e-5；Float64 可取 1e-12）
// 对 [0,1,2,4,5,6,8,9,10] 比较 M 与 M2，最大差实测 5.96e-8
```

动画/插值时直接对 `q` 做 `quat.slerp`，每帧再 `mat4.fromRotationTranslation` 生成节点矩阵——矩阵和四元数永远不会分叉。若输入可能共线，把 `targetTo` 换成 §4.4 的 `frameToMatrixAndQuat`。

**配方 B：渲染用 `lookAt` 视图矩阵，同时需要相机四元数（如相机轨道动画/录像）**

```js
const V = mat4.lookAt(mat4.create(), eye, center, up);

// V 的 3×3 是 R_view（行=轴）；相机本体朝向是 R_view^T（正交阵求逆=转置）
const Rv = mat3.fromMat4(mat3.create(), V);
mat3.transpose(Rv, Rv);
const qCamera = quat.normalize(quat.create(), quat.fromMat3(quat.create(), Rv));

// 校验：mat4.fromQuat(qCamera) 的旋转块 ≈ V 旋转块的转置 ≈ targetTo(同参数) 旋转块
```

更简洁的等价路线是先用配方 A 得到 `M` 与 `q`，视图矩阵需要时用 `mat4.invert(view, M)`（实测 `V ≈ invert(M)`，差 ~6e-8），这样视图与本体朝向仍来自同一帧。

**配方 C：调用方已自行算好 `(gaze, right, up)` 三轴，想用 `quat.setAxes`**

```js
// 先按库约定把轴正交化：right = normalize(cross(gaze, upHint));
//                        upOrth = cross(right, gaze);
const qView = quat.setAxes(quat.create(), gaze, right, upOrth); // ≡ lookAt 视图旋转
// 若该四元数用于“节点本体朝向”（local→world）：
const qWorld = quat.invert(quat.create(), qView); // 单位四元数 invert == conjugate
const Mworld = mat4.fromRotationTranslation(mat4.create(), qWorld, eye);
// 此时 Mworld 旋转块 ≈ mat4.targetTo(eye, eye+gaze, upHint) 的旋转块
```

如果不想记这套"视图/世界"正反，优先用配方 A：`setAxes` 的行布局语义容易误用，而 `targetTo + fromMat3` 的列布局与 `fromQuat` 完全一致。

**配方 D：外部左手坐标/外部四元数进入管线**

先按 §5.4 用 `S = diag(1,1,-1)` 转换所有向量（eye/target/up），再走配方 A/B；对已有矩阵做 `S·M·S` 共轭；对已有四元数经矩阵共轭后 `fromMat3` 重建，或使用映射 `(x,y,z,w)→(−x,−y,z,w)` 后归一化。转换之后，gl-matrix 的矩阵与四元数处于同一右手约定，无需在每次转换后再做手性补偿。

### 6.3 落地检查清单

1. **全项目只选一种手性**（建议直接采用 gl-matrix 原生 RH/OpenGL）；LH 数据只允许在边界出现，并经过同一次 `S` 反射转换。
2. **朝向帧只构造一次**：先得到正交基 `(right, up, z)`，矩阵和四元数都从这组基/同一个旋转矩阵派生，不要分别用 `lookAt` 和"手写四元数"各算一遍。
3. **分清视图矩阵与模型矩阵**：`lookAt`（行=轴、world→camera）与 `targetTo`（列=轴、local→world）互为转置/逆；把 `lookAt` 的 3×3 直接喂 `fromMat3` 得到的是视图旋转，用作对象朝向时必须转置或取逆。
4. **`fromMat3` 之后一律 `quat.normalize`**；`setAxes` 内部已归一化但不校验轴正交性，调用方须保证三轴单位且两两垂直。
5. **退化输入显式处理**：入口 finite 校验；共线 epsilon 带内用确定性备用轴或上一帧锚点；输出断言 `Number.isFinite` 与 `|det−1|≈0`；不要把奇异矩阵送入 `invert`（精确奇异返回 `null`）或法线矩阵计算。
6. **跨表示做数值闭环校验**：`q → mat4.fromQuat → 轴向量变换` 与原矩阵对 `(1,0,0)/(0,1,0)/(0,0,1)` 的变换一致；矩阵↔四元数重建误差在容差内（Float32 ~1e-6 量级、本实验观测 ~6e-8）。
7. **投影与深度约定配套**：RH/OpenGL 配 `perspective`（Z∈[−1,1]）；若用 `perspectiveZO`（[0,1]）或对接 Vulkan/WebGPU/D3D/Metal，要同步确认深度比较函数与近远平面方向，别把 Z 范围差异误判为 look-at 手性 bug。
8. **回归测试**锁定 §4.4 的四类退化输入与共线连续性，以及 §2 中仓库已有的标准姿态断言。

---

## 7. 验证记录与可复现实验

- **测试套件**：在仓库根目录执行 `npm test`（`mocha --require @babel/register --recursive spec`）：**1298 passing / 1 pending**，与 look-at/quat 相关的 `mat4-spec.js`、`quat-spec.js` 全部通过。
- **源码级数值实验**：以 `node --input-type=module` 直接 `import` 仓库 `src/mat4.js`、`src/quat.js`、`src/vec3.js`（不经构建，避免 dist 与 src 不一致），关键结果：

| 实验 | 结果 |
|---|---|
| `lookAt(V)` vs `invert(targetTo(T))`（同参数） | 16 元素最大差 `5.96e-8` |
| `setAxes→fromQuat` vs `lookAt` 旋转块 | 最大差 `5.96e-8` |
| `setAxes→fromQuat` vs `targetTo` 旋转块 / 其转置 | `0.8555` / `5.96e-8` |
| `qSetAxes` vs `conjugate(qFromTargetTo)` 点积 | `0.99999996` |
| `fromMat3(targetTo)→normalize→fromQuat` 闭环 | 最大差 `5.96e-8` |
| 精确共线 `lookAt` 旋转块 | 全零 x/y 行，`det=0`；`invert` 返回 `null` |
| 近共线 `e=±1e-10` 帧 | 滚转相差 180°（见 §4.2 表） |
| `eye≈center`（分量差 5e-7） | 返回 `exactEquals(identity)` |
| `targetTo(eye==target)` | 旋转块全零 + 平移 eye，`det=0` |
| 反射帧 `det=-1` → `fromMat3→fromQuat` | 重构 `det=+1`，元素最大差 `2.0` |
| §4.4 参考帧构造器扫掠共线点 | 回退带内恒定合法帧 `det=+1`，矩阵↔四元数差 `6e-8`；锚定策略全程连续 |

- **相关规格用例**：`spec/gl-matrix/mat4-spec.js:798-968`（lookAt/targetTo 姿态与数值）、`spec/gl-matrix/quat-spec.js:209-249`（lookAt 矩阵→四元数）、`spec/gl-matrix/quat-spec.js:308-428`（setAxes/rotationTo 与退化）。

---

## 8. 对库源码的可选改进方向（本次仅分析，未改动源码）

若后续希望在库层面消除题述风险，最小且不破坏 API 的改进包括：

1. 在 `lookAt`/`targetTo` 的叉积归一化处引入与 `quat.rotationTo` 一致的共线阈值：叉长低于阈值时选择确定性备用轴（优先世界 X，过平行换 Y），保证返回 `det=+1` 的合法帧；可通过新增 `lookAtSafe`/选项保留旧行为，避免影响依赖"零块"或当前符号分支的调用方。
2. 统一 `lookAt` 与 `targetTo` 对 `eye≈center`/`eye==target` 的处理契约（建议都走同一帧构造器，退化策略显式化），并让提前返回的单位阵考虑 `eye` 平移或文档明确其语义。
3. 在 `quat.setAxes`/`fromMat3` 中增加（可选的）正交性/行列式校验或开发期警告；澄清 `setAxes` 文档的行列/视图约定，或新增"列轴 = 局部→世界"的变体，使矩阵与四元数的同源关系一目了然。
4. 增加共线连续性回归测试（近共线扫掠的帧连续性、退化输出 finite/det 断言）。

对当前使用 gl-matrix 3.4.4 的调用方，无需等待库更新：按 §4.4 包一层帧构造与校验、按 §6 从同一矩阵派生四元数、按 §5.4 在边界统一手性，即可满足"近共线给出明确退化结果、不悄悄翻转场景、矩阵与四元数同手性约定"的全部要求。
