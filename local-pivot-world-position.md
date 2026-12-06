# 局部枢轴旋转下的世界位置保持分析

> 代码基线：gl-matrix 3.4.4（分支 `task/472`，提交 `accefb6`）。
> 所有结论均对照 `src/mat4.js`、`src/vec3.js` 的实际实现，并用 `src/` 源码做了数值验证（见文末"数值验证"）。

## 1. 涉及的代码与约定

### 1.1 存储与乘法约定（列主序、右乘）

`mat4` 是列主序（column-major）的 16 元素数组，平移分量在 `m[12..14]`（见 `mat4.getTranslation`，src/mat4.js:1134）。

`mat4.multiply(out, a, b)`（src/mat4.js:457）计算 `out = a · b`。对列向量而言，**b 先作用于点，a 后作用**。因此矩阵表达式 `P · L` 表示"先在节点局部空间做 L，再经父矩阵 P 变换到世界"。

### 1.2 局部变换的构成

`mat4.fromRotationTranslationScale(out, q, v, s)`（src/mat4.js:1320）生成：

```
L = T(v) · R(q) · S(s)
```

即缩放最先、旋转其次、平移最后（TRS 顺序）。旋转与缩放都围绕**节点自身原点**进行。

### 1.3 绕任意原点旋转/缩放的现成实现

`mat4.fromRotationTranslationScaleOrigin(out, q, v, s, o)`（src/mat4.js:1383）正是"局部枢轴"的官方实现。其文档注释（src/mat4.js:1365-1374）给出等价序列：

```js
mat4.identity(dest);
mat4.translate(dest, dest, vec);       // T(v)
mat4.translate(dest, dest, origin);    // T(o)
mat4.multiply(dest, dest, quatMat);    // R(q)
mat4.scale(dest, dest, scale);         // S(s)
mat4.translate(dest, dest, negativeOrigin); // T(-o)
```

即：

```
L' = T(v) · T(o) · R(q) · S(s) · T(-o)
```

平移行的实现（src/mat4.js:1433-1435）：

```js
out[12] = v[0] + ox - (out0 * ox + out4 * oy + out8  * oz);
out[13] = v[1] + oy - (out1 * ox + out5 * oy + out9  * oz);
out[14] = v[2] + oz - (out2 * ox + out6 * oy + out10 * oz);
```

其中 `(out0, out1, ...)` 是 `R·S` 的各列。这等价于把节点的局部平移从 `t` 替换为**补偿平移**：

```
t' = t + o − R·S·o
```

我用 `T(t)·T(o)·R·S·T(-o)` 手工组合与该函数做了逐元素对比，`mat4.equals` 返回 `true`，两者完全一致。

### 1.4 点变换

`vec3.transformMat4`（src/vec3.js:505）计算 `out = M · p` 并做透视除法（`w = w || 1.0`）。场景仿射矩阵最后一行为 `(0,0,0,1)`，`w` 恒为 1，除法无影响；但它意味着该函数对投影矩阵同样安全——这是坐标空间边界之一（见 §4）。

## 2. 设置局部枢轴后的世界位置

### 2.1 不变量推导

设节点原局部变换 `L = T(t)·R₀·S`，局部枢轴 `p`（在**节点局部空间**给出）。绕 `p` 施加增量旋转 `R` 后：

```
L' = T(t) · T(p) · R · R₀ · S · T(-p)
```

把枢轴点 `p` 代入（为简洁取 `R₀ = I`、`S = I`，一般情形同理）：

```
L' · p = T(t)·T(p)·R·S·T(-p) · p
       = T(t)·T(p)·R·S · (p − p)
       = T(t)·T(p) · 0
       = t + p
```

结果与 `R` 无关：**枢轴在父空间中的像恒为 `t + p`，旋转前后不变**。世界位置由父链决定：

```
world(p) = W_parent · (t + p)
```

因此只要编辑器把"绕枢轴旋转"实现为 `T(p)·R·T(-p)` 的夹心结构（或等价的补偿平移 `t' = t + p − R·S·p`），枢轴的世界位置自动保持，无需额外修正。节点上其他点则围绕枢轴转动。

### 2.2 数值示例（非原点枢轴 × 带缩放父节点）

验证场景：

- 父节点：平移 `Tp = (10, 0, 0)`，均匀缩放 `Sp = 2`，无旋转；
- 子节点：`t = (1, 2, 3)`，`s = (1, 1, 1)`；
- 局部枢轴 `p = (1, 1, 0)`（非原点）；
- 增量旋转：绕局部 Z 轴转 90°，`Rz(90°)` 把 `(1,0,0)` 映到 `(0,1,0)`。

**补偿平移**：

```
R·S·p = Rz(90°)·(1,1,0) = (-1, 1, 0)
t' = t + p − R·S·p = (1,2,3) + (1,1,0) − (-1,1,0) = (3, 2, 3)
```

**世界位置数值关系**（父缩放把局部偏移放大 2 倍）：

| 量 | 旋转前 | 旋转后 |
|---|---|---|
| 枢轴世界位置 `P·L·p` | `(14, 6, 6)` | `(14, 6, 6)` ✅ 不变 |
| 节点原点世界位置 | `(12, 4, 6)` | `(16, 4, 6)`（按设计移动） |
| 局部点 `p+(1,0,0)` 的世界位置 | `(16, 6, 6)` | `(14, 8, 6)` |

逐项核对：

- 枢轴世界位置 = `Tp + Sp·(t + p)` = `(10,0,0) + 2·(2,3,3)` = `(14,6,6)`。父缩放 `Sp` 同时作用于 `t` 和 `p`，但由于补偿 `t'` 是在**子局部空间**内求出的，父矩阵 `P` 对旋转前后是同一个仿射映射，不变量 `L'·p = t + p` 经 `P` 变换后依然成立——**父缩放（含非均匀缩放）不会破坏枢轴的世界位置保持**。
- 局部偏移 `(1,0,0)` 绕枢轴转过 90° 后变为 `(0,1,0)`，再被父缩放放大为世界上的 `(0,2,0)`：`(16,6,6) → (14,8,6)`，位移 `(-2,+2,0)` 正是 `Sp · Rz(90°)·(1,0,0)`。

## 3. 平移补偿与父子矩阵组合

编辑器中两种等价实现：

1. **直接改 TRS 分量**（保持节点结构不变，只改局部平移）：
   ```
   t' = t + p − R(q)·S·p        （旋转分量左乘 q，缩放不变）
   ```
   这是 `fromRotationTranslationScaleOrigin` 平移行（src/mat4.js:1433）的代数含义，适合"保持节点自身局部变换语义"的编辑器：用户看到的旋转/缩放值围绕枢轴生效，平移值自动吸收补偿。

2. **矩阵夹心**（运行时组合，不改存储的 TRS）：
   ```
   L' = L · T(p) · R · T(-p)    （在 L 的局部帧内右乘）
   ```
   注意 `mat4.translate(out, a, v)`（src/mat4.js:522）是**右乘** `T(v)`：`out = a · T(v)`，平移量 `v` 会被 `a` 的旋转缩放部分变换（见 src/mat4.js:531-534 中 `a[0]*x + a[4]*y + a[8]*z`）。所以枢轴 `p` 必须以**节点局部坐标**给出，不能用世界坐标直接调 `translate`。

**父子组合**：世界矩阵 `W = P · L'`（`mat4.multiply(W, P, L')`，src/mat4.js:457）。`P` 本身递归地是 `W = W_grandparent · L_parent`。因为补偿只改 `L` 的平移列，`P` 不需要任何改动；枢轴世界位置不变性对任意深度的层级、任意父 TRS 都成立。

**边界情形——带旋转的非均匀缩放父节点**：若父节点同时有旋转和非均匀缩放（如 `Rp = Rz(45°)`, `Sp = (2,1,1)`），`W = P·L` 的上 3×3 部分不再正交，子节点会继承**剪切（shear）**。此时：

- 枢轴世界位置仍然保持（仿射映射的不动点性质不受剪切影响）；
- 但 `mat4.decompose` / `getScaling`（src/mat4.js:1152，取各列长度）对世界矩阵的 TRS 分解是**有损的**——验证中该场景下 `getScaling(W)` 给出 `(1,2,1)` 而非真实的 `(2,1,1)`，列长度把剪切误读为缩放。编辑器若要在世界空间回显/编辑 TRS，必须认识到这个边界。

## 4. 旋转顺序与坐标空间的边界

1. **右乘 = 局部空间旋转**。`mat4.rotate(out, a, rad, axis)`（src/mat4.js:612）计算 `out = a · R(axis, rad)`，只改上 3×3，平移列原样拷贝（src/mat4.js:676-682）。它绕的是**节点当前原点**而非枢轴——单独调用 `rotate` 无法实现枢轴旋转，必须配合 `T(p)/T(-p)` 夹心，或使用 `fromRotationTranslationScaleOrigin`。
2. **旋转轴的空间**：`axis` 表达在**右乘时刻的局部帧**（即 `a` 的输出空间）。若要绕世界轴旋转，需先把轴变换进局部帧（用 `a` 上 3×3 的逆，即含缩放时用 `mat3.normalFromMat4` 而非直接 `transformMat3`）。`rotate` 内部对轴做归一化，且 `len < glMatrix.EPSILON` 时返回 `null`（src/mat4.js:625）——零轴是静默失败点，调用方必须检查返回值。
3. **角度单位**：弧度（`rad`），非角度。
4. **TRS 内顺序固定**：`fromRotationTranslationScale(Origin)` 硬编码 `T·R·S`（缩放最先）。`fromRotationTranslationScaleOrigin` 的枢轴 `o` 对**旋转和缩放同时**生效（src/mat4.js:1364 注释："rotating and scaling around the given origin"）。若编辑器语义是"旋转绕枢轴、缩放绕节点原点"，该函数不适用，需自行组合。
5. **枢轴坐标空间**：`o`/`p` 必须是**节点自身局部空间**（缩放之前还是之后？——是 `T(-o)` 最内层，即枢轴定义在未缩放、未旋转的原始局部空间，与网格顶点同一空间）。世界枢轴需先经 `mat4.invert` + `transformMat4` 转回局部。
6. **透视除法边界**：`vec3.transformMat4` 除以 `w`（src/vec3.js:509-510）。场景图仿射矩阵 `w≡1` 无影响，但若误把投影矩阵混入父链，点的世界位置会被透视除法扭曲——场景节点变换应只用仿射矩阵。
7. **浮点边界**：补偿 `t' = t + p − R·S·p` 中 `R·S·p` 与 `t+p` 量级接近时存在灾难性抵消的风险；大坐标场景（如 |t| ~ 1e6）下枢轴保持精度受 float32/float64 影响。gl-matrix 默认 `Float32Array`（`glMatrix.ARRAY_TYPE`），`mat4.equals`/`exactEquals` 可用于校验不变量。

## 5. 数值验证

验证脚本用 `node` 直接 import `src/index.js`（ESM）运行，关键输出：

```
pivot world before: [ 14, 6, 6 ]
A == B (origin fn vs manual): true        # fromRotationTranslationScaleOrigin ≡ T(t)·T(p)·R·S·T(-p)
compensated local translation t': [ 3, 2, 3 ]
pivot world after:  [ 14, 6, 6 ]          # 枢轴世界位置保持
node origin world before: [ 12, 4, 6 ]
node origin world after:  [ 16, 4, 6 ]    # 节点原点按设计移动
pivot+(1,0,0) world before: [ 16, 6, 6 ]
pivot+(1,0,0) world after:  [ 14, 8, 6 ]  # 偏移量绕枢轴转 90° 并被父缩放 ×2
t + p - R*S*p = [ 3, 2, 3 ]               # 与补偿平移公式一致
world scale under rotated non-uniform-scale parent: [ 1, 2, 1 ]  # 剪切被列长度误读
```

## 6. 结论

- 绕局部枢轴 `p` 旋转且保持枢轴世界位置，等价于把局部平移补偿为 `t' = t + p − R·S·p`；gl-matrix 的 `fromRotationTranslationScaleOrigin`（src/mat4.js:1383）一行即可完成，与手工 `T(p)·R·T(-p)` 夹心逐元素相等。
- 父子组合 `W = P·L'` 下，补偿发生在子局部空间，父节点任意 TRS（含缩放）都不破坏不变量 `world(p) = P·(t+p)`；唯一需要注意的是"旋转 + 非均匀缩放"的父节点会引入剪切，使世界矩阵的 TRS 分解（`decompose`/`getScaling`）失真。
- 边界：旋转轴为局部帧向量且非零（`EPSILON` 守卫返回 `null`）；角度为弧度；TRS 顺序固定为 `T·R·S`；枢轴坐标在节点原始局部空间；`transformMat4` 含透视除法，父链应保持仿射。
