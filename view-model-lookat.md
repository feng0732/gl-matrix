# 观察矩阵（lookAt）与面向目标模型矩阵（targetTo）的组合关系分析

- 项目：gl-matrix `3.4.4`（`VERSION` / `package.json`），分支 `task/476`，基线提交 `accefb6 Update version to 3.4.4`
- 分析对象（实际阅读的源码）：
  - `src/mat4.js` —— `lookAt`（`src/mat4.js:1740-1818`）、`targetTo`（`src/mat4.js:1829-1878`）、`invert`（`src/mat4.js:293-351`）、`multiply`（`src/mat4.js:457` 起）、`getTranslation`（`src/mat4.js:1134-1140`）
  - `src/common.js:7` —— `EPSILON = 0.000001`；`src/vec3.js:505-515` —— `transformMat4`（第 4 分量隐式为 1）
  - 测试：`spec/gl-matrix/mat4-spec.js:798-968`（`lookAt` / `targetTo` 成对用例）
- 验证方式：用 Node v24 直接 `import` 上述 **src 源码** 跑了 500 组随机非退化姿态、非单位 up 缩放扫描和全部退化用例；仓库自带测试 `npm test` 结果 **1298 passing, 1 pending**。

## 报告要点（对应任务要求）

1. **右手坐标下的矩阵方向**：两个函数都在右手系（WebGL/GL 约定，`+X` 右、`+Y` 上、相机朝眼空间 `-Z` 看）中构造同一组正交基 `z = normalize(eye − target)`（相机的 **+Z 后向轴**）、`x = normalize(up × z)`（右）、`y = z × x`（上），且 `x × y = z`、旋转块行列式为 `+1`。`lookAt` 把这组基**按行**写入旋转块并写出视图矩阵 `V`（世界→眼）；`targetTo` 把同一组基**按列**写入旋转块并写出模型矩阵 `M`（局部→世界），二者在非退化域严格满足 `M = V⁻¹`。
2. **非单位上方向**：`up` 不要求归一化，其长度在 `x = normalize(up × z)` 中被消去；实测 `up` 整体缩放 `1e-4 ~ 1e4` 矩阵逐元素不变（浮点误差 ≤ 4.4e-16）。真正起作用的是 `up` 的**方向**，且该方向不能与 `z` 平行。
3. **退化目标向量的结果**：`eye == center`（或三个分量差全部 `< EPSILON=1e-6`）时 `lookAt` 提前返回**单位矩阵**（位置信息丢失，但矩阵可逆）；`eye == target` 传给 `targetTo` 时输出**旋转块全零、平移等于 eye 的奇异矩阵**，`mat4.invert` 返回 `null`；`up ∥ z`（俯视/仰视共线或 `up=(0,0,0)`）时两个函数都把 `x、y` 置零，只剩 `z` 轴，矩阵同样奇异。退化域中两个函数**不再互为逆**。
4. **互相转换的约束**：gl-matrix 的 `mat4` 是**列主序**数组（下标 `col*4 + row`，平移固定在 `[12],[13],[14]`）；视图矩阵的平移列 `t_V = −R·eye` 属于**眼空间（输出空间）**，模型矩阵的平移列是 `eye` 本身、属于**世界空间（输入空间）**。转换必须把旋转块转置与平移重算作为一个整体（用 `mat4.invert` 或用同一三元组重新调用），不能只拷贝 `[12..14]` 或只转置 3×3；组合相乘遵循 `multiply(out,a,b) = a·b`（列向量约定），父级在左、求逆时顺序反转。

---

## 1. 两个函数的职责分工：视图矩阵 vs 面向目标的模型矩阵

`src/mat4.js:1730-1739` 的文档注释已经明确点出二者关系：

> Generates a look-at matrix with the given eye position, focal point, and up axis.
> **If you want a matrix that actually makes an object look at another object, you should use targetTo instead.**

- `mat4.lookAt(out, eye, center, up)` 生成的是**观察（视图）矩阵** `V`：把世界坐标变换到相机/眼坐标，供渲染时作为 `view` 矩阵上传。它的语义是"相机放在 `eye`、看向 `center`"。
- `mat4.targetTo(out, eye, target, up)` 生成的是**面向目标的模型/世界矩阵** `M`：把一个局部坐标系（物体）放到 `eye`，并让其局部 `-Z` 轴（GL 约定的前向）指向 `target`。它可以直接作为模型矩阵与父级/动画矩阵继续 `multiply` 组合。

仓库测试用**完全相同的一组参数**分别断言了二者的字面输出，恰好构成一对互逆矩阵（`spec/gl-matrix/mat4-spec.js:854-866` 与 `950-962`）：

```js
eye    = [0, 0, 1]
center/target = [0, 0, -1]
up     = [0, 1, 0]

// lookAt 的断言（spec 第 860-865 行）：
[1, 0, 0, 0,
 0, 1, 0, 0,
 0, 0, 1, 0,
 0, 0, -1, 1]          // 数学矩阵 = translate(0,0,-1) 的视图矩阵

// targetTo 的断言（spec 第 956-961 行）：
[1, 0, 0, 0,
 0, 1, 0, 0,
 0, 0, 1, 0,
 0, 0, 1, 1]           // 数学矩阵 = translate(0,0,+1) 的模型矩阵
```

`translate(0,0,+1)` 与 `translate(0,0,-1)` 互为逆变换——这正是两个函数组合关系的最小例证。

## 2. 共同的姿态几何：同一次构造产生同一组基

两个函数的前半段算法**逐行同构**（仅变量名 `center/target` 不同），都从同一个 `(eye, target, up)` 三元组构造三个单位向量。

### 2.1 视线轴 `z`：从目标指向观察位置（相机 +Z，后向）

`lookAt`（`src/mat4.js:1760-1767`）与 `targetTo`（`src/mat4.js:1837-1847`）：

```
z = normalize(eye − target) = (z0, z1, z2)
```

注意方向是 **eye 减 target**，不是 target 减 eye。在右手 GL 相机约定中，相机朝眼空间的 **−Z** 方向看，因此世界空间中"从目标回到眼睛"的方向 `z` 对应相机的 **+Z（后向轴）**；真正的前向（eye→target）是 `−z`。

### 2.2 右轴 `x`：`up × z`

`src/mat4.js:1769-1771` 与 `1849-1851`，展开为叉积：

```
x = normalize(up × z)
x0 = upy*z2 − upz*z1
x1 = upz*z0 − upx*z2
x2 = upx*z1 − upy*z0
```

以标准姿态 `eye=(0,0,1)`、`target=(0,0,-1)`、`up=(0,1,0)` 代入：`z=(0,0,1)`，`up × z = (1,0,0)`，即右轴 `+X`，符合右手系直觉。

### 2.3 上轴 `y`：`z × x`（正交化）

- `lookAt` 在 `src/mat4.js:1784-1798` 计算 `y = z × x` 并**再次归一化**（带 `if (!len)` 零向量守卫）。
- `targetTo` 在 `src/mat4.js:1865-1867` 把 `y = z × x` 的三个分量**直接写入**矩阵第 2 列，**不再归一化**（依赖 `z、x` 单位且正交时叉积长度本应为 1）。

由于 `x ⊥ z` 且二者单位，`y = z × x` 也是单位向量；并且

```
x × y = x × (z × x) = z (x·x) − x (x·z) = z
```

所以 `(x, y, z)` 构成**右手正交基**（`x×y=z`，基矩阵行列式 `+1`）。实测对规范用例调用 `mat4.determinant`，`V` 与 `M` 的行列式均为 `1`；500 组随机姿态下旋转块始终是严格旋转（`targetTo` 测试还断言 `mat4.getScaling === [1,1,1]`，`spec/gl-matrix/mat4-spec.js:901-904, 964-967`）。

### 2.4 方向语义的测试佐证

`spec/gl-matrix/mat4-spec.js:804-828` 的"looking down"用例：`eye=(0,0,0)`、`view/target=(0,-1,0)`（向世界 −Y 俯视）、`up=(0,0,-1)`。对 `lookAt` 的输出做 `vec3.transformMat4`（把方向/点按列向量乘矩阵）：

- 视线方向 `(0,-1,0)` → `(0,0,-1)`：目标落在眼空间 **−Z**（相机前方）；
- `up=(0,0,-1)` → `(0,1,0)`：上方向落在眼空间 **+Y**；
- `right=(1,0,0)` → `(1,0,0)`：右轴落在眼空间 **+X**。

这三条断言把"右手系 + 相机朝 −Z"的方向约定钉死在测试里。`targetTo` 同一用例（`spec/gl-matrix/mat4-spec.js:876-905`）则验证其矩阵列方向的摆放：同一世界视线向量经 `targetTo` 矩阵作用得到 `(0,0,1)`，与 `lookAt` 的 `(0,0,-1)` 正好差一个逆变换方向。

## 3. 列主序存储：同一组基的两种摆放

`src/mat4.js:3-4` 的文件头注释明确约定：

> Format: column-major, when typed out it looks like row-major. The matrices are being post multiplied.

gl-matrix 的 `mat4` 是长度 16 的数组，**列主序**存储：数学矩阵中第 `r` 行第 `c` 列的元素位于数组下标 `c*4 + r`。因此把数组按 4 个一组"横着写"出来时，字面顺序看起来像行主序，但每 4 个元素其实是数学矩阵的**一列**。

### 3.1 `lookAt` 写出的视图矩阵 `V`

对照写入代码 `src/mat4.js:1800-1815`，按数学矩阵（列向量约定）展开为：

```
V = ┌ x0  x1  x2   tx  ┐        tx = −(x0·ex + x1·ey + x2·ez) = −x·eye
    │ y0  y1  y2   ty  │        ty = −(y0·ex + y1·ey + y2·ez) = −y·eye
    │ z0  z1  z2   tz  │        tz = −(z0·ex + z1·ey + z2·ez) = −z·eye
    └  0   0   0    1  ┘
```

即旋转块 `R_V` 的**三行**分别是世界空间基向量 `xᵀ、yᵀ、zᵀ`。数组槽位对应关系：

| 数组下标 | 数学位置 | 内容 |
|---|---|---|
| `V[0],V[4],V[8]` | 第 0 行的 3 个旋转元素 | `x0, x1, x2`（x 基作为**行**） |
| `V[1],V[5],V[9]` | 第 1 行 | `y0, y1, y2`（y 基作为**行**） |
| `V[2],V[6],V[10]` | 第 2 行 | `z0, z1, z2`（z 基作为**行**） |
| `V[12],V[13],V[14]` | 最后一列（平移列） | `−x·eye, −y·eye, −z·eye` |
| `V[3],V[7],V[11],V[15]` | 最右/最底齐次行 | `0,0,0,1` |

它的变换含义是 `p_eye = R_V · (p_world − eye)`：先平移把眼睛移到原点，再用基矩阵把世界坐标分量换成沿相机轴的分量。验证：`vec3.transformMat4(eye, V) = (0,0,0)`（眼睛映射到眼空间原点），目标点映射到 `(0,0,−d)`（`d=|eye−target|`，正前方 −Z）。

### 3.2 `targetTo` 写出的模型矩阵 `M`

对照写入代码 `src/mat4.js:1861-1876`，同一组基被放到**列**上：

```
M = ┌ x0  y0  z0   ex ┐
    │ x1  y1  z1   ey │
    │ x2  y2  z2   ez │
    └  0   0   0    1  ┘
```

| 数组下标 | 数学位置 | 内容 |
|---|---|---|
| `M[0],M[1],M[2]` | 第 0 列 | `(x0,x1,x2)` = x 轴（世界方向） |
| `M[4],M[5],M[6]` | 第 1 列 | `(y0,y1,y2)` = y 轴 |
| `M[8],M[9],M[10]` | 第 2 列 | `(z0,z1,z2)` = z 轴 |
| `M[12],M[13],M[14]` | 最后一列 | `(ex,ey,ez)` = **eye 本身（世界坐标）** |

它的变换含义是 `p_world = M · p_local`：局部原点放在 `eye`，局部 `−Z`（`(0,0,−1)`）映射到 `−z = normalize(target−eye)`，即物体前向精确指向目标；局部 `+Y` 映射到正交化后的 `y`（尽量贴合 up），局部 `+X` 映射到 `x`（右侧）。

> 注意两个函数对**同一个向量**的槽位写法不同：例如 x 向量在 `lookAt` 里散落在 `out[0], out[4], out[8]`（数学第 0 行，步长 4），在 `targetTo` 里连续放在 `out[0], out[1], out[2]`（数学第 0 列）。按数组下标 `m[0..2]` 去读 `lookAt` 的"x 轴"是典型错误——那三个数其实是 `(x0, y0, z0)`，即三个基向量在世界 X 方向上的分量。

## 4. 组合关系：`targetTo` 的输出就是 `lookAt` 的逆

记 `R = [x y z]`（以三个基为**列**的 3×3 矩阵，即 `M` 的旋转块）。由于基正交归一，`R⁻¹ = Rᵀ`。于是：

```
V = ⎡ Rᵀ   −Rᵀ·eye ⎤        （lookAt：行是 xᵀ,yᵀ,zᵀ，平移 t_V = −Rᵀ e）
    ⎣ 0      1     ⎦

M = ⎡ R     eye   ⎤        （targetTo：列是 x,y,z，平移就是 eye）
    ⎣ 0      1     ⎦
```

直接做分块求逆：

```
V⁻¹ = ⎡ (Rᵀ)⁻¹   −(Rᵀ)⁻¹·(−Rᵀ e) ⎤ = ⎡ R   e ⎤ = M
      ⎣    0              1        ⎦   ⎣ 0   1 ⎦
```

因此在**非退化域**（`eye≠target` 且 `up` 不与视线轴平行）内，用相同的 `(eye, target, up)` 调用两个函数，得到的矩阵严格满足：

```
targetTo(out, eye, target, up)  ≈  invert(lookAt(...))
lookAt(...) · targetTo(...)     =  I
targetTo(...) · lookAt(...)     =  I
```

### 实测验证（直接运行 src 源码，Float64 数组）

- 规范用例 `eye=(0,0,1), target=(0,0,-1), up=(0,1,0)`：`M` 与 `mat4.invert(V)` **逐元素差为 0**，`V·M`、`M·V` 与单位矩阵差为 0；两个 flat 数组与 `mat4-spec.js` 的断言字面一致。
- 500 组随机 `eye/target/up`（剔除平行退化）：
  - `max |M − invert(V)| = 3.55e-15`（Float64）；
  - `max |V·M − I| = 5.0e-16`；
  - 以真实运行类型 `Float32Array`（`glMatrix.ARRAY_TYPE`，`src/common.js:8-9`）输出时，`max |M − invert(V)| = 9.54e-7`——这是 Float32 舍入量级，比较时应使用 `glMatrix.equals`/`EPSILON` 容差。
- 两个实现的微小差异来源：`lookAt` 对 y 又做了一次归一化（`src/mat4.js:1788-1798`），`targetTo` 没有；数学上等价，数值上只有舍入级差别。

这就是题目所说"同一组姿态还会被作为面向目标的模型矩阵继续组合"的代数基础：**观察矩阵与面向目标模型矩阵不是两套姿态，而是同一个刚体姿态的两个互逆视图**——一个是世界→眼的存放形式（基在行、平移在眼空间），一个是局部→世界的存放形式（基在列、平移在世界空间）。

## 5. 核心约束：平移与旋转必须来自同一个坐标空间构造

题目要求"目标点变化时不能让平移与旋转分属不同坐标空间"。阅读代码可以看到，gl-matrix 的做法是让**旋转块与平移列在同一次函数调用里、由同一组 `x,y,z` 一次性导出**：

- `lookAt` 的平移三个数 `out[12..14]` 是 `−(x·eye), −(y·eye), −(z·eye)`（`src/mat4.js:1812-1814`），用的正是写入旋转块的同一组基；
- `targetTo` 的平移 `out[12..14] = eye`（`src/mat4.js:1873-1875`），而 `eye` 同时参与了 `z = normalize(eye − target)` 的构造。

由此得到转换时必须遵守的坐标空间约束：

### 5.1 视图矩阵的平移列在**眼空间**，不是相机世界位置

`mat4.getTranslation(out, mat)` 只是机械地读取 `mat[12], mat[13], mat[14]`（`src/mat4.js:1134-1140`）。对一个 `lookAt` 矩阵调用它，拿到的是 `t_V = −Rᵀ·eye`（眼空间平移），**不是** `eye`。实测 `eye=[2,3,5]、target=[0,0,0]、up=[0,1,0]`（此时 `eye` 与 `z` 平行，`|eye|=√38≈6.164414`）：

```
getTranslation(lookAt V)   = [ 0, -0, -6.164414]   // t_V：眼空间平移
getTranslation(targetTo M) = [ 2, 3, 5]            // 世界中的相机位置
getTranslation(invert(V)) = [ 2, 3, 5]            // 求逆后才恢复 eye
vec3.transformMat4(eye, V) = [ 0, 0, 0]            // 眼睛在 V 下映射到原点
```

反方向的误用同样有明确后果：把 `lookAt` 的 `V` 直接当作模型矩阵喂给几何变换，局部原点 `(0,0,0)` 会落到 `t_V = (0,0,−6.1644)`，而不是相机位置 `(2,3,5)`——旋转方向也正好是反的（`V` 是世界→眼，直接当 `M` 用等于把逆变换当正变换）。

### 5.2 V ↔ M 的转换是"旋转转置 + 平移重算"的整体操作

对刚体 look-at 矩阵，手动转换公式为：

```
给定 V = [Rᵀ | t_V]（R 的行是 x,y,z；t_V = −Rᵀ e）：
  M 的旋转块 = (Rᵀ)ᵀ = R          （数学转置；在列主序数组上是 3×3 槽位的跨 stride 置换）
  M 的平移   = e = −R · t_V       （注意 R 与 t_V 的乘法方向，不能直接搬 V[12..14]）
```

但工程上**不应手工拼这个置换**，有两条可靠路径：

1. **同一三元组双调用**（推荐，姿态源唯一）：

   ```js
   mat4.lookAt(view, eye, target, up);      // 渲染用 V
   mat4.targetTo(model, eye, target, up);    // 面向目标的模型用 M
   ```

   两者共享同一份 `{eye, target, up}` 状态，目标变化时整体重算，天然保证平移与旋转同属一个姿态。

2. **只有一个矩阵时整体求逆**：`mat4.invert(out, a)`（`src/mat4.js:293-351`）对任意矩阵做完整伴随式/行列式求逆；当 `det === 0`（含 `NaN` 行列式）时**返回 `null`**（`src/mat4.js:328-330`），不会写入 `out` 的有效结果。对非退化 look-at 矩阵，`invert(V)` 数值上就是 `targetTo(...)`（第 4 节实测）。

需要特别注意：`mat4.getRotation`（`src/mat4.js:1179-1227`）+ `mat4.fromRotationTranslation` 的往返只会**重建你传入的那个矩阵自身的约定**——对 `V` 分解再重建得到的仍是 `V`（其四元数表示的是世界→眼旋转 `Rᵀ`），不会自动变成相机的世界朝向 `M`。要拿相机/物体的世界姿态，必须先 `invert(V)` 或直接 `targetTo`。

### 5.3 目标点变化时的正确更新方式

错误模式是"只更新一半"：例如目标移动后只重算 `targetTo` 的旋转列、却沿用旧矩阵的 `[12..14]` 平移；或从新 `lookAt` 取旋转块、从旧模型矩阵取位置。这样拼出的矩阵不再是任何刚体姿态（旋转正交性与平移方程被破坏），在层级组合和渲染中会出现"朝向对了但位置在另一个空间"的撕裂。正确做法是把姿态收敛为一个数据源（`eye / target / up`，或等价的 `position / forward / up`），每次目标变化都从该数据源**同时**生成 `V` 和 `M`（或生成一个后求逆得到另一个），并在调用前做退化校验（第 7 节）。

## 6. 非单位上方向（non-unit up）的处理

两个函数都**没有**对 `up` 本身做归一化，而是直接把原始 `up` 分量代入叉积（`src/mat4.js:1745-1747, 1769-1771` 与 `1833-1835, 1849-1851`）。这不影响结果，因为上方向只通过叉积的**方向**参与构造：

```
x = normalize(up × z)
```

若把 `up` 换成 `k·up`（`k > 0`），则 `(k·up) × z = k·(up × z)`，归一化后：

```
normalize(k·(up × z)) = normalize(up × z)
```

`k` 的长度因子被归一化完全消去；随后 `y = z × x` 只依赖归一化后的 `x`。因此 **`up` 可以是任意长度的非零向量**（`(0, 100, 0)`、`(0, 0.5, 0)` 与 `(0, 1, 0)` 等价），也不必预先单位化。

实测（`eye=[2,3,5]、target=[0.5,-1,0.25]`，非轴对齐 `up=(0.3,1,0.2)`），对 `k ∈ {1, 2, 7, 100, 0.5, 1e-4, 1e4}` 扫描：

```
max |V_k − V_1| ≤ 4.44e-16，max |M_k − M_1| ≤ 2.22e-16（Float64）
up=(0,7,0) 与 up=(0,1,0) 的 lookAt / targetTo 结果逐元素相等
```

两个边界需要知道：

- **`k` 为负**（`up` 反向）不等价：那会把 `x` 翻到另一侧、`y` 随之翻转，得到一个"上下颠倒"的合法但不同的姿态——`up` 的方向（而非长度）承载了朝向信息。
- **`up` 与 `z` 平行**（包括 `up=(0,0,0)`）时 `up × z = 0`，长度再大也救不回来，进入第 7 节的退化情形。

## 7. 退化目标向量与退化上方向的结果

代码对零向量做了部分防御（不会产生 `Infinity/NaN`），但**不做姿态兜底**，退化输入会产出奇异矩阵或身份矩阵。以下结果均为实际运行 src 源码得到。

### 7.1 `eye == center`（观察位置与目标重合）——`lookAt` 提前返回单位矩阵

`lookAt` 在构造任何基之前有一个分量级阈值短路（`src/mat4.js:1752-1758`）：

```js
if (Math.abs(eyex - centerx) < glMatrix.EPSILON &&
    Math.abs(eyey - centery) < glMatrix.EPSILON &&
    Math.abs(eyez - centerz) < glMatrix.EPSILON) {
  return identity(out);
}
```

其中 `glMatrix.EPSILON = 1e-6` 是**绝对**阈值（`src/common.js:7`），且三个分量用 `&&` 连接。实测 `eye=center=[3,4,5]` 时输出严格单位矩阵：

```
V = I = ┌ 1 0 0 0 ┐
        │ 0 1 0 0 │
        │ 0 0 1 0 │
        └ 0 0 0 1 ┘
```

后果与注意点：

- 眼睛位置 `[3,4,5]` **被完全丢弃**：单位视图矩阵等价于"相机在世界原点、朝 −Z"，而不是"相机在 `[3,4,5]`"。这是一个可逆（`det=1`）但语义跳变的兜底。
- 分量差 `(5e-7, -5e-7, 2e-7)`（每个分量都 `< 1e-6`）同样触发 identity。
- 该短路是**硬切换**：在阈值附近，`z = normalize(eye−center)` 的方向对微小差值极度敏感（目标几乎贴到眼睛时视线方向不稳定），库选择直接切到 identity 以避免抖动。
- `targetTo` **没有对应的重合守卫**（见 7.2），所以同一组重合参数下两个函数的关系在退化域断裂。

### 7.2 `eye == target` 传入 `targetTo`——旋转块全零的奇异矩阵

`targetTo` 对 `z` 的归一化是"长度平方 `len > 0` 才除"（`src/mat4.js:1841-1847`）：重合时 `len=0`，跳过归一化，`z` 保持初值 `(0,0,0)`（避免了 `1/0`）。随后 `x = up × z = 0`，其长度平方也是 0，同样跳过（`src/mat4.js:1853-1859`）；`y = z × x = 0`。实测 `eye=target=[3,4,5]、up=(0,1,0)` 的输出（数学矩阵）：

```
M = ┌ 0 0 0 3 ┐
    │ 0 0 0 4 │
    │ 0 0 0 5 │
    └ 0 0 0 1 ┘
```

- 上 3×3 全零，`det = 0`；`mat4.invert` 返回 **`null`**（`src/mat4.js:328`）。
- `vec3.transformMat4([1,2,3], M)` 结果为 `[3,4,5]`：所有点都被映射到平移列 `eye`，旋转信息彻底丢失。
- 若上游把这个 `M` 拿去 `multiply` 组合，结果会传播退化（子物体全部塌缩到同一位置）。

### 7.3 `up ∥ z`：俯视/仰视时上方向与视线轴共线

典型场景：相机在 `eye=[0,2,0]`、看 `target=[0,0,0]`（垂直向下看），却给 `up=[0,1,0]`——此时 `z = normalize(eye−target) = (0,1,0)` 与 up 平行，`up × z = 0`。

**`lookAt` 的结果**（实测，代码路径 `src/mat4.js:1773-1798` 的 `if (!len)` 把 x 置零、y 随之叉积为零并再次置零）：

```
V = ┌ 0 0 0  0 ┐      （列主序 flat:
    │ 0 0 0  0 │        [0,0,0,0, 0,0,1,0, 0,0,0,0, 0,0,-2,1]）
    │ 0 1 0 -2 │        lookAt 把 z 基写在数学第 2 行：z1=1 位于槽位 [6]，
    └ 0 0 0  1 ┘        平移 tz=−dot(z,eye)=−2 位于槽位 [14]
```

**`targetTo` 的结果**（实测）：

```
M = ┌ 0 0 0 0 ┐      （flat:
    │ 0 0 1 2 │        [0,0,0,0, 0,0,0,0, 0,1,0,0, 0,2,0,1]）
    │ 0 0 0 0 │
    └ 0 0 0 1 ┘
```

两个矩阵的旋转块都退化为只剩 `z` 基（3×3 旋转块秩为 1，整个 4×4 行列式为 0），`mat4.invert` 对二者都返回 `null`。`up=(0,0,0)` 是同一类退化（实测 `eye=[0,0,2],target=origin` 时两个 flat 分别为 `[0,0,0,0, 0,0,0,0, 0,0,1,0, 0,0,-2,1]` 与 `[..., 0,0,2,1]`，均可逆性检查为 `null`）。

对比：距离极小但**越过** EPSILON 阈值且 up 与 z 垂直时（`eye=[0,2e-6,0]、target=origin、up=(1,0,0)`），函数输出全部有限，`V·M = I` 误差为 0——问题只出在真正的零/平行，而非"小"本身。

### 7.4 退化域的转换关系与输入防护

| 输入情形 | `lookAt` 行为 | `targetTo` 行为 | 二者互逆？ |
|---|---|---|---|
| 正常非退化 | 正交视图矩阵，`det=1` | 正交模型矩阵，`det=1` | 是（数值误差级） |
| `eye==center`（或分量差全 `<1e-6`） | 返回 **identity**（可逆，位置丢失） | 旋转块全零奇异，`invert→null` | **否**（一个 I、一个奇异） |
| `eye==target` 但未走 lookAt 短路（直接调 targetTo） | — | 同上奇异矩阵 | 不适用 / 转换失败 |
| `up ∥ z` 或 `up=0` | x/y 置零的奇异矩阵，`invert→null` | x/y 为零的奇异矩阵，`invert→null` | 都不可逆 |
| 输入含 `NaN` | 不拦截，`NaN` 传播 | 同左 | 无定义 |

**落地建议**（摄像机系统应在调用 gl-matrix 之前完成）：

```js
const d = vec3.sub(tmp, eye, target);
const dist2 = vec3.squaredLength(d);
if (dist2 < 1e-12) {            // 目标与眼睛重合：保持上一有效姿态或显式重置
  return lastValidPose;         // 不要依赖 lookAt 的 identity 兜底来保留位置
}
const z = vec3.normalize(vec3.create(), d);
const x = vec3.cross(vec3.create(), up, z);
if (vec3.squaredLength(x) < 1e-12) {   // up 与视线共线：换备用上方向
  up = Math.abs(z[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]; // 俯视时改用 +X（或 +Z）
}
// 然后再调用 lookAt / targetTo；对 invert 的返回值做 null 检查
```

## 8. 视图矩阵与模型矩阵互相转换的约束清单

1. **列主序，不要转置上传**。`mat4` 数组下标是 `col*4+row`，与 WebGL `uniformMatrix4fv(loc, false, m)` 的 `transpose=false` 直接对应——gl-matrix 的布局就是 GL 期望的列主序，上传时**不要**再转置。从其他行主序库拿到的矩阵必须先做元素布局转换（或在上传时传 `true`，但那会影响 gl-matrix 自身的 `multiply/invert` 解读）。
2. **平移固定在最后一列**：`[12],[13],[14]` 是平移，`[15]` 恒为 1（这两个函数如此，`fromTranslation`、`getTranslation` 也按此约定）。但要区分这三个数所在的**坐标空间**：`lookAt` 的 `[12..14]` 是眼空间平移 `−Rᵀeye`；`targetTo`/模型矩阵的 `[12..14]` 是世界（或父级）空间位置 `eye`。
3. **转换必须整体进行**。对无缩放的 look-at 姿态，`M = V⁻¹` 等价于"旋转块数学转置 + 平移按 `e = −R·t_V` 重算"；在列主序数组里这不是一次简单的数组转置（齐次行 `[0,0,0,1]` 不参与平移置换）。优先 `mat4.invert` 或同三元组双调用；转换后用 `mat4.multiply` 验证 `V·M≈I`（容差按 Float32 取 ~1e-6）。
4. **旋转与平移同源**。`V` 的旋转行与平移列由同一组 `x,y,z` 导出；`M` 的旋转列与平移 `eye` 由同一三元组导出。目标点/眼睛/up 任一变化都要整体重建，禁止跨调用拼矩阵。
5. **乘法顺序 = 列向量约定**。`mat4.multiply(out, a, b)` 的源码公式（`src/mat4.js:480-483` 等）对应标准 `out = a · b`（列向量先作用 `b` 再作用 `a`）。层级组合是 `world = parent · local`；`mat4.rotate(out,a,...)` 也是 `out = a · Rot(axis,rad)`（`src/mat4.js:663-674`），即"在 `a` 之后再右乘局部旋转"。求逆时 `(A·B)⁻¹ = B⁻¹·A⁻¹`，顺序反转。
6. **刚体前提与缩放**。`lookAt/targetTo` 的输出是纯刚体（正交旋转 + 平移，列长 1、`det=1`），所以"逆 = 转置旋转块 + 重算平移"成立。若组合链中加入了非均匀缩放（`fromRotationTranslationScale` 等），通用 `mat4.invert` 仍能正确互转，但旋转块转置不再等于逆，且着色器的法线矩阵需要单独用 `mat3` 逆转置处理。
7. **精度与类型**。`mat4.create()` 默认产出 `Float32Array`；本分析的代数关系在 Float64 下误差 ~1e-15，在 Float32 下互逆偏差最大约 `9.5e-7`（500 组随机实测）。判定矩阵相等用 `glMatrix.equals`（默认容差 `EPSILON=1e-6`，`src/common.js:67`）而非 `===`。
8. **退化先于转换处理**。`invert` 对奇异矩阵返回 `null` 且不保证写出有效结果；不要对 `7.2/7.3` 的输出继续求逆或组合。

## 9. 同一姿态作为面向目标模型矩阵的继续组合

`targetTo` 产出的 `M` 是标准的局部→世界刚体矩阵，因此可以像任何 model 矩阵一样进入组合链。

### 9.1 与父级/场景层级组合

设父级（摄像机机架、节点）变换为 `P`（例如 `P = translate(10,0,0) · rotateY(0.6)`），面向目标的姿态在**父级空间**中由 `eyeL/targetL/upL` 经 `targetTo` 得到 `W`，则世界模型矩阵为：

```
M_world = P · W          // mat4.multiply(Mworld, P, W)，父在左
```

实测该组合的朝向正确性：`M_world` 把局部前向 `(0,0,-1)`（方向分量，不取平移）映射为 `(-0.564642, 0, -0.825336)`，与把 `eyeL/targetL` 经 `P` 变换到世界后得到的 `normalize(eyeW − targetW)` 方向 `(-0.564642, 0, -0.825336)` 完全一致（最大差 `1.1e-16`；其中 `eyeW=(11.129285,0,1.650671)`、`targetW=(10,0,0)`）。

### 9.2 摄像机本身挂在层级下时，视图矩阵的两条等价路径

- 路径 A（先组合再求逆）：`V_world = invert(M_world) = invert(P·W) = invert(W)·invert(P)`；
- 路径 B（把三元组变换到世界，再直接 `lookAt`）：点 `eye/target` 用 `vec3.transformMat4` 经 `P`（隐式 w=1，含平移）变换；方向 `up` 只用 `P` 的旋转部分（`P` 的平移列为 `(10,0,0)` 时用其旋转矩阵 `R` 即可）变换，然后 `mat4.lookAt(V, eyeW, targetW, upW)`。

实测两条路径结果最大差 `8.88e-16`，且 `invert(P·W)` 与 `invert(W)·invert(P)` 逐元素差为 0。这给了摄像机系统一个稳定的架构选择：

- **单一姿态源 + 双产物**：每帧从 `{eye, target, up}` 生成 `V`（上传 view uniform）和 `M`（作为相机/锚点物体的 model，继续与父级、局部偏移、动画相乘）；
- 或**只维护模型姿态** `M = targetTo(...)`，渲染前 `V = invert(M)`（注意检查 `null`）；在有父级时维护局部 `W`，`M_world = P·W`，`V = invert(M_world)`。

两条路线都保证"观察用的旋转/平移"与"模型组合用的旋转/平移"是同一姿态的互逆表达，不会出现目标点变化后平移与旋转错位到不同坐标空间的问题。

### 9.3 渲染接入要点

```js
// 列主序直接上传，false = 不转置
gl.uniformMatrix4fv(locView, false, view);
gl.uniformMatrix4fv(locModel, false, modelWorld);
// 若还有投影：VP = projection * view（投影在左、视图在右），
// 顶点：clip = projection * view * model * vec4(position, 1)
```

注意 `projection * view * model` 的左乘顺序与第 8.5 节一致；`lookAt` 只负责 `view`，不包含投影。

## 10. 结论

- `src/mat4.js` 中 `lookAt` 与 `targetTo` 是**同一个右手观察姿态的两种矩阵存放形式**：前者是世界→眼的视图矩阵（基向量按行构成旋转块，平移列 `−Rᵀeye` 在眼空间），后者是局部→世界的面向目标模型矩阵（基向量按列构成旋转块，平移列 `eye` 在世界空间）；在非退化域二者互为逆矩阵，实测在 Float64 下吻合到 `1e-15`、Float32 下约 `1e-6`。
- 稳定性来自"三元组 → 同一组正交基 → 旋转与平移在一次构造中同时写出"。摄像机系统应以 `(eye, target, up)` 为唯一姿态数据源，目标变化时整体重建 `V` 与 `M`（或其一加 `invert`），并按父级顺序 `P·W` 组合模型、按 `invert(P·W)` 或世界空间三元组生成视图。
- `up` 的长度无关紧要（归一化叉积消去长度），但方向不能与视线轴平行；重合目标与共线 up 会触发库内的 identity 短路或零旋转奇异矩阵，且退化域内两个函数不再互逆、`invert` 返回 `null`——这些必须在调用前校验并准备备用 up / 保持上一有效姿态。
- 所有转换都受列主序（`col*4+row`、平移在 `[12..14]`、GL 上传不转置）和列向量乘法顺序（`multiply = a·b`、求逆反序）约束；跨坐标空间搬运平移（把 `lookAt` 的 `[12..14]` 当世界位置，或把 `V` 直接当 `M` 组合）是本关系中最主要的错位风险。

---

## 附：本分析引用的关键源码位置

| 内容 | 位置 |
|---|---|
| `lookAt` 完整实现（重合短路、z/x/y 构造、列主序写入） | `src/mat4.js:1740-1818` |
| `targetTo` 完整实现（无重合守卫、基按列写入、平移=eye） | `src/mat4.js:1829-1878` |
| `invert`（det 为 0 返回 `null`） | `src/mat4.js:293-351`（判定在 `328-330`） |
| `multiply`（`out = a·b` 的列主序公式） | `src/mat4.js:457-510` |
| `rotate`（`out = a · Rot`） | `src/mat4.js:612-684` |
| `getTranslation`（只读 `[12..14]`） | `src/mat4.js:1134-1140` |
| `getRotation` / `fromRotationTranslation` 往返约定 | `src/mat4.js:1052`、`1179-1227` |
| 文件头列主序约定说明 | `src/mat4.js:3-4` |
| `EPSILON = 1e-6`、`ARRAY_TYPE = Float32Array` | `src/common.js:7-9` |
| `transformMat4`（点 w=1、透视除法） | `src/vec3.js:505-515` |
| 两函数成对字面量与方向语义测试 | `spec/gl-matrix/mat4-spec.js:798-968` |

验证复现：在仓库根目录用 Node 直接导入 `src/mat4.js` / `src/vec3.js` 执行随机姿态与退化用例即可复现文中数值；仓库测试 `npm test`（mocha + `@babel/register`）当前为 1298 passing / 1 pending。
