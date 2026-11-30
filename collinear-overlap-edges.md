# 共线重叠边段的半边归并：libtess2 源码排查

本文针对 libtess2（GLU tesselator 的 Eric Veach 扫描线算法）排查**共线（collinear）且部分重叠的边段**在扫描线处理中的分割（split）、拼接（splice）与半边归并（merge）全过程，回答两个核心问题：

1. 沿扫描线追踪时，部分重叠的边在分割和拼接后**如何传递绕数（winding number）**；
2. 如何用**内/外面标签（inside flag）**与**零长半边（zero-length half-edge）**解释重叠归并前后的拓扑差异。

---

## 1. 数据结构与不变量基础

### 1.1 半边结构与绕数字段

`Source/mesh.h:134-147` 的 `TESShalfEdge` 是基于 Guibas-Stolfi 四边（quad-edge）结构的半边：

- `Sym`：同一条无向边的反向半边；
- `Onext`：绕原点（Org）逆时针的下一条半边；
- `Lnext`：绕左面（Lface）逆时针的下一条半边；
- `winding`：**从右面（Rface）穿过该半边到左面时绕数的增量**（`mesh.h:144` 注释）。

轮廓录入时（`Source/tess.c:989-995`）每条边被赋初值：

```c
e->winding     = tess->reverseContours ? -1 : 1;   /* CCW 轮廓内部 +1 */
e->Sym->winding = tess->reverseContours ? 1 : -1;
```

即每条原始轮廓边携带 ±1 的"绕数流"，重叠归并的全部语义就是**这些 ±1 在半边上的分裂复制与代数和**。

### 1.2 扫描线不变量

`Source/sweep.c:54-82` 的注释给出三组不变量，与共线重叠直接相关的有：

- 边字典中相邻边满足 `EdgeLeq(e1,e2)`；若互相 `EdgeLeq` 成立则两边**共享端点**（共线重叠边归并后必须满足这一点）；
- **字典中不允许零长边**（"no edge e has zero length"）；
- 已处理网格中**任意两顶点坐标不同**（"no two processed vertices have identical coordinates"）——这正是 `SpliceMergeVertices` 存在的原因；
- 每个 "inside" 区域关于 `VertLeq` 单调。

### 1.3 活动区域与绕数累计

每个活动区域 `ActiveRegion`（`sweep.h`）记录 `eUp`（区域上边界，规范方向为**从右向左**）、`windingNumber`（区域内绕数）、`inside`（按 windingRule 判定）、`fixUpperEdge`（临时边标记）。区域绕数由 `ComputeWinding`（`sweep.c:248-252`）自上而下累计：

```c
reg->windingNumber = RegionAbove(reg)->windingNumber + reg->eUp->winding;
reg->inside = IsWindingInside( tess, reg->windingNumber );
```

即**绕数沿字典从上往下做前缀和**，每穿过一条半边就加上它的 `winding`。这就是"沿扫描线传递绕数"的总机制：半边上的 `winding` 是局部增量，区域上的 `windingNumber` 是累计值，`inside` 是累计值经 `IsWindingInside`（`sweep.c:226-245`，支持 ODD/NONZERO/POSITIVE/NEGATIVE/ABS_GEQ_TWO 五种规则）的布尔化。

---

## 2. 共线部分重叠边的处理时序

设两条共线边 A=[0,10]、B=[3,7]（同一水平线上，部分重叠）。扫描线自左向右（`sweep.c:1293-1298`，事件按 `(s,t)` 字典序从优先队列取出）。

### 阶段 0：扫描前清理

`RemoveDegenerateEdges`（`sweep.c:1172-1204`）先删除输入中已存在的零长边（`VertEq(e->Org, e->Dst)`）和边数 <3 的退化轮廓，保证进入扫描的网格满足不变量。

### 阶段 1：同坐标顶点合并

主循环（`sweep.c:1303-1324`）对每个事件点，先把优先队列中**所有坐标相同的顶点**用 `SpliceMergeVertices`（`sweep.c:401-409`，本质是 `tessMeshSplice` 合并两个顶点环）合并成一个顶点，再调用 `SweepEvent`。注释（`sweep.c:1308-1321`）明确指出：若两条完全相同的边属于不同轮廓而不先合并顶点，分别处理时算出的交点可能有数值差异，留下"两条边之间的细小缝隙"。**顶点合并是共线边归并的前置条件**——它保证重叠段的端点在拓扑上是同一个顶点。

### 阶段 2：落在边上的事件点 → 分割

扫描到 x=3（B 的左端点）时，该顶点位于已处理的边 A 上。`ConnectLeftVertex`（`sweep.c:963`）用 `EdgeSign(eUp->Dst, vEvent, eUp->Org) == 0` 检测到共线，转入 `ConnectLeftDegenerate`（`sweep.c:903-960`）：

```c
/* General case -- splice vEvent into edge e which passes through it */
tessMeshSplitEdge( tess->mesh, e->Sym );
tessMeshSplice( tess->mesh, vEvent->anEdge, e );
SweepEvent( tess, vEvent );  /* 递归处理 */
```

`tessMeshSplitEdge`（`Source/mesh.c:454-474`）把 A 分成 A1=[0,3]、A2=[3,10]，**关键在绕数传递**：

```c
eNew->winding     = eOrg->winding;      /* copy old winding information */
eNew->Sym->winding = eOrg->Sym->winding;
```

分割是**复制**：两段各携带原边的 ±1，重叠与否在此刻还看不出来。

### 阶段 3：同斜率边拼接 → 半边归并

B 的右行边通过 `AddRightEdges`（`sweep.c:329-398`）插入字典。插入后立刻对每对相邻右行边调用 `CheckForRightSplice`（`sweep.c:450-509`）：它检查区域上下边（eUp=A2，eLo=B 的 Sym）在左端点处是否可区分。对共线且共享原点的两条边，`EdgeSign(...) == 0`，于是：

- 若两端点坐标相同但不是同一顶点：`pqDelete` 后 `SpliceMergeVertices` 合并顶点（`sweep.c:491-495`）；
- 返回 TRUE 后，`AddRightEdges` 执行归并（`sweep.c:382-386`）：

```c
if( ! firstTime && CheckForRightSplice( tess, regPrev )) {
    AddWinding( e, ePrev );              /* 绕数累加 */
    DeleteRegion( tess, regPrev );
    tessMeshDelete( tess->mesh, ePrev ); /* 删除被归并的半边 */
}
```

其中 `AddWinding`（`sweep.c:90-91`）**对称地累加两个方向的半边**：

```c
#define AddWinding(eDst,eSrc)  (eDst->winding += eSrc->winding, \
    eDst->Sym->winding += eSrc->Sym->winding)
```

归并是**累加**：重叠段 [3,7] 上只剩一条边，其 winding 为两条原始边 winding 的代数和（同向 ±2，反向 0），`Sym` 侧同步保持反对称。

### 阶段 4：退化双边环的清扫

`WalkDirtyRegions`（`sweep.c:722-806`）在每次字典变化后恢复不变量。末尾（`sweep.c:798-804`）处理共线归并的终极形态——**两条边的 Org 与 Dst 完全重合**（重叠段两端都对齐，或经顶点合并后重合）：

```c
if( eUp->Org == eLo->Org && eUp->Dst == eLo->Dst ) {
    /* A degenerate loop consisting of only two edges -- delete it. */
    AddWinding( eLo, eUp );
    DeleteRegion( tess, regUp );
    tessMeshDelete( tess->mesh, eUp );
    regUp = RegionAbove( regLo );
}
```

这等价于阶段 3 的归并，但发生在"脏区域"巡查中：两条方向相反、端点相同的半边构成一个零面积的双边环，删除其一、绕数并入另一。

### 阶段 5：扫描后清理

`RemoveDegenerateFaces`（`sweep.c:1248-1280`）删除扫描中由 splice 产生的**两条边的退化面**（注释说明：`FinishLeftRegions` 拼接临时边、`CheckForLeftSplice` 拼接已处理边时会产生，且当时删除"非常危险"，因为上层栈还持有指针）：

```c
if( e->Lnext->Lnext == e ) {   /* A face with only two edges */
    AddWinding( e->Onext, e );
    tessMeshDelete( tess->mesh, e );
}
```

同样先 `AddWinding` 再删除——**绕数守恒贯穿所有删除路径**。

---

## 3. 问题一：部分重叠边在分割与拼接后如何传递绕数

综合上述代码路径，绕数传递遵循三条规则：

| 操作 | 代码位置 | 绕数行为 |
|---|---|---|
| 分割 `tessMeshSplitEdge` | `mesh.c:470-471` | **复制**：两段各得原 winding（±1） |
| 顶点合并 `SpliceMergeVertices` | `sweep.c:401-409` | **不动**：只合并顶点环，半边 winding 不变 |
| 归并 `AddWinding` + `tessMeshDelete` | `sweep.c:90-91, 382-386, 798-804, 1273-1277` | **累加**：存活边 winding += 被删边 winding（Sym 同步） |

沿扫描线的完整传递链（以 A=[0,10]、B=[3,7] 同向为例）：

1. **录入**：A、B 各段 winding=+1（Sym 为 −1）。
2. **x=3 分割**：A → A1[0,3]（+1）、A2[3,10]（+1）。绕数总量不变。
3. **x=3 归并**：B 与 A2 共线同原点，`CheckForRightSplice` 成立，`AddWinding(A2, B)` → 重叠段 [3,7] 成为单条边，winding=+2；B 的半边被 `tessMeshDelete` 删除。非重叠段 [0,3]、[7,10] 保持 +1。
4. **区域累计**：`ComputeWinding`/`AddRightEdges`（`sweep.c:375-376` 用 `reg->windingNumber = regPrev->windingNumber - e->winding` 自上而下递推）使重叠段下方区域的 `windingNumber` 比非重叠段下方多 1。
5. **写回面**：区域闭合时 `FinishRegion`（`sweep.c:255-270`）把 `reg->inside` 复制到 `f->inside`——绕数信息至此从"边字典上的前缀和"物化为"面上的内外标签"。

**反向重叠**（B 方向与 A 相反）时，B 在字典中的规范方向半边 winding 为 −1，归并后重叠段 winding = +1 + (−1) = **0**。winding=0 的边两侧区域 `windingNumber` 相同、`inside` 相同，该边在拓扑上不再是边界（见第 4 节）。

**不变式**：整条传递链上，任意垂直于扫描方向的截线穿过所有半边的 winding 代数和守恒——分割（1→1+1 的两段串联）与归并（1+1→2 或 1+(−1)→0）都不改变截面上的总绕数，这正是多边形内外判定在归并前后保持正确的代数原因。

---

## 4. 问题二：内外面标签与零长半边解释的拓扑差异

### 4.1 内外面标签（inside flag）

- 扫描期间，面结构随 splice/split 不断变化，`inside` 无法提前确定；`MakeFace`（`mesh.c:153-183`）仅把新面的 `inside` 从旧面**复制**作为权宜。
- 区域闭合时 `FinishRegion`/`FinishLeftRegions`（`sweep.c:255-326`）才把 `reg->inside` 提交到 `f->inside`。`CheckForLeftSplice` 中分裂出的新面也立即打上 `regUp->inside`（`sweep.c:550, 559`）。
- 扫描结束后：
  - `tessMeshDiscardExterior`（`tess.c:523-535`）`tessMeshZapFace` 所有 `!inside` 的面，外部区域从数据结构中消失；
  - `tessMeshSetWindingNumber`（`tess.c:545-567`）按 `Lface->inside != Rface->inside` 重新判定边界边，把 winding 归一化为 ±value；`keepOnlyBoundary=TRUE`（TESS_BOUNDARY_ONLY 模式）时直接删除两侧同内外性的边。

**拓扑差异的解释**：重叠段归并后，其 winding 决定两侧区域的 `windingNumber` 是否跨越 `IsWindingInside` 的阈值，从而决定两侧面的 `inside` 是否不同：

- **同向重叠**（winding=±2）：在 NONZERO/ODD 规则下，winding 从 0→2 与 0→1 一样使内侧为 inside，拓扑上等价于"加厚的边界"，输出无差异；但在 POSITIVE/NEGATIVE/ABS_GEQ_TWO 规则下，±2 会改变 `inside` 的取值（如 ABS_GEQ_TWO 下 winding=1 的区域是 outside、winding=2 才是 inside），**同一段重叠边在不同规则下产生不同的内外划分**。
- **反向重叠**（winding=0）：两侧 `inside` 相同，`tessMeshSetWindingNumber` 把该边 winding 置 0 或在 boundary-only 模式下删除它——两条轮廓的重叠段在拓扑上**互相抵消**，如同异或（这正是 ODD 规则下反向重叠产生"镂空"的机制）。

### 4.2 零长半边（zero-length half-edge）

零长半边指 `VertEq(e->Org, e->Dst)` 的半边，它在共线归并中以三种方式参与拓扑变化：

1. **预防性清除**：`RemoveDegenerateEdges`（`sweep.c:1185-1202`）在扫描前删除零长边——先 `SpliceMergeVertices` 收缩其 Org，再 `tessMeshDelete` 使边成为自环后移除；不足 3 条边的轮廓整体删除。这维护了"字典中无零长边"的不变量，使 `EdgeLeq` 的斜率比较永远不会遇到 0/0 型的退化方向。
2. **归并的瞬时产物**：`SpliceMergeVertices` 把坐标相同的两个顶点合并后，原来连接这两点的边瞬间变为零长边。共线重叠段的端点对齐正是靠这一步完成的——**零长半边是"几何上重叠"转化为"拓扑上同一顶点"的中间态**。它不在字典中存活，而是立刻被阶段 3/4 的归并逻辑（`CheckForRightSplice` 的顶点合并分支、`WalkDirtyRegions` 的双边环分支）吸收。
3. **拓扑差异的载体**：重叠段两端是否精确对齐（端点是否经合并成为同一顶点）决定了走哪条归并路径：
   - 端点对齐 → `eUp->Org == eLo->Org && eUp->Dst == eLo->Dst`，走 `WalkDirtyRegions` 双边环删除，重叠段完全归并为一条边；
   - 端点未对齐（部分重叠）→ 先由 `ConnectLeftDegenerate`/`CheckForIntersect` **分割**出对齐的子段（分割点处产生新顶点，插入优先队列，`sweep.c:711`），再在下一事件点归并。

   两种路径的最终绕数结果相同（守恒），但**产生的顶点/面划分不同**：部分重叠会留下分割点顶点和更细的面片，这就是"相同几何、不同拓扑输出"的来源。`DeleteRegion` 中的断言（`sweep.c:142-148`，`fixUpperEdge` 的临时边必须 winding==0 才能删除）进一步保证：携带非零绕数的真实边绝不会被当作临时零绕数边误删——零绕数成为"可安全删除的拓扑假象"（临时边、退化环、抵消的重叠段）的统一判据。

---

## 5. 关键代码位置索引

| 功能 | 文件：行 |
|---|---|
| 半边 winding 语义 | `Source/mesh.h:144-145` |
| 轮廓边 winding 初始化 ±1 | `Source/tess.c:989-995` |
| 分割复制 winding | `Source/mesh.c:454-474`（`tessMeshSplitEdge`） |
| `AddWinding` 宏（归并累加） | `Source/sweep.c:87-91` |
| 同坐标顶点合并 | `Source/sweep.c:401-409`（`SpliceMergeVertices`）、`1303-1324`（主循环） |
| 共线事件点分割 | `Source/sweep.c:903-960`（`ConnectLeftDegenerate`） |
| 同斜率边拼接/归并 | `Source/sweep.c:450-509`（`CheckForRightSplice`）、`329-398`（`AddRightEdges`） |
| 双边退化环归并 | `Source/sweep.c:798-804`（`WalkDirtyRegions`） |
| 区域绕数前缀和 | `Source/sweep.c:248-252`（`ComputeWinding`）、`375-376` |
| inside 写回面 | `Source/sweep.c:255-270`（`FinishRegion`） |
| 扫描前零长边清理 | `Source/sweep.c:1172-1204`（`RemoveDegenerateEdges`） |
| 扫描后退化面清理 | `Source/sweep.c:1248-1280`（`RemoveDegenerateFaces`） |
| 外部面删除 / 边界重归一化 | `Source/tess.c:523-535`、`545-567` |
| 扫描线不变量注释 | `Source/sweep.c:54-82` |
