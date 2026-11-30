# 扫描事件与多扇区相接：libtess2 源码分析报告

本文回答两个问题：

1. **多条边只在一个端点相遇**（同一个扫描事件 `tess->event`）时，`ActiveRegion`
   （活动区域，即扫描线与多边形相交得到的区间）是怎样、按什么次序被拆除和重建的；
2. 如何**按顶点周围的面扇区（face sector）**判断是否把两个本应独立的内部区域
   错误地连成了一个，以及多扇区相接时**哪些邻接关系可以成立**。

引用格式为 `文件:起止行`，均指本仓库当前版本（`Source/`、`Include/`、`alg_outline.md`）。
第 5 节的实测数据来自仓库内未跟踪的临时校验程序 `.analysis/`，不修改库源码。

---

## 0. 结论摘要

- 一个事件点上的所有半边构成一个**扇（fan）**：`e0, e1 = e0->Onext, …`。
  扇区 `Si`（`ei` 与 `ei+1` 之间）的左侧面就是 `ei->Lface`；两个相邻扇区是否属于
  同一个面，取决于它们之间那条半边是否为**桥**（`Lface == Rface`）。
- 事件处理严格**先左后右**两阶段（`alg_outline.md:118-148`）：
  1. 左侧（left-going、已在字典中的边）由 `FinishLeftRegions()` **自上而下**
     逐个 `FinishRegion()` 拆掉；
  2. 右侧（right-going、以事件为原点的边）由 `AddRightEdges()` 沿 `Onext`
     （逆时针）逐条插入，插入锚点取 `regUp` 的字典节点，随后**自上而下**沿字典
     重算绕数并 relink 顶点环；最后 `WalkDirtyRegions()` **自下而上**做相交/修复。
- 字典中的**全序**由 `EdgeLeq()` 定义。当两条边的 `Dst` 都等于事件点时按**斜率**
  排序（`sweep.c:117-127`）；右侧边以 `Sym` 形式入字典，使 `eUp->Dst == event`，
  于是多条出边之间的次序就由这条规则决定。
- 方向相同（数值上不可区分）的两条出边会在 `AddRightEdges()` 的重算循环中被
  `CheckForRightSplice()` 识别，`AddWinding()` 合并、`DeleteRegion()` +
  `tessMeshDelete()` 删掉一条；两个**坐标完全相同的顶点**还会合并成一个事件
  （`sweep.c:1303-1326`）。
- **误连判据**：在某顶点 `v` 的扇区环中，若**同一个内部面出现两段及以上互不相邻
  的 run**（等价地：该内部面的环上重复出现 `v`），则两个内部楔形只经由点 `v`
  被并入同一个 loop，这是误连。外部面出现多段 run 是正常的，不算误连。
- **可成立的邻接**：内部–内部点接触必须是**不同内部面**各自占一个连续扇区；
  内部–内部共边只能是 `winding == 0` 的切分边；内部–外部共边是 `±1`；
  外部–外部共边是桥（`winding == 0`，输出时丢弃）；同向出边/重合边必须合并。
- 实测：19 组构造用例 × 4 条 winding rule，以及约 26.7 万个采样点的随机覆盖测试，
  内部面多 run 计数为 0，输出覆盖与独立绕数计算的不一致为 0。

---

## 1. 数据结构回顾

### 1.1 半边、面与 loop

`mesh.h:43-107` 说明半边结构：`Sym`（对边）、`Onext`（绕原点 CCW 下一条）、
`Lnext`（绕左面 CCW 下一条）、`Lface`（左侧面）、`winding`（从右面跨到左面时
绕数的变化量）。下面的宏是全部代码的导航基础（`mesh.h:149-157`）：

```c
#define Rface   Sym->Lface
#define Dst     Sym->Org
#define Oprev   Sym->Lnext      /* 绕原点 CW 前一条 */
#define Lprev   Onext->Sym
#define Dprev   Lnext->Sym
#define Rprev   Sym->Onext
#define Dnext   Rprev->Sym
#define Rnext   Oprev->Sym
```

关键限制见 `mesh.h:92-97`：

> 所谓 “face” 实际只是一个 loop；面可以由多于一个 loop 组成（即非单连通），
> 但数据结构中并没有记录 loop 之间的归属关系。

这正是第 4 节误连判据的根源：**同一个 `TESSface` 可以在同一顶点的扇区里出现多次**。

### 1.2 活动区域与字典

`ActiveRegion` 表示“扫描线上一对相邻边之间的区间”（`sweep.h:56-72`）：

```c
struct ActiveRegion {
    TESShalfEdge *eUp;     /* 上边，方向从右到左（右端点在先） */
    DictNode *nodeUp;
    int windingNumber;     /* 该区间内部的绕数 */
    int inside;            /* 是否落在多边形内部 */
    int sentinel, dirty, fixUpperEdge;
};
```

字典是按键排序的双向链表（`dict.h:45-58`），`dictInsertBefore()` 从给定节点
向前回溯，插到第一个满足 `leq(prev, new)` 的位置（`dict.c:72-90`）。
`dictSearch()` 返回第一个 `key >= 查找键` 的节点（`dict.c:100-110`）。

### 1.3 绕数

输入轮廓的每条边被赋予 `±1`（`tess.c:989-995`）：

```c
e->winding     = tess->reverseContours ? -1 : 1;
e->Sym->winding = tess->reverseContours ?  1 : -1;
```

`winding` 的语义（`tess.h:144-145`）是：**从该半边的右面跨到左面时绕数的变化量**。
所以沿顶点扇区逆时针走，第 `i` 个扇区的绕数满足

```
w(S_i) = w(S_{i-1}) + e_i->winding ,      sum_i e_i->winding = 0
```

（环是闭合的，绕数必须回到起点；第 5 节用这条恒等式做校验。）

---

## 2. 字典全序与“同端点”排序

`EdgeLeq(reg1, reg2)` 回答“`e1` 在 `e2` 下方吗”（`sweep.c:97-137`）：

```c
if (e1->Dst == event) {
    if (e2->Dst == event) {
        /* 两条右向边都汇于事件点：按斜率排序 */
        if (VertLeq(e1->Org, e2->Org))
            return EdgeSign(e2->Dst, e1->Org, e2->Org) <= 0;
        return EdgeSign(e1->Dst, e2->Org, e1->Org) >= 0;
    }
    return EdgeSign(e2->Dst, event, e2->Org) <= 0;
}
if (e2->Dst == event)
    return EdgeSign(e1->Dst, event, e1->Org) >= 0;
/* 一般情形：分别求两条边在事件 s 处的 t 值 */
t1 = EdgeEval(e1->Dst, event, e1->Org);
t2 = EdgeEval(e2->Dst, event, e2->Org);
return t1 >= t2;
```

要点：

- 右侧边插入时用的是 `e->Sym`（`sweep.c:351`），所以字典里的 `eUp->Dst == event`，
  多扇区处的多条出边正好走 `sweep.c:117-127` 的**斜率比较**分支；
- `EdgeSign` 在本仓库被定义为 `tesedgeEval`（`geom.h:52-56`），计算稳定，
  因此“同斜率”判定与排序一致；
- 左侧边的 `eUp->Dst` 已处理（在事件左侧），走一般分支 `EdgeEval`。

`alg_outline.md:162-172` 把这两条写成字典不变量：相邻两条边在任意合法扫描位置
满足 `EdgeLeq`；若反向也满足，则二者共享端点。

---

## 3. 单个事件的处理次序（问题 1）

### 3.1 事件入口：先分类

`SweepEvent()`（`sweep.c:1034-1084`）先绕过事件点的边环，找第一条有
`activeRegion` 的边：

```c
e = vEvent->anEdge;
while (e->activeRegion == NULL) {
    e = e->Onext;
    if (e == vEvent->anEdge) {
        ConnectLeftVertex(tess, vEvent);   /* 所有边都向右：最左顶点 */
        return;
    }
}
```

分三种情况：

| 事件点类型 | 判定 | 入口 |
|---|---|---|
| 只有右向边（最左端点） | 边环上没有任何 `activeRegion` | `ConnectLeftVertex`（`sweep.c:963-1031`） |
| 同时有左向与右向边 | 找到 `activeRegion` | 标准两阶段（下文 3.2/3.3） |
| 只有左向边（最右端点） | 两阶段后 `eBottomLeft->Onext == eTopLeft` | `ConnectRightVertex`（`sweep.c:809-892`） |

此外，`ConnectLeftDegenerate`（`sweep.c:903-960`）处理“事件点恰好落在已处理
边/顶点上”的退化情形：把 `vEvent` splice 进那条边后**递归**调用 `SweepEvent`
（`sweep.c:932-933`），从而转入标准两阶段。

### 3.2 阶段 A：左侧区域自顶向下拆除

```c
regUp = TopLeftRegion(tess, e->activeRegion);   /* sweep.c:1067 */
reg   = RegionBelow(regUp);                     /* sweep.c:1069 */
eTopLeft    = reg->eUp;                         /* sweep.c:1070 */
eBottomLeft = FinishLeftRegions(tess, reg, NULL);/* sweep.c:1071 */
```

- `TopLeftRegion()`（`sweep.c:169-189`）从某条入射边所在区域向上走
  `RegionAbove`，直到上边的 `Org` 不再等于事件点；期间顺带修复
  `fixUpperEdge` 临时边（`sweep.c:182-187`）。于是 `regUp` 是“事件点左向边
  簇”的正上方区域。
- `FinishLeftRegions()`（`sweep.c:273-326`）**自上而下**走 `RegionBelow`：

```c
regPrev = regFirst;  ePrev = regFirst->eUp;
while (regPrev != regLast) {
    regPrev->fixUpperEdge = FALSE;
    reg = RegionBelow(regPrev);
    e   = reg->eUp;
    if (e->Org != ePrev->Org) {         /* 上边链不再经过事件点 */
        if (!reg->fixUpperEdge) { FinishRegion(regPrev); break; }
        /* 否则用 tessMeshConnect + FixUpperEdge 换掉临时边 */
    }
    /* 必要时 relink，使 ePrev->Onext == e */
    if (ePrev->Onext != e) {
        tessMeshSplice(mesh, e->Oprev, e);
        tessMeshSplice(mesh, ePrev, e);
    }
    FinishRegion(regPrev);              /* 可能改变 reg->eUp */
    ePrev = reg->eUp;  regPrev = reg;
}
```

`FinishRegion()`（`sweep.c:255-270`）做三件事：

```c
f->inside = reg->inside;   /* 把 inside 标志抄给面 */
f->anEdge  = e;            /* 供 tessMeshTessellateMonoRegion 使用 */
DeleteRegion(tess, reg);   /* 从字典删除，并归还区域内存 */
```

**次序结论 A**：左侧区域严格按字典序**从高到低**（`RegionAbove → RegionBelow`）
逐个完成；每完成一个就从字典中删除。因为每个区域的上/下边都在事件点终止，
其最终 `inside` 只能在此刻确定，所以必须“关闭之后再删除”，不能只删不抄
（`sweep.c:299-304` 的注释专门解释了为什么用 `FinishRegion` 而不是
`DeleteRegion`）。

### 3.3 阶段 B：右侧边插入与自顶向下重算

若还有右向边，调用（`sweep.c:1081-1083`）：

```c
AddRightEdges(tess, regUp, eBottomLeft->Onext, eTopLeft, eTopLeft, TRUE);
/*                 eFirst                    eLast       eTopLeft     cleanUp */
```

`AddRightEdges()`（`sweep.c:329-398`）分三步：

**(1) 沿 `Onext` 逆时针逐条插入**（`sweep.c:347-353`）：

```c
e = eFirst;
do {
    AddRegionBelow(tess, regUp, e->Sym);   /* 以 regUp 的字典节点为锚点插入 */
    e = e->Onext;
} while (e != eLast);
```

`AddRegionBelow()` 用 `dictInsertBefore(dict, regUp->nodeUp, regNew)`
（`sweep.c:216`）：以 `regUp` 的节点为锚点向前回溯，找到第一个满足
`leq(prev, new)` 的位置再插入（`dict.c:72-90`）。新边在字典中的最终位置由
`EdgeLeq` 的**斜率比较**决定（两条边都满足 `Dst == event`，见 `sweep.c:117-127`），
锚点只用来缩小搜索范围，**并不决定绝对次序**。

因此关键结论是：**这些出边在字典里的次序完全由 `EdgeLeq` 的斜率比较（即它们在
事件点处的几何上下次序）决定**，与 `Onext` 的遍历次序在一般情况下并不相同。由于
字典的自顶向下次序就是几何次序，随后的“自顶向下重算”实际就是**按几何次序
自上而下处理**这些出边。实测可以印证：

- `tri-cross-vertex`（事件 `(0,0)`）：`Onext` 插入链为 `→(2,0)`、`→(1,2)`、
  `→(0,2)`；重算次序为 `→(0,2)`、`→(1,2)`、`→(2,0)`（恰好是反序）。
- `4tri-shared-v`（事件 `(0,0)`，度 8）：`Onext` 插入链为 `→(0,1)`、`→(1,0)`、
  `→(1,0)`、`→(0,1)`；重算先处理 `→(0,1)`，再 `→(0,1)`，再 `→(1,0)`，最后
  `→(1,0)`——**不是**插入次序的逆序，而是按斜率排好的几何次序（两条共线出边
  相邻，由 `CheckForRightSplice` 合并）。

也就是说，“自上而下”始终成立，但这并不等于“插入次序的逆序”；插入次序与字典次序
之间没有固定关系。

**(2) 自顶向下沿字典重算绕数并 relink**（`sweep.c:362-390`）：

```c
regPrev = regUp;  ePrev = (eTopLeft==NULL) ? RegionBelow(regUp)->eUp->Rprev : eTopLeft;
for (;;) {
    reg = RegionBelow(regPrev);
    e   = reg->eUp->Sym;             /* 恢复成“从事件点出发”的方向 */
    if (e->Org != ePrev->Org) break;  /* 离开事件点的边簇 */

    if (e->Onext != ePrev) {          /* 让网格顶点环的次序与字典一致 */
        tessMeshSplice(mesh, e->Oprev, e);
        tessMeshSplice(mesh, ePrev->Oprev, e);
    }
    reg->windingNumber = regPrev->windingNumber - e->winding;
    reg->inside        = IsWindingInside(tess, reg->windingNumber);

    regPrev->dirty = TRUE;
    if (!firstTime && CheckForRightSplice(tess, regPrev)) {
        AddWinding(e, ePrev);
        DeleteRegion(tess, regPrev);
        tessMeshDelete(mesh, ePrev);
    }
    firstTime = FALSE;
    regPrev = reg;  ePrev = e;
}
regPrev->dirty = TRUE;
if (cleanUp) WalkDirtyRegions(tess, regPrev);
```

这里 `reg->windingNumber - e->winding` 的符号来自 `winding` 的定义：`regUp`
的上边方向从右到左，跨过它到下方区域时绕数**减去**该边的 `winding`。
实测（同一事件）：`regPrev` 绕数 0、被跨边 `winding = -1`，得到新区域绕数 1，
与代码一致。

**(3) 清理**（`sweep.c:394-397`）：从 `regPrev` 起 `WalkDirtyRegions()` 自下而上
检查 `CheckForLeftSplice`/`CheckForIntersect`，修正数值误差造成的次序破坏，
并删除退化两边形（`sweep.c:722-806`）。

### 3.4 一个事件的完整时序

以 `tri-cross-vertex`（三个三角形共顶点，事件点 `(0,0)`）为例，事件前字典中与
`(0,0)` 相连的两条左向边为 `(0,0)→(-2,0)` 与 `(0,0)→(0,-2)`。按源码，事件处理如下：

```
SweepEvent(v=(0,0))
├─ 定位：边环上找到已有 activeRegion 的边 → 标准两阶段
├─ regUp = TopLeftRegion(...)          /* 从该边所在区域向上走到左向边簇之上 */
├─ 阶段A: FinishLeftRegions(reg, NULL) /* 自上而下 */
│    ├─ 相邻左向边都从 v 出发 → 必要时 relink 顶点环（本例如 ePrev->Onext != e）
│    ├─ FinishRegion：抄 inside 标志给面，删除该字典区域
│    └─ 遇到上边 Org≠v 的区域 → FinishRegion 后 break
├─ 阶段B: AddRightEdges(regUp, eFirst, eTopLeft, eTopLeft, TRUE)
│    ├─ 逆时针插入 v→(2,0)、v→(1,2)、v→(0,2)（各自 Sym 入字典，Dst=v）
│    ├─ 自顶向下重算（按几何次序）：先 v→(0,2)，再 v→(1,2)，最后 v→(2,0)
│    │    w = 上方绕数 − 跨越边 winding；同斜率对可能被 CheckForRightSplice 合并
│    └─ WalkDirtyRegions：自下而上做 Dst 侧次序修复
└─ 若阶段B之前 eBottomLeft->Onext == eTopLeft（无右向边）→ ConnectRightVertex
```

本事件的具体数值（trace）：插入链 `v→(2,0), v→(1,2), v→(0,2)`；重算时先处理
`v→(0,2)` 得绕数 1（inside），再 `v→(1,2)` 得 0（outside），最后 `v→(2,0)` 得
−1（inside）。`CheckForRightSplice` 报告同斜率对（`"merge coincident origins"`），
`AddWinding` 把与之重合的另一条边并入 `v→(2,0)`，使该边绕数变为 2；随后它作为
下一条事件的右向边继续参与扫描。

“关闭几个左侧区域”由事件点左侧边簇的局部形状决定：`FinishLeftRegions()` 会
自上而下关闭所有相邻左向边都从 `v` 出发的区域，并在下一条区域的上边 `Org≠v` 时
再 `FinishRegion` 后 break（`sweep.c:297-307`）。无论数量多少，**次序不变**：
始终自上而下关闭、自上而下重算；重算的几何次序由 `EdgeLeq` 的斜率比较决定，
与 `Onext` 插入次序无固定对应关系。

### 3.5 退化与特殊路径

- **无左向边（最左端点）**：`ConnectLeftVertex()`（`sweep.c:963-1031`）用
  `tmp.eUp = vEvent->anEdge->Sym` 搜索所在区域（`sweep.c:986-989`）；
  用 `EdgeSign(eUp->Dst, vEvent, eUp->Org) == 0` 判断是否恰好落在已处理边上
  （`sweep.c:999`），是则转 `ConnectLeftDegenerate`。
  否则选 `eLo->Dst`、`eUp->Dst` 中更靠右者（`sweep.c:1007`）：
  - 若所在区域内部或为临时边：`tessMeshConnect` 连一条新边、
    `AddRegionBelow` + `ComputeWinding`，然后**递归** `SweepEvent`
    （`sweep.c:1024`），此时该顶点已有左向边，走标准两阶段；
  - 若在外部区域：不连接，直接 `AddRightEdges(vEvent->anEdge, …)`
    （`sweep.c:1029`），这些边会在后续事件处被合并。
- **无右向边（最右端点）**：`ConnectRightVertex()`（`sweep.c:809-892`）：
  先 `CheckForIntersect`（若上下边的 `Dst` 不同），再处理“边恰好经过事件点”
  的退化；非退化时连到 `eLo->Org`/`eUp->Org` 中较近者，并用
  `fixUpperEdge = TRUE` 标记为临时边（`sweep.c:878-890`）。临时边随后在
  `TopLeftRegion()`（`sweep.c:182-187`）或 `FinishLeftRegions()`
  （`sweep.c:308-313`）中被 `FixUpperEdge()` 替换为连到真正最右左端点的边。
  `alg_outline.md:185-192` 的扫描不变量要求这种临时边是该顶点的唯一右向边。
- **坐标完全相同的顶点**：在 `tessComputeInterior()` 中先合并成一个事件
  （`sweep.c:1303-1326`），`SpliceMergeVertices()`（`sweep.c:401-409`）。
  这样同一位置只处理一次，是“多扇区”能正确合并的前提。
- **同斜率/重合边**：`CheckForRightSplice()`（`sweep.c:450-509`）在
  `AddRightEdges()` 内、相交测试之前调用（`sweep.c:378-386`）；
  若两侧 `Org` 坐标相同则合并顶点并 `pqDelete` 取消其待处理事件
  （`sweep.c:491-495`）。
- **结束**：`DoneEdgeDict()`（`sweep.c:1147-1169`）断言字典最后只剩两条
  哨兵边，外加至多一条 fixable 边，且绕数为 0。

---

## 4. 多扇区相接的判定（问题 2）

### 4.1 扇区与绕数

设已处理顶点 `v` 的出边环为 `e_0, e_1, …, e_{k-1}`（`e_{i+1} = e_i->Onext`，
`k = deg(v)`）。扇区 `S_i` 是 `e_i` 与 `e_{i+1}` 之间的楔形，其左侧面为
`F_i = e_i->Lface`，绕数满足第 1.3 节的递推。若 `F_i == F_{i+1}`，则 `e_{i+1}`
是**桥**（`Lface == Rface`），两侧属于同一个面。

把一个顶点周围的扇区按面做**循环 run 划分**（相邻同面合并，首尾也合并）。
记某个面在 `v` 处有 `runs(F)` 段互不相邻的 run。

### 4.2 误连判据

> **误连（interior pinch）** 当且仅当存在某个 `F_i->inside == TRUE` 的面，
> 使 `runs(F) ≥ 2`；等价地，该内部面的 loop 中 `v` 出现两次以上。

理由：`TESSface` 只表示一个 loop（`mesh.h:92-97`）；`runs(F) ≥ 2` 说明该 loop
在 `v` 处被“捏”了一次，即 `v` 两侧的两块内部区域被并进同一个 loop。输出时
`OutputPolymesh()` 会把这个 loop 当作一个多边形输出（`tess.c:799-834`），
`OutputContours()` 同样按 loop 输出（`tess.c:894-919`），于是会出现重复顶点/
自相交的多边形。更本质地，内部面必须是 x-单调的（`alg_outline.md:179-183`；
`tess.c:387-400` 只对 `inside` 面做 `tessMeshTessellateMonoRegion()`），
而“在 `v` 处两段 run”意味着穿过 `v` 的竖直线在一侧与内部相交于两个区间，
违反单调性。

可用两条**可计算**的等价检查验证：

1. **run 计数**：`runs(F) ≥ 2` 且 `F->inside`；
2. **绕数一致性**：同属一个面的所有扇区必须绕数相同。若同一个 `F` 的两个扇区
   绕数不同，说明它们本应是两个面，却在某处被并成了一个——这同样会暴露误连
   或漏切分。第 4.1 节的 `sum_i winding == 0` 还给出一个廉价的自检。

实测中三者（closure、faceWinding、run）在 19 组 × 4 条 rule 上全部通过。

### 4.3 可成立的邻接关系

下表按“两个相邻扇区 + 它们之间的半边”分类，`w` 为该半边 `winding`：

| 相邻扇区 | 分界边 | `w` | `Lface`/`Rface` | 是否合法 | 产生方式 |
|---|---|---|---|---|---|
| 内部 – 内部（**不同**面） | 切分边 | 0 | 都在 inside | 合法（单调切分） | `ConnectLeftVertex`/`ConnectRightVertex` 加边，或 `tessMeshConnect` |
| 内部 – 内部（**不同**面） | 输入边界（叠层/嵌套轮廓） | ±1 | 都在 inside、绕数不同 | 合法（绕数规则允许时） | 输入轮廓（如 NONZERO 下嵌套两环） |
| 内部 – 外部 | 多边形边界 | ±1 | inside / outside | 合法 | 输入轮廓 |
| 外部 – 外部 | 桥/缝 | 0 | `Lface == Rface` | 合法；输出丢弃 | 哨兵边、外部 loop 的公共边 |
| 内部 – 内部（**同一**面、扇区不连续） | （仅经点 `v`） | — | 同面、多 run | **禁止（误连）** | 若出现即为缺陷 |
| 同一方向的两条出边 | 被合并 | 相加 | — | 不允许并存 | `CheckForRightSplice` + `AddWinding` |
| 完全重合的两条边 | 被合并 | 相加（可 ±2） | — | 不允许并存 | `AddWinding` + `DeleteRegion` + `tessMeshDelete` |

几组实测扇区（`S0…Sk-1`，`*` 表示 inside，`w` 为扇区绕数，`|` 标记面变化）：

**两组正方形只在一个角点接触**（`two-sq-corner`，接触点 `(0,0)`）：

```
v(0,0) deg=4 fan:
  |S0[F1 w=0]  |S1[F0* w=1]  |S2[F1 w=0]  |S3[F2* w=1]
   \_ 外部 F1 在第一段    /      \_ 外部 F1 在第二段（多 run，正常）
```

两个内部楔形分别是**不同**面 `F0`、`F2`，各自一段 run；外部 `F1` 有两段 run。
这正是“合法的点接触”：两个内部区域没有共享同一个面，因此没有误连。

**对角接触**（`diag-squares`，接触点 `(1,1)`，度 4）：

```
v(1,1) deg=4 fan: |S0[F0 w=0] |S1[F1* w=1] |S2[F0 w=0] |S3[F2* w=1]
```

外部 `F0` 占两段 run（`S0`、`S2`），两个内部面 `F1`、`F2` 各占一段——与
`two-sq-corner` 同型，合法。

**四个三角形共顶点**（`4tri-shared-v`，原点到度 8）：

```
v(0,0) deg=8 fan:
  |S0[F2 w=0] |S1[F5* w=1] |S2[F1 w=0] |S3[F4* w=1]
  |S4[F1 w=0] |S5[F6* w=1] |S6[F0 w=0] |S7[F3* w=1]
```

四个内部面对应 `F5,F4,F6,F3`，各一段；外部 `F1` 两段。仍然合法。

**两洞点接触**（`two-holes-touch`，接触点 `(5,5)`）：

```
v(5,5) deg=4 fan:
  |S0[F1* w=1] |S1[F3 w=0] |S2[F2* w=1] |S3[F4 w=0]
```

外部/洞 `F3`、`F4` 各一段，两个内部区域 `F1`、`F2` 各一段、互不相同——合法。

**嵌套轮廓：内部–内部共边与绕数不同的两个内部面**（`nested-ccw`，两条同向 CCW
轮廓；以 NONZERO 规则为例，内外两条轮廓都构成内部，所以内部之间出现共边）：
`.analysis/edges nested-ccw 2` 的输出：

```
e 4(2,2)->3(0,6)  w=0/0  L=F2(inside) R=F1(inside)    ← 内部–内部 w=0
e 7(2,4)->6(4,4)  w=-1/1 L=F1(inside) R=F3(inside)    ← 内部–内部 w=-1
```

以及扇区（`-v`，绝对绕数）：

```
v(2,2) deg=3 fan: |S0[F2* w=1] |S1[F3 w=2] |S2[F1* w=1]
```

`F1`（绕数 1）与 `F3`（绕数 2）都在 inside、绕数不同——它们是**不同**面，恰好
经过一条 `w=-1` 的边相邻。这类“内部–内部共边”在 NONZERO 下是合法的（两轮廓
各自贡献一个单位绕数）；允许的取值：一条内部–内部边若由输入边界构成，其 `w` 是 ±1；若由切分步骤
引入，则为 0。若同一个面被错误地捏成
`runs ≥ 2` 或同一面各扇区绕数不同，就会触发 4.2 的检查。

**误连长什么样**：若把上面的 `S0`、`S2` 的 inside 扇区改成同一个面，就会得到
`|S0[F* w] |S1[out] |S2[F* w] |S3[out]`，即同一个内部面出现两段 run。第 4.2
节的检查会在该顶点报错。这也解释了为什么不能用“顶点度数 > 2”判断误连：
度数大只是多扇区，关键是**内部面的 run 是否连续**。

### 4.4 为什么实现中不会把两个内部区域误连

四条机制共同保证了 4.2 的判据不被触发：

1. **同一坐标顶点先合并**（`sweep.c:1303-1326`）：保证 `v` 在排列中只出现一次，
   不会留下“同名顶点”造成的伪扇区。
2. **事件的两阶段 + relink**（`sweep.c:273-326`、`362-390`）：左侧区域关闭时
   抄写 `inside`；右侧区域的绕数按字典次序增量计算，并在 `e->Onext != ePrev`
   时用两次 `tessMeshSplice` 把顶点环调成与字典一致的次序。这保证“面”与
   “扇区”一一对应，而不是把不相邻的楔形塞进同一个 loop。
3. **同向边合并与退化处理**（`sweep.c:378-386`、`450-509`、`491-495`）：
   同斜率出边合并、重合顶点合并，消除“两条射线之间零角度扇区”的歧义。
4. **Dst 侧次序修复**（`sweep.c:722-806` 的 `CheckForLeftSplice`/`CheckForIntersect`）：
   数值误差可能破坏字典次序；这些例程用拓扑操作（split + splice）恢复次序，
   避免错误地把两个面并在一起。

反过来，**外部面**允许在 `v` 处占多段 run：外部区域本身是连通的（只经由点
`v` 也连通），它的 loop 在 `v` 处被捏一次是正常拓扑；`OutputPolymesh()` 只输出
`inside` 面（`tess.c:801-834`），外部 loop 不参与输出，因此不会造成错误多边形。
`tessMeshSetWindingNumber()`（`tess.c:545-567`）在只输出边界时也按
`Rface->inside != Lface->inside` 删除内部边，进一步保证输出只含边界。

---

## 5. 实测验证

临时校验程序位于 `.analysis/`（未跟踪）：先分别做“只算排列”和“完整三角化 +
独立绕数采样”两套验证。

### 5.1 扇区不变量检查

程序遍历每个已处理顶点，沿 `Onext` 构造扇区环，检查：

- `sum_i e_i->winding == 0`（闭环）；
- 同一 `Lface` 的扇区绕数一致（同面同绕数）；
- 内部面的循环 run 计数 ≥ 2 的次数。

```
$ ./.analysis/sector            # 19 组用例 × 4 条 winding rule（76 行输出）
quadrants            r=0  V: 9 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:0
...
two-sq-corner        r=0  V: 7 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:2
diag-squares         r=0  V: 7 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:2
4tri-shared-v        r=0  V: 9 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:2
hole-vertex          r=0  V: 8 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:0
two-holes-touch      r=0  V:11 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:0
coincident-contours  r=0  V: 4 closureFail:0 faceWindFail:0 INpinch:0 OUTpinch:0
```

覆盖的用例包括：四个象限块、两个正方形共角/共边/对角、四个三角形共顶点、
蝴蝶结（bowtie）、单轮廓自接触（figure-eight）、洞的顶点落在外部边上、
洞与外部边在某点接触、洞与洞点接触、岛与洞点接触、重叠正方形、环面、
缺口自接触、重合轮廓、三三角形共顶点。**所有用例、所有 winding rule：
closure/faceWinding 无一失败，内部面 run ≥ 2 一次也没有出现**；只有外部面
出现多 run（`OUTpinch`），与 4.4 的分析一致。

### 5.2 端到端覆盖一致性

随机生成 1–4 条整数坐标轮廓（3–10 个顶点，允许重访前面的顶点以制造点接触），
在 ODD / NONZERO / ABS_GEQ_TWO 下三角化，然后在格点偏移半格的采样点上，
用独立实现的绕数算法计算“应在内部”，并与输出三角形是否覆盖该点比较
（跳过落在边/顶点上的采样点）：

```
./.analysis/coverage iters seed grid
done iters=2000 seed=1 grid=4 tessfail=0 samples=25740 mismatches=0 pinches=0
done iters=2000 seed=2 grid=4 tessfail=0 samples=25704 mismatches=0 pinches=0
done iters=2000 seed=3 grid=4 tessfail=0 samples=25561 mismatches=0 pinches=0
done iters=2000 seed=1 grid=6 tessfail=0 samples=63516 mismatches=0 pinches=0
done iters=2000 seed=2 grid=6 tessfail=0 samples=63503 mismatches=0 pinches=0
done iters=2000 seed=3 grid=6 tessfail=0 samples=63416 mismatches=0 pinches=0
```

这六组共 267,440 个采样点，`tessfail=0`（即六组内的输入全部成功三角化），输出
覆盖与独立绕数**完全一致**，内部面多 run 计数为 0。另外用这些用例做扇区检查，
closure / faceWinding / run 三项在上述所有随机输入的成功样本上均无失败。
这从输出侧验证了：多扇区相接没有把内外或两个内部区域错误合并。

**需要如实说明的一点**：为把“内部面被捏合”查得更严，覆盖面测试还用了另一个
更激进的随机生成器（`.analysis/failrate`，允许零面积/零长度/共线轮廓；5000 例里约
4400–4700 例含退化轮廓）。统计结果：

```
iters=5000 degenerate=4568 fail=1 fail_without_degenerate=0
iters=5000 degenerate=4559 fail=0 fail_without_degenerate=0
iters=5000 degenerate=4371 fail=0 fail_without_degenerate=0
iters=5000 degenerate=4734 fail=0 fail_without_degenerate=0
```

即约 2 万例中出现 1 例 `tessTesselate` 返回 0，**且这 1 例含退化轮廓**；不含退化
轮廓的样本 0 失败。最小复现见 `.analysis/repro_degenerate.c`：三角形
`(3,1)-(0,3)-(0,4)` 与一条退化的共线四边形 `(4,0)-(3,1)-(2,2)-(1,3)` 在边
`(3,1)-(0,4)` 上部分重合，两者的 `TESS_REVERSE_CONTOURS` 都置 1。`NDEBUG` 构建下
它表现为 `tessTesselate` 返回 0（`ok=0`，不崩溃）；debug 构建下会触发
`AddRightEdges` 的 `assert( VertLeq( e->Org, e->Dst ))`（`sweep.c:350`）并中止。
纯“顶点落在边上”的退化（洞的顶点恰在外框边上、洞与外框共角、两洞点接触）
在 debug 构建下都能稳定完成（见 5.1、5.3），上述失败需要的是
**零面积/共线轮廓与真实边重合**这种更极端的退化。该失败与本文的“多扇区误连”
无关，是库对极端退化输入的独立薄弱点，记录在第 6 节。

### 5.3 具体输出的 sanity check

- `two-sq-corner`（两个 1×1 正方形只共角点）输出面积 2 = 1 + 1；点接触不产生
  共享面积，两个正方形保持为两个独立的内部面；
- `diag-squares`（对角共点）输出面积 2；
- `4tri-shared-v`（四个三角形共顶点）输出 4 个三角形，面积 8；
- `annulus-clean`（10×10 外框挖 4×4 洞，内侧环 CW，不用 REVERSE 选项）输出
  面积 84 = 100 − 16；
- `two-holes-clean`（10×10 挖两个 3×3 洞，两洞仅在 `(5,5)` 点接触，均 CW）输出
  面积 82 = 100 − 9 − 9，两个洞各自被扣除、点接触处没有漏掉的面积；
- `hole-vtx-clean`（洞的一个顶点恰落在外框底边上）输出面积 14 = 16 − 2，洞被
  完整扣除；`hole-corner-clean`（洞与外框共角点）输出面积 12 = 16 − 4。

---

## 6. 边界与风险

- 本实现以**精确坐标相等**判定“同一点”（`geom.h:46-47` 的 `VertEq`），并且
  只在 `(s,t)` 完全相同时合并顶点（`sweep.c:1305-1306`、`1308-1323`）。因此
  “多条边只在一个端点接触”能够被准确识别；但**近邻但不重合**的顶点不会被合并，
  属于 `sweep.c:894-909` 中 `TOLERANCE_NONZERO`（`sweep.c:901`）讨论的未实现
  容差场景。
- `EdgeSign` 被直接定义为 `EdgeEval`（`geom.h:52-56`），以牺牲速度换取与排序
  一致；但底层仍是浮点，极端退化输入下靠 `CheckForLeftSplice`/
  `CheckForIntersect` 的拓扑修复兜底，而非精确谓词。
- 输出阶段不再维护“面与扇区一致”：`OutputPolymesh()`/`OutputContours()`
  按 loop 直接输出（`tess.c:702-920`），所以第 4.2 节的内部面单 run 性质
  必须在扫描阶段就成立，不能期望输出阶段补救。这也说明把“内部面多 run”
  作为回归检查是有意义的。
- `tessMeshCheckMesh()`（`mesh.c:866-917`）只在 `NDEBUG` 未定义时启用，
  校验半边环的自洽性，但不检查“面是否被捏”；后者需要本报告 4.2 的扇区检查。
- **退化输入的独立薄弱点**（与多扇区误连无关）：当零面积/共线轮廓与真实边
  部分重合时，扫描可能生成 `Org == Dst` 的退化右向边，触发 `sweep.c:350` 的
  `assert( VertLeq( e->Org, e->Dst ))`；`NDEBUG` 构建下则表现为 `tessTesselate`
  返回 0。这是对随机退化输入观察到的现象（约 1/2 万），不在本文的交接/扇区
  分析范围内，但它说明“退化输入”与“多扇区相接”是两类不同的问题：前者是
  零长度边，后者是合法非零边的多端点汇聚。

---

## 7. 复现方式

校验程序均以本仓库源码直接编译（不链接 `Build/`），可直接运行 `.analysis/` 下
保留的 `.c` 源码。下面的命令都已在当前仓库验证可重现（注意 `repro_degenerate`
在 debug 构建下预期触发断言并以 134 退出，这是它要演示的现象）：

```
# 扇区不变量 + 绝对绕数（19 组用例 × 4 条 winding rule，-v 打印扇区）
cc -g -O0 -I Source -I Include -o .analysis/sector .analysis/sector.c Source/*.c -lm
./.analysis/sector -v

# 面 loop 与每条边的 winding/inside（可 grep SEAM / BOTH-IN）
cc -g -O0 -I Source -I Include -o .analysis/edges .analysis/edges.c Source/*.c -lm
./.analysis/edges two-sq-corner

# 端到端覆盖一致性（iters seed grid；ASan 版把 -O0 换成 -O0 -fsanitize=address）
cc -g -O2 -DNDEBUG -I Source -I Include -o .analysis/coverage .analysis/coverage.c Source/*.c -lm
./.analysis/coverage 2000 1 6

# 退化输入失败率的随机统计
cc -g -O2 -DNDEBUG -I Source -I Include -o .analysis/failrate .analysis/failrate.c Source/*.c -lm
./.analysis/failrate 5000 1 5

# 退化输入最小复现（NDEBUG 下打印 ok=0；debug 下触发 sweep.c:350 断言）
cc -g -O0 -I Source -I Include -o .analysis/repro_degenerate .analysis/repro_degenerate.c Source/*.c -lm
./.analysis/repro_degenerate
```

`.analysis/` 只放分析用的 `.c`，不属于库的构建（`BUILD.bazel`/`premake4.lua`），
可按需删除。第 5 节里出现的 `tri-cross-vertex`、`two-sq-corner`、`4tri-shared-v`
等用例，`sector.c` / `edges.c` / `coverage.c` 里都有对应的构造代码可查。

---

## 8. 小结

- **次序**：同一事件点上，先自上而下拆除左向边围成的活动区域（抄 `inside`、
  删字典节点、必要时 relink），再沿 `Onext` 逆时针把右向边以 `Sym` 插入字典
  锚定在 `regUp` 下（最终次序由 `EdgeLeq` 的斜率比较决定），随后自上而下增量重算绕数并
  再次 relink，最后自下而上做 `WalkDirtyRegions` 的次序修复；无左向边走
  `ConnectLeftVertex`，无右向边走 `ConnectRightVertex`（临时 `fixUpperEdge`
  边）。
- **判据**：看顶点周围扇区的面 run。内部面出现 ≥2 段互不相邻的 run（或同一
  内部面各扇区绕数不一致），就是误连；外部面多 run 属正常。
- **可成立的邻接**：内部–内部必须是不同面 + 各自连续扇区（跨 `w=0` 切分边）；
  内部–外部是 `±1` 边界；外部–外部是 `w=0` 桥；同向/重合边必须合并成一条。
  实测与随机覆盖均未发现内部面被捏合的情形。
