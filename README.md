# ColliderSystem

从零实现的 Unity 凸体碰撞检测系统。不依赖内置物理引擎(但是有使用Unity的Collider作为初始数据容器)，完整覆盖物理管线的四段：**实体收集 → 粗筛 → 精算 → 求解与事件**
---

## 管线

```
① 实体收集   ColliderDic → 按类型拆到 4 个 NativeArray（Box / Sphere / Capsule / Mesh）
       │
② 粗筛       Mesh 本地 BVH（引用计数缓存）+ 顶层 Morton 码 LBVH → 候选碰撞对（NativeStream）
       │
③ 精算       GJK 判交 → EPA 求穿透深度 → 最小平移向量（MTV）
       │
④ 求解/事件   MTV 按逆质量加权 → IJobParallelForTransform 回写 Transform
             双缓冲 HashSet 对比前后两帧 → Trigger 的 Enter / Stay / Exit
```

## 目录结构

```
Assets/ColliderSystem/
├── ColliderSystem.cs          # 主流程：收集 → 粗筛 → 精算 → 求解 → 事件
├── ColliderData.cs            # 实体与碰撞对数据结构
├── BoundingBox.cs / OrientedBoundingBox.cs / Interval.cs / Ray.cs
├── BVHTree/
│   ├── BVTTree.cs             # 顶层 BVH（Morton 码 LBVH）
│   ├── BVTJobs.cs             # 建树与查询 Job
│   ├── MeshTree.cs            # 网格本地 BVH（两层结构的底层）
│   └── MeshTreeJob.cs
├── ColliderJobs/
│   ├── ColliderHandler.cs     # 精算调度
│   ├── FillEntityJob.cs       # 并行填充世界变换与包围盒
│   └── ColliderMTVJob.cs      # 并行回写 Transform
├── Colliders/                 # MBox / MSphere / MCapsule / MMesh
└── Tool/
    ├── GJKTool.cs             # GJK 判交
    ├── EPATool.cs             # EPA 求穿透深度
    ├── OBBTool.cs
    └── GeometryMathTool.cs
```

---

## 运行

1. 用 Unity Hub 以 **2022.3.62f3c1** 打开本目录；
2. 打开 `Assets/Scenes/ColliderTestScene.unity`；
3. 场景中的 `TriggerColliderTest` 会在 `FixedUpdate` 调用 `ColliderSystem.UpdateCollision()`。
4. 该Test主要校验的是Trigger的运行数量上限，Collider之间的碰撞挤压可以使用"ColliderSystem/TestPrefab"里面的Prefab来查看碰撞挤压情况
