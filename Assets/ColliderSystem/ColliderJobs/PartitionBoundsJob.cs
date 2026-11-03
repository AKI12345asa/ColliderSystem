using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;

[BurstCompile]
public struct PartitionBoundsJob : IJob
{
    [ReadOnly] public NativeArray<ColliderBoundsData> Bounds;
    [ReadOnly] public NativeArray<int> IsStatic;
    public NativeList<ColliderBoundsData>.ParallelWriter DynamicWriter;
    public NativeList<ColliderBoundsData>.ParallelWriter StaticWriter;

    public void Execute()
    {
        for (int i = 0; i < Bounds.Length; i++)
        {
            var bound = Bounds[i];
            if (IsStatic[bound.EntityIndex] != 0) StaticWriter.AddNoResize(bound);
            else DynamicWriter.AddNoResize(bound);
        }
    }
}
