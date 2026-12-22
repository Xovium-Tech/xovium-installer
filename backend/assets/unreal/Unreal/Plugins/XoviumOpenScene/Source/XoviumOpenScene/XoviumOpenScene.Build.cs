using UnrealBuildTool;

public class XoviumOpenScene : ModuleRules
{
    public XoviumOpenScene(ReadOnlyTargetRules target) : base(target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PrivateDependencyModuleNames.AddRange(new[] {
            "Core", "CoreUObject", "Engine", "DynamicTerrain",
            "ProceduralMeshComponent", "LidarPointCloudRuntime", "PhysicsCore", "Json"
        });
    }
}
