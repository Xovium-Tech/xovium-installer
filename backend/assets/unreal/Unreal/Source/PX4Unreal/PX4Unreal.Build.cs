using UnrealBuildTool;
using System.IO;

public class PX4Unreal : ModuleRules
{
    public PX4Unreal(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        CppStandard = CppStandardVersion.Cpp20;
        bUseUnity = false;
        PublicDependencyModuleNames.AddRange(new[] {
            "Core", "CoreUObject", "Engine", "InputCore", "DynamicTerrain", "PhysicsCore", "ProceduralMeshComponent", "Json", "RenderCore", "RHI", "ImageCore", "XoviumSensorCore", "XoviumSensorUI"
        });
        PrivateDependencyModuleNames.AddRange(new[] { "UMG", "SlateCore", "JsonUtilities" });
        string RepositoryRoot = Path.GetFullPath(Path.Combine(ModuleDirectory, "../../.."));
        PublicIncludePaths.Add(Path.Combine(RepositoryRoot, "native/include"));
        string SharedAnimation = Path.GetFullPath(Path.Combine(RepositoryRoot, "../shared/animation"));
        if (Directory.Exists(SharedAnimation)) PublicIncludePaths.Add(SharedAnimation);
        string SharedCatapult = Path.GetFullPath(Path.Combine(RepositoryRoot, "../shared/catapult"));
        if (Directory.Exists(SharedCatapult)) PublicIncludePaths.Add(SharedCatapult);
        PublicSystemIncludePaths.Add(Path.Combine(RepositoryRoot, "ThirdParty/mavlink/include"));
        ExternalDependencies.Add(Path.Combine(RepositoryRoot, "native/src/mavlink_link.cpp"));
        if (Target.Platform != UnrealTargetPlatform.Linux)
        {
            throw new BuildException("PX4Unreal currently supports Linux only.");
        }
    }
}
