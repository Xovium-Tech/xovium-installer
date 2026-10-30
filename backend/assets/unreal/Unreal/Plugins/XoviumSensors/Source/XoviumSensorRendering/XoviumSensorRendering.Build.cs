using UnrealBuildTool;
public class XoviumSensorRendering : ModuleRules
{
    public XoviumSensorRendering(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        CppStandard = CppStandardVersion.Cpp20;
        bUseUnity = false;
        bEnableExceptions = true; // Report OpenCV input/runtime failures through sensor diagnostics.
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "XoviumSensorCore" });
        PrivateDependencyModuleNames.AddRange(new[] { "RenderCore", "RHI", "Json", "ProceduralMeshComponent", "OpenCV", "OpenCVHelper" });
    }
}
