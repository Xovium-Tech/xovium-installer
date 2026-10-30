using UnrealBuildTool;
public class XoviumSensorUI : ModuleRules
{
    public XoviumSensorUI(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        bUseUnity = false;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "UMG", "XoviumSensorCore", "XoviumSensorRendering", "RHI" });
        PrivateDependencyModuleNames.AddRange(new[] { "Slate", "SlateCore", "InputCore", "Json", "JsonUtilities" });
    }
}
