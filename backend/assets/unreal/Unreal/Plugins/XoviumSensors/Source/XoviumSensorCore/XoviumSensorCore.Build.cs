using UnrealBuildTool;
using System.IO;

public class XoviumSensorCore : ModuleRules
{
    public XoviumSensorCore(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        CppStandard = CppStandardVersion.Cpp20;
        bUseUnity = false;
        bEnableExceptions = true; // Real GPS validates almanacs with standard exceptions.
        PrivateIncludePaths.Add(Path.Combine(ModuleDirectory, "../../ThirdParty/RealGps/include"));
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.AddRange(new[] { "Json", "JsonUtilities", "Eigen", "PhysicsCore", "Chaos", "TinyXML2", "Cbor" });
    }
}
