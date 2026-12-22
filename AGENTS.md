# Repository guide for coding agents

## Scope and entry points

This is the rocos-sia fork of the Windows x64 SolidWorks COM add-in. The solution is `SW2URDF.sln`. The plugin is a classic C# .NET Framework 4.5.2 project with WinForms, WPF, embedded SolidWorks interop types and MathNet.Numerics. Use Windows PowerShell or PowerShell 7 with Visual Studio MSBuild for builds. SolidWorks automation requires a Windows desktop session.

| Area | Start here |
| --- | --- |
| COM registration, menus and document callbacks | `SW2URDF/SW/SwAddin.cs` |
| Link assignment, component selection and initial joint settings | `SW2URDF/URDFExport/ExportPropertyManager*.cs` |
| Building the tree, resolving features, inferring motion, mass and local frames | `SW2URDF/URDFExport/ExportHelperExtension.cs` |
| Final joint and link editor, axis reversal and export commands | `SW2URDF/UI/AssemblyExportForm*.cs` |
| Package writing, validation, mesh export and preferences | `SW2URDF/URDFExport/ExportHelper.cs` and `URDFPackage.cs` |
| Rotation math and binary mesh transforms | `SW2URDF/Utilities/MathOPS.cs` and `BinaryStl.cs` |
| URDF objects, attributes and XML output | `SW2URDF/URDF/` |
| Saved assembly configuration, CSV and merge | `SW2URDF/URDFExport/ConfigurationSerialization.cs`, `CSV/` and `URDFMerge/` |
| Regression tests, example assemblies and reference packages | `SW2URDF/Test/`, `examples/` |

Read the relevant partial classes together. Follow the assembly path from `ExportButtonPress` to `CreateRobotFromTreeView`, `CreateJoint`, `LocalizeJoint`, the final editor, then `ExportRobot`. The single-part path has separate export logic.

## Coordinate and state invariants

- Use meters and radians. With column vectors, the pose of joint J relative to parent P is `inverse(T_assembly_parent) * T_assembly_joint`. Express the exported axis in J with `transpose(R_assembly_joint) * axis_assembly`. Translate points but never directions or normals.
- Preserve the sign of a valid axis. The manual reference convention is start minus end. Reversing motion also changes asymmetric limits, calibration, safety bounds and mimic relationships. Check saved configuration round trips.
- A zero relative pose is valid. Reject invalid rotation matrices and zero or non-finite motion axes. Compare reconstructed rotations near pitch ±π/2 because Euler triples can differ for the same rotation.
- Resolve a component by its complete instance path. Two instances can share a file and reference different configurations. Apply the root-context component placement once.
- A component-frame STL starts in assembly coordinates and is localized once. Named assembly frames use the SolidWorks export setting directly. Test both paths. Preserve the historical example files, including the original arm's legacy pose and assembly-space meshes.
- Use `TemporaryAssemblyChanges` to restore CAD state on failure as well as success. Register inverse operations before changing mates, component fixed states, visibility or export preferences. Keep actions scoped to the intended document.
- Maintain compatibility with existing DataContract configurations. Distinguish CAD reference names, saved direction metadata and signed CSV values. Review both serialization and merge paths when adding fields.

## Build and validation

1. Read [README.md](README.md) for prerequisites and [the focused test guide](docs/solidworks-2025-testing.md) for commands. Restore with `-p:RestorePackagesConfig=true`. Supply `SolidWorksDir` if interop DLLs live outside the default install path.
2. The classic project lists source files explicitly. Add new C# files to `SW2URDF/SW2URDF.csproj`. Prefer changes in the form's partial class over hand editing generated designer files.
3. Use x64 Debug for tests. Both COM registration and a post-build RegAsm command are enabled by default in x64 builds. Pass **both** `-p:RegisterForComInterop=false` and `'-p:PostBuildEvent='` unless an installation or registration was requested.
4. Run `TestKinematics` for offline changes. Use `TestSolidWorksFrames` for export changes with SolidWorks open and no documents loaded. It opens the three fixtures read-only, exports to unique build directories and closes each fixture. Other legacy tests call `CloseAllDocuments(true)`. Avoid unfiltered test runs in a user's session.
5. Report exactly which tests ran and any missing live coverage. Keep test logs, generated packages, local CAD files and machine-specific diagnostics out of commits. Never overwrite user changes or regenerate reference assets just to satisfy a test.

## Packaging and releases

- The primary branch is `master`. Confirm the remote and intended repository before publishing. Use numeric tags such as `1.7.0` to match existing tags. Publish only when requested.
- Update the numeric assembly version in `SW2URDF/AssemblyInfo.cs`. The pre-build script `scripts/UpdateVersionInfo.ps1` generates ignored `VersionInfo.cs` from Git. Build from a clean tagged commit and check the product version before uploading.
- Run the following from a VS Developer PowerShell after restore. Release excludes the in-assembly tests. Use Inno Setup 6.7.3 or a compatible compiler.

```powershell
msbuild SW2URDF.sln -t:Rebuild -p:Configuration=Release -p:Platform=x64 -p:RegisterForComInterop=false '-p:PostBuildEvent='
ISCC.exe INSTALL\Install.iss
Get-FileHash INSTALL\Output\sw2urdfSetup.exe -Algorithm SHA256
```

- Preserve the installer AppId and add-in GUID across upgrades. Check the runtime DLL list and menu icons against `INSTALL/Install.iss` when dependencies change. Never package the complete Debug folder. Attach the executable to the release, keep generated binaries out of Git and verify the published asset against the local hash.
