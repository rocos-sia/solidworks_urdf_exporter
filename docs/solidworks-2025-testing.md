# Joint frames and SolidWorks 2025 regression tests

Choose the reference coordinate system, axis and type in the SolidWorks property manager. The final joint editor keeps the reference selectors read-only because changing frames would also invalidate mesh placement, inertias and downstream transforms.

* Place the origin of a revolute or continuous joint on its reference axis, within 0.01 mm. The sign of a manually selected axis follows the exporter's historical start-minus-end convention.
* Use **Reverse axis** in the joint editor to change the positive direction. This updates hard and soft limits, calibration and mimic relationships. The setting is saved in the model configuration. Verify the resulting limits against the mechanical zero and controller conventions. A CSV with explicit kinematics contains the resulting signed vector.
* If automatic detection reports ambiguous motion, choose the joint type and both references explicitly. Set fixed joints to **fixed**. A zero relative pose is valid.
* After upgrading from an older exporter, recompute kinematics and regenerate STL files together. Reusing old CSV poses or meshes can retain the old frame errors.

## Running focused tests

Use a VS 2022 Developer PowerShell at the repository root with the .NET Framework 4.5.2 targeting pack and SolidWorks interop assemblies installed. Set the MSBuild property `SolidWorksDir` for a non-default installation.

```powershell
msbuild SW2URDF.sln -t:Restore -p:RestorePackagesConfig=true -p:Platform=x64 -p:Configuration=Debug
msbuild SW2URDF.sln -t:Build -p:Platform=x64 -p:Configuration=Debug -p:RegisterForComInterop=false '-p:PostBuildEvent='
$bin = 'SW2URDF\bin\x64\Debug'
vstest.console.exe "$bin\SW2URDF.dll" /Platform:x64 "/TestAdapterPath:$bin" '/TestCaseFilter:FullyQualifiedName~TestKinematics' /InIsolation
```

The build above skips add-in registration. The offline suite exercises rotations, binary STL localization, reference axes, state restoration, configuration persistence, direction reversal and validation.

For integration tests, start SolidWorks with no documents open. Leave the session idle until the tests finish. Run only the named suite below. Some older tests in this project close all documents.

```powershell
$env:SW2URDF_SAMPLE_DIR = (Resolve-Path examples).Path
vstest.console.exe "$bin\SW2URDF.dll" /Platform:x64 "/TestAdapterPath:$bin" '/TestCaseFilter:FullyQualifiedName~TestSolidWorksFrames' /InIsolation
```

The tests open each sample read-only, export into a unique directory under the test output's `samples` folder and close that sample. They check joint poses and signed axes for two arms and a four-wheel assembly, plus mesh bounds within 0.05 mm. The original arm fixture stores its non-base meshes in assembly coordinates and contains a legacy first-joint roll error. The test corrects the reference roll by π and reconstructs the assembly mesh bounds using the exported joint chain. It leaves the repository fixtures unchanged.
