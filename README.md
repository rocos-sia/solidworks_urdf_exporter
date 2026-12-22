# SolidWorks to URDF Exporter

SW2URDF is a Windows add-in that exports SolidWorks parts and assemblies as robot descriptions for ROS. The [rocos-sia fork](https://github.com/rocos-sia/solidworks_urdf_exporter) focuses on joint direction, coordinate frames and mesh alignment in SolidWorks 2025.

**[Download sw2urdfSetup.exe for Windows x64](https://github.com/rocos-sia/solidworks_urdf_exporter/releases/download/1.7.1/sw2urdfSetup.exe)** · [1.7.1 release notes](https://github.com/rocos-sia/solidworks_urdf_exporter/releases/tag/1.7.1) · [Examples](examples/)

## Install or upgrade

Version 1.7.1 targets **SolidWorks 2025**. All 28 offline tests passed, including URDF and CSV checks for offset pivots. The three live assembly tests below last ran on SolidWorks 2025 SP0.0 with version 1.7.0. Live verification of the new alignment prompt is pending. Earlier releases for older versions are available from [upstream](https://github.com/ros/solidworks_urdf_exporter/releases).

1. Save your work and close SolidWorks. Download the installer from this fork's release page. The installer is unsigned. You can compare its SHA-256 with the value in the release notes using `Get-FileHash .\sw2urdfSetup.exe`.
2. Run `sw2urdfSetup.exe` with administrator privileges. Keep the default installation folder so the menu icons can be found. The installer uses the same add-in identifier as the upstream version.
3. Start SolidWorks and enable **SW2URDF** under **Tools → Add-Ins**. Open a saved part or assembly and select **Tools → Export as URDF**.

**Upgrading an existing robot?** Recompute joint kinematics and export URDF and meshes together to a fresh folder. An older CSV can carry incorrect roll angles, and an older STL may still use assembly coordinates.

## Export an assembly

1. Start with a copy of your model. The exporter can create reference geometry and save the link tree in the assembly. Resolve lightweight components and rebuild the model.
2. Assign components to the base and each child link. Choose the base frame and give links and joints unique names.
3. Choose the joint type, coordinate system and reference axis. For a revolute or continuous joint, place the frame origin on the axis within **0.01 mm**. If automatic detection cannot identify one free motion, specify all three fields explicitly.
4. Select **Preview and Export...** and check the origins, signed axes and limits. Use **Reverse axis** to change the positive direction. To replace a reference frame or axis, return to the initial setup and recompute the tree.
5. Select **Next**, review mass, inertia and visual properties, then choose **Export URDF and Meshes...** and STL. Use a ROS package name such as `arm_description`.

The assembly exporter creates a package with URDF and CSV files in `urdf/`, geometry in `meshes/`, ROS 1 launch files, configuration and an export log. Open the model at zero pose, then move one joint at a time through a small positive displacement. Check the direction against your CAD and controller conventions.

### Align an offset pivot in 1.7.1

Enable joint kinematics recomputation before preview. If a revolute or continuous joint is more than 0.01 mm off its selected axis, **URDF joint alignment** shows the joint, frame, axis and distance. Confirm **Yes** only if the selected axis is the intended mechanical pivot. **No** stops the export before any proposed corrections are applied. Version 1.7.0 stops on this condition without offering alignment.

The preview, URDF and CSV use the nearest point on the axis. The exporter compensates the visual, collision and center-of-mass origins and each direct child joint, preserving the zero pose. CAD references stay in place and the saved assembly configuration uses the original frames. Recompute kinematics on subsequent exports to apply the correction again. Export fresh STL files with the URDF.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| A link is already upside down at zero pose | Inspect the first incorrect parent-to-joint transform. Recompute old RPY values, especially near pitch ±90°. |
| The frame is correct but the mesh is displaced | Regenerate the mesh. Check the component instance and its coordinate system. |
| A positive angle moves the joint backwards | Compare axes in a common frame. Use **Reverse axis** and check the updated limits and mimic relationships. |
| A link swings around an offset pivot | Verify the reference axis. Move the reference origin onto it in SolidWorks or use the alignment prompt when available. |
| A reference cannot be resolved | Check suppression, configuration, component path and renamed features. Reselect the reference before exporting. |
| The export command is missing | Verify the add-in is enabled and a part or assembly is active. Check `%HOMEDRIVE%%HOMEPATH%\sw2urdf_logs\sw2urdf.log`. |

A joint axis is expressed in the **joint frame**. In [4_WHEELER](examples/4_WHEELER/), the left and right wheels have opposite local X signs. All four axes point in the same direction when expressed in the base frame.

### Optional color mesh conversion

For the 3DXML export path, the upstream workflow uses `scikit-robot` to convert meshes to DAE and rewrite the URDF. The 2025 regression tests cover STL.

```bash
python -m pip install -U scikit-robot
convert-urdf-mesh input.urdf --output output.urdf
```

## Build and test

Use Visual Studio 2022 with .NET desktop development, the .NET Framework 4.5.2 reference assemblies, and the SolidWorks API assemblies. Open a Developer PowerShell at the repository root.

```powershell
msbuild SW2URDF.sln -t:Restore -p:RestorePackagesConfig=true -p:Configuration=Debug -p:Platform=x64
msbuild SW2URDF.sln -t:Build -p:Configuration=Debug -p:Platform=x64 -p:RegisterForComInterop=false '-p:PostBuildEvent='
```

For a custom SolidWorks installation, pass `"-p:SolidWorksDir=D:\SOLIDWORKS"` to MSBuild with the actual directory containing the interop DLLs. The flags above disable the two registration steps for local development.

See [focused test instructions](docs/solidworks-2025-testing.md) and [repository guidance](AGENTS.md). Only run the live tests in an empty SolidWorks session. Some legacy tests close every open document.

| Regression model | What it checks |
| --- | --- |
| [3_DOF_ARM](examples/3_DOF_ARM/) | Three serial joint transforms and signed axes |
| [4_WHEELER](examples/4_WHEELER/) | Four wheel joints with mirrored local frames |
| [ORIGINAL_3_DOF_ARM](examples/ORIGINAL_3_DOF_ARM/) | Multiple instances, a singular pitch and mesh bounds reconstructed in assembly coordinates |

## Credits and license

Based on [ros/solidworks_urdf_exporter](https://github.com/ros/solidworks_urdf_exporter), originally authored by Stephen Brawner. Past supporters include PickNik Consulting, Verb Surgical, Open Robotics and Willow Garage. See the [MIT license](LICENSE) and the original [ROS tutorials](https://wiki.ros.org/sw_urdf_exporter/Tutorials).
