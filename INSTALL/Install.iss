#define AppTitle "SolidWorks to URDF Exporter"
#define ProjectURL "https://github.com/rocos-sia/solidworks_urdf_exporter"
#define BinDir AddBackslash(SourcePath) + "..\SW2URDF\bin\x64\Release\"
#define Exporter BinDir + "SW2URDF.dll"
#define FileVersion GetVersionNumbersString(Exporter)
#define ProductVersion GetFileProductVersion(Exporter)

[Setup]
; Preserve the upstream application ID and upgrade path.
AppId={{E43E85A9-071D-430A-91B2-84B7AB923170}
AppName={#AppTitle}
AppVersion={#ProductVersion}
VersionInfoVersion={#FileVersion}
VersionInfoProductName={#AppTitle}
AppPublisher=rocos-sia
AppPublisherURL={#ProjectURL}
AppSupportURL={#ProjectURL}/issues
AppUpdatesURL={#ProjectURL}/releases
DefaultDirName={autopf}\SOLIDWORKS Corp\SOLIDWORKS\URDFExporter
PrivilegesRequired=admin
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputDir=Output
OutputBaseFilename=sw2urdfSetup
Compression=lzma
SolidCompression=yes
UninstallDisplayName={#AppTitle} {#ProductVersion}

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Files]
Source: "{#Exporter}"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}CsvHelper.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}log4net.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}MathNet.Numerics.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}solidworkstools.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}SW2URDF.png"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#BinDir}images\ros_logo_*.png"; DestDir: "{app}\images"; Flags: ignoreversion
Source: "..\LICENSE"; DestDir: "{app}"; DestName: "LICENSE.txt"; Flags: ignoreversion

[Run]
Filename: "{win}\Microsoft.NET\Framework64\v4.0.30319\RegAsm.exe"; Parameters: """{app}\SW2URDF.dll"" /codebase"; StatusMsg: "Registering SW2URDF..."; Flags: runhidden

[UninstallRun]
Filename: "{win}\Microsoft.NET\Framework64\v4.0.30319\RegAsm.exe"; Parameters: """{app}\SW2URDF.dll"" /unregister"; RunOnceId: "UnregisterSW2URDF"; Flags: runhidden
