param (
    [string]$filename
 )

$CommitVersion = git describe --tags --dirty --always
if ($LASTEXITCODE -ne 0) { throw 'Cannot determine the Git version for SW2URDF.' }
$FileContent = 'using System.Reflection;

[assembly: AssemblyInformationalVersion("{0}")]' -f $CommitVersion
$FileContent | Out-File $filename
