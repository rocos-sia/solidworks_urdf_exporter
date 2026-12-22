using SW2URDF.Utilities;
using System.Diagnostics;

namespace SW2URDF.Versioning
{
    internal class Version
    {
        public static string GetCommitVersion()
        {
            // Getting commit version which is attached to the latest git commit
            return FileVersionInfo.GetVersionInfo(typeof(Logger).Assembly.Location).ProductVersion;
        }

        public static string GetBuildVersion()
        {
            // AssemblyVersion is the numeric release version from AssemblyInfo.cs.
            return typeof(Logger).Assembly.GetName().Version.ToString();
        }
    }
}
